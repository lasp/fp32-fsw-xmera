#include "../regionsOfInterestSelectAlgorithm.h"
#include "regionsOfInterestSelectTestHelpers.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>

// Test constants
constexpr int32_t DEFAULT_MAX_SEPARATION = 1'000;
constexpr int32_t DEFAULT_MIN_DETECTION = 2;
constexpr int32_t DEFAULT_IMAGE_SIZE = 1'024;

/*! @brief Builds a validated config; a zero window size selects the full image */
RegionsOfInterestSelectConfig makeConfig(
    int32_t maxSeparation = DEFAULT_MAX_SEPARATION,
    int32_t minDetection = DEFAULT_MIN_DETECTION,
    Eigen::Vector2i const &imageSize = Eigen::Vector2i::Constant(DEFAULT_IMAGE_SIZE),
    Eigen::Vector2i const &windowCorner = Eigen::Vector2i::Zero(),
    Eigen::Vector2i const &windowSize = Eigen::Vector2i::Zero()) {
    return RegionsOfInterestSelectConfig::create(maxSeparation, minDetection, imageSize, windowCorner, windowSize);
}

/*! @brief Returns the pixel count selected for a single region at (x, y) */
int32_t selectedPixelsAt(RegionsOfInterestSelectAlgorithm const &algorithm, int32_t x, int32_t y) {
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};
    regions[0].numberOfPixels = 100;
    regions[0].centerOfBrightness << x, y;
    return algorithm.update(regions).numberOfPixels;
}

/*! @brief Test and validate RegionsOfInterestSelectAlgorithm region identification
 *
 *  This function sets up the algorithm with test regions and validates that
 *  the identified ROI matches expected behavior.
 *
 *  @param regions Input array of detected regions
 *  @param expectedCenter Expected center of the identified ROI
 *  @param expectedPixels Expected pixel count of the identified ROI
 *  @param windowCorner Optional window top-left corner
 *  @param windowWidth Optional window width (zero: no windowing)
 *  @param windowHeight Optional window height
 *  @param maxSeparation Maximum separation for region merging
 */
inline void testRegionIdentification(std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const &regions,
                                     Eigen::Vector2i const &expectedCenter,
                                     int expectedPixels,
                                     Eigen::Vector2i const &windowCorner = Eigen::Vector2i::Zero(),
                                     int32_t windowWidth = 0,
                                     int32_t windowHeight = 0,
                                     int32_t maxSeparation = DEFAULT_MAX_SEPARATION) {
    RegionsOfInterestSelectAlgorithm const algorithm{makeConfig(maxSeparation,
                                                                DEFAULT_MIN_DETECTION,
                                                                Eigen::Vector2i::Constant(DEFAULT_IMAGE_SIZE),
                                                                windowCorner,
                                                                Eigen::Vector2i(windowWidth, windowHeight))};

    RegionOfInterest result = algorithm.update(regions);

    EXPECT_EQ(expectedCenter[0], result.centerOfBrightness[0]);
    EXPECT_EQ(expectedCenter[1], result.centerOfBrightness[1]);
    EXPECT_EQ(expectedPixels, result.numberOfPixels);
}

// ============================================================================
// FIXTURE CLASS
// ============================================================================

class RegionsOfInterestSelectAlgorithmTest : public ::testing::Test {
   protected:
    RegionsOfInterestSelectAlgorithm algorithm{makeConfig()};
};

// ============================================================================
// WINDOW COMPUTATION TESTS
// ============================================================================

TEST_F(RegionsOfInterestSelectAlgorithmTest, ComputeWindowNoWindowDefined) {
    // When no window is defined, the window should cover the entire image (bounds exclusive)
    algorithm.setConfig(makeConfig(DEFAULT_MAX_SEPARATION, DEFAULT_MIN_DETECTION, Eigen::Vector2i(1'000, 2'000)));
    EXPECT_EQ(100, selectedPixelsAt(algorithm, 1, 1));
    EXPECT_EQ(100, selectedPixelsAt(algorithm, 999, 1'999));
    EXPECT_EQ(0, selectedPixelsAt(algorithm, 0, 1'000));
    EXPECT_EQ(0, selectedPixelsAt(algorithm, 1'000, 1'000));
    EXPECT_EQ(0, selectedPixelsAt(algorithm, 500, 2'000));
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, ComputeWindowValidWindow) {
    // Window with corner (300, 350) and size 400x300 spans (300, 350) to (700, 650), bounds exclusive
    algorithm.setConfig(makeConfig(DEFAULT_MAX_SEPARATION,
                                   DEFAULT_MIN_DETECTION,
                                   Eigen::Vector2i(1'000, 1'000),
                                   Eigen::Vector2i(300, 350),
                                   Eigen::Vector2i(400, 300)));
    EXPECT_EQ(100, selectedPixelsAt(algorithm, 301, 351));
    EXPECT_EQ(100, selectedPixelsAt(algorithm, 699, 649));
    EXPECT_EQ(0, selectedPixelsAt(algorithm, 300, 500));
    EXPECT_EQ(0, selectedPixelsAt(algorithm, 500, 650));
}

// ============================================================================
// REGION IDENTIFICATION TESTS
// ============================================================================

TEST_F(RegionsOfInterestSelectAlgorithmTest, EmptyRegions) {
    Eigen::Vector2i windowCorner(312, 362);  // window centered at (512, 512)
    algorithm.setConfig(makeConfig(DEFAULT_MAX_SEPARATION,
                                   DEFAULT_MIN_DETECTION,
                                   Eigen::Vector2i(1'024, 1'024),
                                   windowCorner,
                                   Eigen::Vector2i(400, 300)));
    // All regions have zero pixels - should return empty region
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    RegionOfInterest result = algorithm.update(regions);

    EXPECT_EQ(0, result.numberOfPixels);
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, SingleRegion) {
    Eigen::Vector2i windowCorner(312, 362);  // window centered at (512, 512)
    algorithm.setConfig(
        makeConfig(500, DEFAULT_MIN_DETECTION, Eigen::Vector2i(1'024, 1'024), windowCorner, Eigen::Vector2i(400, 300)));
    // Single region above threshold
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 100;
    regions[0].centerOfBrightness << 512, 384;
    regions[0].regionCorner << 487, 359;  // center (512, 384)
    regions[0].regionSize << 50, 50;

    RegionOfInterest result = algorithm.update(regions);

    EXPECT_EQ(100, result.numberOfPixels);
    EXPECT_EQ(512, result.centerOfBrightness[0]);
    EXPECT_EQ(384, result.centerOfBrightness[1]);
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, MultipleRegionsSelectsLargest) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    Eigen::Vector2i windowCorner(62, 62);  // window centered at (512, 512)
    algorithm.setConfig(
        makeConfig(50, DEFAULT_MIN_DETECTION, Eigen::Vector2i(1'024, 1'024), windowCorner, Eigen::Vector2i(900, 900)));
    // Multiple regions, should select the largest one if they're far apart (small separation prevents merging)
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 100;
    regions[0].centerOfBrightness << 200, 200;

    regions[1].numberOfPixels = 150;
    regions[1].centerOfBrightness << 800, 600;

    regions[2].numberOfPixels = 50;
    regions[2].centerOfBrightness << 400, 400;

    RegionOfInterest result = algorithm.update(regions);

    // Should return the largest region (150 pixels)
    EXPECT_EQ(150, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = regions[1].centerOfBrightness;
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, CloseRegionsMerges) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    Eigen::Vector2i windowCorner(312, 362);  // window centered at (512, 512)
    algorithm.setConfig(
        makeConfig(50, DEFAULT_MIN_DETECTION, Eigen::Vector2i(1'024, 1'024), windowCorner, Eigen::Vector2i(400, 300)));
    // Two regions close together should be merged (separation 50 is close enough)
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 100;
    regions[0].centerOfBrightness << 500, 400;

    regions[1].numberOfPixels = 80;
    regions[1].centerOfBrightness << 510, 405;

    RegionOfInterest result = algorithm.update(regions);

    // Should merge: total pixels = 180
    EXPECT_EQ(180, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = (regions[0].numberOfPixels * regions[0].centerOfBrightness +
                                       regions[1].numberOfPixels * regions[1].centerOfBrightness) /
                                      (regions[0].numberOfPixels + regions[1].numberOfPixels);
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, ThreeRegionsTwoCloseMerges) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    Eigen::Vector2i windowCorner(312, 362);  // window centered at (512, 512)
    algorithm.setConfig(
        makeConfig(50, DEFAULT_MIN_DETECTION, Eigen::Vector2i(1'024, 1'024), windowCorner, Eigen::Vector2i(400, 300)));
    // Three regions: two close together, one far away
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 100;
    regions[0].centerOfBrightness << 500, 400;

    regions[1].numberOfPixels = 80;
    regions[1].centerOfBrightness << 510, 405;

    regions[2].numberOfPixels = 50;
    regions[2].centerOfBrightness << 800, 600;  // Far away

    RegionOfInterest result = algorithm.update(regions);

    // Should merge the two close regions (180 total pixels)
    EXPECT_EQ(regions[0].numberOfPixels + regions[1].numberOfPixels, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = (regions[0].numberOfPixels * regions[0].centerOfBrightness +
                                       regions[1].numberOfPixels * regions[1].centerOfBrightness) /
                                      (regions[0].numberOfPixels + regions[1].numberOfPixels);
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, FiltersRegionsBelowThreshold) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    Eigen::Vector2i windowCorner(312, 362);  // window centered at (512, 512)
    algorithm.setConfig(
        makeConfig(DEFAULT_MAX_SEPARATION, 10, Eigen::Vector2i(1'024, 1'024), windowCorner, Eigen::Vector2i(400, 300)));
    // Regions below minimum detection threshold should be filtered
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 5;  // Below threshold
    regions[0].centerOfBrightness << 500, 400;

    regions[1].numberOfPixels = 2;  // Below threshold
    regions[1].centerOfBrightness << 510, 405;

    RegionOfInterest result = algorithm.update(regions);

    // Should return empty region since all are below threshold
    EXPECT_EQ(0, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = Eigen::Vector2i::Zero();
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, ExludeRegionsBelowThreshold) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    Eigen::Vector2i windowCorner(312, 362);  // window centered at (512, 512)
    algorithm.setConfig(
        makeConfig(DEFAULT_MAX_SEPARATION, 10, Eigen::Vector2i(1'024, 1'024), windowCorner, Eigen::Vector2i(400, 300)));
    // Regions below minimum detection threshold should be filtered
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 5;  // Below threshold
    regions[0].centerOfBrightness << 500, 400;

    regions[1].numberOfPixels = 2;  // Below threshold
    regions[1].centerOfBrightness << 510, 405;

    regions[2].numberOfPixels = 20;
    regions[2].centerOfBrightness << 520, 415;

    RegionOfInterest result = algorithm.update(regions);

    // Should return empty region since all are below threshold
    EXPECT_EQ(20, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = regions[2].centerOfBrightness;
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

// ============================================================================
// WINDOWING TESTS
// ============================================================================

TEST_F(RegionsOfInterestSelectAlgorithmTest, WindowingFiltersOutsideRegions) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    // Set up a window
    Eigen::Vector2i windowCorner(312, 234);
    algorithm.setConfig(makeConfig(DEFAULT_MAX_SEPARATION,
                                   DEFAULT_MIN_DETECTION,
                                   Eigen::Vector2i(1'024, 1'024),
                                   windowCorner,
                                   Eigen::Vector2i(400, 300)));

    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    // Region inside window
    regions[0].numberOfPixels = 100;
    regions[0].centerOfBrightness << 500, 380;

    // Region outside window
    regions[1].numberOfPixels = 150;
    regions[1].centerOfBrightness << 100, 100;

    RegionOfInterest result = algorithm.update(regions);

    // Should only consider the region inside the window (100 pixels)
    EXPECT_EQ(100, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = regions[0].centerOfBrightness;
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, WindowingAllRegionsOutsideReturnsEmpty) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    // Set up a window
    Eigen::Vector2i windowCorner(412, 309);
    algorithm.setConfig(makeConfig(DEFAULT_MAX_SEPARATION,
                                   DEFAULT_MIN_DETECTION,
                                   Eigen::Vector2i(1'024, 1'024),
                                   windowCorner,
                                   Eigen::Vector2i(200, 150)));

    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    // All regions outside window
    regions[0].numberOfPixels = 100;
    regions[0].centerOfBrightness << 100, 100;

    regions[1].numberOfPixels = 150;
    regions[1].centerOfBrightness << 800, 700;

    RegionOfInterest result = algorithm.update(regions);

    // Should return empty region
    EXPECT_EQ(0, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = Eigen::Vector2i::Zero();
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

// ============================================================================
// REGION ORDERING TESTS
// ============================================================================

TEST_F(RegionsOfInterestSelectAlgorithmTest, RegionsOrderedByPixelCount) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    // Verify that regions are processed in descending order of pixel count
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 50;
    regions[0].centerOfBrightness << 200, 200;

    regions[1].numberOfPixels = 150;  // Largest
    regions[1].centerOfBrightness << 500, 400;

    regions[2].numberOfPixels = 100;
    regions[2].centerOfBrightness << 300, 300;

    algorithm.setConfig(makeConfig(10));  // Small separation to prevent merging

    RegionOfInterest result = algorithm.update(regions);

    // Should select the largest region (150 pixels) even though it's not first
    EXPECT_EQ(150, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = regions[1].centerOfBrightness;
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

// ============================================================================
// EDGE CASE TESTS
// ============================================================================

TEST_F(RegionsOfInterestSelectAlgorithmTest, MaxNumberOfRegions) {
    // Fill all possible regions
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    for (size_t i = 0; i < MAX_NUMBER_REGIONS; ++i) {
        regions[i].numberOfPixels = 10 + i;
        regions[i].centerOfBrightness << 100 + i * 10, 100 + i * 10;
    }

    EXPECT_NO_THROW(algorithm.update(regions));
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, SetConfigReconfigures) {
    // The full-image default accepts a region at (100, 100); the new window excludes it
    EXPECT_EQ(100, selectedPixelsAt(algorithm, 100, 100));
    algorithm.setConfig(makeConfig(DEFAULT_MAX_SEPARATION,
                                   DEFAULT_MIN_DETECTION,
                                   Eigen::Vector2i(1'024, 1'024),
                                   Eigen::Vector2i(312, 234),
                                   Eigen::Vector2i(400, 300)));
    EXPECT_EQ(0, selectedPixelsAt(algorithm, 100, 100));
    EXPECT_EQ(100, selectedPixelsAt(algorithm, 500, 380));
}

TEST_F(RegionsOfInterestSelectAlgorithmTest, RegionSizeBasedOnMaxSeparation) {
    // Verify that the output region size is correctly computed
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 100;
    regions[0].centerOfBrightness << 500, 400;

    int32_t maxSep = 100;
    algorithm.setConfig(makeConfig(maxSep));

    RegionOfInterest result = algorithm.update(regions);

    // Region size is the square containing the maxSeparation circle: 2 * maxSeparation
    EXPECT_EQ(2 * maxSep, result.regionSize[0]);
    EXPECT_EQ(2 * maxSep, result.regionSize[1]);

    // 2 * maxSeparation past the int range is clamped
    algorithm.setConfig(makeConfig(INT32_MAX));
    result = algorithm.update(regions);
    EXPECT_EQ(INT32_MAX, result.regionSize[0]);
    EXPECT_EQ(INT32_MAX, result.regionSize[1]);
}

// ============================================================================
// INTEGRATION TESTS WITH REALISTIC SCENARIOS
// ============================================================================

TEST(RegionsOfInterestSelectTest, SingleBrightTarget) {
    // Simulate a single bright target detection
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 250;
    regions[0].centerOfBrightness << 512, 384;
    regions[0].regionCorner << 502, 374;  // center (512, 384)
    regions[0].regionSize << 20, 20;
    regions[0].timeTag = 1.0;

    EXPECT_NO_THROW(testRegionIdentification(regions, Eigen::Vector2i(512, 384), 250));
}

TEST(RegionsOfInterestSelectTest, MultipleTargetsSelectBrightest) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    // Multiple targets, should select the brightest
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 150;
    regions[0].centerOfBrightness << 300, 300;

    regions[1].numberOfPixels = 250;  // Brightest
    regions[1].centerOfBrightness << 512, 384;

    regions[2].numberOfPixels = 100;
    regions[2].centerOfBrightness << 700, 500;

    EXPECT_NO_THROW(testRegionIdentification(regions,
                                             Eigen::Vector2i(512, 384),
                                             250,
                                             Eigen::Vector2i::Zero(),
                                             0,
                                             0,
                                             50));  // Small separation
}

TEST(RegionsOfInterestSelectTest, SplitDetectionMerges) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    // Object split into two detections due to saturation
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    regions[0].numberOfPixels = 120;
    regions[0].centerOfBrightness << 510, 382;

    regions[1].numberOfPixels = 130;
    regions[1].centerOfBrightness << 514, 386;

    // Close separation should merge them
    RegionsOfInterestSelectAlgorithm const algorithm{makeConfig(50)};

    RegionOfInterest result = algorithm.update(regions);

    // Should merge to 250 total pixels
    EXPECT_EQ(250, result.numberOfPixels);
    Eigen::Vector2i predictedCenter = (regions[0].numberOfPixels * regions[0].centerOfBrightness +
                                       regions[1].numberOfPixels * regions[1].centerOfBrightness) /
                                      (regions[0].numberOfPixels + regions[1].numberOfPixels);
    for (auto i = 0; i < 2; ++i) {
        EXPECT_EQ(predictedCenter[i], result.centerOfBrightness[i]);
    }
}

TEST(RegionsOfInterestSelectTest, WindowedDetectionFiltersSurroundings) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    // Use windowing to focus on a specific region of the sky
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};

    // Target star in window
    regions[0].numberOfPixels = 150;
    regions[0].centerOfBrightness << 512, 384;

    // Bright star outside window
    regions[1].numberOfPixels = 300;
    regions[1].centerOfBrightness << 100, 100;

    EXPECT_NO_THROW(
        testRegionIdentification(regions, Eigen::Vector2i(512, 384), 150, Eigen::Vector2i(312, 234), 400, 300));
}

// ============================================================================
// REGRESSION TESTS AGAINST THE REFERENCE IMPLEMENTATION
// ============================================================================

namespace {
// Full-image window on the default image
RefRegionsOfInterestSelectParams fullImageParams(int32_t maxSeparation, int32_t minDetection = DEFAULT_MIN_DETECTION) {
    return {maxSeparation,
            minDetection,
            Eigen::Vector2i::Constant(DEFAULT_IMAGE_SIZE),
            Eigen::Vector2i::Zero(),
            Eigen::Vector2i::Zero()};
}
}  // namespace

TEST(RegionsOfInterestSelectRegressionTest, SetupTest) { testRegionsOfInterestSelectSetup(); }

TEST(RegionsOfInterestSelectRegressionTest, NoRegionsReturnsEmpty) {
    testRegionsOfInterestSelect({}, fullImageParams(100));
}

TEST(RegionsOfInterestSelectRegressionTest, SingleRegionKeepsOwnFields) {
    // Time tag and region center pass through; only the region size is replaced
    testRegionsOfInterestSelect({makeRegion(250, 512, 384, 3.5)}, fullImageParams(100));
}

TEST(RegionsOfInterestSelectRegressionTest, FarApartRegionsSelectLargest) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    testRegionsOfInterestSelect({makeRegion(150, 300, 300), makeRegion(250, 512, 384), makeRegion(120, 700, 500)},
                                fullImageParams(100));
}

TEST(RegionsOfInterestSelectRegressionTest, CloseRegionsMerge) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    testRegionsOfInterestSelect({makeRegion(100, 500, 400), makeRegion(80, 510, 405)}, fullImageParams(50));
}

TEST(RegionsOfInterestSelectRegressionTest, MergeIncludesValidRegionOutsideSeparation) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    // Two regions are close, so the merge uses every valid region, including the far one
    testRegionsOfInterestSelect({makeRegion(100, 500, 400), makeRegion(80, 510, 405), makeRegion(50, 800, 600)},
                                fullImageParams(200));
}

TEST(RegionsOfInterestSelectRegressionTest, BelowThresholdRegionsIgnored) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    testRegionsOfInterestSelect({makeRegion(5, 500, 400), makeRegion(9, 510, 405), makeRegion(20, 520, 415)},
                                fullImageParams(1'000, 10));
}

TEST(RegionsOfInterestSelectRegressionTest, AllBelowThresholdReturnsEmpty) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    testRegionsOfInterestSelect({makeRegion(10, 500, 400), makeRegion(3, 510, 405)}, fullImageParams(1'000, 10));
}

TEST(RegionsOfInterestSelectRegressionTest, WindowExcludesOutsideAndBoundaryRegions) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    // Window spans (312, 234) to (712, 534); bounds are exclusive
    const RefRegionsOfInterestSelectParams params{500,
                                                  DEFAULT_MIN_DETECTION,
                                                  Eigen::Vector2i(1'024, 1'024),
                                                  Eigen::Vector2i(312, 234),
                                                  Eigen::Vector2i(400, 300)};
    testRegionsOfInterestSelect({makeRegion(100, 500, 380), makeRegion(300, 100, 100), makeRegion(200, 712, 400)},
                                params);
}

TEST(RegionsOfInterestSelectRegressionTest, EmptySlotsNearOriginDoNotForceMerge) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    // Barycenter lands within maxSeparation of (0, 0), where the empty third slot sits
    testRegionsOfInterestSelect({makeRegion(200, 20, 20, 7.0), makeRegion(10, 1'000, 1'000)}, fullImageParams(100));
}

TEST(RegionsOfInterestSelectRegressionTest, SingleRegionNearOriginKeepsOwnFields) {
    testRegionsOfInterestSelect({makeRegion(200, 30, 30, 7.0)}, fullImageParams(100));
}

// ============================================================================
// PROPERTY AND EDGE CASE TESTS
// ============================================================================

TEST(RegionsOfInterestSelectPropertyTest, OutputIndependentOfInputOrder) {
    if (MAX_NUMBER_REGIONS < 3) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 3 regions this test uses";
    }
    // One merging and one non-merging input set; pixel counts are distinct so ordering is well defined
    const std::array<std::array<RegionOfInterest, 3>, 2> inputSets{{
        {makeRegion(100, 500, 400, 1.0), makeRegion(80, 510, 405, 2.0), makeRegion(50, 800, 600, 3.0)},
        {makeRegion(150, 300, 300, 1.0), makeRegion(250, 512, 384, 2.0), makeRegion(120, 700, 500, 3.0)},
    }};
    for (const auto &inputs : inputSets) {
        const RegionsOfInterestSelectAlgorithm algorithm{makeConfig(200)};
        std::array<size_t, 3> order{0, 1, 2};
        std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};
        for (size_t i = 0; i < order.size(); ++i) {
            regions[i] = inputs[order[i]];
        }
        const RegionOfInterest expected = algorithm.update(regions);
        while (std::next_permutation(order.begin(), order.end())) {
            for (size_t i = 0; i < order.size(); ++i) {
                regions[i] = inputs[order[i]];
            }
            const RegionOfInterest result = algorithm.update(regions);
            EXPECT_EQ(expected.timeTag, result.timeTag);
            EXPECT_EQ(expected.regionCorner, result.regionCorner);
            EXPECT_EQ(expected.regionSize, result.regionSize);
            EXPECT_EQ(expected.centerOfBrightness, result.centerOfBrightness);
            EXPECT_EQ(expected.numberOfPixels, result.numberOfPixels);
        }
    }
}

TEST(RegionsOfInterestSelectPropertyTest, NonEmptyOutputLiesInsideWindow) {
    // Window spans (312, 234) to (712, 534), bounds exclusive; a merged barycenter is a weighted
    // average of in-window points, so every non-empty output must stay inside
    const RegionsOfInterestSelectAlgorithm algorithm{makeConfig(300,
                                                                DEFAULT_MIN_DETECTION,
                                                                Eigen::Vector2i(1'024, 1'024),
                                                                Eigen::Vector2i(312, 234),
                                                                Eigen::Vector2i(400, 300))};
    uint32_t seed = 12'345U;
    const auto next = [&seed](int32_t modulus) {
        seed = seed * 1'103'515'245U + 12'345U;  // Deterministic LCG
        return static_cast<int32_t>((seed >> 8U) % static_cast<uint32_t>(modulus));
    };
    for (int trial = 0; trial < 2'000; ++trial) {
        std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};
        for (auto &region : regions) {
            region = makeRegion(next(500), next(1'024), next(1'024));
        }
        const RegionOfInterest result = algorithm.update(regions);
        if (result.numberOfPixels > 0) {
            EXPECT_GT(result.centerOfBrightness.x(), 312) << "trial " << trial;
            EXPECT_LT(result.centerOfBrightness.x(), 712) << "trial " << trial;
            EXPECT_GT(result.centerOfBrightness.y(), 234) << "trial " << trial;
            EXPECT_LT(result.centerOfBrightness.y(), 534) << "trial " << trial;
        }
    }
}

TEST(RegionsOfInterestSelectEdgeCaseTest, DetectionThresholdIsExclusive) {
    const RegionsOfInterestSelectAlgorithm algorithm{makeConfig(DEFAULT_MAX_SEPARATION, 10)};
    EXPECT_EQ(0, algorithm.update({makeRegion(10, 500, 400)}).numberOfPixels);
    EXPECT_EQ(11, algorithm.update({makeRegion(11, 500, 400)}).numberOfPixels);

    // A zero threshold accepts a single-pixel region
    const RegionsOfInterestSelectAlgorithm zeroThreshold{makeConfig(DEFAULT_MAX_SEPARATION, 0)};
    EXPECT_EQ(1, zeroThreshold.update({makeRegion(1, 500, 400)}).numberOfPixels);
}

TEST(RegionsOfInterestSelectEdgeCaseTest, SeparationBoundaryIsExclusive) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    // Barycenter is (500, 500): region A is 50 px away, region B exactly 150 px away
    const std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{makeRegion(300, 450, 500),
                                                                   makeRegion(100, 650, 500)};

    const RegionOfInterest atBoundary = RegionsOfInterestSelectAlgorithm{makeConfig(150)}.update(regions);
    EXPECT_EQ(300, atBoundary.numberOfPixels);  // B not close: no merge, largest region returned
    EXPECT_EQ(Eigen::Vector2i(450, 500), atBoundary.centerOfBrightness);

    const RegionOfInterest pastBoundary = RegionsOfInterestSelectAlgorithm{makeConfig(151)}.update(regions);
    EXPECT_EQ(400, pastBoundary.numberOfPixels);  // Both close: merged at the barycenter
    EXPECT_EQ(Eigen::Vector2i(500, 500), pastBoundary.centerOfBrightness);
}

TEST(RegionsOfInterestSelectEdgeCaseTest, TiedLargestRegionsPreferEarlierSlot) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    // Far apart, so no merge: the tied 200 px regions resolve by input slot
    const RegionsOfInterestSelectAlgorithm algorithm{makeConfig(100)};
    const RegionOfInterest a = makeRegion(200, 100, 100, 1.0);
    const RegionOfInterest b = makeRegion(200, 800, 600, 2.0);
    EXPECT_EQ(Eigen::Vector2i(100, 100), algorithm.update({a, b}).centerOfBrightness);
    EXPECT_EQ(Eigen::Vector2i(800, 600), algorithm.update({b, a}).centerOfBrightness);
}

TEST(RegionsOfInterestSelectEdgeCaseTest, CoincidentRegionsMerge) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    testRegionsOfInterestSelect({makeRegion(100, 500, 400), makeRegion(60, 500, 400)}, fullImageParams(50));
}

TEST(RegionsOfInterestSelectEdgeCaseTest, LargeRegionsDoNotOverflow) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    // On a 2048x2048 image, pixels * coordinate exceeds int32
    const RegionsOfInterestSelectAlgorithm algorithm{
        makeConfig(500, DEFAULT_MIN_DETECTION, Eigen::Vector2i(2'048, 2'048))};
    const RegionOfInterest result =
        algorithm.update({makeRegion(1'500'000, 2'000, 1'000), makeRegion(1'400'000, 2'010, 1'005)});
    EXPECT_EQ(2'900'000, result.numberOfPixels);
    EXPECT_EQ(Eigen::Vector2i(2'004, 1'002), result.centerOfBrightness);
}

TEST(RegionsOfInterestSelectEdgeCaseTest, MergedPixelCountClampsToIntRange) {
    if (MAX_NUMBER_REGIONS < 2) {
        GTEST_SKIP() << "MAX_NUMBER_REGIONS is less than the 2 regions this test uses";
    }
    const RegionsOfInterestSelectAlgorithm algorithm{makeConfig(50)};
    const RegionOfInterest result =
        algorithm.update({makeRegion(2'000'000'000, 500, 400), makeRegion(2'000'000'000, 500, 400)});
    EXPECT_EQ(INT32_MAX, result.numberOfPixels);
    EXPECT_EQ(Eigen::Vector2i(500, 400), result.centerOfBrightness);
}
