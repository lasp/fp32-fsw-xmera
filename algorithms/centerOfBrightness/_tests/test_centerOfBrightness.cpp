#include "centerOfBrightnessTestHelpers.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <limits>
#include <memory>
#include <vector>

// Test constants
constexpr int32_t kDefaultBrightnessAvgPoints = 5;
constexpr float kTestTolerance = 1e-4F;
constexpr int32_t kImageRows = 64;
constexpr int32_t kImageCols = 64;

// ============================================================================
// FIXTURE CLASS
// ============================================================================

class CenterOfBrightnessAlgorithmTest : public ::testing::Test {
   protected:
    CenterOfBrightnessAlgorithm algorithm{CenterOfBrightnessConfig::create(0.0F, kDefaultBrightnessAvgPoints)};
    TestImage image{kImageRows, kImageCols};

    CenterOfBrightnessResult update() { return algorithm.update(image.view(), image.fullRegion()); }
};

// ============================================================================
// CONFIG VALIDATION AND ROUND TRIP
// ============================================================================

TEST(CenterOfBrightnessConfigTest, SetupTest) { testCenterOfBrightnessSetup(); }

// ============================================================================
// IMAGE WITH NO BRIGHT PIXELS → NO PIXEL TRIGGER
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, DarkImageSetsNoPixelTrigger) {
    CenterOfBrightnessResult result = update();

    EXPECT_FALSE(result.valid);
    EXPECT_EQ(0, result.pixelsFound);
    EXPECT_NEAR(0.0F, result.centerOfBrightness[0], kTestTolerance);
    EXPECT_NEAR(0.0F, result.centerOfBrightness[1], kTestTolerance);
    EXPECT_NEAR(0.0F, result.rollingAverageBrightness, kTestTolerance);
    EXPECT_TRUE(result.noPixelTrigger);
    EXPECT_FALSE(result.notExceedingBrightnessIncreaseTrigger);
}

// ============================================================================
// ONE BRIGHT PIXEL → CENTROID AT THAT PIXEL
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, SingleBrightPixelCentroidAtPixel) {
    image.set(50, 30);

    CenterOfBrightnessResult result = update();

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(1, result.pixelsFound);
    EXPECT_NEAR(50.0F, result.centerOfBrightness[0], kTestTolerance);
    EXPECT_NEAR(30.0F, result.centerOfBrightness[1], kTestTolerance);
    EXPECT_FALSE(result.noPixelTrigger);
    EXPECT_FALSE(result.notExceedingBrightnessIncreaseTrigger);
}

// ============================================================================
// SYMMETRIC PIXEL PATTERN → CENTROID AT CENTER
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, SymmetricPixelPatternCentroidAtCenter) {
    // Four symmetric pixels around (50, 50)
    image.set(49, 49);
    image.set(51, 49);
    image.set(49, 51);
    image.set(51, 51);

    CenterOfBrightnessResult result = update();

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(4, result.pixelsFound);
    EXPECT_NEAR(50.0F, result.centerOfBrightness[0], kTestTolerance);
    EXPECT_NEAR(50.0F, result.centerOfBrightness[1], kTestTolerance);
}

// ============================================================================
// BRIGHTNESS THRESHOLD VALIDATION
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, BrightnessIncreaseThresholdInvalidatesResult) {
    // Set a high brightness increase threshold
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.5F, 2));

    image.set(50, 50);

    // First call: no prior history, brightnessIncrease = 0.0 < 0.5 threshold → not valid
    CenterOfBrightnessResult result1 = update();
    EXPECT_FALSE(result1.valid);
    EXPECT_FALSE(result1.noPixelTrigger);  // pixels were found
    EXPECT_TRUE(result1.notExceedingBrightnessIncreaseTrigger);

    // Second call with same data: increase = 0.0 < 0.5 threshold, still not valid
    CenterOfBrightnessResult result2 = update();
    EXPECT_FALSE(result2.valid);
    EXPECT_TRUE(result2.notExceedingBrightnessIncreaseTrigger);
}

TEST_F(CenterOfBrightnessAlgorithmTest, BrightnessIncreaseAboveThresholdValidatesResult) {
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.5F, 2));

    image.set(50, 50);

    // First call: establishes brightness history with 1 pixel (avgOld = 0 → increase = 0)
    CenterOfBrightnessResult result1 = update();
    EXPECT_FALSE(result1.valid);

    // Second call with 4 pixels: avgOld = 1.0, history becomes [4, 1], avgNew = 2.5
    // increase = (2.5 - 1.0) / 1.0 = 1.5 >= 0.5 threshold → valid
    image.set(51, 50);
    image.set(50, 51);
    image.set(51, 51);

    CenterOfBrightnessResult result2 = update();
    EXPECT_TRUE(result2.valid);
    EXPECT_FALSE(result2.notExceedingBrightnessIncreaseTrigger);
    EXPECT_EQ(4, result2.pixelsFound);
}

// ============================================================================
// ROLLING AVERAGE BRIGHTNESS TRACKING
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, RollingAverageBrightnessTracking) {
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.0F, 3));

    image.set(50, 50);

    // First update establishes initial brightness
    CenterOfBrightnessResult result1 = update();
    EXPECT_GT(result1.rollingAverageBrightness, 0.0F);
    float firstBrightness = result1.rollingAverageBrightness;

    // Second update with same data should give similar brightness
    CenterOfBrightnessResult result2 = update();
    EXPECT_NEAR(firstBrightness, result2.rollingAverageBrightness, kTestTolerance);
}

// ============================================================================
// RESET CLEARS BRIGHTNESS HISTORY
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, ResetClearsBrightnessHistory) {
    image.set(50, 50);

    // Build up some brightness history
    update();
    update();

    // Reset should clear it
    algorithm.reset();

    // After reset, the first call should behave like a fresh start
    // (no prior brightness history, so averageBrightnessOld = 0)
    CenterOfBrightnessResult result = update();
    EXPECT_TRUE(result.valid);
    EXPECT_FALSE(result.noPixelTrigger);
}

// ============================================================================
// IMAGE BUFFER AND REGION OF INTEREST
// ============================================================================

namespace {

/*! Make sure that the result is correct for an update that found no bright pixels */
void expectNoPixelResult(const CenterOfBrightnessResult& result) {
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(0, result.pixelsFound);
    EXPECT_EQ(0.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(0.0F, result.centerOfBrightness[1]);
    EXPECT_EQ(0.0F, result.rollingAverageBrightness);
    EXPECT_TRUE(result.noPixelTrigger);
    EXPECT_FALSE(result.notExceedingBrightnessIncreaseTrigger);
}

}  // namespace

TEST_F(CenterOfBrightnessAlgorithmTest, ImageCentroidIsColumnThenRow) {
    image = TestImage(8, 10);
    image.set(3, 5);

    const CenterOfBrightnessResult result = algorithm.update(image.view(), image.fullRegion());

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(1, result.pixelsFound);
    EXPECT_EQ(3.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(5.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageAnyNonZeroValueIsBright) {
    image = TestImage(4, 4);
    image.set(1, 1, 1U);
    image.set(3, 3, 128U);

    const CenterOfBrightnessResult result = algorithm.update(image.view(), image.fullRegion());

    EXPECT_EQ(2, result.pixelsFound);
    EXPECT_EQ(2.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(2.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImagePixelAtOriginIsCounted) {
    image = TestImage(4, 4);
    image.set(0, 0);
    image.set(2, 2);

    const CenterOfBrightnessResult result = algorithm.update(image.view(), image.fullRegion());

    EXPECT_EQ(2, result.pixelsFound);
    EXPECT_EQ(1.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(1.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageEvenRegionBounds) {
    // With centerX = 5 and width = 4, the region has columns [3, 7).
    // With centerY = 5 and height = 2, the region has rows [4, 6).
    image = TestImage(10, 10);
    image.set(2, 4);  // left of window
    image.set(3, 4);  // first column
    image.set(6, 5);  // last column, last row
    image.set(7, 5);  // right of window
    image.set(4, 3);  // above window
    image.set(4, 6);  // below window

    const CenterOfBrightnessResult result =
        algorithm.update(image.view(), {.centerX = 5, .centerY = 5, .width = 4, .height = 2});

    EXPECT_EQ(2, result.pixelsFound);
    EXPECT_EQ(4.5F, result.centerOfBrightness[0]);
    EXPECT_EQ(4.5F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageOddRegionBounds) {
    // With centerX = 5 and width = 3, the region has columns [4, 7).
    // With centerY = 5 and height = 1, the region has only row 5.
    image = TestImage(10, 10);
    image.set(3, 5);  // left of window
    image.set(4, 5);  // first column
    image.set(6, 5);  // last column
    image.set(7, 5);  // right of window
    image.set(5, 4);  // above window

    const CenterOfBrightnessResult result =
        algorithm.update(image.view(), {.centerX = 5, .centerY = 5, .width = 3, .height = 1});

    EXPECT_EQ(2, result.pixelsFound);
    EXPECT_EQ(5.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(5.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageRegionIsClippedAtImageEdges) {
    image = TestImage(6, 8);
    image.set(0, 0);
    image.set(7, 5);

    // The region has its center on the top-left corner, and it has columns [-4, 4) and rows [-4, 4).
    const CenterOfBrightnessResult topLeft =
        algorithm.update(image.view(), {.centerX = 0, .centerY = 0, .width = 8, .height = 8});
    EXPECT_EQ(1, topLeft.pixelsFound);
    EXPECT_EQ(0.0F, topLeft.centerOfBrightness[0]);
    EXPECT_EQ(0.0F, topLeft.centerOfBrightness[1]);

    algorithm.reset();
    // A region that is larger than the image includes all of the image.
    const CenterOfBrightnessResult all =
        algorithm.update(image.view(), {.centerX = 4, .centerY = 3, .width = 100, .height = 100});
    EXPECT_EQ(2, all.pixelsFound);
    EXPECT_EQ(3.5F, all.centerOfBrightness[0]);
    EXPECT_EQ(2.5F, all.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageRegionOutsideImageSetsNoPixelTrigger) {
    image = TestImage(6, 8);
    image.set(0, 0);
    expectNoPixelResult(algorithm.update(image.view(), {.centerX = 100, .centerY = 100, .width = 4, .height = 4}));
    expectNoPixelResult(algorithm.update(image.view(), {.centerX = -100, .centerY = 3, .width = 4, .height = 4}));
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageEmptyRegionSetsNoPixelTrigger) {
    image = TestImage(6, 8);
    image.set(4, 3);
    expectNoPixelResult(algorithm.update(image.view(), {.centerX = 4, .centerY = 3, .width = 0, .height = 4}));
    expectNoPixelResult(algorithm.update(image.view(), {.centerX = 4, .centerY = 3, .width = 4, .height = 0}));
    expectNoPixelResult(algorithm.update(image.view(), {.centerX = 4, .centerY = 3, .width = -4, .height = 4}));
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageExtremeRegionValuesDoNotOverflow) {
    image = TestImage(6, 8);
    image.set(4, 3);
    constexpr int32_t kMax = std::numeric_limits<int32_t>::max();
    constexpr int32_t kMin = std::numeric_limits<int32_t>::min();

    EXPECT_EQ(1,
              algorithm.update(image.view(), {.centerX = 0, .centerY = 0, .width = kMax, .height = kMax}).pixelsFound);
    expectNoPixelResult(
        algorithm.update(image.view(), {.centerX = kMax, .centerY = kMax, .width = kMax, .height = kMax}));
    expectNoPixelResult(
        algorithm.update(image.view(), {.centerX = kMin, .centerY = kMin, .width = kMax, .height = kMax}));
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageRowPaddingIsIgnored) {
    image = TestImage(4, 4, 3);
    image.set(1, 2);
    // The algorithm must ignore the non-zero bytes in the padding after each row.
    for (int32_t row = 0; row < image.rows; ++row) {
        for (int32_t pad = image.cols; pad < image.strideBytes; ++pad) {
            image.set(pad, row);
        }
    }

    const CenterOfBrightnessResult result =
        algorithm.update(image.view(), {.centerX = 2, .centerY = 2, .width = 100, .height = 100});

    EXPECT_EQ(1, result.pixelsFound);
    EXPECT_EQ(1.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(2.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageInvalidViewSetsNoPixelTrigger) {
    image = TestImage(4, 4);
    image.set(1, 1);
    const CobRegionOfInterest_c roi = image.fullRegion();

    expectNoPixelResult(algorithm.update({.pixels = nullptr, .rows = 4, .cols = 4, .strideBytes = 4}, roi));
    expectNoPixelResult(algorithm.update({.pixels = image.buffer.data(), .rows = 0, .cols = 4, .strideBytes = 4}, roi));
    expectNoPixelResult(algorithm.update({.pixels = image.buffer.data(), .rows = 4, .cols = 0, .strideBytes = 4}, roi));
    expectNoPixelResult(
        algorithm.update({.pixels = image.buffer.data(), .rows = -1, .cols = 4, .strideBytes = 4}, roi));
    expectNoPixelResult(algorithm.update({.pixels = image.buffer.data(), .rows = 4, .cols = 4, .strideBytes = 3}, roi));
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageInvalidInputDoesNotChangeBrightnessHistory) {
    TestImage onePixel(4, 4);
    onePixel.set(1, 1);
    TestImage threePixels(4, 4);
    threePixels.set(1, 1);
    threePixels.set(2, 2);
    threePixels.set(3, 3);

    CenterOfBrightnessAlgorithm reference{CenterOfBrightnessConfig::create(0.0F, kDefaultBrightnessAvgPoints)};
    reference.update(onePixel.view(), onePixel.fullRegion());
    const CenterOfBrightnessResult expected = reference.update(threePixels.view(), threePixels.fullRegion());

    algorithm.update(onePixel.view(), onePixel.fullRegion());
    algorithm.update({.pixels = nullptr, .rows = 4, .cols = 4, .strideBytes = 4}, onePixel.fullRegion());
    algorithm.update(onePixel.view(), {.centerX = 100, .centerY = 100, .width = 2, .height = 2});
    const CenterOfBrightnessResult result = algorithm.update(threePixels.view(), threePixels.fullRegion());

    EXPECT_EQ(expected.rollingAverageBrightness, result.rollingAverageBrightness);
    EXPECT_EQ(expected.valid, result.valid);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageLargeRegionCentroidIsExact) {
    // All pixels of a 2001 x 3001 image are bright. The coordinate sums (approximately 4.5e9 and 3.0e9) are
    // much more than 2^24. For values more than 2^24, float sums do not keep integer precision.
    // The correct centroid is (1500, 1000).
    image = TestImage(2001, 3001);
    std::fill(image.buffer.begin(), image.buffer.end(), uint8_t{255});

    const CenterOfBrightnessResult result = update();

    EXPECT_EQ(2001 * 3001, result.pixelsFound);
    EXPECT_EQ(1500.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(1000.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageCentroidKeepsFraction) {
    // Pixels at columns 1000, 1001, and 1001 give x = 1000 + 2 / 3.
    // Pixels at rows 7, 7, and 6 give y = 6 + 2 / 3.
    image = TestImage(8, 1002);
    image.set(1000, 7);
    image.set(1001, 7);
    image.set(1001, 6);

    const CenterOfBrightnessResult result = update();

    EXPECT_FLOAT_EQ(1000.0F + 2.0F / 3.0F, result.centerOfBrightness[0]);
    EXPECT_FLOAT_EQ(6.0F + 2.0F / 3.0F, result.centerOfBrightness[1]);
}

// ============================================================================
// REGRESSION TESTS: ALGORITHM VS REFERENCE
// ============================================================================

TEST(CenterOfBrightnessRegressionTest, DiskInFullImage) {
    const std::vector<CenterOfBrightnessResult> results = testCenterOfBrightness(
        0.0F, kDefaultBrightnessAvgPoints, {fullRegionStep(diskImage(kImageRows, kImageCols, 40, 20, 6))});
    EXPECT_TRUE(results[0].valid);
}

TEST(CenterOfBrightnessRegressionTest, RegionCutsDisk) {
    // The region has rows [10, 18), so it includes only the top half of the disk.
    const CobRegionOfInterest_c roi{.centerX = 40, .centerY = 14, .width = 20, .height = 8};
    const std::vector<CenterOfBrightnessResult> results = testCenterOfBrightness(
        0.0F, kDefaultBrightnessAvgPoints, {{diskImage(kImageRows, kImageCols, 40, 20, 6), roi}});
    EXPECT_TRUE(results[0].valid);
}

TEST(CenterOfBrightnessRegressionTest, RegionClippedAtImageCorner) {
    // The disk and the region both extend past the bottom-left corner of the image.
    const CobRegionOfInterest_c roi{.centerX = 0, .centerY = kImageRows - 1, .width = 16, .height = 16};
    const std::vector<CenterOfBrightnessResult> results = testCenterOfBrightness(
        0.0F, kDefaultBrightnessAvgPoints, {{diskImage(kImageRows, kImageCols, 2, kImageRows - 3, 5), roi}});
    EXPECT_TRUE(results[0].valid);
}

TEST(CenterOfBrightnessRegressionTest, BrightnessIncreaseOverSteps) {
    // Disk radii 3, 3, 5, 5, 2: the brightness stays the same, increases, then decreases.
    std::vector<CenterOfBrightnessStep> steps;
    for (const int32_t radius : {3, 3, 5, 5, 2}) {
        steps.push_back(fullRegionStep(diskImage(kImageRows, kImageCols, 30, 30, radius)));
    }
    const std::vector<CenterOfBrightnessResult> results = testCenterOfBrightness(0.2F, 3, steps);
    EXPECT_TRUE(results[0].notExceedingBrightnessIncreaseTrigger);
    EXPECT_TRUE(results[2].valid);
    EXPECT_TRUE(results[4].notExceedingBrightnessIncreaseTrigger);
}

TEST(CenterOfBrightnessRegressionTest, StepsWithNoPixelsDoNotChangeHistory) {
    const CobRegionOfInterest_c outsideImage{.centerX = 200, .centerY = 200, .width = 8, .height = 8};
    const std::vector<CenterOfBrightnessResult> results =
        testCenterOfBrightness(0.1F,
                               3,
                               {fullRegionStep(diskImage(kImageRows, kImageCols, 30, 30, 3)),
                                fullRegionStep(TestImage(kImageRows, kImageCols)),
                                {diskImage(kImageRows, kImageCols, 30, 30, 3), outsideImage},
                                fullRegionStep(diskImage(kImageRows, kImageCols, 30, 30, 5))});
    EXPECT_TRUE(results[1].noPixelTrigger);
    EXPECT_TRUE(results[2].noPixelTrigger);
    EXPECT_TRUE(results[3].valid);
}

TEST(CenterOfBrightnessRegressionTest, HistoryLongerThanAverageWindow) {
    // With 2 points in the average, the oldest brightness value leaves the history at each step after the second.
    std::vector<CenterOfBrightnessStep> steps;
    for (const int32_t radius : {4, 7, 2, 6, 6, 3}) {
        steps.push_back(fullRegionStep(diskImage(kImageRows, kImageCols, 25, 35, radius)));
    }
    const std::vector<CenterOfBrightnessResult> results = testCenterOfBrightness(0.0F, 2, steps);
    EXPECT_TRUE(results[1].valid);
    EXPECT_TRUE(results[2].notExceedingBrightnessIncreaseTrigger);
}
