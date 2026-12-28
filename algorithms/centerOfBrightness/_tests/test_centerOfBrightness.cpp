#include "centerOfBrightnessTestHelpers.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// Test constants
constexpr int32_t kDefaultBrightnessAvgPoints = 5;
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
// SINGLE UPDATE: NO PIXELS AND ONE PIXEL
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

TEST_F(CenterOfBrightnessAlgorithmTest, DarkImageSetsNoPixelTrigger) { expectNoPixelResult(update()); }

TEST_F(CenterOfBrightnessAlgorithmTest, SingleBrightPixelCentroidIsColumnThenRow) {
    // The column (50) and the row (30) are different, so the test fails if x and y are swapped.
    image.set(50, 30);

    const CenterOfBrightnessResult result = update();

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(1, result.pixelsFound);
    EXPECT_EQ(50.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(30.0F, result.centerOfBrightness[1]);
    EXPECT_FALSE(result.noPixelTrigger);
    EXPECT_FALSE(result.notExceedingBrightnessIncreaseTrigger);
}

// ============================================================================
// BRIGHTNESS INCREASE THRESHOLD AND HISTORY
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, BrightnessIncreaseThreshold) {
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.5F, 2));
    image.set(50, 50);

    // First update: there is no history, so the increase is 0 < 0.5. The result is not valid.
    const CenterOfBrightnessResult first = update();
    EXPECT_FALSE(first.valid);
    EXPECT_FALSE(first.noPixelTrigger);
    EXPECT_TRUE(first.notExceedingBrightnessIncreaseTrigger);

    // Same brightness: the history is [1, 1], so the increase is 0 < 0.5. The result is not valid.
    const CenterOfBrightnessResult same = update();
    EXPECT_FALSE(same.valid);
    EXPECT_TRUE(same.notExceedingBrightnessIncreaseTrigger);

    // 4 pixels: the old average is 1, the history is [4, 1] and the new average is 2.5.
    // The increase is (2.5 - 1) / 1 = 1.5 >= 0.5, so the result is valid.
    image.set(51, 50);
    image.set(50, 51);
    image.set(51, 51);
    const CenterOfBrightnessResult brighter = update();
    EXPECT_TRUE(brighter.valid);
    EXPECT_FALSE(brighter.notExceedingBrightnessIncreaseTrigger);
    EXPECT_EQ(4, brighter.pixelsFound);
    EXPECT_EQ(2.5F, brighter.rollingAverageBrightness);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ResetClearsBrightnessHistory) {
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.5F, kDefaultBrightnessAvgPoints));
    image.set(50, 50);
    EXPECT_FALSE(update().valid);

    // 4 pixels: the history is [4, 1].
    image.set(51, 50);
    image.set(50, 51);
    image.set(51, 51);
    EXPECT_TRUE(update().valid);

    algorithm.reset();

    // After reset, the history holds only this update, so the average is 4. Without reset, it is 3.
    const CenterOfBrightnessResult result = update();
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(result.notExceedingBrightnessIncreaseTrigger);
    EXPECT_EQ(4.0F, result.rollingAverageBrightness);
}

TEST_F(CenterOfBrightnessAlgorithmTest, SetConfigSmallerWindowKeepsNewestSamples) {
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.5F, 3));
    image.set(50, 50);
    EXPECT_FALSE(update().valid);
    EXPECT_FALSE(update().valid);

    // 4 pixels: the history is [4, 1, 1].
    image.set(51, 50);
    image.set(50, 51);
    image.set(51, 51);
    EXPECT_TRUE(update().valid);

    // N = 1 keeps only the newest sample, [4]. The old average is 4 and the new history is [4], so the increase
    // is 0. Without truncation, the history becomes [4, 4, 1], and the increase is (3 - 2) / 2 = 0.5.
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.5F, 1));
    const CenterOfBrightnessResult result = update();
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(result.notExceedingBrightnessIncreaseTrigger);
    EXPECT_EQ(4.0F, result.rollingAverageBrightness);
}

TEST_F(CenterOfBrightnessAlgorithmTest, SetConfigLargerWindowKeepsAllSamples) {
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.0F, 2));
    image.set(50, 50);
    update();
    image.set(51, 50);
    update();  // history [2, 1]

    // N = 5 keeps both samples, and the history then grows to [3, 2, 1].
    algorithm.setConfig(CenterOfBrightnessConfig::create(0.0F, 5));
    image.set(52, 50);
    EXPECT_EQ(2.0F, update().rollingAverageBrightness);
}

// ============================================================================
// IMAGE BUFFER AND REGION OF INTEREST
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, ImageAnyNonZeroValueIsBright) {
    image = TestImage(4, 4);
    image.set(1, 1, 1U);
    image.set(3, 3, 128U);

    const CenterOfBrightnessResult result = algorithm.update(image.view(), image.fullRegion());

    EXPECT_EQ(2, result.pixelsFound);
    EXPECT_EQ(2.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(2.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageCornerPixelsAreCounted) {
    // The pixel at (0, 0) is counted, and so are the pixels in the last row and the last column.
    image = TestImage(4, 4);
    image.set(0, 0);
    image.set(3, 0);
    image.set(0, 3);
    image.set(3, 3);

    const CenterOfBrightnessResult result = update();

    EXPECT_EQ(4, result.pixelsFound);
    EXPECT_EQ(1.5F, result.centerOfBrightness[0]);
    EXPECT_EQ(1.5F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageEvenRegionBounds) {
    // With cornerX = 3 and width = 4, the region has columns [3, 7).
    // With cornerY = 4 and height = 2, the region has rows [4, 6).
    image = TestImage(10, 10);
    image.set(2, 4);  // left of window
    image.set(3, 4);  // first column
    image.set(6, 5);  // last column, last row
    image.set(7, 5);  // right of window
    image.set(4, 3);  // above window
    image.set(4, 6);  // below window

    const CenterOfBrightnessResult result =
        algorithm.update(image.view(), {.cornerX = 3, .cornerY = 4, .width = 4, .height = 2});

    EXPECT_EQ(2, result.pixelsFound);
    EXPECT_EQ(4.5F, result.centerOfBrightness[0]);
    EXPECT_EQ(4.5F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageOddRegionBounds) {
    // With cornerX = 4 and width = 3, the region has columns [4, 7).
    // With cornerY = 5 and height = 1, the region has only row 5.
    image = TestImage(10, 10);
    image.set(3, 5);  // left of window
    image.set(4, 5);  // first column
    image.set(6, 5);  // last column
    image.set(7, 5);  // right of window
    image.set(5, 4);  // above window

    const CenterOfBrightnessResult result =
        algorithm.update(image.view(), {.cornerX = 4, .cornerY = 5, .width = 3, .height = 1});

    EXPECT_EQ(2, result.pixelsFound);
    EXPECT_EQ(5.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(5.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageRegionWithNoPixelsSetsNoPixelTrigger) {
    image = TestImage(6, 8);
    image.set(0, 0);
    image.set(4, 3);

    // Region fully outside the image
    expectNoPixelResult(algorithm.update(image.view(), {.cornerX = 100, .cornerY = 100, .width = 4, .height = 4}));
    expectNoPixelResult(algorithm.update(image.view(), {.cornerX = -100, .cornerY = 3, .width = 4, .height = 4}));

    // Region with zero or negative size
    expectNoPixelResult(algorithm.update(image.view(), {.cornerX = 4, .cornerY = 3, .width = 0, .height = 4}));
    expectNoPixelResult(algorithm.update(image.view(), {.cornerX = 4, .cornerY = 3, .width = 4, .height = 0}));
    expectNoPixelResult(algorithm.update(image.view(), {.cornerX = 4, .cornerY = 3, .width = -4, .height = 4}));
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageExtremeRegionValuesDoNotOverflow) {
    image = TestImage(6, 8);
    image.set(4, 3);
    constexpr int32_t kMax = std::numeric_limits<int32_t>::max();
    constexpr int32_t kMin = std::numeric_limits<int32_t>::min();

    EXPECT_EQ(1,
              algorithm.update(image.view(), {.cornerX = 0, .cornerY = 0, .width = kMax, .height = kMax}).pixelsFound);
    expectNoPixelResult(
        algorithm.update(image.view(), {.cornerX = kMax, .cornerY = kMax, .width = kMax, .height = kMax}));
    expectNoPixelResult(
        algorithm.update(image.view(), {.cornerX = kMin, .cornerY = kMin, .width = kMax, .height = kMax}));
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
        algorithm.update(image.view(), {.cornerX = 0, .cornerY = 0, .width = 100, .height = 100});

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
    algorithm.update(onePixel.view(), {.cornerX = 100, .cornerY = 100, .width = 2, .height = 2});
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
    const CobRegionOfInterest_c roi{.cornerX = 30, .cornerY = 10, .width = 20, .height = 8};
    const std::vector<CenterOfBrightnessResult> results = testCenterOfBrightness(
        0.0F, kDefaultBrightnessAvgPoints, {{diskImage(kImageRows, kImageCols, 40, 20, 6), roi}});
    EXPECT_TRUE(results[0].valid);
}

TEST(CenterOfBrightnessRegressionTest, RegionClippedAtImageCorner) {
    // The disk and the region both extend past the bottom-left corner of the image.
    const CobRegionOfInterest_c roi{.cornerX = -8, .cornerY = kImageRows - 9, .width = 16, .height = 16};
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
    const CobRegionOfInterest_c outsideImage{.cornerX = 200, .cornerY = 200, .width = 8, .height = 8};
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

// ============================================================================
// PROPERTY TESTS
// ============================================================================

namespace {

constexpr float kInf = std::numeric_limits<float>::infinity();

/*! Test image with bright pixels at the corners, on the edges and in two clusters */
TestImage propertyTestImage() {
    TestImage image(16, 20);
    image.set(0, 0);
    image.set(19, 0);
    image.set(0, 15);
    image.set(19, 15);
    image.set(10, 0);
    image.set(0, 8);
    for (int32_t row = 4; row < 7; ++row) {
        for (int32_t col = 12; col < 16; ++col) {
            image.set(col, row);
        }
    }
    for (int32_t row = 10; row < 13; ++row) {
        for (int32_t col = 3; col < 6; ++col) {
            image.set(col, row);
        }
    }
    return image;
}

/*! Make an image whose first pixels in row-major order are bright */
TestImage imageWithBrightPixels(int32_t count) {
    TestImage image(kImageRows, kImageCols);
    for (int32_t i = 0; i < count; ++i) {
        image.set(i % kImageCols, i / kImageCols);
    }
    return image;
}

}  // namespace

TEST(CenterOfBrightnessPropertyTest, PropertiesHoldForAllRegions) {
    // Regions inside, partly outside and fully outside the image, with negative, zero, small and large sizes.
    // A new algorithm with threshold 0 gives valid or no-pixel results, and one with threshold +inf gives
    // no-pixel or not-exceeding results. One algorithm keeps its brightness history over all the updates.
    const TestImage image = propertyTestImage();
    CenterOfBrightnessAlgorithm statefulAlgorithm{CenterOfBrightnessConfig::create(0.1F, 3)};
    const std::vector<int32_t> corners{-12, -1, 0, 3, 9, 15, 19, 20, 31};
    const std::vector<int32_t> sizes{-3, 0, 1, 2, 5, 8, 17, 40};

    for (const int32_t cornerX : corners) {
        for (const int32_t cornerY : corners) {
            for (const int32_t width : sizes) {
                for (const int32_t height : sizes) {
                    const CobRegionOfInterest_c roi{
                        .cornerX = cornerX, .cornerY = cornerY, .width = width, .height = height};
                    SCOPED_TRACE("roi corner (" + std::to_string(cornerX) + ", " + std::to_string(cornerY) +
                                 "), size (" + std::to_string(width) + ", " + std::to_string(height) + ")");
                    const ClippedRegion region = referenceClippedRegion(image, roi);

                    CenterOfBrightnessAlgorithm zeroThreshold{
                        CenterOfBrightnessConfig::create(0.0F, kDefaultBrightnessAvgPoints)};
                    CenterOfBrightnessAlgorithm infThreshold{
                        CenterOfBrightnessConfig::create(kInf, kDefaultBrightnessAvgPoints)};
                    expectResultProperties(zeroThreshold.update(image.view(), roi), region);
                    expectResultProperties(infThreshold.update(image.view(), roi), region);
                    expectResultProperties(statefulAlgorithm.update(image.view(), roi), region);
                }
            }
        }
    }
}

TEST(CenterOfBrightnessPropertyTest, ShiftedImageAndRegionShiftCentroid) {
    // The region has columns [1, 7) and rows [2, 8). The pixel at (8, 3) is outside the region.
    const std::vector<Eigen::Vector2i> pixels{{2, 3}, {4, 3}, {5, 6}, {3, 7}, {8, 3}};
    const CobRegionOfInterest_c roi{.cornerX = 1, .cornerY = 2, .width = 6, .height = 6};
    const TestImage baseImage = pixelsToImage(kImageRows, kImageCols, pixels);
    CenterOfBrightnessAlgorithm baseAlgorithm{CenterOfBrightnessConfig::create(0.0F, kDefaultBrightnessAvgPoints)};
    const CenterOfBrightnessResult expected = baseAlgorithm.update(baseImage.view(), roi);
    ASSERT_EQ(4, expected.pixelsFound);

    for (const auto& [dx, dy] : std::vector<std::pair<int32_t, int32_t>>{{1, 0}, {0, 1}, {17, 5}, {40, 50}}) {
        SCOPED_TRACE("shift (" + std::to_string(dx) + ", " + std::to_string(dy) + ")");
        std::vector<Eigen::Vector2i> shiftedPixels;
        for (const auto& p : pixels) {
            shiftedPixels.emplace_back(p[0] + dx, p[1] + dy);
        }
        const TestImage image = pixelsToImage(kImageRows, kImageCols, shiftedPixels);
        const CobRegionOfInterest_c shiftedRoi{
            .cornerX = roi.cornerX + dx, .cornerY = roi.cornerY + dy, .width = roi.width, .height = roi.height};
        CenterOfBrightnessAlgorithm algorithm{CenterOfBrightnessConfig::create(0.0F, kDefaultBrightnessAvgPoints)};

        const CenterOfBrightnessResult result = algorithm.update(image.view(), shiftedRoi);

        EXPECT_EQ(expected.pixelsFound, result.pixelsFound);
        EXPECT_FLOAT_EQ(expected.centerOfBrightness[0] + static_cast<float>(dx), result.centerOfBrightness[0]);
        EXPECT_FLOAT_EQ(expected.centerOfBrightness[1] + static_cast<float>(dy), result.centerOfBrightness[1]);
    }
}

// ============================================================================
// EDGE CASE TESTS
// ============================================================================

TEST_F(CenterOfBrightnessAlgorithmTest, ImageOneByOne) {
    image = TestImage(1, 1);
    image.set(0, 0);
    const CenterOfBrightnessResult result = update();
    EXPECT_TRUE(result.valid);
    EXPECT_EQ(1, result.pixelsFound);
    EXPECT_EQ(0.0F, result.centerOfBrightness[0]);
    EXPECT_EQ(0.0F, result.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageSingleRowAndSingleColumn) {
    image = TestImage(1, 10);
    image.set(2, 0);
    image.set(7, 0);
    const CenterOfBrightnessResult row = update();
    EXPECT_EQ(2, row.pixelsFound);
    EXPECT_EQ(4.5F, row.centerOfBrightness[0]);
    EXPECT_EQ(0.0F, row.centerOfBrightness[1]);

    image = TestImage(10, 1);
    image.set(0, 1);
    image.set(0, 8);
    const CenterOfBrightnessResult column = update();
    EXPECT_EQ(2, column.pixelsFound);
    EXPECT_EQ(0.0F, column.centerOfBrightness[0]);
    EXPECT_EQ(4.5F, column.centerOfBrightness[1]);
}

TEST_F(CenterOfBrightnessAlgorithmTest, ImageAllBrightClippedRegionCountsClippedArea) {
    image = TestImage(6, 8);
    std::fill(image.buffer.begin(), image.buffer.end(), uint8_t{255});

    // Columns [-2, 2) and rows [-2, 2) are clipped to [0, 2) x [0, 2).
    const CenterOfBrightnessResult topLeft =
        algorithm.update(image.view(), {.cornerX = -2, .cornerY = -2, .width = 4, .height = 4});
    EXPECT_EQ(4, topLeft.pixelsFound);
    EXPECT_EQ(0.5F, topLeft.centerOfBrightness[0]);
    EXPECT_EQ(0.5F, topLeft.centerOfBrightness[1]);

    algorithm.reset();
    // Columns [5, 10) and rows [4, 7) are clipped to [5, 8) x [4, 6).
    const CenterOfBrightnessResult bottomRight =
        algorithm.update(image.view(), {.cornerX = 5, .cornerY = 4, .width = 5, .height = 3});
    EXPECT_EQ(6, bottomRight.pixelsFound);
    EXPECT_EQ(6.0F, bottomRight.centerOfBrightness[0]);
    EXPECT_EQ(4.5F, bottomRight.centerOfBrightness[1]);
}

TEST(CenterOfBrightnessThresholdTest, IncreaseEqualToThresholdIsValid) {
    // With one point in the average, 1 then 2 bright pixels give an increase of exactly (2 - 1) / 1 = 1.
    const TestImage onePixel = imageWithBrightPixels(1);
    const TestImage twoPixels = imageWithBrightPixels(2);

    CenterOfBrightnessAlgorithm atThreshold{CenterOfBrightnessConfig::create(1.0F, 1)};
    atThreshold.update(onePixel.view(), onePixel.fullRegion());
    const CenterOfBrightnessResult equal = atThreshold.update(twoPixels.view(), twoPixels.fullRegion());
    EXPECT_TRUE(equal.valid);

    CenterOfBrightnessAlgorithm aboveThreshold{CenterOfBrightnessConfig::create(std::nextafter(1.0F, kInf), 1)};
    aboveThreshold.update(onePixel.view(), onePixel.fullRegion());
    const CenterOfBrightnessResult less = aboveThreshold.update(twoPixels.view(), twoPixels.fullRegion());
    EXPECT_FALSE(less.valid);
    EXPECT_TRUE(less.notExceedingBrightnessIncreaseTrigger);
}

TEST(CenterOfBrightnessThresholdTest, InfiniteThresholdIsNeverValid) {
    // The rolling average still uses each step: 1 / 1, (4 + 1) / 2, (16 + 4 + 1) / 3.
    CenterOfBrightnessAlgorithm algorithm{CenterOfBrightnessConfig::create(kInf, 3)};
    const std::vector<std::pair<int32_t, float>> steps{{1, 1.0F}, {4, 2.5F}, {16, 7.0F}};

    for (const auto& [pixelCount, expectedAverage] : steps) {
        SCOPED_TRACE("pixel count " + std::to_string(pixelCount));
        const TestImage image = imageWithBrightPixels(pixelCount);
        const CenterOfBrightnessResult result = algorithm.update(image.view(), image.fullRegion());
        EXPECT_FALSE(result.valid);
        EXPECT_TRUE(result.notExceedingBrightnessIncreaseTrigger);
        EXPECT_EQ(0, result.pixelsFound);
        EXPECT_EQ(expectedAverage, result.rollingAverageBrightness);
    }
}

TEST(CenterOfBrightnessThresholdTest, OnePointAverageIsCurrentBrightness) {
    // With threshold 0, a brightness decrease is not valid and an increase is valid.
    CenterOfBrightnessAlgorithm algorithm{CenterOfBrightnessConfig::create(0.0F, 1)};
    const std::vector<std::pair<int32_t, bool>> steps{{3, true}, {1, false}, {5, true}};

    for (const auto& [pixelCount, expectedValid] : steps) {
        SCOPED_TRACE("pixel count " + std::to_string(pixelCount));
        const TestImage image = imageWithBrightPixels(pixelCount);
        const CenterOfBrightnessResult result = algorithm.update(image.view(), image.fullRegion());
        EXPECT_EQ(static_cast<float>(pixelCount), result.rollingAverageBrightness);
        EXPECT_EQ(expectedValid, result.valid);
    }
}
