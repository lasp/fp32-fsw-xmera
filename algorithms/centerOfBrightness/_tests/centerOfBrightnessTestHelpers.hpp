#ifndef CENTER_OF_BRIGHTNESS_TEST_HELPERS_HPP
#define CENTER_OF_BRIGHTNESS_TEST_HELPERS_HPP

#include "../centerOfBrightnessAlgorithm.h"
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <string>
#include <utility>
#include <vector>

// ============================================================================
// TEST IMAGE
// ============================================================================

/*! Single-channel 8-bit test image that holds its pixel buffer, with optional row padding */
struct TestImage {
    int32_t rows;
    int32_t cols;
    int32_t strideBytes;
    std::vector<uint8_t> buffer;

    TestImage(int32_t numRows, int32_t numCols, int32_t padding = 0)
        : rows(numRows),
          cols(numCols),
          strideBytes(numCols + padding),
          buffer(static_cast<size_t>(numRows) * static_cast<size_t>(numCols + padding), 0U) {}

    void set(int32_t col, int32_t row, uint8_t value = 255U) {
        buffer[static_cast<size_t>(row) * static_cast<size_t>(strideBytes) + static_cast<size_t>(col)] = value;
    }

    bool isSet(int32_t col, int32_t row) const {
        return buffer[static_cast<size_t>(row) * static_cast<size_t>(strideBytes) + static_cast<size_t>(col)] != 0U;
    }

    ImageView_c view() const {
        return {.pixels = buffer.data(), .rows = rows, .cols = cols, .strideBytes = strideBytes};
    }
    CobRegionOfInterest_c fullRegion() const {
        return {.centerX = cols / 2, .centerY = rows / 2, .width = cols, .height = rows};
    }
};

/*! Make an image of the given size with all pixels at 0, then set the given (x = column, y = row) pixels */
inline TestImage pixelsToImage(int32_t rows, int32_t cols, const std::vector<Eigen::Vector2i>& pixels) {
    TestImage image(rows, cols);
    for (const auto& p : pixels) {
        image.set(p[0], p[1]);
    }
    return image;
}

// ============================================================================
// REFERENCE STATE (brightness history for multi-step testing)
// ============================================================================

struct ReferenceState {
    std::deque<float> brightnessHistory;
    int32_t maxHistorySize = 1;
};

// ============================================================================
// REFERENCE IMPLEMENTATION
// ============================================================================

/*! Reference result for a list of different bright pixel coordinates (x = column, y = row) */
inline CenterOfBrightnessResult referenceUpdate(const std::vector<Eigen::Vector2i>& pixels,
                                                float brightnessThreshold,
                                                ReferenceState& state) {
    // Calculate the centroid of the bright pixels
    Eigen::Vector2f centroid = Eigen::Vector2f::Zero();
    int32_t count = 0;
    for (const auto& p : pixels) {
        centroid[0] += static_cast<float>(p[0]);
        centroid[1] += static_cast<float>(p[1]);
        ++count;
    }
    if (count > 0) {
        centroid /= static_cast<float>(count);
    }

    // Build result (matching defaults in CenterOfBrightnessResult)
    CenterOfBrightnessResult result{};
    result.noPixelTrigger = count == 0;

    if (count > 0) {
        // Compute old brightness average
        float avgOld = 0.0F;
        if (!state.brightnessHistory.empty()) {
            float sum = 0.0F;
            for (float v : state.brightnessHistory) {
                sum += v;
            }
            avgOld = sum / static_cast<float>(state.brightnessHistory.size());
        }

        // Update history: grow if not at full size, then shift and insert at front
        if (static_cast<int32_t>(state.brightnessHistory.size()) < state.maxHistorySize) {
            state.brightnessHistory.push_back(0.0F);
        }
        for (auto i = static_cast<int>(state.brightnessHistory.size()) - 1; i > 0; --i) {
            state.brightnessHistory[static_cast<size_t>(i)] = state.brightnessHistory[static_cast<size_t>(i - 1)];
        }
        state.brightnessHistory[0] = static_cast<float>(count);

        // Compute new brightness average
        float sumNew = 0.0F;
        for (float v : state.brightnessHistory) {
            sumNew += v;
        }
        float avgNew = sumNew / static_cast<float>(state.brightnessHistory.size());

        // Compute relative increase
        float brightnessIncrease = 0.0F;
        if (avgOld > 0.0F) {
            brightnessIncrease = (avgNew - avgOld) / avgOld;
        }

        if (brightnessIncrease >= brightnessThreshold) {
            result.valid = true;
            result.centerOfBrightness = centroid;
            result.pixelsFound = count;
        } else {
            result.notExceedingBrightnessIncreaseTrigger = true;
        }
        result.rollingAverageBrightness = avgNew;
    }

    return result;
}

/*! Bright pixels of an image inside a region of interest, in row-major order.
 *  This function calculates the window bounds without the algorithm code:
 *  [center - size / 2, center - size / 2 + size).
 */
inline std::vector<Eigen::Vector2i> referenceRegionPixels(const TestImage& image, const CobRegionOfInterest_c& roi) {
    const int64_t colStart = static_cast<int64_t>(roi.centerX) - roi.width / 2;
    const int64_t rowStart = static_cast<int64_t>(roi.centerY) - roi.height / 2;
    std::vector<Eigen::Vector2i> pixels;
    for (int32_t row = 0; row < image.rows; ++row) {
        for (int32_t col = 0; col < image.cols; ++col) {
            const bool inside =
                col >= colStart && col < colStart + roi.width && row >= rowStart && row < rowStart + roi.height;
            if (inside && image.isSet(col, row)) {
                pixels.emplace_back(col, row);
            }
        }
    }
    return pixels;
}

// ============================================================================
// REGRESSION TEST: algorithm vs reference over a sequence of updates
// ============================================================================

/*! Image and region of interest for one update */
struct CenterOfBrightnessStep {
    TestImage image;
    CobRegionOfInterest_c roi;
};

/*! Make an update step whose region of interest is the full image */
inline CenterOfBrightnessStep fullRegionStep(TestImage image) {
    const CobRegionOfInterest_c roi = image.fullRegion();
    return {std::move(image), roi};
}

/*! Make an image with all pixels at 0, then set the pixels inside a disk. Pixels outside the image are ignored. */
inline TestImage diskImage(int32_t rows, int32_t cols, int32_t centerCol, int32_t centerRow, int32_t radius) {
    TestImage image(rows, cols);
    for (int32_t row = 0; row < rows; ++row) {
        for (int32_t col = 0; col < cols; ++col) {
            const int32_t dx = col - centerCol;
            const int32_t dy = row - centerRow;
            if (dx * dx + dy * dy <= radius * radius) {
                image.set(col, row);
            }
        }
    }
    return image;
}

/*! Make sure that every field of an algorithm result is the same as in the reference result */
inline void expectMatchesReference(const CenterOfBrightnessResult& result, const CenterOfBrightnessResult& refResult) {
    constexpr float kTolerance = 1e-4F;
    EXPECT_NEAR(result.centerOfBrightness[0], refResult.centerOfBrightness[0], kTolerance);
    EXPECT_NEAR(result.centerOfBrightness[1], refResult.centerOfBrightness[1], kTolerance);
    EXPECT_EQ(result.pixelsFound, refResult.pixelsFound);
    EXPECT_NEAR(result.rollingAverageBrightness, refResult.rollingAverageBrightness, kTolerance);
    EXPECT_EQ(result.valid, refResult.valid);
    EXPECT_EQ(result.noPixelTrigger, refResult.noPixelTrigger);
    EXPECT_EQ(result.notExceedingBrightnessIncreaseTrigger, refResult.notExceedingBrightnessIncreaseTrigger);
}

/*! Run the algorithm and the reference on the same updates, and compare the results at each step.
 @return algorithm results, one for each step
 @param brightnessThreshold Relative brightness increase threshold
 @param avgWindowSize Number of points in the rolling brightness average
 @param steps Image and region of interest for each update
 */
inline std::vector<CenterOfBrightnessResult> testCenterOfBrightness(float brightnessThreshold,
                                                                    int32_t avgWindowSize,
                                                                    const std::vector<CenterOfBrightnessStep>& steps) {
    CenterOfBrightnessAlgorithm alg{CenterOfBrightnessConfig::create(brightnessThreshold, avgWindowSize)};
    ReferenceState refState;
    refState.maxHistorySize = avgWindowSize;

    std::vector<CenterOfBrightnessResult> results;
    for (size_t k = 0; k < steps.size(); ++k) {
        SCOPED_TRACE("step " + std::to_string(k));
        const CenterOfBrightnessStep& step = steps[k];
        const CenterOfBrightnessResult result = alg.update(step.image.view(), step.roi);
        const CenterOfBrightnessResult refResult =
            referenceUpdate(referenceRegionPixels(step.image, step.roi), brightnessThreshold, refState);
        expectMatchesReference(result, refResult);
        results.push_back(result);
    }
    return results;
}

// ============================================================================
// PROPERTY TEST: invariants of one update result
// ============================================================================

/*! Half-open pixel ranges [colBegin, colEnd) x [rowBegin, rowEnd) of a region of interest after clipping to
 *  the image. The ranges are empty (end <= begin) when the region is fully outside the image.
 */
struct ClippedRegion {
    int64_t colBegin;
    int64_t colEnd;
    int64_t rowBegin;
    int64_t rowEnd;

    int64_t area() const { return std::max<int64_t>(0, colEnd - colBegin) * std::max<int64_t>(0, rowEnd - rowBegin); }
};

/*! Clip a region of interest to the image bounds without the algorithm code */
inline ClippedRegion referenceClippedRegion(const TestImage& image, const CobRegionOfInterest_c& roi) {
    const int64_t colStart = static_cast<int64_t>(roi.centerX) - roi.width / 2;
    const int64_t rowStart = static_cast<int64_t>(roi.centerY) - roi.height / 2;
    return {.colBegin = std::clamp<int64_t>(colStart, 0, image.cols),
            .colEnd = std::clamp<int64_t>(colStart + roi.width, 0, image.cols),
            .rowBegin = std::clamp<int64_t>(rowStart, 0, image.rows),
            .rowEnd = std::clamp<int64_t>(rowStart + roi.height, 0, image.rows)};
}

/*! Make sure that an update result has the properties that are true for all inputs
 @param result Algorithm result
 @param region Region of interest of the update, clipped to the image
 */
inline void expectResultProperties(const CenterOfBrightnessResult& result, const ClippedRegion& region) {
    EXPECT_TRUE(std::isfinite(result.centerOfBrightness[0]));
    EXPECT_TRUE(std::isfinite(result.centerOfBrightness[1]));
    EXPECT_TRUE(std::isfinite(result.rollingAverageBrightness));

    // Exactly one outcome: valid, no pixels, or brightness increase less than the threshold
    EXPECT_EQ(1,
              static_cast<int32_t>(result.valid) + static_cast<int32_t>(result.noPixelTrigger) +
                  static_cast<int32_t>(result.notExceedingBrightnessIncreaseTrigger));

    EXPECT_GE(result.pixelsFound, 0);
    EXPECT_LE(result.pixelsFound, region.area());

    if (result.valid) {
        // The centroid is a mean of pixel coordinates, so it is inside the clipped region
        EXPECT_GT(result.pixelsFound, 0);
        EXPECT_GE(result.centerOfBrightness[0], static_cast<float>(region.colBegin));
        EXPECT_LE(result.centerOfBrightness[0], static_cast<float>(region.colEnd - 1));
        EXPECT_GE(result.centerOfBrightness[1], static_cast<float>(region.rowBegin));
        EXPECT_LE(result.centerOfBrightness[1], static_cast<float>(region.rowEnd - 1));
    } else {
        EXPECT_EQ(0, result.pixelsFound);
        EXPECT_EQ(0.0F, result.centerOfBrightness[0]);
        EXPECT_EQ(0.0F, result.centerOfBrightness[1]);
    }

    if (result.noPixelTrigger) {
        EXPECT_EQ(0.0F, result.rollingAverageBrightness);
    } else {
        EXPECT_GT(result.rollingAverageBrightness, 0.0F);
    }
}

// ============================================================================
// CONFIG VALIDATION
// ============================================================================

inline void testCenterOfBrightnessSetup() {
    constexpr float kInf = std::numeric_limits<float>::infinity();
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

    // Valid: zero threshold, +inf threshold (a result is never valid), one-point average
    EXPECT_NO_THROW((void)CenterOfBrightnessConfig::create(0.0F, 1));
    EXPECT_NO_THROW((void)CenterOfBrightnessConfig::create(0.5F, 10));
    EXPECT_NO_THROW((void)CenterOfBrightnessConfig::create(kInf, 5));

    // Invalid threshold: negative or NaN
    EXPECT_THROW((void)CenterOfBrightnessConfig::create(-1e-6F, 5), fsw::invalid_argument);
    EXPECT_THROW((void)CenterOfBrightnessConfig::create(-1.0F, 5), fsw::invalid_argument);
    EXPECT_THROW((void)CenterOfBrightnessConfig::create(-kInf, 5), fsw::invalid_argument);
    EXPECT_THROW((void)CenterOfBrightnessConfig::create(kNaN, 5), fsw::invalid_argument);

    // Invalid number of points: zero or negative
    EXPECT_THROW((void)CenterOfBrightnessConfig::create(0.0F, 0), fsw::invalid_argument);
    EXPECT_THROW((void)CenterOfBrightnessConfig::create(0.0F, -1), fsw::invalid_argument);
    EXPECT_THROW((void)CenterOfBrightnessConfig::create(0.0F, std::numeric_limits<int32_t>::min()),
                 fsw::invalid_argument);

    // Round trip
    const CenterOfBrightnessConfig cfg = CenterOfBrightnessConfig::create(0.25F, 7);
    EXPECT_EQ(0.25F, cfg.getRelativeBrightnessIncreaseThreshold());
    EXPECT_EQ(7, cfg.getNumberOfPointsBrightnessAverage());
    EXPECT_EQ(kInf, CenterOfBrightnessConfig::create(kInf, 1).getRelativeBrightnessIncreaseThreshold());
}

// ============================================================================
// FUZZ TEST: single step
// ============================================================================

inline void fuzzCenterOfBrightness(int32_t rows,
                                   int32_t cols,
                                   int32_t numPixels,
                                   std::vector<int32_t> pixelXs,
                                   std::vector<int32_t> pixelYs,
                                   CobRegionOfInterest_c roi,
                                   float brightnessThreshold,
                                   int32_t avgWindowSize) {
    numPixels = std::min(numPixels, static_cast<int32_t>(pixelXs.size()));
    numPixels = std::min(numPixels, static_cast<int32_t>(pixelYs.size()));

    // Make the image. The modulo operation keeps each pixel coordinate inside the image.
    TestImage image(rows, cols);
    for (int32_t i = 0; i < numPixels; ++i) {
        image.set(pixelXs[static_cast<size_t>(i)] % cols, pixelYs[static_cast<size_t>(i)] % rows);
    }

    // Run algorithm
    CenterOfBrightnessAlgorithm alg{CenterOfBrightnessConfig::create(brightnessThreshold, avgWindowSize)};
    CenterOfBrightnessResult result = alg.update(image.view(), roi);

    // Run reference
    const std::vector<Eigen::Vector2i> pixels = referenceRegionPixels(image, roi);
    ReferenceState refState;
    refState.maxHistorySize = avgWindowSize;
    CenterOfBrightnessResult refResult = referenceUpdate(pixels, brightnessThreshold, refState);

    // Reference correctness (tolerance widened for FP32 precision)
    EXPECT_NEAR(result.centerOfBrightness[0], refResult.centerOfBrightness[0], 1e-4F);
    EXPECT_NEAR(result.centerOfBrightness[1], refResult.centerOfBrightness[1], 1e-4F);
    EXPECT_EQ(result.pixelsFound, refResult.pixelsFound);
    EXPECT_NEAR(result.rollingAverageBrightness, refResult.rollingAverageBrightness, 1e-4F);
    EXPECT_EQ(result.valid, refResult.valid);
    EXPECT_EQ(result.noPixelTrigger, refResult.noPixelTrigger);
    EXPECT_EQ(result.notExceedingBrightnessIncreaseTrigger, refResult.notExceedingBrightnessIncreaseTrigger);

    // Finiteness
    EXPECT_TRUE(std::isfinite(result.centerOfBrightness[0]));
    EXPECT_TRUE(std::isfinite(result.centerOfBrightness[1]));
    EXPECT_TRUE(std::isfinite(result.rollingAverageBrightness));

    // Structural invariants
    EXPECT_GE(result.pixelsFound, 0);
    EXPECT_LE(result.pixelsFound, numPixels);
    if (result.valid && result.pixelsFound > 0) {
        // The centroid is inside the image
        EXPECT_GE(result.centerOfBrightness[0], -1e-4F);
        EXPECT_LE(result.centerOfBrightness[0], static_cast<float>(cols - 1) + 1e-4F);
        EXPECT_GE(result.centerOfBrightness[1], -1e-4F);
        EXPECT_LE(result.centerOfBrightness[1], static_cast<float>(rows - 1) + 1e-4F);
    }
}

// ============================================================================
// FUZZ TEST: multi-step (rolling average statefulness)
// ============================================================================

inline void fuzzMultiStepBrightness(int32_t avgWindowSize,
                                    float brightnessThreshold,
                                    std::vector<int32_t> pixelCountsPerStep) {
    constexpr int32_t kRows = 256;
    constexpr int32_t kCols = 256;

    CenterOfBrightnessAlgorithm alg{CenterOfBrightnessConfig::create(brightnessThreshold, avgWindowSize)};

    ReferenceState refState;
    refState.maxHistorySize = avgWindowSize;

    for (int32_t pixelCount : pixelCountsPerStep) {
        // Make a pixel vector with different coordinates that are not random. The pixel count changes at each step.
        std::vector<Eigen::Vector2i> pixels;
        for (int32_t i = 0; i < pixelCount; ++i) {
            pixels.emplace_back(100 + (i % 50), 200 + (i / 50));
        }

        const TestImage image = pixelsToImage(kRows, kCols, pixels);
        CenterOfBrightnessResult result = alg.update(image.view(), image.fullRegion());
        CenterOfBrightnessResult refResult = referenceUpdate(pixels, brightnessThreshold, refState);

        EXPECT_EQ(result.pixelsFound, refResult.pixelsFound);
        EXPECT_NEAR(result.rollingAverageBrightness, refResult.rollingAverageBrightness, 1e-4F);
        EXPECT_EQ(result.valid, refResult.valid);
        EXPECT_EQ(result.noPixelTrigger, refResult.noPixelTrigger);
        EXPECT_EQ(result.notExceedingBrightnessIncreaseTrigger, refResult.notExceedingBrightnessIncreaseTrigger);
        EXPECT_TRUE(std::isfinite(result.rollingAverageBrightness));
    }
}

#endif  // CENTER_OF_BRIGHTNESS_TEST_HELPERS_HPP
