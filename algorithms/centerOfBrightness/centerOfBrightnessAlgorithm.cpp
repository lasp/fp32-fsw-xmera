#include "centerOfBrightnessAlgorithm.h"

#include <algorithm>
#include <span>

namespace {

/*! Half-open pixel ranges [rowBegin, rowEnd) x [colBegin, colEnd) inside the image */
struct PixelWindow {
    int32_t rowBegin;
    int32_t rowEnd;
    int32_t colBegin;
    int32_t colEnd;
};

/*! Make sure that the image view describes a buffer that the function can read */
bool isValidImage(const ImageView_c& image) {
    return image.pixels != nullptr && image.rows > 0 && image.cols > 0 && image.strideBytes >= image.cols;
}

/*! Clip the region of interest to the image bounds.
 @return pixel window. The window is empty (begin >= end) when the region is fully outside the image
 @param image Image view
 @param roi Region of interest in full-image coordinates
 */
PixelWindow clipToImage(const ImageView_c& image, const CobRegionOfInterest_c& roi) {
    // The function uses 64-bit arithmetic. Thus int32 inputs at their limits cannot cause an overflow.
    const auto colStart = static_cast<int64_t>(roi.cornerX);
    const auto rowStart = static_cast<int64_t>(roi.cornerY);
    const int64_t colStop = colStart + roi.width;
    const int64_t rowStop = rowStart + roi.height;
    return {.rowBegin = static_cast<int32_t>(std::clamp<int64_t>(rowStart, 0, image.rows)),
            .rowEnd = static_cast<int32_t>(std::clamp<int64_t>(rowStop, 0, image.rows)),
            .colBegin = static_cast<int32_t>(std::clamp<int64_t>(colStart, 0, image.cols)),
            .colEnd = static_cast<int32_t>(std::clamp<int64_t>(colStop, 0, image.cols))};
}

/*! Get the pixels of a row in the columns [colBegin, colEnd) */
std::span<const uint8_t> rowPixels(const ImageView_c& image, int32_t row, int32_t colBegin, int32_t colEnd) {
    const auto stride = static_cast<size_t>(image.strideBytes);
    const std::span<const uint8_t> pixels(image.pixels, static_cast<size_t>(image.rows) * stride);
    return pixels.subspan((static_cast<size_t>(row) * stride) + static_cast<size_t>(colBegin),
                          static_cast<size_t>(std::max<int32_t>(colEnd - colBegin, 0)));
}

/*! Centroid and count of the bright pixels in a window */
struct BrightPixels {
    Eigen::Vector2f centroid;  //!< [px] [0] = column (x), [1] = row (y). Zero when count is 0.
    int32_t count;             //!< [-] number of non-zero pixels
};

/*! Calculate sum / count as a float. The function does not convert the large sum to float.
 * The quotient is a pixel coordinate, so float holds it with no error. Only the fraction has a rounding error.
 @return mean value
 @param sum Non-negative sum of pixel coordinates
 @param count Number of coordinates in the sum. It must be more than 0.
 */
float meanOf(const int64_t sum, const int32_t count) {
    const int64_t quotient = sum / count;
    const int64_t remainder = sum % count;
    return static_cast<float>(quotient) + (static_cast<float>(remainder) / static_cast<float>(count));
}

/*! Calculate the unweighted centroid of the non-zero pixels inside a window of the image.
 * The function adds the coordinates in 64-bit integers. Float sums do not keep integer precision for
 * values more than 2^24.
 @return centroid and count of the bright pixels
 @param image Correct image view (isValidImage is true)
 @param window Window inside the image bounds
 */
BrightPixels computeBrightPixels(const ImageView_c& image, const PixelWindow& window) {
    const auto [rowBegin, rowEnd, colBegin, colEnd] = window;

    int64_t sumX = 0;
    int64_t sumY = 0;
    int32_t count = 0;
    for (int32_t row = rowBegin; row < rowEnd; ++row) {
        int32_t col = colBegin;
        for (const uint8_t pixel : rowPixels(image, row, colBegin, colEnd)) {
            if (pixel != 0U) {
                sumX += col;
                sumY += row;
                ++count;
            }
            ++col;
        }
    }
    if (count == 0) {
        return {.centroid = Eigen::Vector2f::Zero(), .count = 0};
    }
    return {.centroid = Eigen::Vector2f(meanOf(sumX, count), meanOf(sumY, count)), .count = count};
}

}  // namespace

CenterOfBrightnessAlgorithm::CenterOfBrightnessAlgorithm(const CenterOfBrightnessConfig& config) : cfg(config) {}

/*! Replace the configuration. The brightness history keeps its newest min(count, N) samples. */
void CenterOfBrightnessAlgorithm::setConfig(const CenterOfBrightnessConfig& config) {
    this->cfg = config;
    // brightnessHistory[0] is the newest sample, so the first N entries are the newest N
    this->historyCount = std::min(this->historyCount, this->cfg.getNumberOfPointsBrightnessAverage());
}

/*! Reset algorithm state: clears brightness history */
void CenterOfBrightnessAlgorithm::reset() { this->historyCount = 0; }

/*! Primary entry point: calculates the center of brightness of the non-zero pixels inside a region of interest.
 * The function clips the region to the image bounds. If the image view is incorrect or the region is
 * fully outside the image, the function finds no bright pixels. Then the result has only noPixelTrigger set,
 * and the brightness history does not change.
 @return CenterOfBrightnessResult with coordinates in full-image pixels, [0] = column (x), [1] = row (y)
 @param image Single-channel 8-bit image. Non-zero pixels are bright.
 @param roi Region of interest in full-image pixel coordinates
 */
CenterOfBrightnessResult CenterOfBrightnessAlgorithm::update(const ImageView_c& image,
                                                             const CobRegionOfInterest_c& roi) {
    if (!isValidImage(image)) {
        return this->evaluateBrightness(Eigen::Vector2f::Zero(), 0);
    }
    const auto [centroid, pixelsFound] = computeBrightPixels(image, clipToImage(image, roi));
    return this->evaluateBrightness(centroid, pixelsFound);
}

/*! Do the brightness-increase check on a calculated centroid and update the brightness history.
 @return CenterOfBrightnessResult
 @param coordinates Centroid of the bright pixels
 @param pixelsFound Number of bright pixels
 */
CenterOfBrightnessResult CenterOfBrightnessAlgorithm::evaluateBrightness(const Eigen::Vector2f& coordinates,
                                                                         const int32_t pixelsFound) {
    CenterOfBrightnessResult result{.noPixelTrigger = pixelsFound == 0};
    if (pixelsFound > 0) {
        const float brightnessIncrease = this->computeBrightnessIncrease(pixelsFound);
        if (brightnessIncrease >= this->cfg.getRelativeBrightnessIncreaseThreshold()) {
            result.valid = true;
            result.centerOfBrightness = coordinates;
            result.pixelsFound = pixelsFound;
        } else {
            result.notExceedingBrightnessIncreaseTrigger = true;
        }
        result.rollingAverageBrightness = this->brightnessHistoryMean();
    }
    return result;
}

/*! Compute relative brightness increase from the rolling average.
 @return relative brightness increase
 @param pixelsFound Number of bright pixels found this timestep
 */
float CenterOfBrightnessAlgorithm::computeBrightnessIncrease(const int32_t pixelsFound) {
    float averageBrightnessOld = 0.0F;
    if (this->historyCount > 0) {
        averageBrightnessOld = this->brightnessHistoryMean();
    }
    this->updateBrightnessHistory(pixelsFound);
    const float averageBrightnessNew = this->brightnessHistoryMean();
    float brightnessIncrease = 0.0F;
    if (averageBrightnessOld > 0.0F) {
        brightnessIncrease = (averageBrightnessNew - averageBrightnessOld) / averageBrightnessOld;
    }
    return brightnessIncrease;
}

/*! Insert the newest pixel count at the front of the brightness history. The older values move back one
 * entry. When the history already holds N values, the oldest one is dropped.
 @param pixelsFound Number of bright pixels found this timestep
 */
void CenterOfBrightnessAlgorithm::updateBrightnessHistory(const int32_t pixelsFound) {
    if (this->historyCount < this->cfg.getNumberOfPointsBrightnessAverage()) {
        ++this->historyCount;
    }
    const std::span<int32_t> history =
        std::span<int32_t>(this->brightnessHistory).first(static_cast<size_t>(this->historyCount));
    // Move [0, count - 1) to [1, count): drops the oldest when full
    std::ranges::copy_backward(history.first(history.size() - 1), history.end());
    history.front() = pixelsFound;
}

/*! Mean of the brightness history. The sum is a 64-bit integer, so only the final division rounds.
 @return rolling average brightness
 @note historyCount must be more than 0
 */
float CenterOfBrightnessAlgorithm::brightnessHistoryMean() const {
    const std::span<const int32_t> history =
        std::span<const int32_t>(this->brightnessHistory).first(static_cast<size_t>(this->historyCount));
    int64_t sum = 0;
    for (const int32_t pixels : history) {
        sum += pixels;
    }
    return static_cast<float>(sum) / static_cast<float>(this->historyCount);
}
