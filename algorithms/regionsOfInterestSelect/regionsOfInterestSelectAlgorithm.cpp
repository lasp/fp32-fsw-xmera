#include "regionsOfInterestSelectAlgorithm.h"

#include <math.h>

#include <numbers>

// Minimum number of regions near the barycenter for them to be merged
static constexpr int32_t kMinRegionsToMerge = 2;

/*! Algorithm constructor */
RegionsOfInterestSelectAlgorithm::RegionsOfInterestSelectAlgorithm() = default;

/*! Algorithm destructor */
RegionsOfInterestSelectAlgorithm::~RegionsOfInterestSelectAlgorithm() = default;

/**
 * @brief Performs a complete reset of the algorithm
 *
 * The algorithm holds no time varying state. This method recomputes the window
 * corners from the configured window and image parameters.
 *
 * @throws fsw::invalid_argument If the window extends outside the image
 */
void RegionsOfInterestSelectAlgorithm::reset() { this->computeWindow(); }

/**
 * @brief Main update method that processes regions and identifies the key ROI
 *
 * This method performs the complete processing pipeline:
 * 1. Applies windowing to filter out regions outside the detection area
 * 2. Orders the windowed regions by size (pixel count)
 * 3. Identifies the most relevant region of interest
 *
 * @param regions Input array of detected regions from image processing
 * @return RegionOfInterest The identified key region of interest
 */
RegionOfInterest RegionsOfInterestSelectAlgorithm::update(
    const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions) const {
    // Apply spatial windowing to filter regions
    auto const regionsWindowed = this->applyWindow(regions);

    // Order regions by pixel count (largest first)
    auto const windowedAndOrderedRegions = RegionsOfInterestSelectAlgorithm::orderRegions(regionsWindowed);

    // Identify the key region of interest
    const RegionOfInterest outputRegion = this->identifyRoi(windowedAndOrderedRegions);

    return outputRegion;
}

/**
 * @brief Applies windowing filter to input regions
 *
 * This method checks each region to see if its center of brightness falls within
 * the defined window bounds. Only regions within the window are retained, packed at
 * the front of the array; the remaining slots are zero-initialized.
 *
 * @param regions Input array of regions to filter
 * @return std::array<RegionOfInterest, MAX_NUMBER_REGIONS> Filtered regions within window bounds
 */
std::array<RegionOfInterest, MAX_NUMBER_REGIONS> RegionsOfInterestSelectAlgorithm::applyWindow(
    const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions) const {
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> checkedRegions{};
    size_t index = 0;

    // Check each region against window bounds
    for (auto const& region : regions) {
        if (this->regionInWindow(region)) {
            checkedRegions.at(index) = region;
            ++index;
        }
    }
    return checkedRegions;
}

/**
 * @brief Orders regions by pixel count in descending order
 *
 * Uses std::ranges::sort with a lambda comparator to arrange regions from largest
 * to smallest based on numberOfPixels. Regions with equal pixel counts are in
 * unspecified order.
 *
 * @param regions Input array of regions
 * @return std::array<RegionOfInterest, MAX_NUMBER_REGIONS> Sorted array with largest regions first
 */
std::array<RegionOfInterest, MAX_NUMBER_REGIONS> RegionsOfInterestSelectAlgorithm::orderRegions(
    const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions) {
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> sorted = regions;
    std::ranges::sort(sorted.begin(), sorted.end(), [](const RegionOfInterest& a, const RegionOfInterest& b) {
        return a.numberOfPixels > b.numberOfPixels;
    });
    return sorted;
}

/**
 * @brief Checks if a region's center of brightness is within the window bounds
 *
 * A region is considered within the window if its center of brightness is strictly
 * inside the window rectangle (not on the boundary).
 *
 * @param region The region to check
 * @return bool True if center of brightness is within window bounds, false otherwise
 */
bool RegionsOfInterestSelectAlgorithm::regionInWindow(const RegionOfInterest& region) const {
    const Eigen::Vector2i centerOfBrightness = region.centerOfBrightness;
    return (windowPointTopLeft.x() < centerOfBrightness.x() && windowPointTopLeft.y() < centerOfBrightness.y() &&
            windowPointBottomRight.x() > centerOfBrightness.x() && windowPointBottomRight.y() > centerOfBrightness.y());
}

/**
 * @brief Computes the corner points of the windowing rectangle
 *
 * This method calculates the top-left and bottom-right corners based on the
 * window center and dimensions. If no window is defined (center is zero or either
 * dimension is zero), the window center and size are overwritten to cover the
 * entire image.
 *
 * The method validates that the computed window stays within image boundaries
 * and throws exceptions if the window extends outside.
 *
 * @throws fsw::invalid_argument If window extends beyond left edge
 * @throws fsw::invalid_argument If window extends beyond top edge
 * @throws fsw::invalid_argument If window extends beyond right edge
 * @throws fsw::invalid_argument If window extends beyond bottom edge
 */
void RegionsOfInterestSelectAlgorithm::computeWindow() {
    // If no window is defined, use entire image
    if (this->windowCenter.isZero() || this->windowWidth == 0 || this->windowHeight == 0) {
        this->windowCenter.x() = this->imageSize.x() / 2;
        this->windowCenter.y() = this->imageSize.y() / 2;
        this->windowWidth = this->imageSize.x();
        this->windowHeight = this->imageSize.y();
    }
    // Compute window corners from center and size
    this->windowPointTopLeft.x() = this->windowCenter.x() - this->windowWidth / 2;
    this->windowPointTopLeft.y() = this->windowCenter.y() - this->windowHeight / 2;
    this->windowPointBottomRight.x() = this->windowCenter.x() + this->windowWidth / 2;
    this->windowPointBottomRight.y() = this->windowCenter.y() + this->windowHeight / 2;

    // Validate window boundaries
    if (windowPointTopLeft.x() < 0) {
        FSW_THROW_INVALID_ARGUMENT("Window went outside of the image to the left");
    }
    if (windowPointTopLeft.y() < 0) {
        FSW_THROW_INVALID_ARGUMENT("Window went outside of the image to the top");
    }
    if (windowPointBottomRight.x() > this->imageSize.x()) {
        FSW_THROW_INVALID_ARGUMENT("Window went outside of the image to the right");
    }
    if (windowPointBottomRight.y() > this->imageSize.y()) {
        FSW_THROW_INVALID_ARGUMENT("Window went outside of the image to the bottom");
    }
}

/**
 * @brief Identifies the key region of interest from an ordered array of regions
 *
 * This method implements the core region selection/merging logic:
 *
 * 1. If all regions are at or below the minimum detection threshold, returns empty region
 * 2. Calculates the pixel-weighted barycenter of the centers of brightness of all valid regions
 * 3. Counts how many regions are close to this barycenter (within maxSeparation)
 * 4. If fewer than two regions are close to the barycenter: returns the largest region
 * 5. If multiple regions are close: merges them into a composite region
 *    - Center of brightness and region center become the barycenter
 *    - Total pixel count is sum of all valid regions
 * 6. In both cases, the region size is set to the square inscribed in the maxSeparation circle
 *
 * The barycentric approach handles cases where a single object has been split
 * into multiple detected regions due to image processing artifacts.
 *
 * @param regions Input array of regions, ordered by size (largest first)
 * @return RegionOfInterest The identified key region, or empty region if none found
 */
RegionOfInterest RegionsOfInterestSelectAlgorithm::identifyRoi(
    const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions) const {
    RegionOfInterest keyRegion{};
    Eigen::Vector2i cobBarycenter = Eigen::Vector2i::Zero();
    const auto threshold = this->minDetectionPixel;

    // Check if all regions are below detection threshold
    const auto all_zero = std::ranges::all_of(
        regions, [threshold](const RegionOfInterest& item) { return item.numberOfPixels <= threshold; });

    if (!all_zero) {
        std::array<RegionOfInterest, MAX_NUMBER_REGIONS> nonZeroRegions{};
        auto index = 0;
        for (auto const& region : regions) {
            if (region.numberOfPixels > threshold) {
                nonZeroRegions.at(index) = region;
            }
            ++index;
        }

        // Calculate weighted barycenter of all valid regions
        auto totalPixels = 0;
        for (auto const& region : nonZeroRegions) {
            cobBarycenter += region.numberOfPixels * region.centerOfBrightness;
            totalPixels += region.numberOfPixels;
        }
        cobBarycenter /= totalPixels;

        // Count regions close to barycenter (squared distances, exact in int64)
        const int64_t maxSeparationSq = static_cast<int64_t>(this->maxSeparation) * this->maxSeparation;
        auto numberOfRegionsCloseToBarycenter = 0;
        for (auto const& region : nonZeroRegions) {
            if (const Eigen::Vector2i distanceToBarycenter = region.centerOfBrightness - cobBarycenter;
                distanceToBarycenter.cast<int64_t>().squaredNorm() < maxSeparationSq) {
                ++numberOfRegionsCloseToBarycenter;
            }
        }

        // Decide whether to use single region or merged composite
        if (numberOfRegionsCloseToBarycenter < kMinRegionsToMerge) {
            // Only one significant region - use it directly
            keyRegion = regions.at(0);
        } else {
            // Multiple close regions - create merged region at barycenter
            keyRegion.centerOfBrightness = cobBarycenter;
            keyRegion.regionCenter = cobBarycenter;
            keyRegion.numberOfPixels = totalPixels;
        }

        // Set region size based on maxSeparation (square inscribed in separation circle)
        const auto sizePx =
            static_cast<int32_t>(floorf(static_cast<float>(this->maxSeparation) / std::numbers::sqrt2_v<float>));
        keyRegion.regionSize = Eigen::Vector2i(sizePx, sizePx);
    }

    return keyRegion;
}

/**
 * @brief Sets the maximum pixel separation for region merging
 *
 * Regions whose centers of brightness are within this distance of the pixel-weighted
 * barycenter are considered potentially part of the same object and may be merged.
 * Also sets the output region size.
 *
 * @param pixelSeparation Maximum separation distance in pixels
 */
void RegionsOfInterestSelectAlgorithm::setMaxRoiSeparation(const int32_t pixelSeparation) {
    this->maxSeparation = pixelSeparation;
}

/**
 * @brief Gets the current maximum ROI separation setting
 *
 * @return int32_t Maximum separation in pixels
 */
int32_t RegionsOfInterestSelectAlgorithm::getMaxRoiSeparation() const { return this->maxSeparation; }

/**
 * @brief Sets the camera ID for this algorithm instance
 *
 * @param id Camera identifier
 */
void RegionsOfInterestSelectAlgorithm::setCameraId(const int32_t id) { this->cameraId = id; }

/**
 * @brief Gets the current camera ID
 *
 * @return int32_t Camera identifier
 */
int32_t RegionsOfInterestSelectAlgorithm::getCameraId() const { return this->cameraId; }

/**
 * @brief Sets the minimum detection size threshold
 *
 * Regions with this many pixels or fewer will be considered invalid
 * and will be filtered out during processing.
 *
 * @param pixels Pixel count a region must exceed to be a valid detection
 */
void RegionsOfInterestSelectAlgorithm::setMinimumDetectionSize(const int32_t pixels) {
    this->minDetectionPixel = pixels;
}

/**
 * @brief Gets the current minimum detection size
 *
 * @return int32_t Pixel count a region must exceed to be a valid detection
 */
int32_t RegionsOfInterestSelectAlgorithm::getMinimumDetectionSize() const { return this->minDetectionPixel; }

/**
 * @brief Sets the center point of the windowing mask
 *
 * The window defines a rectangular region of the image where detections are
 * considered valid. Regions outside this window will be filtered out. A zero
 * center selects the full-image window at reset.
 *
 * @param center Center point coordinates (x, y) in pixels
 */
void RegionsOfInterestSelectAlgorithm::setWindowCenter(const Eigen::Vector2i& center) { this->windowCenter = center; }

/**
 * @brief Gets the current window center coordinates
 *
 * @return Eigen::Vector2i Window center as (x, y) in pixels
 */
Eigen::Vector2i RegionsOfInterestSelectAlgorithm::getWindowCenter() const { return this->windowCenter; }

/**
 * @brief Sets the image size
 *
 * The image size defines the total number of x and y pixels.
 *
 * @param width Image width (x) in pixels
 * @param height Image height (y) in pixels
 */
void RegionsOfInterestSelectAlgorithm::setImageSize(const int32_t width, const int32_t height) {
    this->imageSize << width, height;
}

/**
 * @brief Gets the image size
 *
 * @return Eigen::Vector2i Image size as (x, y) in pixels
 */
Eigen::Vector2i RegionsOfInterestSelectAlgorithm::getImageSize() const { return this->imageSize; }

/**
 * @brief Sets the dimensions of the windowing mask
 *
 * The window is a rectangle centered at windowCenter with these dimensions. A zero
 * width or height selects the full-image window at reset.
 *
 * @param width Window width in pixels
 * @param height Window height in pixels
 */
void RegionsOfInterestSelectAlgorithm::setWindowSize(const int32_t width, const int32_t height) {
    this->windowWidth = width;
    this->windowHeight = height;
}

/**
 * @brief Gets the current window dimensions
 *
 * @return Eigen::Vector2i Window size as (width, height) in pixels
 */
Eigen::Vector2i RegionsOfInterestSelectAlgorithm::getWindowSize() const {
    const Eigen::Vector2i size = {this->windowWidth, this->windowHeight};
    return size;
}
