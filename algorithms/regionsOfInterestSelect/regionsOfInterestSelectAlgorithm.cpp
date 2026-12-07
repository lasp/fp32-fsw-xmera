#include "regionsOfInterestSelectAlgorithm.h"

#include <math.h>

#include <numbers>

// Minimum number of regions near the barycenter for them to be merged
static constexpr int32_t kMinRegionsToMerge = 2;

/**
 * @brief Constructs the algorithm from a validated configuration
 *
 * @param config Validated configuration
 */
RegionsOfInterestSelectAlgorithm::RegionsOfInterestSelectAlgorithm(const RegionsOfInterestSelectConfig& config)
    : cfg(config) {
    this->setConfig(config);
}

/**
 * @brief Replaces the configuration and recomputes the window corners
 *
 * @param config Validated configuration
 */
void RegionsOfInterestSelectAlgorithm::setConfig(const RegionsOfInterestSelectConfig& config) {
    this->cfg = config;
    this->computeWindow();
}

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
 * Arranges regions from largest to smallest based on numberOfPixels. Regions with equal
 * pixel counts keep their input order, so the result is deterministic. Sorting slot
 * indices with a strict total order gives a stable result without the buffer
 * allocation std::stable_sort may make.
 *
 * @param regions Input array of regions
 * @return std::array<RegionOfInterest, MAX_NUMBER_REGIONS> Sorted array with largest regions first
 */
std::array<RegionOfInterest, MAX_NUMBER_REGIONS> RegionsOfInterestSelectAlgorithm::orderRegions(
    const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions) {
    std::array<size_t, MAX_NUMBER_REGIONS> order{};
    for (size_t index = 0; index < order.size(); ++index) {
        order.at(index) = index;
    }
    // Larger pixel count first; on a tie, the earlier slot first
    std::ranges::sort(order, [&regions](const size_t a, const size_t b) {
        const int pixelsA = regions.at(a).numberOfPixels;
        const int pixelsB = regions.at(b).numberOfPixels;
        return pixelsA != pixelsB ? pixelsA > pixelsB : a < b;
    });

    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> sorted{};
    for (size_t index = 0; index < order.size(); ++index) {
        sorted.at(index) = regions.at(order.at(index));
    }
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
 * This method calculates the top-left and bottom-right corners from the configured
 * window center and size. If no window is defined (center is zero or either
 * dimension is zero), the window covers the entire image. The Config guarantees
 * the window lies inside the image.
 */
void RegionsOfInterestSelectAlgorithm::computeWindow() {
    Eigen::Vector2i center = this->cfg.getWindowCenter();
    Eigen::Vector2i size = this->cfg.getWindowSize();

    // If no window is defined, use entire image
    if (center.isZero() || size.x() == 0 || size.y() == 0) {
        size = this->cfg.getImageSize();
        center = size / 2;
    }

    // Compute window corners from center and size
    const Eigen::Vector2i halfSize = size / 2;
    this->windowPointTopLeft = center - halfSize;
    this->windowPointBottomRight = center + halfSize;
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
 *    - Center of brightness becomes the barycenter
 *    - Total pixel count is sum of all valid regions
 * 6. In both cases, the region size is set to the square inscribed in the maxSeparation circle, and the
 *    region's top-left corner is set so that the region is centered on the center of brightness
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
    const auto threshold = this->cfg.getMinimumDetectionSize();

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

        // Calculate weighted barycenter of all valid regions (int64 sums avoid overflow)
        int64_t totalPixels = 0;
        Eigen::Matrix<int64_t, 2, 1> weightedCobSum = Eigen::Matrix<int64_t, 2, 1>::Zero();
        for (auto const& region : nonZeroRegions) {
            weightedCobSum += static_cast<int64_t>(region.numberOfPixels) * region.centerOfBrightness.cast<int64_t>();
            totalPixels += region.numberOfPixels;
        }
        const Eigen::Vector2i cobBarycenter = (weightedCobSum / totalPixels).cast<Eigen::Vector2i::Scalar>();

        // Count valid regions close to barycenter (squared distances, exact in int64); empty slots don't count
        const int32_t maxSeparation = this->cfg.getMaxRoiSeparation();
        const int64_t maxSeparationSq = static_cast<int64_t>(maxSeparation) * maxSeparation;
        auto numberOfRegionsCloseToBarycenter = 0;
        for (auto const& region : nonZeroRegions) {
            if (const Eigen::Vector2i distanceToBarycenter = region.centerOfBrightness - cobBarycenter;
                region.numberOfPixels > threshold &&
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
            keyRegion.numberOfPixels = totalPixels > INT32_MAX ? INT32_MAX : static_cast<int32_t>(totalPixels);
        }

        // Set region size based on maxSeparation (square inscribed in separation circle)
        const auto sizePx =
            static_cast<int32_t>(floorf(static_cast<float>(maxSeparation) / std::numbers::sqrt2_v<float>));
        keyRegion.regionSize = Eigen::Vector2i(sizePx, sizePx);
        // Top-left corner of the region centered on the center of brightness
        keyRegion.regionCorner = keyRegion.centerOfBrightness - (keyRegion.regionSize / 2);
    }

    return keyRegion;
}
