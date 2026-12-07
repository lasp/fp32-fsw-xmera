/**
 * This module selects the key region of interest from a set of detected image regions,
 * based on pixel count and spatial proximity of their centers of brightness.
 */

#ifndef F32XMERA_REGIONS_OF_INTEREST_SELECT_ALGORITHM_H
#define F32XMERA_REGIONS_OF_INTEREST_SELECT_ALGORITHM_H

#include <mission/parameters.h>
#include <stdint.h>

#include <Eigen/Core>

#include "utilities/fsw/freestandingInvalidArgument.h"

/**
 * @brief Structure representing a detected region of interest in an image
 */
struct RegionOfInterest {
    double timeTag{};                                        //!< [sec] Time tag of the image which provided the region
    Eigen::Vector2i regionCorner = Eigen::Vector2i::Zero();  //!< [pix] Top-left corner pixel coordinate (x, y)
    Eigen::Vector2i regionSize = Eigen::Vector2i::Zero();    //!< [pix] Width and height of the region
    Eigen::Vector2i centerOfBrightness = Eigen::Vector2i::Zero();  //!< [pix] Center of brightness coordinate (x, y)
    int numberOfPixels{};                                          //!< [-] Number of pixels in the region
};

/**
 * @brief Validated configuration for RegionsOfInterestSelectAlgorithm
 *
 * A zero window width or height selects the full-image window.
 */
class RegionsOfInterestSelectConfig final {
   public:
    static constexpr int32_t kDefaultImageSizePx = 1'024;     //!< [px] Default image width and height
    static constexpr int32_t kDefaultMinDetectionPixels = 2;  //!< [-] Default minimum detection pixel count
    static constexpr int32_t kDefaultMaxSeparationPx = 500;   //!< [px] Default max distance to barycenter

    static RegionsOfInterestSelectConfig create(int32_t maxRoiSeparation,
                                                int32_t minimumDetectionSize,
                                                const Eigen::Vector2i& imageSize,
                                                const Eigen::Vector2i& windowCorner,
                                                const Eigen::Vector2i& windowSize) {
        if (!isValidMaxRoiSeparation(maxRoiSeparation)) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: maxRoiSeparation must be > 0");
        }
        if (!isValidMinimumDetectionSize(minimumDetectionSize)) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: minimumDetectionSize must be >= 0");
        }
        if (!isValidImageSize(imageSize)) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: imageSize components must be > 0");
        }
        if (!isValidWindowCorner(windowCorner)) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: windowCorner components must be >= 0");
        }
        if (!isValidWindowSize(windowSize)) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: windowSize components must be >= 0");
        }
        if (!isValidWindow(windowCorner, windowSize, imageSize)) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: window must lie inside the image");
        }
        return {maxRoiSeparation, minimumDetectionSize, imageSize, windowCorner, windowSize};
    }

    static bool isValidMaxRoiSeparation(int32_t maxRoiSeparation) { return maxRoiSeparation > 0; }
    static bool isValidMinimumDetectionSize(int32_t minimumDetectionSize) { return minimumDetectionSize >= 0; }
    static bool isValidImageSize(const Eigen::Vector2i& imageSize) { return imageSize.x() > 0 && imageSize.y() > 0; }
    static bool isValidWindowCorner(const Eigen::Vector2i& windowCorner) {
        return windowCorner.x() >= 0 && windowCorner.y() >= 0;
    }
    static bool isValidWindowSize(const Eigen::Vector2i& windowSize) {
        return windowSize.x() >= 0 && windowSize.y() >= 0;
    }
    // Window must stay inside the image (int64 avoids overflow)
    static bool isValidWindow(const Eigen::Vector2i& windowCorner,
                              const Eigen::Vector2i& windowSize,
                              const Eigen::Vector2i& imageSize) {
        if (windowSize.x() == 0 || windowSize.y() == 0) {
            return true;
        }
        return static_cast<int64_t>(windowCorner.x()) + windowSize.x() <= imageSize.x() &&
               static_cast<int64_t>(windowCorner.y()) + windowSize.y() <= imageSize.y();
    }

    int32_t getMaxRoiSeparation() const { return maxRoiSeparation; }
    int32_t getMinimumDetectionSize() const { return minimumDetectionSize; }
    Eigen::Vector2i getImageSize() const { return imageSize; }
    Eigen::Vector2i getWindowCorner() const { return windowCorner; }
    Eigen::Vector2i getWindowSize() const { return windowSize; }

   private:
    RegionsOfInterestSelectConfig(int32_t maxRoiSeparation,
                                  int32_t minimumDetectionSize,
                                  const Eigen::Vector2i& imageSize,
                                  const Eigen::Vector2i& windowCorner,
                                  const Eigen::Vector2i& windowSize)
        : maxRoiSeparation(maxRoiSeparation),
          minimumDetectionSize(minimumDetectionSize),
          imageSize(imageSize),
          windowCorner(windowCorner),
          windowSize(windowSize) {}

    int32_t maxRoiSeparation;      //!< [px] Max distance to barycenter for merging
    int32_t minimumDetectionSize;  //!< [-] Regions at or below this pixel count are ignored
    Eigen::Vector2i imageSize;     //!< [px] Image (width, height)
    Eigen::Vector2i windowCorner;  //!< [px] Window top-left corner (x, y)
    Eigen::Vector2i windowSize;    //!< [px] Window (width, height)
};

/**
 * @brief Selects the key region of interest from a set of detected regions
 *
 * This class implements a region of interest identification algorithm that can:
 * - Apply windowing to filter regions based on spatial constraints
 * - Order regions by pixel count
 * - Identify the most relevant region based on proximity and size
 * - Handle multiple regions that may represent the same object
 *
 * The algorithm uses a barycenter approach when multiple regions are close together,
 * treating them as potentially the same object that has been split into multiple
 * detections.
 */
class RegionsOfInterestSelectAlgorithm final {
   public:
    explicit RegionsOfInterestSelectAlgorithm(const RegionsOfInterestSelectConfig& config);

    void setConfig(const RegionsOfInterestSelectConfig& config);

    RegionOfInterest update(std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const& regions) const;

   private:
    void computeWindow();
    bool regionInWindow(RegionOfInterest const& region) const;
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> applyWindow(
        std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const& regions) const;
    RegionOfInterest identifyRoi(std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const& regions) const;
    static std::array<RegionOfInterest, MAX_NUMBER_REGIONS> orderRegions(
        std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const& regions);

    RegionsOfInterestSelectConfig cfg;                                 //!< Validated configuration
    Eigen::Vector2i windowPointTopLeft = Eigen::Vector2i::Zero();      //!< [px] top left point of window
    Eigen::Vector2i windowPointBottomRight = Eigen::Vector2i::Zero();  //!< [px] bottom right point of window
};

#endif  // F32XMERA_REGIONS_OF_INTEREST_SELECT_ALGORITHM_H
