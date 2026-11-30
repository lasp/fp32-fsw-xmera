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
    Eigen::Vector2i regionCenter = Eigen::Vector2i::Zero();  //!< [pix] Center pixel coordinate (x, y)
    Eigen::Vector2i regionSize = Eigen::Vector2i::Zero();    //!< [pix] Width and height of the region
    Eigen::Vector2i centerOfBrightness = Eigen::Vector2i::Zero();  //!< [pix] Center of brightness coordinate (x, y)
    int numberOfPixels{};                                          //!< [-] Number of pixels in the region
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
    RegionsOfInterestSelectAlgorithm();
    ~RegionsOfInterestSelectAlgorithm();

    RegionOfInterest update(std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const &regions) const;
    void reset();

    void setMaxRoiSeparation(int32_t pixelSeparation);
    int32_t getMaxRoiSeparation() const;
    void setCameraId(int32_t id);
    int32_t getCameraId() const;
    void setMinimumDetectionSize(int32_t pixels);
    int32_t getMinimumDetectionSize() const;
    void setWindowCenter(Eigen::Vector2i const &center);
    Eigen::Vector2i getWindowCenter() const;
    void setWindowSize(int32_t width, int32_t height);
    Eigen::Vector2i getWindowSize() const;
    void setImageSize(int32_t width, int32_t height);
    Eigen::Vector2i getImageSize() const;

   private:
    void computeWindow();
    bool regionInWindow(RegionOfInterest const &region) const;
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> applyWindow(
        std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const &regions) const;
    RegionOfInterest identifyRoi(std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const &regions) const;
    static std::array<RegionOfInterest, MAX_NUMBER_REGIONS> orderRegions(
        std::array<RegionOfInterest, MAX_NUMBER_REGIONS> const &regions);

    static constexpr int32_t kDefaultImageSizePx = 1'024;     //!< [px] Default image width and height
    static constexpr int32_t kDefaultMinDetectionPixels = 2;  //!< [-] Default minimum detection pixel count
    static constexpr int32_t kDefaultMaxSeparationPx = 500;   //!< [px] Default max distance to barycenter

    RegionOfInterest regionOfInterest{};  //!< [-] Final region of interest (unused)
    Eigen::Vector2i imageSize =
        Eigen::Vector2i(kDefaultImageSizePx, kDefaultImageSizePx);  //!< [px] Size of the incoming image (width, height)
    int32_t minDetectionPixel = kDefaultMinDetectionPixels;         //!< [-] Regions at or below this size are ignored
    int32_t maxSeparation{kDefaultMaxSeparationPx};                 //!< [px] Max distance to barycenter for merging
    int32_t cameraId{};                                             //!< [-] Id of the camera imaging
    Eigen::Vector2i windowCenter = Eigen::Vector2i::Zero();         //!< [px] center of mask to be used for windowing
    int32_t windowWidth{};                                          //!< [px] width of mask to be used for windowing
    int32_t windowHeight{};                                         //!< [px] height of mask to be used for windowing
    Eigen::Vector2i windowPointTopLeft = Eigen::Vector2i(0, 0);     //!< [px] top left point of window
    Eigen::Vector2i windowPointBottomRight =
        Eigen::Vector2i(kDefaultImageSizePx, kDefaultImageSizePx);  //!< [px] bottom right point of window
};

#endif  // F32XMERA_REGIONS_OF_INTEREST_SELECT_ALGORITHM_H
