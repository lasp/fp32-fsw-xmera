#include "regionsOfInterestSelect.h"

/*! Module constructor */
RegionsOfInterestSelect::RegionsOfInterestSelect() = default;

/*! Module destructor */
RegionsOfInterestSelect::~RegionsOfInterestSelect() = default;

/**
 * @brief Performs a complete reset of the module
 *
 * Resets the underlying algorithm, which recomputes the window from the configured parameters.
 *
 * @param currentSimNanos The clock time at which the function was called (nanoseconds)
 * @throws fsw::invalid_argument If the window extends outside the image
 */
void RegionsOfInterestSelect::reset(const uint64_t currentSimNanos) { this->algorithm.reset(); }

/**
 * @brief Updates the module state and processes detected regions
 *
 * This method performs the complete processing workflow:
 * 1. Reads the input message containing an array of detected regions
 * 2. Converts the message payload format to RegionOfInterest structures (the center of
 *    brightness is set to the region center, as the input payload carries no brightness centroid)
 * 3. Calls the algorithm's update method to identify the key ROI
 * 4. Converts the result back to message payload format
 * 5. Writes the output message with timing information
 *
 * @param currentSimNanos The clock time at which the function was called (nanoseconds)
 */
void RegionsOfInterestSelect::updateState(const uint64_t currentSimNanos) {
    // Read input message containing detected regions
    const auto regionsMsgPayload = this->roisInMsg();

    // Convert message payload to algorithm structures
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regionsInput{};
    for (size_t index = 0; index < MAX_NUMBER_REGIONS; ++index) {
        RegionOfInterest regionInput{};
        regionInput.timeTag = regionsMsgPayload.timeTag[index];
        regionInput.regionCenter << regionsMsgPayload.centerX[index], regionsMsgPayload.centerY[index];
        regionInput.regionSize << regionsMsgPayload.width[index], regionsMsgPayload.height[index];
        regionInput.centerOfBrightness << regionsMsgPayload.centerX[index], regionsMsgPayload.centerY[index];
        regionInput.numberOfPixels = regionsMsgPayload.numberOfPixels[index];
        regionsInput.at(index) = regionInput;
    }

    // Process regions through algorithm
    const auto [timeTag, regionCenter, regionSize, centerOfBrightness, numberOfPixels] =
        this->algorithm.update(regionsInput);
    // Convert result back to message payload format
    const RegionOfInterestMsgF32Payload regionOutMsgPayload{.timeTag = timeTag,
                                                            .centerX = regionCenter.x(),
                                                            .centerY = regionCenter.y(),
                                                            .width = regionSize.x(),
                                                            .height = regionSize.y(),
                                                            .numberOfPixels = numberOfPixels,
                                                            .centerOfBrightnessX = centerOfBrightness.x(),
                                                            .centerOfBrightnessY = centerOfBrightness.y()};

    // Write output message
    this->regionOutMsg.write(regionOutMsgPayload, this->moduleID, currentSimNanos);
}

/**
 * @brief Sets the maximum pixel separation for region merging
 *
 * Delegates to the underlying algorithm.
 *
 * @param pixelSeparation Maximum separation distance in pixels
 * @throws fsw::invalid_argument If pixelSeparation is not > 0
 */
void RegionsOfInterestSelect::setMaxRoiSeparation(int32_t const pixelSeparation) {
    if (pixelSeparation <= 0) {
        FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: maxRoiSeparation must be > 0");
    }
    this->algorithm.setMaxRoiSeparation(pixelSeparation);
}

/**
 * @brief Gets the current maximum ROI separation
 *
 * Delegates to the underlying algorithm.
 *
 * @return int32_t Maximum separation in pixels
 */
int32_t RegionsOfInterestSelect::getMaxRoiSeparation() const { return this->algorithm.getMaxRoiSeparation(); }

/**
 * @brief Sets the center point of the windowing mask
 *
 * Delegates to the underlying algorithm.
 *
 * @param center Window center (x, y) in pixels; zero selects the full-image window
 * @throws fsw::invalid_argument If either component is negative
 */
void RegionsOfInterestSelect::setWindowCenter(Eigen::Vector2i const &center) {
    if (center.x() < 0 || center.y() < 0) {
        FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: windowCenter components must be >= 0");
    }
    Eigen::Vector2i const windowCenter = {center.x(), center.y()};
    this->algorithm.setWindowCenter(windowCenter);
}

/**
 * @brief Gets the current window center
 *
 * Delegates to the underlying algorithm.
 *
 * @return Eigen::Vector2i Window center (x, y) in pixels
 */
Eigen::Vector2i RegionsOfInterestSelect::getWindowCenter() const {
    const auto windowCenter = this->algorithm.getWindowCenter();
    const Eigen::Vector2i center = {windowCenter.x(), windowCenter.y()};
    return center;
}

/**
 * @brief Sets the dimensions of the windowing mask
 *
 * Delegates to the underlying algorithm.
 *
 * @param size Window size (width, height) in pixels; zero selects the full-image window
 * @throws fsw::invalid_argument If either component is negative
 */
void RegionsOfInterestSelect::setWindowSize(const Eigen::Vector2i &size) {
    if (size.x() < 0 || size.y() < 0) {
        FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: windowSize components must be >= 0");
    }
    this->algorithm.setWindowSize(size.x(), size.y());
}

/**
 * @brief Gets the current window dimensions
 *
 * Delegates to the underlying algorithm.
 *
 * @return Eigen::Vector2i Window size (width, height) in pixels
 */
Eigen::Vector2i RegionsOfInterestSelect::getWindowSize() const {
    const auto windowSize = this->algorithm.getWindowSize();
    const Eigen::Vector2i size = {windowSize.x(), windowSize.y()};
    return size;
}

/**
 * @brief Sets the image size
 *
 * The image size defines the total number of x and y pixels. Delegates to the underlying algorithm.
 *
 * @param size Image size (width, height) in pixels
 * @throws fsw::invalid_argument If either component is not > 0
 */
void RegionsOfInterestSelect::setImageSize(const Eigen::Vector2i &size) {
    if (size.x() <= 0 || size.y() <= 0) {
        FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: imageSize components must be > 0");
    }
    this->algorithm.setImageSize(size.x(), size.y());
}

/**
 * @brief Gets the image size
 *
 * @return Eigen::Vector2i Image size as (x, y) in pixels
 */
Eigen::Vector2i RegionsOfInterestSelect::getImageSize() const { return this->algorithm.getImageSize(); }

/**
 * @brief Sets the minimum detection size threshold
 *
 * Regions with this many pixels or fewer are ignored. Delegates to the underlying algorithm.
 *
 * @param pixels Pixel count a region must exceed to be a valid detection
 * @throws fsw::invalid_argument If pixels is negative
 */
void RegionsOfInterestSelect::setMinimumDetectionSize(const int32_t pixels) {
    if (pixels < 0) {
        FSW_THROW_INVALID_ARGUMENT("regionsOfInterestSelect: minimumDetectionSize must be >= 0");
    }
    this->algorithm.setMinimumDetectionSize(pixels);
}

/**
 * @brief Gets the minimum detection size threshold
 *
 * @return int32_t Pixel count a region must exceed to be a valid detection
 */
int32_t RegionsOfInterestSelect::getMinimumDetectionSize() const { return this->algorithm.getMinimumDetectionSize(); }
