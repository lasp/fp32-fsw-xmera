#include "regionsOfInterestSelect.h"

#include "utilities/xmera/xmeraLifecycleException.h"

#include <stdexcept>

/**
 * @brief Performs a complete reset of the module
 *
 * Validates the input message connection and builds the algorithm from the
 * configuration properties.
 *
 * @param currentSimNanos The clock time at which the function was called (nanoseconds, unused)
 * @throws std::invalid_argument If roisInMsg is not connected
 * @throws fsw::invalid_argument If a configuration property is invalid
 */
void RegionsOfInterestSelect::reset(uint64_t /*currentSimNanos*/) {
    if (!this->roisInMsg.isLinked()) {
        throw std::invalid_argument("RegionsOfInterestSelect.roisInMsg wasn't connected.");
    }
    const RegionsOfInterestSelectConfig config = RegionsOfInterestSelectConfig::create(
        this->maxRoiSeparation, this->minimumDetectionSize, this->imageSize, this->windowCorner, this->windowSize);
    this->algorithm = std::make_unique<RegionsOfInterestSelectAlgorithm>(config);
}

/**
 * @brief Updates the module state and processes detected regions
 *
 * This method performs the complete processing workflow:
 * 1. Reads the input message containing an array of detected regions
 * 2. Converts the message payload format to RegionOfInterest structures. The input regions are top-left
 *    corner + size, so the region center is computed as corner + size / 2. The center of brightness is set
 *    to the region center, as the input payload carries no brightness centroid
 * 3. Calls the algorithm's update method to identify the key ROI
 * 4. Converts the result back to message payload format
 * 5. Writes the output message with timing information
 *
 * @param currentSimNanos The clock time at which the function was called (nanoseconds)
 * @throws XmeraLifecycleException If reset() has not been called
 */
void RegionsOfInterestSelect::updateState(const uint64_t currentSimNanos) {
    if (!this->algorithm) {
        throw XmeraLifecycleException("RegionsOfInterestSelect reset() has not been called.");
    }

    // Read input message containing detected regions
    const auto regionsMsgPayload = this->roisInMsg();

    // Convert message payload to algorithm structures
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regionsInput{};
    for (size_t index = 0; index < MAX_NUMBER_REGIONS; ++index) {
        RegionOfInterest regionInput{};
        regionInput.timeTag = regionsMsgPayload.timeTag[index];
        regionInput.regionSize << regionsMsgPayload.width[index], regionsMsgPayload.height[index];
        regionInput.regionCorner << regionsMsgPayload.cornerX[index], regionsMsgPayload.cornerY[index];
        // The input payload has no center of brightness; use the region center, corner + size / 2
        regionInput.centerOfBrightness = regionInput.regionCorner + (regionInput.regionSize / 2);
        regionInput.numberOfPixels = regionsMsgPayload.numberOfPixels[index];
        regionsInput.at(index) = regionInput;
    }

    // Process regions through algorithm
    const auto [timeTag, regionCorner, regionSize, centerOfBrightness, numberOfPixels] =
        this->algorithm->update(regionsInput);
    // Convert result back to message payload format. The output message gives the region center, corner + size / 2
    const Eigen::Vector2i regionCenter = regionCorner + (regionSize / 2);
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
