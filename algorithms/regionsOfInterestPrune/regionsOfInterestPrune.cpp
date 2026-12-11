#include "regionsOfInterestPrune.h"

#include "utilities/fsw/timeConversion.hpp"
#include "utilities/xmera/xmeraLifecycleException.h"

#include <algorithm>
#include <limits>
#include <stdexcept>

// numberOfPixels is an int: the largest litPixelCount must fit, so it is published with a plain cast.
static_assert(MAX_SPAN_LIT_PIXELS <= static_cast<uint64_t>(std::numeric_limits<int>::max()),
              "litPixelCount must fit in the int numberOfPixels field");

/*! @brief Reset internal state, validate that rowColSumInMsg and binGridInMsg are connected, and
 *         construct the algorithm from the currently-set config properties.
 *  @param callTime Current simulation time in nanoseconds (unused).
 *  @throws std::invalid_argument If rowColSumInMsg or binGridInMsg is not connected, or if a config
 *          property is invalid.
 */
void RegionsOfInterestPrune::reset(uint64_t /*callTime*/) {
    if (!this->rowColSumInMsg.isLinked()) {
        throw std::invalid_argument("RegionsOfInterestPrune.rowColSumInMsg wasn't connected.");
    }
    if (!this->binGridInMsg.isLinked()) {
        throw std::invalid_argument("RegionsOfInterestPrune.binGridInMsg wasn't connected.");
    }
    this->algorithm = std::make_unique<RegionsOfInterestPruneAlgorithm>(this->toConfig());
}

/*! @brief Build a validated RegionsOfInterestPruneConfig from the adapter's stored properties. */
RegionsOfInterestPruneConfig RegionsOfInterestPrune::toConfig() const {
    return RegionsOfInterestPruneConfig::create(this->centralPoint,
                                                this->alphaAreaPruneScaling,
                                                this->distanceScale,
                                                this->distanceExponent,
                                                this->bypassCostFunction);
}

/*! @brief Push a fresh configuration into the algorithm without reconstructing it.
 *  @throws XmeraLifecycleException If reset() has not been called yet.
 */
void RegionsOfInterestPrune::reconfigure() const {
    if (!this->algorithm) {
        throw XmeraLifecycleException("RegionsOfInterestPrune reset() has not been called.");
    }
    this->algorithm->setConfig(this->toConfig());
}

void RegionsOfInterestPrune::updateState(uint64_t callTime) {
    if (!this->algorithm) {
        throw XmeraLifecycleException("RegionsOfInterestPrune reset() has not been called.");
    }

    const FpgaRowColSumMsgF32Payload rowColSumMsg = this->rowColSumInMsg();
    // The algorithm takes its own grid type, not the payload: copy the lit counts out of the
    // {x, y, litPixelCount} regions into a contiguous array. numRegions is clamped to the array size;
    // the algorithm rejects a grid whose tile count does not match the image.
    const FpgaBinGridMsgF32Payload& gridMsg = this->binGridInMsg();
    const uint32_t numRegions = std::min(gridMsg.numRegions, static_cast<uint32_t>(FPGA_BIN_GRID_MAX_REGIONS));
    for (uint32_t i = 0; i < numRegions; ++i) {
        this->litCounts[i] = gridMsg.regions[i].litPixelCount;
    }
    const RoiBinGrid binGrid{.regionSize = gridMsg.regionSize,
                             .numRegionRows = gridMsg.numRegionRows,
                             .numRegionCols = gridMsg.numRegionCols,
                             .litCounts = std::span<const uint32_t>(this->litCounts.data(), numRegions)};

    const RoiCandidates candidates =
        this->algorithm->update(Eigen::Vector2<uint32_t>(rowColSumMsg.numCols, rowColSumMsg.numRows),
                                rowColSumMsg.rowSums,
                                rowColSumMsg.rowIntensities,
                                rowColSumMsg.colSums,
                                rowColSumMsg.colIntensities,
                                binGrid);

    RegionsIdentifiedMsgF32Payload output{};
    const uint32_t numPublished = std::min(candidates.numCandidates, static_cast<uint32_t>(MAX_NUMBER_REGIONS));
    const double timeTagSec = fsw::nanosToSeconds(callTime);
    output.numberOfRegions = static_cast<int>(numPublished);
    for (uint32_t k = 0; k < numPublished; ++k) {
        const auto& candidate = candidates.candidates[k];
        output.timeTag[k] = timeTagSec;
        output.cornerX[k] = static_cast<int>(candidate.col);
        output.cornerY[k] = static_cast<int>(candidate.row);
        output.width[k] = static_cast<int>(candidate.width);
        output.height[k] = static_cast<int>(candidate.height);
        output.numberOfPixels[k] = static_cast<int>(candidate.litPixelCount);
        output.intensity[k] = static_cast<float>(candidate.intensity);
    }
    this->regionsIdentifiedOutMsg.write(output, moduleID, callTime);
}
