#ifndef F32XMERA_REGIONS_OF_INTEREST_PRUNE_H
#define F32XMERA_REGIONS_OF_INTEREST_PRUNE_H

#include "msgPayloadDef/FpgaBinGridMsgF32Payload.h"
#include "msgPayloadDef/FpgaRowColSumMsgF32Payload.h"
#include "msgPayloadDef/RegionsIdentifiedMsgF32Payload.h"
#include <architecture/_GeneralModuleFiles/sys_model.h>
#include <architecture/messaging/messaging.h>

#include "regionsOfInterestPruneAlgorithm.h"

#include <array>
#include <memory>

/*! @brief adapter for the regions-of-interest pruning module.
 *
 *  Reads the row/col sums (FpgaRowColSumMsgF32Payload) and the bin grid (FpgaBinGridMsgF32Payload),
 *  delegates computation to RegionsOfInterestPruneAlgorithm, and publishes at most ROI_CANDIDATES_OUT_MAX
 *  candidates to regionsIdentifiedOutMsg (RegionsIdentifiedMsgF32Payload), sorted by cost descending with ties
 *  broken by distance to the reference point centralPoint, or by distance alone when the cost is bypassed.
 */
class RegionsOfInterestPrune : public SysModel {
   public:
    void reset(uint64_t callTime) override;
    void updateState(uint64_t callTime) override;

    void reconfigure() const;

    // Phase 1: Public config properties -- set before reset().
    //!< [px] Reference point: x() = column in (0, MAX_IMAGE_COLS), y() = row in (0, MAX_IMAGE_ROWS), image edges
    //!< excluded, as fractional positions on the pixel edges (pixel p's center is p + 0.5); the published
    //!< cornerX/cornerY are pixel numbers
    Eigen::Vector2f centralPoint{DEFAULT_CENTRAL_POINT_X, DEFAULT_CENTRAL_POINT_Y};
    float alphaAreaPruneScaling = DEFAULT_ALPHA_AREA_PRUNE_SCALING;  //!< [-] In [-1, 1]; the area term of the cost
    float distanceScale = DEFAULT_DISTANCE_SCALE;        //!< [px] > 0; d0 in the cost's distance term (1 + d / d0)^g
    float distanceExponent = DEFAULT_DISTANCE_EXPONENT;  //!< [-] In [0, 5]; g in the distance term, 0 = off
    bool bypassCostFunction = false;  //!< [-] true: rank by distance to centralPoint only, the cost is not used

    // --- Message interfaces ---
    ReadFunctor<FpgaRowColSumMsgF32Payload> rowColSumInMsg;           //!< Row/col accumulators from fpgaImagePipeline
    ReadFunctor<FpgaBinGridMsgF32Payload> binGridInMsg;               //!< ROI bin grid from fpgaImagePipeline
    Message<RegionsIdentifiedMsgF32Payload> regionsIdentifiedOutMsg;  //!< Pruned candidates as RegionsIdentifiedMsg

   private:
    RegionsOfInterestPruneConfig toConfig() const;  //!< Single source of truth for reset() + reconfigure()
    std::unique_ptr<RegionsOfInterestPruneAlgorithm> algorithm = nullptr;
    //!< Lit count per tile copied out of binGridInMsg each update, so the algorithm sees them contiguously.
    //!< A member rather than a local keeps the 12 KB off the stack.
    std::array<uint32_t, FPGA_BIN_GRID_MAX_REGIONS> litCounts{};
};

#endif
