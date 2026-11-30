#ifndef F32XMERA_REGIONS_OF_INTEREST_SELECT_H
#define F32XMERA_REGIONS_OF_INTEREST_SELECT_H

#include "regionsOfInterestSelectAlgorithm.h"

#include <architecture/messaging/messaging.h>
#include <stdint.h>
#include <Eigen/Core>
#include <memory>

#include "msgPayloadDef/RegionOfInterestMsgF32Payload.h"
#include "msgPayloadDef/RegionsIdentifiedMsgF32Payload.h"
#include <architecture/_GeneralModuleFiles/sys_model.h>

/*! @brief Module adapter that selects the key region of interest from detected regions */
class RegionsOfInterestSelect final : public SysModel {
   public:
    void updateState(uint64_t currentSimNanos) override;
    void reset(uint64_t currentSimNanos) override;

    // Phase 1: public configuration properties -- set before reset()
    int32_t maxRoiSeparation =
        RegionsOfInterestSelectConfig::kDefaultMaxSeparationPx;  //!< [px] Max distance to barycenter for merging
    int32_t minimumDetectionSize =
        RegionsOfInterestSelectConfig::kDefaultMinDetectionPixels;  //!< [-] Regions at or below this size are ignored
    Eigen::Vector2i imageSize =
        Eigen::Vector2i::Constant(RegionsOfInterestSelectConfig::kDefaultImageSizePx);  //!< [px] Image (width, height)
    Eigen::Vector2i windowCenter = Eigen::Vector2i::Zero();  //!< [px] Window center (x, y); zero selects full image
    Eigen::Vector2i windowSize = Eigen::Vector2i::Zero();    //!< [px] Window (width, height); zero selects full image

    ReadFunctor<RegionsIdentifiedMsgF32Payload> roisInMsg;  //!< Input message containing detected regions
    Message<RegionOfInterestMsgF32Payload> regionOutMsg;    //!< Output message with identified ROI

   private:
    std::unique_ptr<RegionsOfInterestSelectAlgorithm> algorithm = nullptr;  //!< Core algorithm, built in reset()
};

#endif  // F32XMERA_REGIONS_OF_INTEREST_SELECT_H
