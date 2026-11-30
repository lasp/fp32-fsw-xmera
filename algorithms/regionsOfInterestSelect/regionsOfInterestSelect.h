#ifndef F32XMERA_REGIONS_OF_INTEREST_SELECT_H
#define F32XMERA_REGIONS_OF_INTEREST_SELECT_H

#include "regionsOfInterestSelectAlgorithm.h"

#include <architecture/messaging/messaging.h>
#include <stdint.h>
#include <Eigen/Core>

#include <architecture/_GeneralModuleFiles/sys_model.h>
#include <architecture/msgPayloadDef/RegionOfInterestMsgPayload.h>
#include <architecture/msgPayloadDef/RegionsIdentifiedMsgPayload.h>

/*! @brief Module adapter that selects the key region of interest from detected regions */
class RegionsOfInterestSelect : public SysModel {
   public:
    RegionsOfInterestSelect();
    ~RegionsOfInterestSelect() override;

    void updateState(uint64_t currentSimNanos) override;
    void reset(uint64_t currentSimNanos) override;

    void setMaxRoiSeparation(int32_t pixelSeparation);
    int32_t getMaxRoiSeparation() const;
    void setWindowCenter(const Eigen::Vector2i& center);
    Eigen::Vector2i getWindowCenter() const;
    void setWindowSize(int32_t width, int32_t height);
    Eigen::Vector2i getWindowSize() const;
    void setImageSize(int32_t width, int32_t height);
    Eigen::Vector2i getImageSize() const;

    ReadFunctor<RegionsIdentifiedMsgPayload> roisInMsg;  //!< Input message containing detected regions
    Message<RegionOfInterestMsgPayload> regionOutMsg;    //!< Output message with identified ROI

   private:
    RegionsOfInterestSelectAlgorithm algorithm{};  //!< Core algorithm instance
};

#endif  // F32XMERA_REGIONS_OF_INTEREST_SELECT_H
