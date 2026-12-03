#ifndef F32XMERA_ATT_REF_CORRECTION_H
#define F32XMERA_ATT_REF_CORRECTION_H

#include "attRefCorrectionAlgorithm.h"
#include "msgPayloadDef/AttRefMsgF32Payload.h"
#include <architecture/_GeneralModuleFiles/sys_model.h>
#include <architecture/messaging/messaging.h>
#include <stdint.h>
#include <Eigen/Core>
#include <memory>

/*! @brief Attitude reference correction adapter. */
class AttRefCorrection final : public SysModel {
   public:
    void reset(uint64_t callTime) override;
    void updateState(uint64_t callTime) override;

    void reconfigure() const;

    Eigen::Vector3f sigma_RR0 = Eigen::Vector3f::Zero();          //!< [-] fixed rotation of R wrt R0
    CorrectionDirection direction = CorrectionDirection::Direct;  //!< [-] Direct or Transposed use of sigma_RR0

    ReadFunctor<AttRefMsgF32Payload> attRefInMsg;  //!< input reference R0
    Message<AttRefMsgF32Payload> attRefOutMsg;     //!< output reference R

   private:
    AttRefCorrectionConfig toConfig() const;
    std::unique_ptr<AttRefCorrectionAlgorithm> algorithm = nullptr;
};

#endif
