#ifndef F32XMERA_ATT_REF_CORRECTION_ALGORITHM_H
#define F32XMERA_ATT_REF_CORRECTION_ALGORITHM_H

#include "utilities/fsw/freestandingInvalidArgument.h"
#include "utilities/fsw/rigidBodyKinematics.hpp"

#include <Eigen/Core>
#include <cstdint>

/*! @brief Which rotation sigma_RR0 gives. Direct applies [RR0] = [M(sigma_RR0)]. Transposed applies its transpose,
 *  [M(-sigma_RR0)].
 */
enum class CorrectionDirection : std::uint8_t { Direct = 0U, Transposed = 1U };

// An attitude reference frame shaped like AttRefMsgF32Payload; used for both the input and the corrected reference.
struct AttRefCorrectionAttRef {
    Eigen::Vector3f sigma_RN{Eigen::Vector3f::Zero()};     //!< [-] reference attitude wrt inertial N
    Eigen::Vector3f omega_RN_N{Eigen::Vector3f::Zero()};   //!< [rad/s] reference angular velocity, N axes
    Eigen::Vector3f domega_RN_N{Eigen::Vector3f::Zero()};  //!< [rad/s^2] reference angular acceleration, N axes
};

class AttRefCorrectionConfig final {
   public:
    static AttRefCorrectionConfig create(const Eigen::Vector3f& sigma_RR0, const CorrectionDirection direction) {
        if (!isValidSigma_RR0(sigma_RR0)) {
            FSW_THROW_INVALID_ARGUMENT("attRefCorrection: sigma_RR0 must be finite");
        }
        if (!isValidDirection(direction)) {
            FSW_THROW_INVALID_ARGUMENT("attRefCorrection: direction must be Direct or Transposed");
        }
        return {mrpSwitch(sigma_RR0), direction};
    }

    static bool isValidSigma_RR0(const Eigen::Vector3f& sigma) { return sigma.allFinite(); }
    static bool isValidDirection(const CorrectionDirection direction) {
        return direction == CorrectionDirection::Direct || direction == CorrectionDirection::Transposed;
    }

    const Eigen::Vector3f& getSigma_RR0() const { return this->sigma_RR0; }
    CorrectionDirection getDirection() const { return this->direction; }

   private:
    AttRefCorrectionConfig(const Eigen::Vector3f& sigma_RR0, const CorrectionDirection direction)
        : sigma_RR0(sigma_RR0), direction(direction) {}

    Eigen::Vector3f sigma_RR0;      //!< [-] fixed rotation of the output reference R wrt the input reference R0
    CorrectionDirection direction;  //!< [-] Direct applies sigma_RR0, Transposed applies the transpose of its DCM
};

class AttRefCorrectionAlgorithm final {
   public:
    explicit AttRefCorrectionAlgorithm(const AttRefCorrectionConfig& config);

    void setConfig(const AttRefCorrectionConfig& config);

    AttRefCorrectionAttRef update(const AttRefCorrectionAttRef& attRef) const;

   private:
    AttRefCorrectionConfig cfg;

    Eigen::Matrix3f dcm_RR0{Eigen::Matrix3f::Identity()};  //!< [-] cached [RR0], set by setConfig
};

#endif
