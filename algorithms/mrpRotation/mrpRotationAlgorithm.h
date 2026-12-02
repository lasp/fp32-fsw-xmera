#ifndef F32XMERA_MRP_ROTATION_ALGORITHM_H
#define F32XMERA_MRP_ROTATION_ALGORITHM_H

#include "utilities/fsw/freestandingInvalidArgument.h"
#include "utilities/fsw/freestandingIsFinite.hpp"
#include "utilities/fsw/rigidBodyKinematics.hpp"

#include <math.h>
#include <Eigen/Core>

/*! @brief Algorithm-native input bundle that mirrors AttRefMsgF32Payload. The adapter converts the
 *  payload's float[3] arrays into Eigen vectors via eigenSupport.h before calling update().
 */
struct MrpRotationAttRefInputs {
    Eigen::Vector3f sigma_R0N{Eigen::Vector3f::Zero()};     //!< [-] input ref MRP attitude wrt inertial N
    Eigen::Vector3f omega_R0N_N{Eigen::Vector3f::Zero()};   //!< [rad/s] input ref angular velocity, N-frame components
    Eigen::Vector3f domega_R0N_N{Eigen::Vector3f::Zero()};  //!< [rad/s^2] input ref angular acceleration, N-frame
};

/*! @brief Algorithm-native output bundle shaped like AttRefMsgF32Payload. The adapter packs these
 *  Eigen fields back into the payload via eigenSupport.h.
 */
struct MrpRotationOutput {
    Eigen::Vector3f sigma_RN{Eigen::Vector3f::Zero()};     //!< [-] output ref MRP wrt inertial N
    Eigen::Vector3f omega_RN_N{Eigen::Vector3f::Zero()};   //!< [rad/s] output ref angular velocity, N-frame
    Eigen::Vector3f domega_RN_N{Eigen::Vector3f::Zero()};  //!< [rad/s^2] output ref angular acceleration, N-frame
};

class MrpRotationConfig final {
   public:
    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
    static MrpRotationConfig create(const Eigen::Vector3f& sigma_RpR0,
                                    const Eigen::Vector3f& spinAxis_Rp,
                                    float spinRate,
                                    float controlPeriod) {
        if (!isValidSigma_RpR0(sigma_RpR0)) {
            FSW_THROW_INVALID_ARGUMENT("mrpRotation: sigma_RpR0 must be finite");
        }
        if (!isValidSpinRate(spinRate)) {
            FSW_THROW_INVALID_ARGUMENT("mrpRotation: spinRate must be finite");
        }
        if (!isValidSpinAxis_Rp(spinAxis_Rp, spinRate)) {
            FSW_THROW_INVALID_ARGUMENT(
                "mrpRotation: spinAxis_Rp must be finite, with norm within 1e-3 of 1.0 when spinRate is nonzero");
        }
        if (!isValidControlPeriod(controlPeriod)) {
            FSW_THROW_INVALID_ARGUMENT("mrpRotation: controlPeriod must be > 0");
        }
        const Eigen::Vector3f spinHat_Rp =
            (spinRate == 0.0F) ? Eigen::Vector3f::Zero() : Eigen::Vector3f(spinAxis_Rp.stableNormalized());
        return {mrpSwitch(sigma_RpR0), spinHat_Rp, spinRate, controlPeriod};
    }

    static bool isValidSigma_RpR0(const Eigen::Vector3f& sigma) { return sigma.allFinite(); }
    static bool isValidSpinAxis_Rp(const Eigen::Vector3f& spinAxis_Rp, float spinRate) {
        constexpr float kUnitNormTol = 1e-3F;
        if (!spinAxis_Rp.allFinite()) {
            return false;
        }
        return spinRate == 0.0F || fabsf(spinAxis_Rp.stableNorm() - 1.0F) <= kUnitNormTol;
    }
    static bool isValidSpinRate(float spinRate) { return fsw::is_finite(spinRate); }
    static bool isValidControlPeriod(float period) { return fsw::is_finite(period) && period > 0.0F; }

    const Eigen::Vector3f& getSigma_RpR0() const { return this->sigma_RpR0; }
    const Eigen::Vector3f& getSpinAxis_Rp() const { return this->spinAxis_Rp; }
    float getSpinRate() const { return this->spinRate; }
    float getControlPeriod() const { return this->controlPeriod; }

   private:
    // NOLINTBEGIN(bugprone-easily-swappable-parameters)
    MrpRotationConfig(const Eigen::Vector3f& sigma_RpR0,
                      const Eigen::Vector3f& spinAxis_Rp,
                      float spinRate,
                      float controlPeriod)
        : sigma_RpR0(sigma_RpR0), spinAxis_Rp(spinAxis_Rp), spinRate(spinRate), controlPeriod(controlPeriod) {}
    // NOLINTEND(bugprone-easily-swappable-parameters)

    Eigen::Vector3f sigma_RpR0;   //!< [-] pointing offset: frame Rp wrt input reference R0
    Eigen::Vector3f spinAxis_Rp;  //!< [-] unit spin axis of R wrt Rp, in Rp axes; zero when spinRate is zero
    float spinRate;               //!< [rad/s] signed spin rate of R wrt Rp about spinAxis_Rp
    float controlPeriod;          //!< [s] forward-Euler integration step
};

/*! @brief MRP Rotation algorithm class. */
class MrpRotationAlgorithm final {
   public:
    explicit MrpRotationAlgorithm(const MrpRotationConfig& config);

    void setConfig(const MrpRotationConfig& config);

    void reInitialize();

    MrpRotationOutput update(const MrpRotationAttRefInputs& attRef);

   private:
    MrpRotationConfig cfg;

    Eigen::Matrix3f dcm_RpR0{Eigen::Matrix3f::Identity()};  //!< [-] cached [RpR0], set by setConfig
    Eigen::Vector3f sigma_RRp{Eigen::Vector3f::Zero()};     //!< [-] integrated rotation of R wrt Rp
};

#endif
