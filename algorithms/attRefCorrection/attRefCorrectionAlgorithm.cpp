#include "attRefCorrectionAlgorithm.h"
#include "utilities/fsw/rigidBodyKinematics.hpp"

#include <Eigen/Core>

/*! @brief Construct the algorithm with a validated configuration.
 @param config Validated configuration.
 */
AttRefCorrectionAlgorithm::AttRefCorrectionAlgorithm(const AttRefCorrectionConfig& config) : cfg(config) {
    setConfig(config);
}

/*! @brief Replace the configuration at runtime. The new rotation applies at the next update.
 @param config New validated configuration.
 */
void AttRefCorrectionAlgorithm::setConfig(const AttRefCorrectionConfig& config) {
    this->cfg = config;
    const Eigen::Vector3f& sigma = this->cfg.getSigma_RR0();
    this->dcm_RR0 =
        mrpToDcm((this->cfg.getDirection() == CorrectionDirection::Transposed) ? Eigen::Vector3f(-sigma) : sigma);
}

/*! @brief Compose the output reference [RN] = [RR0][R0N]. R is fixed in R0, so the angular velocity and
 acceleration pass through unchanged.
 @param attRef Input reference R0.
 @return AttRefCorrectionAttRef Corrected reference R.
 */
AttRefCorrectionAttRef AttRefCorrectionAlgorithm::update(const AttRefCorrectionAttRef& attRef) const {
    const Eigen::Matrix3f dcm_RN = this->dcm_RR0 * mrpToDcm(attRef.sigma_RN);
    return AttRefCorrectionAttRef{
        .sigma_RN = dcmToMrp(dcm_RN),
        .omega_RN_N = attRef.omega_RN_N,
        .domega_RN_N = attRef.domega_RN_N,
    };
}
