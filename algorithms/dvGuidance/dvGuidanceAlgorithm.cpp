#include "dvGuidanceAlgorithm.h"
#include "utilities/fsw/rigidBodyKinematics.hpp"
#include <Eigen/Geometry>

namespace {
/// Computes the burn-frame MRP sigma_RN from a validated configuration.
Eigen::Vector3f computeAttitudeReference(const DvGuidanceConfig& config) {
    // r2Hat_N is the component of the secondary direction perpendicular to the burn direction r1Hat_N.
    const Eigen::Vector3f r1Hat_N = config.getRequestedDv().stableNormalized();
    const Eigen::Vector3f r3Hat_N = r1Hat_N.cross(config.getSecondaryDirection()).stableNormalized();
    const Eigen::Vector3f r2Hat_N = r3Hat_N.cross(r1Hat_N).stableNormalized();

    // The DCM rows are the R axes in N coordinates.
    Eigen::Matrix3f dcm_RN;
    dcm_RN.row(0) = r1Hat_N;
    dcm_RN.row(1) = r2Hat_N;
    dcm_RN.row(2) = r3Hat_N;
    return dcmToMrp(dcm_RN);
}
}  // namespace

DvGuidanceAlgorithm::DvGuidanceAlgorithm(const DvGuidanceConfig& config) : cfg(config) { setConfig(config); }

void DvGuidanceAlgorithm::setConfig(const DvGuidanceConfig& config) {
    this->cfg = config;                                 // copy of the config: requestedDv_N and secondaryDirection_N
    this->sigma_RN = computeAttitudeReference(config);  // the computed burn-frame MRP
}

Eigen::Vector3f DvGuidanceAlgorithm::update() const { return this->sigma_RN; }
