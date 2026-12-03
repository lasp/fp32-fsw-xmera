#ifndef TEST_ATT_REF_CORRECTION_H
#define TEST_ATT_REF_CORRECTION_H

#include "attRefCorrectionAlgorithm.h"
#include "utilities/fsw/freestandingInvalidArgument.h"
#include "utilities/fsw/rigidBodyKinematics.hpp"
#include <gtest/gtest.h>
#include <Eigen/Core>

constexpr float kDcmTol = 2e-5F;

// Independent double-precision reference: the DCM of an MRP from its closed form, so that the check does not
// reuse the float code path.
inline Eigen::Matrix3d referenceDcm(const Eigen::Vector3f& sigmaF) {
    const Eigen::Vector3d sigma = sigmaF.cast<double>();
    const double s2 = sigma.squaredNorm();
    Eigen::Matrix3d tilde;
    tilde << 0.0, -sigma(2), sigma(1), sigma(2), 0.0, -sigma(0), -sigma(1), sigma(0), 0.0;
    return Eigen::Matrix3d::Identity() + (8.0 * tilde * tilde - 4.0 * (1.0 - s2) * tilde) / ((1.0 + s2) * (1.0 + s2));
}

inline Eigen::Matrix3d referenceDcm_RN(const Eigen::Vector3f& sigma_RR0,
                                       const CorrectionDirection direction,
                                       const Eigen::Vector3f& sigma_R0N) {
    const Eigen::Matrix3d dcm = referenceDcm(sigma_RR0);
    const Eigen::Matrix3d dcm_RR0 =
        (direction == CorrectionDirection::Transposed) ? Eigen::Matrix3d(dcm.transpose()) : dcm;
    return dcm_RR0 * referenceDcm(sigma_R0N);
}

inline void expectDcmNear(const Eigen::Vector3f& sigma_RN, const Eigen::Matrix3d& expected, const float tol) {
    const Eigen::Matrix3d actual = referenceDcm(sigma_RN);
    EXPECT_LE((actual - expected).cwiseAbs().maxCoeff(), tol) << "actual\n" << actual << "\nexpected\n" << expected;
}

inline CorrectionDirection directionFromBool(const bool transposed) {
    return transposed ? CorrectionDirection::Transposed : CorrectionDirection::Direct;
}

inline void runRegressionCase(const Eigen::Vector3f& sigma_RR0,
                              const bool transposed,
                              const Eigen::Vector3f& sigma_R0N,
                              const Eigen::Vector3f& omega_R0N_N,
                              const Eigen::Vector3f& domega_R0N_N) {
    const CorrectionDirection direction = directionFromBool(transposed);
    const AttRefCorrectionAlgorithm algorithm(AttRefCorrectionConfig::create(sigma_RR0, direction));
    const AttRefCorrectionAttRef out = algorithm.update({sigma_R0N, omega_R0N_N, domega_R0N_N});

    expectDcmNear(out.sigma_RN, referenceDcm_RN(sigma_RR0, direction, sigma_R0N), kDcmTol);
    EXPECT_EQ(out.omega_RN_N, omega_R0N_N);
    EXPECT_EQ(out.domega_RN_N, domega_R0N_N);
}

inline void propertySigmaRNNormLessOrEqualToOne(const Eigen::Vector3f& sigma_RR0,
                                                const bool transposed,
                                                const Eigen::Vector3f& sigma_R0N) {
    const AttRefCorrectionAlgorithm algorithm(AttRefCorrectionConfig::create(sigma_RR0, directionFromBool(transposed)));
    const AttRefCorrectionAttRef out = algorithm.update({sigma_R0N, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()});
    EXPECT_TRUE(out.sigma_RN.allFinite());
    EXPECT_LE(out.sigma_RN.stableNorm(), 1.0F + 1e-5F);
}

inline void propertyTransposedUndoesDirect(const Eigen::Vector3f& sigma_RR0, const Eigen::Vector3f& sigma_R0N) {
    const AttRefCorrectionAlgorithm direct(AttRefCorrectionConfig::create(sigma_RR0, CorrectionDirection::Direct));
    const AttRefCorrectionAlgorithm transposed(
        AttRefCorrectionConfig::create(sigma_RR0, CorrectionDirection::Transposed));
    const AttRefCorrectionAttRef mid = direct.update({sigma_R0N, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()});
    const AttRefCorrectionAttRef out =
        transposed.update({mid.sigma_RN, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()});
    expectDcmNear(out.sigma_RN, referenceDcm(sigma_R0N), 4.0F * kDcmTol);
}

inline void propertyTransposedEqualsDirectOfNegatedSigma(const Eigen::Vector3f& sigma_RR0,
                                                         const Eigen::Vector3f& sigma_R0N) {
    const AttRefCorrectionAlgorithm transposed(
        AttRefCorrectionConfig::create(sigma_RR0, CorrectionDirection::Transposed));
    const AttRefCorrectionAlgorithm negated(
        AttRefCorrectionConfig::create(Eigen::Vector3f(-sigma_RR0), CorrectionDirection::Direct));
    const AttRefCorrectionAttRef in{sigma_R0N, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()};
    expectDcmNear(transposed.update(in).sigma_RN, referenceDcm(negated.update(in).sigma_RN), 2.0F * kDcmTol);
}

#endif
