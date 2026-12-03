#include "attRefCorrectionTestHelpers.hpp"
#include <gtest/gtest.h>
#include <limits>

TEST(AttRefCorrectionTest, DirectRegression) {
    runRegressionCase(Eigen::Vector3f(-0.2F, 0.1F, 0.05F),
                      /* transposed = */ false,
                      Eigen::Vector3f(0.1F, 0.2F, 0.3F),
                      Eigen::Vector3f(0.01F, -0.02F, 0.03F),
                      Eigen::Vector3f(1e-4F, 2e-4F, -3e-4F));
}

TEST(AttRefCorrectionTest, TransposedRegression) {
    runRegressionCase(Eigen::Vector3f(-0.2F, 0.1F, 0.05F),
                      /* transposed = */ true,
                      Eigen::Vector3f(0.1F, 0.2F, 0.3F),
                      Eigen::Vector3f(0.01F, -0.02F, 0.03F),
                      Eigen::Vector3f(1e-4F, 2e-4F, -3e-4F));
}

TEST(AttRefCorrectionTest, ZeroSigmaPassesInputThrough) {
    const Eigen::Vector3f sigma_R0N(0.1F, -0.4F, 0.2F);
    for (const CorrectionDirection direction : {CorrectionDirection::Direct, CorrectionDirection::Transposed}) {
        const AttRefCorrectionAlgorithm algorithm(AttRefCorrectionConfig::create(Eigen::Vector3f::Zero(), direction));
        const AttRefCorrectionAttRef out =
            algorithm.update({sigma_R0N, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()});
        expectDcmNear(out.sigma_RN, referenceDcm(sigma_R0N), kDcmTol);
    }
}

TEST(AttRefCorrectionTest, TransposedTurnsTheOppositeWay) {
    // 90 deg about +Z: sigma = tan(90 deg / 4) Z. From an identity input, Transposed gives -90 deg about +Z.
    const Eigen::Vector3f sigma_RR0(0.0F, 0.0F, 0.41421356F);
    const AttRefCorrectionAlgorithm algorithm(
        AttRefCorrectionConfig::create(sigma_RR0, CorrectionDirection::Transposed));
    const AttRefCorrectionAttRef out =
        algorithm.update({Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()});
    EXPECT_TRUE(out.sigma_RN.isApprox(-sigma_RR0, 1e-6F)) << out.sigma_RN.transpose();
}

TEST(AttRefCorrectionTest, SetConfigAppliesNewRotation) {
    const Eigen::Vector3f sigma_R0N(0.1F, 0.2F, 0.3F);
    const Eigen::Vector3f sigma_RR0(0.05F, -0.3F, 0.1F);
    AttRefCorrectionAlgorithm algorithm(AttRefCorrectionConfig::create(sigma_RR0, CorrectionDirection::Direct));
    algorithm.setConfig(AttRefCorrectionConfig::create(sigma_RR0, CorrectionDirection::Transposed));
    const AttRefCorrectionAttRef out = algorithm.update({sigma_R0N, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()});
    expectDcmNear(out.sigma_RN, referenceDcm_RN(sigma_RR0, CorrectionDirection::Transposed, sigma_R0N), kDcmTol);
}

TEST(AttRefCorrectionTest, ShadowSetGivesSameOutput) {
    const Eigen::Vector3f sigma_RR0(0.3F, -0.2F, 0.5F);
    const Eigen::Vector3f shadow = -sigma_RR0 / sigma_RR0.squaredNorm();
    const Eigen::Vector3f sigma_R0N(0.1F, 0.2F, 0.3F);
    const AttRefCorrectionConfig config = AttRefCorrectionConfig::create(shadow, CorrectionDirection::Direct);
    EXPECT_LE(config.getSigma_RR0().stableNorm(), 1.0F);
    const AttRefCorrectionAlgorithm algorithm(config);
    const AttRefCorrectionAttRef out = algorithm.update({sigma_R0N, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()});
    expectDcmNear(out.sigma_RN, referenceDcm_RN(sigma_RR0, CorrectionDirection::Direct, sigma_R0N), kDcmTol);
}

TEST(AttRefCorrectionTest, TransposedUndoesDirect) {
    propertyTransposedUndoesDirect(Eigen::Vector3f(0.4F, -0.7F, 0.2F), Eigen::Vector3f(-0.3F, 0.5F, 0.6F));
}

TEST(AttRefCorrectionTest, TransposedEqualsDirectOfNegatedSigma) {
    propertyTransposedEqualsDirectOfNegatedSigma(Eigen::Vector3f(0.4F, -0.7F, 0.2F),
                                                 Eigen::Vector3f(-0.3F, 0.5F, 0.6F));
}

TEST(AttRefCorrectionTest, ConfigValidation) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    EXPECT_NO_THROW(AttRefCorrectionConfig::create(Eigen::Vector3f::Zero(), CorrectionDirection::Direct));
    EXPECT_NO_THROW(AttRefCorrectionConfig::create(Eigen::Vector3f(5.0F, 0.0F, 0.0F), CorrectionDirection::Transposed));
    EXPECT_THROW(AttRefCorrectionConfig::create(Eigen::Vector3f(nan, 0.0F, 0.0F), CorrectionDirection::Direct),
                 fsw::invalid_argument);
    EXPECT_THROW(AttRefCorrectionConfig::create(Eigen::Vector3f(0.0F, inf, 0.0F), CorrectionDirection::Direct),
                 fsw::invalid_argument);
    EXPECT_THROW(AttRefCorrectionConfig::create(Eigen::Vector3f::Zero(), static_cast<CorrectionDirection>(2)),
                 fsw::invalid_argument);

    EXPECT_TRUE(AttRefCorrectionConfig::isValidSigma_RR0(Eigen::Vector3f(0.1F, 0.2F, 0.3F)));
    EXPECT_FALSE(AttRefCorrectionConfig::isValidSigma_RR0(Eigen::Vector3f(0.0F, 0.0F, -inf)));
    EXPECT_TRUE(AttRefCorrectionConfig::isValidDirection(CorrectionDirection::Direct));
    EXPECT_TRUE(AttRefCorrectionConfig::isValidDirection(CorrectionDirection::Transposed));
    EXPECT_FALSE(AttRefCorrectionConfig::isValidDirection(static_cast<CorrectionDirection>(-1)));

    const Eigen::Vector3f sigma_RR0(0.1F, -0.2F, 0.3F);
    const AttRefCorrectionConfig config = AttRefCorrectionConfig::create(sigma_RR0, CorrectionDirection::Transposed);
    EXPECT_EQ(config.getSigma_RR0(), sigma_RR0);
    EXPECT_EQ(config.getDirection(), CorrectionDirection::Transposed);
}
