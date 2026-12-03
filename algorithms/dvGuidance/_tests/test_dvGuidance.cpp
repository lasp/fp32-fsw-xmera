#include "dvGuidanceTestHelpers.hpp"
#include <gtest/gtest.h>
#include <limits>

TEST(DvGuidanceTest, ReferenceTest) {
    // The secondary direction is not orthogonal to the delta-V command.
    testDvGuidanceRegression(Eigen::Vector3f{5.0F, 5.0F, 5.0F},   // requestedDv_N
                             Eigen::Vector3f{1.0F, 0.0F, 0.0F});  // secondaryDirection_N
}

TEST(DvGuidanceTest, ReferenceTestSecondaryDirectionPerpendicularToDeltaV) {
    // The secondary direction is orthogonal to the delta-V command, so it becomes the 2nd axis.
    testDvGuidanceRegression(Eigen::Vector3f{3.0F, 0.0F, 0.0F},   // requestedDv_N
                             Eigen::Vector3f{0.0F, 1.0F, 0.0F});  // secondaryDirection_N
}

TEST(DvGuidanceTest, SigmaNormBounded) {
    // A delta-V command along -x with the secondary direction along -y gives a 180 deg rotation about z,
    // the MRP shadow-set boundary: |sigma_RN| is expected to remain <= 1 + tolerance.
    propertySigmaNormBounded(Eigen::Vector3f{-1.0F, 0.0F, 0.0F}, Eigen::Vector3f{0.0F, -1.0F, 0.0F});
}

TEST(DvGuidanceTest, ZeroDeltaVCommand) {
    // A zero delta-V command does not define a burn direction, so the configuration is rejected.
    testDvGuidanceInvalidConfigRejected(Eigen::Vector3f{0.0F, 0.0F, 0.0F}, Eigen::Vector3f{0.0F, 1.0F, 0.0F});
}

TEST(DvGuidanceTest, SecondaryDirectionParallelToDeltaV) {
    // secondaryDirection_N parallel to requestedDv_N collapses the cross product, so the configuration is rejected.
    const Eigen::Vector3f requestedDv_N{1.0F, 2.0F, -3.0F};
    testDvGuidanceInvalidConfigRejected(requestedDv_N, requestedDv_N.stableNormalized());
}

TEST(DvGuidanceTest, ZeroSecondaryDirection) {
    // A zero secondaryDirection_N is not a unit direction, so the configuration is rejected.
    testDvGuidanceInvalidConfigRejected(Eigen::Vector3f{1.0F, 2.0F, -3.0F}, Eigen::Vector3f{0.0F, 0.0F, 0.0F});
}

TEST(DvGuidanceTest, SecondaryDirectionAntiParallelToDeltaV) {
    // secondaryDirection_N antiparallel to requestedDv_N collapses the cross product, so the configuration is rejected.
    const Eigen::Vector3f requestedDv_N{1.0F, 2.0F, -3.0F};
    testDvGuidanceInvalidConfigRejected(requestedDv_N, -requestedDv_N.stableNormalized());
}

TEST(DvGuidanceTest, SecondaryDirectionBelowMinCross) {
    // secondaryDirection_N tilted from requestedDv_N by half of kMinCross falls below kMinCross, so the configuration
    // is rejected.
    testDvGuidanceInvalidConfigRejected(Eigen::Vector3f{1.0F, 0.0F, 0.0F},
                                        Eigen::Vector3f{1.0F, 0.5F * DvGuidanceConfig::kMinCross, 0.0F});
}

TEST(DvGuidanceTest, DeltaVNormBoundary) {
    // requestedDv_N norm is tested at kMinNorm and immediately below it:
    // equality is expected to be accepted, while the value below is rejected.
    testDvGuidanceDeltaVNormBoundary(Eigen::Vector3f{0.0F, 1.0F, 0.0F});
}

TEST(DvGuidanceTest, OutputIsFinite) {
    // all sigma_RN components are expected to remain finite.
    propertyOutputIsFinite(Eigen::Vector3f{2.0F, -1.0F, 4.0F}, Eigen::Vector3f{0.0F, 0.0F, 1.0F});
}

TEST(DvGuidanceTest, SetupTest) {
    // Valid config should not throw
    EXPECT_NO_THROW(DvGuidanceConfig::create(Eigen::Vector3f::UnitZ(), Eigen::Vector3f::UnitY()));

    // Non-finite requestedDv_N or secondaryDirection_N should throw
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const Eigen::Vector3f requestedDv_N{1.0F, 2.0F, -3.0F};
    EXPECT_THROW(DvGuidanceConfig::create(Eigen::Vector3f{nan, 0.0F, 0.0F}, Eigen::Vector3f::UnitY()),
                 fsw::invalid_argument);
    EXPECT_THROW(DvGuidanceConfig::create(requestedDv_N, Eigen::Vector3f{nan, 0.0F, 0.0F}), fsw::invalid_argument);

    // A non-unit secondaryDirection_N should throw
    EXPECT_THROW(DvGuidanceConfig::create(requestedDv_N, Eigen::Vector3f{0.0F, 3.0F, 0.0F}), fsw::invalid_argument);

    // Config round-trip: requestedDv_N is stored as given, secondaryDirection_N is stored normalized
    const Eigen::Vector3f secondaryDirection_N{0.0F, 1.0005F, 0.0F};
    const auto config = DvGuidanceConfig::create(requestedDv_N, secondaryDirection_N);
    EXPECT_EQ(config.getRequestedDv(), requestedDv_N);
    EXPECT_TRUE(config.getSecondaryDirection().isApprox(Eigen::Vector3f::UnitY(), 1e-7F));

    // Static validators
    EXPECT_TRUE(DvGuidanceConfig::isValidRequestedDv(requestedDv_N));
    EXPECT_FALSE(DvGuidanceConfig::isValidRequestedDv(Eigen::Vector3f::Zero()));
    EXPECT_TRUE(DvGuidanceConfig::isValidSecondaryDirection(requestedDv_N, secondaryDirection_N));
    EXPECT_FALSE(DvGuidanceConfig::isValidSecondaryDirection(requestedDv_N, Eigen::Vector3f::Zero()));
    EXPECT_FALSE(DvGuidanceConfig::isValidSecondaryDirection(requestedDv_N, Eigen::Vector3f{0.0F, 3.0F, 0.0F}));
}

// setConfig() installs the new configuration. Thus the module uses the new delta-V command.
TEST(DvGuidanceTest, SetConfigAppliesNewDeltaV) {
    const Eigen::Vector3f requestedDv_N = Eigen::Vector3f::UnitX();
    const Eigen::Vector3f secondaryDirection_N = Eigen::Vector3f::UnitY();
    DvGuidanceAlgorithm alg{DvGuidanceConfig::create(requestedDv_N, secondaryDirection_N)};
    EXPECT_TRUE(alg.update().isZero());

    const Eigen::Vector3f newRequestedDv_N = Eigen::Vector3f::UnitZ();
    alg.setConfig(DvGuidanceConfig::create(newRequestedDv_N, secondaryDirection_N));
    const Eigen::Matrix3f dcm_RN = mrpToDcm<float>(alg.update());
    EXPECT_TRUE(dcm_RN.row(0).transpose().isApprox(newRequestedDv_N, 1e-5F));
    EXPECT_TRUE(dcm_RN.row(1).transpose().isApprox(secondaryDirection_N, 1e-5F));
}

TEST(DvGuidanceTest, FirstAxisAlignedWithDeltaV) {
    // The burn frame's 1st axis r1 is expected to point along the requested delta-V direction.
    propertyFirstAxisAlignedWithDeltaV(Eigen::Vector3f{2.0F, -1.0F, 4.0F}, Eigen::Vector3f{0.0F, 1.0F, 0.0F});
}

TEST(DvGuidanceTest, SecondAxisTowardSecondaryDirection) {
    // The burn frame's 2nd axis r2 is expected to point toward the secondary direction (r2 . secondaryDirection > 0).
    propertySecondAxisTowardSecondaryDirection(Eigen::Vector3f{2.0F, -1.0F, 4.0F}, Eigen::Vector3f{0.0F, 1.0F, 0.0F});
}
