#include "mrpSteeringTestHelpers.hpp"
#include "utilities/testUtilities/eigenFuzzDomains.hpp"
#include <fuzztest/fuzztest.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

namespace {

// Inertia matrices that MrpSteeringConfig accepts: symmetric, positive definite, and with principal moments that
// satisfy the triangle inequality. The principal moments come from three positive second moments of mass a, b
// and c as (b + c, a + c, a + b), so the triangle inequality holds by construction. A random rotation gives the
// off-diagonal terms. The entries of the domain are those of the 3x3 matrix, in column-major order.
auto ValidInertiaEntries() {
    return fuzztest::Map(
        [](const Eigen::Vector3f& secondMoments, const Eigen::Vector4f& quaternionEntries) {
            const Eigen::Vector3f principalMoments{secondMoments.y() + secondMoments.z(),
                                                   secondMoments.x() + secondMoments.z(),
                                                   secondMoments.x() + secondMoments.y()};
            Eigen::Quaternionf rotation{
                quaternionEntries(0), quaternionEntries(1), quaternionEntries(2), quaternionEntries(3)};
            if (rotation.norm() < 1e-3F) {
                rotation = Eigen::Quaternionf::Identity();
            }
            rotation.normalize();
            const Eigen::Matrix3f dcm = rotation.toRotationMatrix();
            const Eigen::Matrix3f rotated = dcm * principalMoments.asDiagonal() * dcm.transpose();
            const Eigen::Matrix3f inertia = 0.5F * (rotated + rotated.transpose());
            return std::vector<float>(inertia.data(), inertia.data() + inertia.size());
        },
        xmera::fuzz::Vector3fInRange(1.0F, 1e3F),
        xmera::fuzz::EigenVectorOf<float, 4>(fuzztest::InRange(-1.0F, 1.0F)));
}

}  // namespace

FUZZ_TEST(MrpSteeringAlgorithmFuzz, testMrpSteering)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1e6F, 1e6F),                                    // sigma_BR_B
                 fuzztest::InRange(0.0F, 1e6F),                                                // Kp1
                 fuzztest::InRange(0.0F, 1e6F),                                                // Kp3
                 fuzztest::InRange(1e-6F, 1e6F),                                               // omegaMax
                 fuzztest::Arbitrary<bool>(),                                                  // ignoreFF
                 fuzztest::InRange(0.0F, 1e6F),                                                // Kd
                 fuzztest::InRange(0.0F, 1e6F),                                                // Ki
                 fuzztest::InRange(0.0F, 1e6F),                                                // integralLimit
                 xmera::fuzz::Vector3fInRange(-1e6F, 1e6F),                                    // knownTorquePntB_B
                 xmera::fuzz::Vector3fInRange(-1e6F, 1e6F),                                    // omega_BR_B
                 xmera::fuzz::Vector3fInRange(-1e6F, 1e6F),                                    // omega_RN_B
                 xmera::fuzz::Vector3fInRange(-1e6F, 1e6F),                                    // domega_RN_B
                 fuzztest::VectorOf(fuzztest::InRange(-1e6F, 1e6F)).WithSize(kMaxNumRw),       // wheelSpeeds
                 fuzztest::VectorOf(fuzztest::Arbitrary<bool>()).WithSize(kMaxNumRw),          // wheelAvailabilityBool
                 fuzztest::VectorOf(fuzztest::InRange(-1e6F, 1e6F)).WithSize(kMaxNumRw),       // JsList
                 fuzztest::VectorOf(fuzztest::InRange(-1e6F, 1e6F)).WithSize(kMaxNumRw * 3U),  // GsMatrix_B
                 ValidInertiaEntries(),                                                        // ISCPntB_B
                 fuzztest::Arbitrary<bool>(),                                                  // rwIsLinked
                 fuzztest::InRange(1e-6F, 1e10F)                                               // dt
    );
