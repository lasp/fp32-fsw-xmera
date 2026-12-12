#ifndef TEST_THRUST_MAPPING_H
#define TEST_THRUST_MAPPING_H

#include "msgPayloadDef/definitions.h"
#include "thrustMappingAlgorithm.h"
#include "utilities/testUtilities/rejectedInputs.hpp"

#include <gtest/gtest.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

// Forward declarations for layout fixtures defined at the bottom of this file. The balanced-layout
// property helper below uses these directly; the fixtures themselves stay grouped with the other
// regression-test geometries.
inline std::vector<Eigen::Vector3f> rcsPositions1();
inline std::vector<Eigen::Vector3f> rcsDirections1();

// Every axis selected — the selection a layout that controls all six axes uses.
inline constexpr std::array<bool, 6> kAllControlAxes{true, true, true, true, true, true};

inline bool anyAxisSelected(const std::array<bool, 6>& axes) {
    for (const bool axis : axes) {
        if (axis) {
            return true;
        }
    }
    return false;
}

// Build a configured algorithm from a thruster array, CoM, and axis selection. The mapping is computed
// in the constructor and throws if a selected axis is uncontrollable.
inline ThrustMappingAlgorithm makeMappingAlgorithm(const ThrusterArrayConfiguration& config,
                                                   const Eigen::Vector3f& CoM,
                                                   const std::array<bool, 6>& axes) {
    return ThrustMappingAlgorithm{ThrustMappingConfig::create(config, CoM, axes)};
}

// Combined atol + rtol tolerance for fp32 comparisons.
inline float combinedTolerance(float expected, float atol, float rtol) { return atol + rtol * std::fabs(expected); }

// Build the DG matrix (6 x kMaxThrusterCount) from a configured thruster array and CoM. Rows 0-2 are
// moment arms (r-CoM)×g, rows 3-5 are thrust directions g. Trailing columns beyond numThrusters
// are zero. Used by property helpers that need to compute the achieved force/torque from the
// algorithm's output independently of the algorithm's internal storage.
inline Eigen::Matrix<float, 6, kMaxThrusterCount> buildDG(const ThrusterArrayConfiguration& config,
                                                          const Eigen::Vector3f& CoM) {
    Eigen::Matrix<float, 6, kMaxThrusterCount> DG = Eigen::Matrix<float, 6, kMaxThrusterCount>::Zero();
    for (std::uint32_t i = 0; i < config.numThrusters; ++i) {
        const Eigen::Vector3f r(
            config.thrusters.at(i).r_TB_B[0], config.thrusters.at(i).r_TB_B[1], config.thrusters.at(i).r_TB_B[2]);
        const Eigen::Vector3f g(
            config.thrusters.at(i).tHat_B[0], config.thrusters.at(i).tHat_B[1], config.thrusters.at(i).tHat_B[2]);
        const Eigen::Vector3f arm = r - CoM;
        DG.col(static_cast<int>(i)).head<3>() = arm.cross(g);
        DG.col(static_cast<int>(i)).tail<3>() = g;
    }
    return DG;
}

// The largest axis selection ThrustMappingConfig::create accepts for this geometry: every
// axis whose basis vector lies in the column space of DG. Those rows are jointly full row rank -- a
// nonzero combination of them lies in the column space and so cannot be orthogonal to it -- which is what
// create() requires. Property helpers select this instead of a fixed mask so a fuzzed layout of any rank
// is exercised rather than skipped. An all-false result means the layout controls no axis on its own.
inline std::array<bool, 6> maxControllableAxes(const ThrusterArrayConfiguration& config, const Eigen::Vector3f& CoM) {
    const Eigen::Matrix<float, 6, kMaxThrusterCount> DG = buildDG(config, CoM);
    const Eigen::JacobiSVD<Eigen::Matrix<float, 6, kMaxThrusterCount>> svd(DG,
                                                                           Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Vector<float, 6> sv = svd.singularValues();
    constexpr int kMaxDim = (6 > kMaxThrusterCount) ? 6 : kMaxThrusterCount;
    const float tol = sv(0) * std::numeric_limits<float>::epsilon() * static_cast<float>(kMaxDim);

    std::array<bool, 6> axes{};
    for (int axis = 0; axis < 6; ++axis) {
        float residualSq = 0.0F;
        for (int k = 0; k < 6; ++k) {
            if (sv(k) <= tol) {
                residualSq += svd.matrixU()(axis, k) * svd.matrixU()(axis, k);
            }
        }
        axes.at(static_cast<std::size_t>(axis)) = residualSq <= 1e-6F;
    }
    return axes;
}

// Build a ThrusterArrayConfiguration from raw per-thruster vectors. `directions` are normalized here so the
// resulting config is always valid for `setThrusters`. Returns false if the inputs cannot produce a
// valid configuration (wrong count, size mismatch, or near-zero direction vector), in which case the
// caller should skip the test input. This is used by both gtest and fuzz harnesses.
inline bool buildThrusterConfig(std::uint32_t numThrusters,
                                const std::vector<Eigen::Vector3f>& positions,
                                const std::vector<Eigen::Vector3f>& directions,
                                ThrusterArrayConfiguration& config) {
    if (numThrusters < 1U || numThrusters > kMaxThrusterCount) {
        return false;
    }
    if (positions.size() < numThrusters || directions.size() < numThrusters) {
        return false;
    }

    config = ThrusterArrayConfiguration{};
    config.numThrusters = numThrusters;
    config.thrusterAvailability.fill(fsw::DeviceAvailability::Available);
    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        config.thrusters.at(i).r_TB_B = {positions[i].x(), positions[i].y(), positions[i].z()};

        Eigen::Vector3f dir = directions[i];
        const float norm = dir.stableNorm();
        if (norm < 1e-3F) {
            return false;
        }
        dir /= norm;
        config.thrusters.at(i).tHat_B = {dir.x(), dir.y(), dir.z()};
    }
    return true;
}

// An algorithm configured for the largest axis selection the geometry supports, paired with that
// selection so callers can hand the same one to referenceUpdate. Returns nullopt when create() would
// reject the input, which lets the fuzz harness drop unusable samples silently.
struct ConfiguredMapping {
    ThrustMappingAlgorithm algorithm;
    std::array<bool, 6> axes;
};

inline std::optional<ConfiguredMapping> configureForControllableAxes(const ThrusterArrayConfiguration& config,
                                                                     const Eigen::Vector3f& CoM) {
    const std::array<bool, 6> axes = maxControllableAxes(config, CoM);
    if (!anyAxisSelected(axes) || !ThrustMappingConfig::isValidMapping(config, CoM, axes)) {
        return std::nullopt;
    }
    return ConfiguredMapping{.algorithm = makeMappingAlgorithm(config, CoM, axes), .axes = axes};
}

// Independent implementation of update(), used as the truth value. It uses fp32, the same precision as
// the algorithm. An fp64 reference does not work here. The step divides by an entry of the shift
// direction, so the choice of entry changes with the precision. For a command the array cannot achieve,
// fp32 and fp64 thus clamp different entries. Each result is non-negative and valid, but the two are not
// equal. At equal precision, the comparison shows a difference in the implementation, and not a
// difference in the arithmetic.
//
// Three details must agree with the algorithm:
//   1. DG has the same shape (6 x kMaxThrusterCount, with zero columns at the end). The left singular
//      vectors and the kept singular values thus come from the same operator.
//   2. The reference sets the rows of the axes outside `axes` to zero, as the algorithm does. Both then
//      solve the same reduced problem.
//   3. The reference normalizes the directions again, as the algorithm normalizes its stored unit
//      vectors. Both then build DG from the same columns.
// The `directions` must be unit vectors already. Call buildThrusterConfig first if necessary.
inline Eigen::Vector<float, kMaxThrusterCount> referenceUpdate(std::uint32_t numThrusters,
                                                               const std::vector<Eigen::Vector3f>& positions,
                                                               const std::vector<Eigen::Vector3f>& directions,
                                                               const Eigen::Vector3f& CoM_B,
                                                               const std::array<bool, 6>& axes,
                                                               const Eigen::Vector3f& requestedTorque_B,
                                                               const Eigen::Vector3f& requestedForce_B,
                                                               float* absErrorScale = nullptr) {
    Eigen::Vector<float, kMaxThrusterCount> result = Eigen::Vector<float, kMaxThrusterCount>::Zero();
    if (numThrusters < 1U || numThrusters > kMaxThrusterCount) {
        return result;
    }

    Eigen::Matrix<float, 6, kMaxThrusterCount> DG = Eigen::Matrix<float, 6, kMaxThrusterCount>::Zero();
    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        const Eigen::Vector3f g = directions[i].stableNormalized();
        const Eigen::Vector3f arm = positions[i] - CoM_B;
        DG.col(static_cast<int>(i)).head<3>() = arm.cross(g);
        DG.col(static_cast<int>(i)).tail<3>() = g;
    }
    for (int axis = 0; axis < 6; ++axis) {
        if (!axes.at(static_cast<std::size_t>(axis))) {
            DG.row(axis).setZero();
        }
    }

    Eigen::Vector<float, 6> ft;
    ft << requestedTorque_B, requestedForce_B;

    const Eigen::JacobiSVD<Eigen::Matrix<float, 6, kMaxThrusterCount>> svd(DG,
                                                                           Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Vector<float, 6> sv = svd.singularValues();
    constexpr int kMaxDim = (6 > kMaxThrusterCount) ? 6 : kMaxThrusterCount;
    const float tol = sv(0) * std::numeric_limits<float>::epsilon() * static_cast<float>(kMaxDim);

    Eigen::Vector<float, 6> invSv = Eigen::Vector<float, 6>::Zero();
    float minKeptSv = sv(0);
    std::uint32_t rank = 0;
    for (int i = 0; i < 6; ++i) {
        if (sv(i) > tol) {
            invSv(i) = 1.0F / sv(i);
            minKeptSv = sv(i);  // sv is sorted descending, so this ends on the smallest kept value
            ++rank;
        }
    }
    Eigen::Vector<float, kMaxThrusterCount> thrForces =
        svd.matrixV().leftCols<6>() * invSv.asDiagonal() * svd.matrixU().transpose() * ft;

    // Error scale for the comparison: cond * ||F_pre||_inf. Both sides use fp32, but the order of the
    // operations differs, so the residual still increases with the condition number.
    if (absErrorScale != nullptr) {
        const float cond = sv(0) / minKeptSv;
        *absErrorScale = cond * thrForces.head(numThrusters).cwiseAbs().maxCoeff();
    }

    // Null space dimension is numThrusters - rank. With no dimension, there is no shift.
    Eigen::Vector<float, kMaxThrusterCount> nullSpaceShift{Eigen::Vector<float, kMaxThrusterCount>::Zero()};
    if (rank < numThrusters) {
        Eigen::Vector<float, kMaxThrusterCount> ones{Eigen::Vector<float, kMaxThrusterCount>::Zero()};
        ones.head(numThrusters).setOnes();
        nullSpaceShift = ones;
        for (int k = 0; k < 6; ++k) {
            if (sv(k) > tol) {
                const Eigen::Vector<float, kMaxThrusterCount> rowSpaceDirection = svd.matrixV().col(k);
                nullSpaceShift -= rowSpaceDirection.dot(ones) * rowSpaceDirection;
            }
        }
        if (numThrusters < kMaxThrusterCount) {
            nullSpaceShift.tail(kMaxThrusterCount - numThrusters).setZero();
        }
    }

    constexpr float kNullSpaceTol = 1e-6F;
    constexpr float kShiftReachTol = 1e-1F;
    const float shiftScale = nullSpaceShift.head(numThrusters).cwiseAbs().maxCoeff();
    if (shiftScale > kNullSpaceTol) {
        float step = 0.0F;
        for (std::uint32_t j = 0; j < numThrusters; ++j) {
            if (nullSpaceShift(static_cast<int>(j)) > kShiftReachTol * shiftScale) {
                step = fmaxf(step, -thrForces(static_cast<int>(j)) / nullSpaceShift(static_cast<int>(j)));
            }
        }
        thrForces.head(numThrusters) += step * nullSpaceShift.head(numThrusters);
    }

    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        result[static_cast<int>(i)] = fmaxf(thrForces(static_cast<int>(i)), 0.0F);
    }
    return result;
}

// Configures the algorithm, runs update(), and compares against the SVD reference.
inline void runRegressionCase(std::uint32_t numThrusters,
                              std::vector<Eigen::Vector3f> positions,
                              std::vector<Eigen::Vector3f> directions,
                              const Eigen::Vector3f& CoM,
                              const Eigen::Vector3f& requestedTorque_B,
                              const Eigen::Vector3f& requestedForce_B) {
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, positions, directions, config)) {
        xmera::test::noteRejectedInput();
        return;
    }
    // create() rejects ill-conditioned or uncontrollable configs; skip the inputs it would reject.
    const std::optional<ConfiguredMapping> configured = configureForControllableAxes(config, CoM);
    if (!configured.has_value()) {
        xmera::test::noteRejectedInput();
        return;
    }
    const ThrustMappingAlgorithm& alg = configured->algorithm;

    const Eigen::Vector<float, kMaxThrusterCount> out = alg.update(requestedTorque_B, requestedForce_B);

    // The reference uses the post-normalization directions stored in the config so that both
    // implementations start from identical unit-norm inputs.
    std::vector<Eigen::Vector3f> unitDirs(numThrusters);
    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        unitDirs[i] = Eigen::Vector3f(
            config.thrusters.at(i).tHat_B[0], config.thrusters.at(i).tHat_B[1], config.thrusters.at(i).tHat_B[2]);
    }
    float absErrorScale = 0.0F;
    const Eigen::Vector<float, kMaxThrusterCount> ref = referenceUpdate(
        numThrusters, positions, unitDirs, CoM, configured->axes, requestedTorque_B, requestedForce_B, &absErrorScale);

    // Flat 1e-3 budget plus the fp32 algorithm error floor sqrt(n)*eps*absErrorScale: absolute error is
    // ~eps*cond*||F_pre||_inf (= absErrorScale), and sqrt(n) is the inf<-2 norm conversion bounding
    // the per-entry error. This term dominates for large commands on near-cond-100 layouts.
    constexpr float kAtol = 1e-3F;
    constexpr float kRtol = 1e-3F;
    const float fpErrorTol =
        std::sqrt(static_cast<float>(numThrusters)) * std::numeric_limits<float>::epsilon() * absErrorScale;
    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        const int idx = static_cast<int>(i);
        EXPECT_TRUE(std::isfinite(out[idx]));
        EXPECT_NEAR(out[idx], ref[idx], combinedTolerance(ref[idx], kAtol, kRtol) + fpErrorTol);
    }
    for (int i = static_cast<int>(numThrusters); i < kMaxThrusterCount; ++i) {
        EXPECT_FLOAT_EQ(out[i], 0.0F);
    }
}

// ---------------------------------------------------------------------------
// Property test helper functions — each asserts an invariant that must hold
// for any valid thruster configuration and any commanded torque/force.
// Each has an early-return guard for invalid inputs so the fuzz harness can
// drop unusable samples silently.
// ---------------------------------------------------------------------------

// Every active thruster force is non-negative (min-shift guarantees this).
inline void propertyNonNegativeForces(std::uint32_t numThrusters,
                                      std::vector<Eigen::Vector3f> positions,
                                      std::vector<Eigen::Vector3f> directions,
                                      const Eigen::Vector3f& CoM,
                                      const Eigen::Vector3f& requestedTorque_B,
                                      const Eigen::Vector3f& requestedForce_B) {
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, positions, directions, config)) {
        xmera::test::noteRejectedInput();
        return;
    }
    // create() rejects ill-conditioned or uncontrollable configs; skip the inputs it would reject.
    const std::optional<ConfiguredMapping> configured = configureForControllableAxes(config, CoM);
    if (!configured.has_value()) {
        xmera::test::noteRejectedInput();
        return;
    }
    const ThrustMappingAlgorithm& alg = configured->algorithm;

    const Eigen::Vector<float, kMaxThrusterCount> out = alg.update(requestedTorque_B, requestedForce_B);

    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        EXPECT_GE(out[static_cast<int>(i)], -1e-5F);  // small slack for fp32 round-off
    }
}

// The minimum active thruster force is zero. This is true only on a balanced layout, where the shift
// direction is the all-ones vector. An unbalanced layout keeps a minimum above zero.
inline void propertyMinimumIsZeroForBalancedLayout(const Eigen::Vector3f& CoM,
                                                   const Eigen::Vector3f& requestedTorque_B,
                                                   const Eigen::Vector3f& requestedForce_B) {
    constexpr std::uint32_t numThrusters = 8U;
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, rcsPositions1(), rcsDirections1(), config)) {
        xmera::test::noteRejectedInput();
        return;
    }
    const ThrustMappingAlgorithm alg = makeMappingAlgorithm(config, CoM, {true, true, true, false, true, true});

    const Eigen::Vector<float, kMaxThrusterCount> out = alg.update(requestedTorque_B, requestedForce_B);

    float minVal = out[0];
    for (std::uint32_t i = 1; i < numThrusters; ++i) {
        minVal = std::min(minVal, out[static_cast<int>(i)]);
    }
    EXPECT_EQ(minVal, 0.0F);
}

// Output entries beyond numThrusters are exactly zero — the algorithm must not touch unused slots.
inline void propertyPaddingIsZero(std::uint32_t numThrusters,
                                  std::vector<Eigen::Vector3f> positions,
                                  std::vector<Eigen::Vector3f> directions,
                                  const Eigen::Vector3f& CoM,
                                  const Eigen::Vector3f& requestedTorque_B,
                                  const Eigen::Vector3f& requestedForce_B) {
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, positions, directions, config)) {
        xmera::test::noteRejectedInput();
        return;
    }
    // create() rejects ill-conditioned or uncontrollable configs; skip the inputs it would reject.
    const std::optional<ConfiguredMapping> configured = configureForControllableAxes(config, CoM);
    if (!configured.has_value()) {
        xmera::test::noteRejectedInput();
        return;
    }
    const ThrustMappingAlgorithm& alg = configured->algorithm;

    const Eigen::Vector<float, kMaxThrusterCount> out = alg.update(requestedTorque_B, requestedForce_B);

    for (int i = static_cast<int>(numThrusters); i < kMaxThrusterCount; ++i) {
        EXPECT_FLOAT_EQ(out[i], 0.0F);
    }
}

// Raw direction norms must be large enough that normalization doesn't turn fp32 noise into an
// arbitrary unit vector. Without this, two thrusters whose raw directions are ~1e-3 can normalize
// to near-identical unit vectors, making DG near-rank-deficient and pseudo-inverse entries grow
// to ~1e5 — at which point any fp32 noise in the arm computation swamps the invariance under test.
// Used by the numerically-sensitive property helpers (scale, CoM translation).
inline bool rawDirectionsWellScaled(std::uint32_t numThrusters, const std::vector<Eigen::Vector3f>& directions) {
    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        if (directions[i].stableNorm() < 0.5F) {
            return false;
        }
    }
    return true;
}

// Positive scaling of the commanded torque and force scales the output by the same factor.
// Rationale: pseudoInverseDG * (k * v) = k * (pseudoInverseDG * v); for k > 0 the min-shift is also
// scaled by k, so the post-shift output scales linearly. create() rejects ill-conditioned layouts, so the
// kept singular subspace has condition number <= 100 and the linear-scaling residual stays within tolerance.
inline void propertyScaleInvariance(std::uint32_t numThrusters,
                                    std::vector<Eigen::Vector3f> positions,
                                    std::vector<Eigen::Vector3f> directions,
                                    const Eigen::Vector3f& CoM,
                                    const Eigen::Vector3f& requestedTorque_B,
                                    const Eigen::Vector3f& requestedForce_B,
                                    float scale) {
    if (!(scale > 0.0F) || !std::isfinite(scale)) {
        xmera::test::noteRejectedInput();
        return;
    }
    if (!rawDirectionsWellScaled(numThrusters, directions)) {
        xmera::test::noteRejectedInput();
        return;
    }
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, positions, directions, config)) {
        xmera::test::noteRejectedInput();
        return;
    }
    // create() rejects ill-conditioned or uncontrollable configs; skip the inputs it would reject.
    const std::optional<ConfiguredMapping> configured = configureForControllableAxes(config, CoM);
    if (!configured.has_value()) {
        xmera::test::noteRejectedInput();
        return;
    }
    const ThrustMappingAlgorithm& alg = configured->algorithm;

    const Eigen::Vector<float, kMaxThrusterCount> baseOut = alg.update(requestedTorque_B, requestedForce_B);
    const Eigen::Vector<float, kMaxThrusterCount> scaledOut =
        alg.update(scale * requestedTorque_B, scale * requestedForce_B);

    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        const int idx = static_cast<int>(i);
        const float expected = scale * baseOut[idx];
        EXPECT_NEAR(scaledOut[idx], expected, combinedTolerance(expected, 1e-4F, 1e-4F));
    }
}

// update() is const — repeated calls with the same inputs must return bitwise-identical output.
inline void propertyStateless(std::uint32_t numThrusters,
                              std::vector<Eigen::Vector3f> positions,
                              std::vector<Eigen::Vector3f> directions,
                              const Eigen::Vector3f& CoM,
                              const Eigen::Vector3f& requestedTorque_B,
                              const Eigen::Vector3f& requestedForce_B) {
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, positions, directions, config)) {
        xmera::test::noteRejectedInput();
        return;
    }
    // create() rejects ill-conditioned or uncontrollable configs; skip the inputs it would reject.
    const std::optional<ConfiguredMapping> configured = configureForControllableAxes(config, CoM);
    if (!configured.has_value()) {
        xmera::test::noteRejectedInput();
        return;
    }
    const ThrustMappingAlgorithm& alg = configured->algorithm;

    const Eigen::Vector<float, kMaxThrusterCount> first = alg.update(requestedTorque_B, requestedForce_B);
    for (int step = 0; step < 5; ++step) {
        const Eigen::Vector<float, kMaxThrusterCount> again = alg.update(requestedTorque_B, requestedForce_B);
        for (int i = 0; i < kMaxThrusterCount; ++i) {
            EXPECT_EQ(first[i], again[i]);
        }
    }
}

// All output components are finite for finite inputs — no NaN/Inf leakage even for rank-deficient D.
inline void propertyFiniteOutput(std::uint32_t numThrusters,
                                 std::vector<Eigen::Vector3f> positions,
                                 std::vector<Eigen::Vector3f> directions,
                                 const Eigen::Vector3f& CoM,
                                 const Eigen::Vector3f& requestedTorque_B,
                                 const Eigen::Vector3f& requestedForce_B) {
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, positions, directions, config)) {
        xmera::test::noteRejectedInput();
        return;
    }
    // create() rejects ill-conditioned or uncontrollable configs; skip the inputs it would reject.
    const std::optional<ConfiguredMapping> configured = configureForControllableAxes(config, CoM);
    if (!configured.has_value()) {
        xmera::test::noteRejectedInput();
        return;
    }
    const ThrustMappingAlgorithm& alg = configured->algorithm;

    const Eigen::Vector<float, kMaxThrusterCount> out = alg.update(requestedTorque_B, requestedForce_B);
    for (int i = 0; i < kMaxThrusterCount; ++i) {
        EXPECT_TRUE(std::isfinite(out[i]));
    }
}

// Reachable commands are reproduced exactly on a balanced layout. Pinned to layout 1 (verified
// analytically: sum(g_i) = 0 and sum(r_i × g_i) = 0), so DG·1 = 0 regardless of CoM (the CoM
// translation contribution is -CoM × sum(g) = 0). With DG·1 = 0, the algorithm's min-shift
// (x_alg = x_pre - min·1) shifts strictly within the null space and so doesn't disturb the
// achieved FT — the algorithm reproduces requested exactly modulo fp32 noise. CoM and per-thruster
// forces fuzz; the layout stays fixed.
inline void propertyAchievesCommandForBalancedLayout(const Eigen::Vector3f& CoM,
                                                     const Eigen::Matrix<float, 8, 1>& testForces) {
    constexpr std::uint32_t numThrusters = 8U;
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, rcsPositions1(), rcsDirections1(), config)) {
        xmera::test::noteRejectedInput();
        return;
    }

    // Layout 1's directions all lie in the body y-z plane, so force_x is uncontrollable and is left
    // out of the selection; every other axis is selected.
    ThrustMappingAlgorithm alg = makeMappingAlgorithm(config, CoM, {true, true, true, false, true, true});

    const Eigen::Matrix<float, 6, kMaxThrusterCount> DG = buildDG(config, CoM);

    // Build a non-negative test force vector — requested = DG·x_test is then in the row space of DG.
    Eigen::Vector<float, kMaxThrusterCount> x_test = Eigen::Vector<float, kMaxThrusterCount>::Zero();
    for (std::uint32_t i = 0; i < numThrusters; ++i) {
        x_test[static_cast<int>(i)] = std::fabs(testForces[static_cast<int>(i)]);
    }
    const Eigen::Vector<float, 6> requested = DG * x_test;

    const Eigen::Vector<float, kMaxThrusterCount> out = alg.update(requested.head<3>(), requested.tail<3>());
    const Eigen::Vector<float, 6> achieved = DG * out;

    // 1e-4 atol covers fp32 absolute round-off in DG·out when the commanded component happens to
    // be zero — the rtol budget collapses to atol alone in that case, and fuzz x_test up to 10
    // drives ||DG·out|| accumulator noise to ~1e-5 absolute, just past 1e-5.
    for (int i = 0; i < 6; ++i) {
        EXPECT_NEAR(achieved[i], requested[i], combinedTolerance(requested[i], 1e-4F, 1e-4F));
    }
}

// Output magnitude stays bounded for any input within the configured fuzz domain. The truncated-SVD
// pinv has ‖pinv‖ ≤ 1/(σ_max · eps · max(m,n)); combined with the bounded request magnitude, ‖out‖ is
// bounded above. The threshold below is loose enough to absorb worst-case ill-conditioning within
// the configured fuzz ranges, but tight enough to catch a genuine numerical regression in the
// truncation logic (e.g. a removed eps · max(m,n) factor would let ‖pinv‖ blow up by ~1e6).
inline void propertyOutputMagnitudeBounded(std::uint32_t numThrusters,
                                           std::vector<Eigen::Vector3f> positions,
                                           std::vector<Eigen::Vector3f> directions,
                                           const Eigen::Vector3f& CoM,
                                           const Eigen::Vector3f& requestedTorque_B,
                                           const Eigen::Vector3f& requestedForce_B) {
    ThrusterArrayConfiguration config{};
    if (!buildThrusterConfig(numThrusters, positions, directions, config)) {
        xmera::test::noteRejectedInput();
        return;
    }
    // create() rejects ill-conditioned or uncontrollable configs; skip the inputs it would reject.
    const std::optional<ConfiguredMapping> configured = configureForControllableAxes(config, CoM);
    if (!configured.has_value()) {
        xmera::test::noteRejectedInput();
        return;
    }
    const ThrustMappingAlgorithm& alg = configured->algorithm;

    const Eigen::Vector<float, kMaxThrusterCount> out = alg.update(requestedTorque_B, requestedForce_B);

    constexpr float kMagnitudeBound = 1e7F;
    const float maxAbs = out.head(numThrusters).cwiseAbs().maxCoeff();
    EXPECT_LT(maxAbs, kMagnitudeBound);
}

// ---------------------------------------------------------------------------
// Fixed test-vector constants — mirror the Python test parametrizations so the
// C++ regression suite exercises the same geometries.
// ---------------------------------------------------------------------------

// 8-thruster RCS layout 1: directions lie in the y-z plane (no X-axis thrust component), so
// force_X is uncontrollable and gets dropped by the selector. torque_X, torque_Y, torque_Z,
// force_Y, force_Z are all controllable. The layout is balanced: sum(g_i) = 0 and
// sum(r_i × g_i) = 0, so DG·1 = 0 and the min-shift preserves the requested force and torque.
inline std::vector<Eigen::Vector3f> rcsPositions1() {
    return {{0.964717F, 0.88138F, 1.800225F},
            {0.964717F, 0.88138F, 0.565785F},
            {-0.964717F, 0.88138F, 1.800225F},
            {-0.964717F, 0.88138F, 0.565785F},
            {-0.964717F, -0.88138F, 1.800225F},
            {-0.964717F, -0.88138F, 0.565785F},
            {0.964717F, -0.88138F, 1.800225F},
            {0.964717F, -0.88138F, 0.565785F}};
}

inline std::vector<Eigen::Vector3f> rcsDirections1() {
    constexpr float s = 0.70710678F;
    return {{0.0F, -s, s},
            {0.0F, -s, -s},
            {0.0F, -s, s},
            {0.0F, -s, -s},
            {0.0F, s, s},
            {0.0F, s, -s},
            {0.0F, s, s},
            {0.0F, s, -s}};
}

// 8-thruster layout 2 — thrusters cover all six axes so DG is full-rank. Two thrusters at each of
// the four corners, keeping the corner symmetry of the twelve-thruster arrangement this was cut
// down from when MAX_EFF_CNT dropped to 8. [DG] stays rank 6 (condition number 2.0 about the
// origin, 2.2 about the {0.1, 0.1, 0.1} CoM the tests use), so every axis remains controllable.
inline std::vector<Eigen::Vector3f> rcsPositions2() {
    return {{-1.0F, -1.0F, 1.0F},
            {-1.0F, -1.0F, 1.0F},
            {1.0F, 1.0F, 1.0F},
            {1.0F, 1.0F, 1.0F},
            {1.0F, 1.0F, -1.0F},
            {1.0F, 1.0F, -1.0F},
            {-1.0F, -1.0F, -1.0F},
            {-1.0F, -1.0F, -1.0F}};
}

inline std::vector<Eigen::Vector3f> rcsDirections2() {
    return {{0.0F, 1.0F, 0.0F},
            {0.0F, 0.0F, -1.0F},
            {0.0F, 0.0F, -1.0F},
            {-1.0F, 0.0F, 0.0F},
            {0.0F, -1.0F, 0.0F},
            {-1.0F, 0.0F, 0.0F},
            {1.0F, 0.0F, 0.0F},
            {0.0F, 1.0F, 0.0F}};
}

#endif  // TEST_THRUST_MAPPING_H
