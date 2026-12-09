#include "utilities/fsw/rigidBodyKinematics.hpp"
#include "utilities/testUtilities/eigenFuzzDomains.hpp"

#include <fuzztest/fuzztest.h>
#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <cmath>
#include <limits>
#include <numbers>
#include <type_traits>

/**
 * @file test_rigidBodyKinematicsF32_fuzz.cpp
 * @brief Property-based fuzz tests for the rigid-body kinematics utilities.
 *
 * @section scope Scope
 * Each function in rigidBodyKinematics.hpp has a section with the same name as in the GTest file. The GTests check
 * known values and the C reference; the fuzz tests check mathematical properties over wide input ranges, such as
 * round trips, identities between functions, and agreement with an independent Eigen construction.
 *
 * @section structure Structure
 * A section holds a templated `<name>Properties` function with the checks, float and double wrappers, and one
 * FUZZ_TEST per precision. Each domain is commented with its range. MRP inputs are random components in [-2, 2],
 * which cover principal and shadow sets. Rotation axes have components in [-1, 1] and rotation angles are in
 * [0, 2 pi]; angular velocities and other vectors have components in [-2, 2].
 *
 * @section tolerances Tolerances
 * Each bound scales with the quantity that limits accuracy, for example the MRP norm or 1 / cos(pitch), and is
 * explained next to the check. The constants were set from measurements with margin, not chosen to make a test pass.
 *
 * @section running Running
 * In unit-test mode, ctest runs each FUZZ_TEST for a short time with random inputs. For longer runs, use
 * `--fuzz=RigidBodyKinematicsFuzz.<name> --fuzz_for=<time>` on a fuzzing-mode build. A failure prints the input that
 * caused it, so it can be reproduced.
 */

namespace {
bool closeRel(Eigen::Vector3d const& a, Eigen::Vector3d const& b, double tol) {
    return (a - b).norm() <= tol * (1.0 + b.norm());
}

// prv -> ep -> prv round-trips for ||prv|| < pi.
void roundTripPrvEp(double px, double py, double pz) {
    Eigen::Vector3d const prv(px, py, pz);
    double const angle = prv.norm();
    Eigen::Quaterniond const q =
        (angle == 0.0) ? Eigen::Quaterniond::Identity() : Eigen::Quaterniond(Eigen::AngleAxisd(angle, prv / angle));
    Eigen::Vector3d const out = epToPrv<double>(Eigen::Vector4d(q.w(), q.x(), q.y(), q.z()));
    ASSERT_TRUE(out.allFinite());
    EXPECT_TRUE(closeRel(out, prv, 1e-9));
}

FUZZ_TEST(RigidBodyKinematicsFuzz, roundTripPrvEp)
    .WithDomains(fuzztest::InRange(-1.0, 1.0), fuzztest::InRange(-1.0, 1.0), fuzztest::InRange(-1.0, 1.0));

// mrp -> ep -> mrp round-trips for the canonical set (||mrp|| < 1).
void roundTripMrpEp(double mx, double my, double mz) {
    Eigen::Vector3d const mrp(mx, my, mz);
    Eigen::Vector3d const out = epToMrp<double>(mrpToEp<double>(mrp));
    ASSERT_TRUE(out.allFinite());
    EXPECT_TRUE(closeRel(out, mrp, 1e-9));
}

FUZZ_TEST(RigidBodyKinematicsFuzz, roundTripMrpEp)
    .WithDomains(fuzztest::InRange(-0.5, 0.5), fuzztest::InRange(-0.5, 0.5), fuzztest::InRange(-0.5, 0.5));

// ---------------------------------------------------------------------------
// addPrv: computes the PRV of two successive rotations, first prv1, then prv2.
// ---------------------------------------------------------------------------
template <typename T>
void addPrvProperties(const Eigen::Vector3<T>& direction1, T angle1, const Eigen::Vector3<T>& direction2, T angle2) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tolerance = T(4) * std::numeric_limits<T>::epsilon();
    T const dcmTolerance = T(30) * std::numeric_limits<T>::epsilon();

    // Exclude zero directions because they do not define rotation axes.
    if (direction1.isZero(T(0)) || direction2.isZero(T(0))) {
        return;
    }

    Vec3 const axis1 = direction1.stableNormalized();
    Vec3 const axis2 = direction2.stableNormalized();

    // Construct the PRVs using prv = phi * axis.
    Vec3 const prv1 = angle1 * axis1;
    Vec3 const prv2 = angle2 * axis2;

    Vec3 const result = addPrv(prv1, prv2);

    // Verify that the resulting PRV contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify that the result represents the shortest rotation.
    EXPECT_LE(result.stableNorm(), std::numbers::pi_v<T> * (T(1) + tolerance));

    // Construct the passive DCMs independently using Eigen AngleAxis.
    Mat3 const dcm1 = Eigen::AngleAxis<T>(angle1, axis1).toRotationMatrix().transpose();

    Mat3 const dcm2 = Eigen::AngleAxis<T>(angle2, axis2).toRotationMatrix().transpose();

    // Verify DCM consistency for two successive rotations:
    // C(addPrv(prv1, prv2)) = C2 * C1.
    Mat3 const analyticalReference = dcm2 * dcm1;
    Mat3 const resultDcm = prvToDcm(result);

    EXPECT_TRUE(resultDcm.isApprox(analyticalReference, dcmTolerance));
}

void addPrvPropertiesFloat(const Eigen::Vector3f& direction1,
                           float angle1,
                           const Eigen::Vector3f& direction2,
                           float angle2) {
    addPrvProperties(direction1, angle1, direction2, angle2);
}

void addPrvPropertiesDouble(const Eigen::Vector3d& direction1,
                            double angle1,
                            const Eigen::Vector3d& direction2,
                            double angle2) {
    addPrvProperties(direction1, angle1, direction2, angle2);
}

// Sample rotations from 0 to 180 deg about varying axes.
FUZZ_TEST(RigidBodyKinematicsFuzz, addPrvPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 fuzztest::InRange(0.0F, std::numbers::pi_v<float>),
                 xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 fuzztest::InRange(0.0F, std::numbers::pi_v<float>));

FUZZ_TEST(RigidBodyKinematicsFuzz, addPrvPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-1.0, 1.0),
                 fuzztest::InRange(0.0, std::numbers::pi),
                 xmera::fuzz::Vector3dInRange(-1.0, 1.0),
                 fuzztest::InRange(0.0, std::numbers::pi));

// ---------------------------------------------------------------------------
// mrpToEulerAngles321: converts an MRP set to 3-2-1 Euler angles.
// ---------------------------------------------------------------------------
template <typename T>
Eigen::Matrix3<T> euler321DcmReference(const Eigen::Vector3<T>& euler321) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Mat3 const yawDcm = Eigen::AngleAxis<T>(euler321(0), Vec3::UnitZ()).toRotationMatrix().transpose();
    Mat3 const pitchDcm = Eigen::AngleAxis<T>(euler321(1), Vec3::UnitY()).toRotationMatrix().transpose();
    Mat3 const rollDcm = Eigen::AngleAxis<T>(euler321(2), Vec3::UnitX()).toRotationMatrix().transpose();

    return rollDcm * pitchDcm * yawDcm;
}

template <typename T>
void mrpToEulerAngles321Properties(const Eigen::Vector3<T>& mrp) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const eps = std::numeric_limits<T>::epsilon();
    T const pi = std::numbers::pi_v<T>;

    Vec3 const result = mrpToEulerAngles321(mrp);

    ASSERT_TRUE(result.allFinite());

    // Verify the Euler angle ranges.
    EXPECT_LE(std::abs(result(0)), pi);
    EXPECT_LE(std::abs(result(1)), pi / T(2));
    EXPECT_LE(std::abs(result(2)), pi);

    // Construct the reference DCM from the MRP angle and axis.
    Mat3 analyticalReference = Mat3::Identity();

    if (!mrp.isZero(T(0))) {
        T const angle = T(4) * std::atan(mrp.stableNorm());
        Vec3 const axis = mrp.stableNormalized();

        analyticalReference = Eigen::AngleAxis<T>(angle, axis).toRotationMatrix().transpose();
    }

    T const expectedPitch =
        std::atan2(-analyticalReference(0, 2), std::hypot(analyticalReference(0, 0), analyticalReference(0, 1)));

    T const pitchTolerance = T(8) * eps;
    EXPECT_NEAR(result(1), expectedPitch, pitchTolerance);

    // Verify attitude reconstruction away from gimbal lock.
    if (std::abs(expectedPitch) < pi / T(2) - T(0.1)) {
        Mat3 const resultDcm = euler321DcmReference(result);

        T const tolerance = (T(16) + T(2) / std::cos(expectedPitch)) * eps;
        T const error = (resultDcm - analyticalReference).cwiseAbs().maxCoeff();

        EXPECT_LE(error, tolerance);
    }
}

void mrpToEulerAngles321PropertiesFloat(const Eigen::Vector3f& mrp) { mrpToEulerAngles321Properties(mrp); }

void mrpToEulerAngles321PropertiesDouble(const Eigen::Vector3d& mrp) { mrpToEulerAngles321Properties(mrp); }

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToEulerAngles321PropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToEulerAngles321PropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// Fuzzer counterexamples for the pitch check: non-principal MRP sets with a pitch error of 5 eps, which exceeded
// the earlier 4 eps bound.
TEST(RigidBodyKinematicsFuzz, mrpToEulerAngles321PropertiesFloatRegression) {
    mrpToEulerAngles321PropertiesFloat(Eigen::Vector3f(-0.130525231F, 1.54673433F, -0.144707561F));
    mrpToEulerAngles321PropertiesFloat(Eigen::Vector3f(-0.351687312F, 1.52830887F, -0.411329865F));
}

// Verify pitch extraction near and at gimbal lock.
template <typename T>
void mrpToEulerAngles321GimbalLockProperties(T yaw, T roll) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const eps = std::numeric_limits<T>::epsilon();
    T const halfPi = std::numbers::pi_v<T> / T(2);

    for (T const offset : {T(0), T(1e-4), T(1e-3), T(1e-2)}) {
        for (T const sign : {T(1), T(-1)}) {
            T const pitch = sign * (halfPi - offset);

            Vec3 const euler321(yaw, pitch, roll);

            Eigen::Quaternion<T> const q = Eigen::AngleAxis<T>(yaw, Vec3::UnitZ()) *
                                           Eigen::AngleAxis<T>(pitch, Vec3::UnitY()) *
                                           Eigen::AngleAxis<T>(roll, Vec3::UnitX());

            // Construct the principal MRP set.
            T const qSign = q.w() < T(0) ? T(-1) : T(1);
            Vec3 const mrp = qSign * q.vec() / (T(1) + qSign * q.w());

            Vec3 const result = mrpToEulerAngles321(mrp);

            ASSERT_TRUE(result.allFinite());

            T const pitchTolerance = T(8) * eps;
            EXPECT_NEAR(result(1), pitch, pitchTolerance);

            // Yaw and roll are not uniquely defined at exact gimbal lock.
            if (offset != T(0)) {
                Mat3 const analyticalReference = euler321DcmReference(euler321);
                Mat3 const resultDcm = euler321DcmReference(result);

                T const tolerance = (T(8) + T(2) / std::cos(pitch)) * eps;
                T const error = (resultDcm - analyticalReference).cwiseAbs().maxCoeff();

                EXPECT_LE(error, tolerance);
            }
        }
    }
}

void mrpToEulerAngles321GimbalLockPropertiesFloat(float yaw, float roll) {
    mrpToEulerAngles321GimbalLockProperties(yaw, roll);
}

void mrpToEulerAngles321GimbalLockPropertiesDouble(double yaw, double roll) {
    mrpToEulerAngles321GimbalLockProperties(yaw, roll);
}

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToEulerAngles321GimbalLockPropertiesFloat)
    .WithDomains(fuzztest::InRange(-3.1416F, 3.1416F), fuzztest::InRange(-3.1416F, 3.1416F));

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToEulerAngles321GimbalLockPropertiesDouble)
    .WithDomains(fuzztest::InRange(-3.1416, 3.1416), fuzztest::InRange(-3.1416, 3.1416));

// ---------------------------------------------------------------------------
// mrpShadow: maps an MRP set to its shadow set, which describes the same attitude.
// ---------------------------------------------------------------------------
template <typename T>
void mrpShadowProperties(const Eigen::Vector3<T>& mrp) {
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const mrpSquaredNorm = mrp.squaredNorm();

    // Exclude zero and extremely small MRPs whose squared norm
    // is below the normal floating-point range.
    if (mrpSquaredNorm < std::numeric_limits<T>::min()) {
        return;
    }

    Vec3 const result = mrpShadow(mrp);

    // Verify that the shadow MRP contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify the shadow identity: -sigma_shadow * |sigma|^2 = sigma.
    Vec3 const recoveredMrp = -result * mrpSquaredNorm;

    T const relativeError = (recoveredMrp - mrp).stableNorm() / mrp.stableNorm();

    EXPECT_LT(relativeError, tolerance);

    // Applying the shadow transformation twice restores the original MRP.
    Vec3 const doubleShadow = mrpShadow(result);

    T const doubleShadowError = (doubleShadow - mrp).stableNorm() / mrp.stableNorm();

    EXPECT_LT(doubleShadowError, tolerance);
}

void mrpShadowPropertiesFloat(const Eigen::Vector3f& mrp) { mrpShadowProperties(mrp); }

void mrpShadowPropertiesDouble(const Eigen::Vector3d& mrp) { mrpShadowProperties(mrp); }

// Sample principal and shadow MRP sets.
FUZZ_TEST(RigidBodyKinematicsFuzz, mrpShadowPropertiesFloat).WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpShadowPropertiesDouble).WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// ---------------------------------------------------------------------------
// mrpSwitch: keeps an MRP within the norm limit, otherwise returns its shadow set.
// ---------------------------------------------------------------------------
template <typename T>
void mrpSwitchProperties(const Eigen::Vector3<T>& mrp, T mrpNormLimit) {
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const result = mrpSwitch(mrp, mrpNormLimit);

    // Verify that the resulting MRP contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify that the result remains within the switching norm limit,
    // allowing for floating-point rounding.
    EXPECT_LE(result.stableNorm(), mrpNormLimit * (T(1) + tolerance));

    T const mrpSquaredNorm = mrp.squaredNorm();

    if (mrpSquaredNorm > mrpNormLimit * mrpNormLimit) {
        // Calculate the shadow MRP using sigma_shadow = -sigma / |sigma|^2.
        Vec3 const analyticalReference = -mrp / mrpSquaredNorm;

        EXPECT_TRUE(result.isApprox(analyticalReference, tolerance));
    } else {
        // An MRP within or at the switching limit remains unchanged.
        EXPECT_EQ(result, mrp);
    }
}

void mrpSwitchPropertiesFloat(const Eigen::Vector3f& mrp, float mrpNormLimit) {
    mrpSwitchProperties(mrp, mrpNormLimit);
}

void mrpSwitchPropertiesDouble(const Eigen::Vector3d& mrp, double mrpNormLimit) {
    mrpSwitchProperties(mrp, mrpNormLimit);
}

// Sample MRP components and switching norm limits.
FUZZ_TEST(RigidBodyKinematicsFuzz, mrpSwitchPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F), fuzztest::InRange(1.0F, 3.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpSwitchPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0), fuzztest::InRange(1.0, 3.0));

// ---------------------------------------------------------------------------
// dcmToMrp: converts a DCM to the principal MRP set with norm at most 1.
// ---------------------------------------------------------------------------
template <typename T>
void dcmToMrpProperties(const Eigen::Vector3<T>& inputMrp) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    Mat3 const dcm = mrpToDcm(inputMrp);
    Vec3 const resultMrp = dcmToMrp(dcm);
    T const tol = T(10) * std::numeric_limits<T>::epsilon();

    // Verify that the converted MRP contains only finite values.
    ASSERT_TRUE(resultMrp.allFinite());

    // The principal MRP norm must not exceed 1, allowing for rounding at 180 degrees.
    EXPECT_LE(resultMrp.norm(), T(1) + tol);

    // Converting the result back to a DCM must preserve the original attitude.
    EXPECT_TRUE(mrpToDcm(resultMrp).isApprox(dcm, tol));

    T const inputMrpNorm = inputMrp.stableNorm();
    if (inputMrpNorm < T(1) - tol) {
        // Principal MRPs must be recovered unchanged.
        EXPECT_TRUE(resultMrp.isApprox(inputMrp, tol));
    } else if (inputMrpNorm > T(1) + tol) {
        // Non-principal MRPs must be converted to their shadow set.
        EXPECT_TRUE(resultMrp.isApprox(mrpShadow(inputMrp), tol));
    } else {
        // Near the 180-degree boundary, rounding can affect principal/shadow
        // selection. Accept either equivalent MRP representation within tolerance.
        EXPECT_TRUE(resultMrp.isApprox(inputMrp, tol) || resultMrp.isApprox(mrpShadow(inputMrp), tol));
    }
}

void dcmToMrpPropertiesFloat(const Eigen::Vector3f& mrp) { dcmToMrpProperties(mrp); }

void dcmToMrpPropertiesDouble(const Eigen::Vector3d& mrp) { dcmToMrpProperties(mrp); }

// MRP components in [-2, 2] cover principal and shadow sets.
FUZZ_TEST(RigidBodyKinematicsFuzz, dcmToMrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));  // Random MRP components.

FUZZ_TEST(RigidBodyKinematicsFuzz, dcmToMrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0));  // Random MRP components.

// ---------------------------------------------------------------------------
// mrpToDcm: converts an MRP set to its direction cosine matrix.
// ---------------------------------------------------------------------------
template <typename T>
void mrpToDcmProperties(const Eigen::Vector3<T>& mrp) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Mat3 const result = mrpToDcm(mrp);

    // Verify that the DCM contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // A zero MRP represents the identity rotation.
    Mat3 analyticalReference = Mat3::Identity();

    T const mrpNorm = mrp.stableNorm();

    if (mrpNorm > T(0)) {
        // Construct the rotation using phi = 4 atan(|sigma|)
        // about the MRP axis.
        Vec3 const axis = mrp.stableNormalized();
        T const angle = T(4) * std::atan(mrpNorm);

        // Transpose the active rotation matrix to obtain the passive DCM.
        analyticalReference = Eigen::AngleAxis<T>(angle, axis).toRotationMatrix().transpose();
    }

    // Compare the C++ implementation against the analytical reference.
    EXPECT_TRUE(result.isApprox(analyticalReference, tolerance));

    // Verify that the DCM represents a proper rotation, not a reflection.
    EXPECT_GT(result.determinant(), T(0));
}

void mrpToDcmPropertiesFloat(const Eigen::Vector3f& mrp) { mrpToDcmProperties(mrp); }

void mrpToDcmPropertiesDouble(const Eigen::Vector3d& mrp) { mrpToDcmProperties(mrp); }

// Sample MRP components in [-2, 2], including principal and shadow sets.
FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToDcmPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));  // Random MRP components.

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToDcmPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0));  // Random MRP components.

// ---------------------------------------------------------------------------
// epToMrp: converts Euler parameters to the principal MRP set.
// ---------------------------------------------------------------------------
template <typename T>
void epToMrpProperties(const Eigen::Vector3<T>& direction, T rotationAngle) {
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const pi = std::numbers::pi_v<T>;

    // A zero direction cannot define a rotation axis.
    if (direction.isZero(T(0))) {
        return;
    }

    Vec3 const axis = direction.stableNormalized();

    // Construct Euler parameters using
    // q = (cos(phi / 2), sin(phi / 2) * axis).
    Vec4 ep;
    ep << std::cos(rotationAngle / T(2)), std::sin(rotationAngle / T(2)) * axis;

    // Both q and -q represent the same attitude.
    Vec4 const negatedEp = -ep;

    // Determine the shortest equivalent rotation angle.
    T const principalAngle = rotationAngle > pi ? rotationAngle - T(2) * pi : rotationAngle;

    // Calculate the principal MRP using sigma = axis * tan(phi / 4).
    Vec3 const analyticalReference = axis * std::tan(principalAngle / T(4));

    // Verify both quaternion representations of the same attitude.
    for (Vec4 const& testEp : {ep, negatedEp}) {
        Vec3 const result = epToMrp(testEp);

        // Verify that the resulting MRP contains only finite values.
        ASSERT_TRUE(result.allFinite());

        // Verify that the principal MRP norm is at most 1,
        // allowing for floating-point rounding.
        EXPECT_LE(result.stableNorm(), T(1) + tolerance);

        T const error = (result - analyticalReference).stableNorm();

        // Near 180 degrees, rounding can affect the selection
        // between the two equivalent MRP representations.
        if (std::abs(rotationAngle - pi) <= tolerance) {
            T const alternateAngle = rotationAngle > pi ? rotationAngle : rotationAngle - T(2) * pi;

            Vec3 const alternateReference = axis * std::tan(alternateAngle / T(4));

            T const alternateError = (result - alternateReference).stableNorm();

            EXPECT_TRUE(error <= tolerance || alternateError <= tolerance);
        } else {
            // Verify the result against the analytical principal MRP.
            EXPECT_LE(error, tolerance);
        }
    }
}

void epToMrpPropertiesFloat(const Eigen::Vector3f& direction, float rotationAngle) {
    epToMrpProperties(direction, rotationAngle);
}

void epToMrpPropertiesDouble(const Eigen::Vector3d& direction, double rotationAngle) {
    epToMrpProperties(direction, rotationAngle);
}

// Sample rotation angles from 0 to 360 degrees about random axes.
FUZZ_TEST(RigidBodyKinematicsFuzz, epToMrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F), fuzztest::InRange(0.0F, 2.0F * std::numbers::pi_v<float>));

FUZZ_TEST(RigidBodyKinematicsFuzz, epToMrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-1.0, 1.0), fuzztest::InRange(0.0, 2.0 * std::numbers::pi_v<double>));

// ---------------------------------------------------------------------------
// epToPrv: converts Euler parameters to the principal rotation vector,
// preserving the sign of q0.
// ---------------------------------------------------------------------------
template <typename T>
void epToPrvProperties(const Eigen::Vector3<T>& direction, T phi, T epScale) {
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const twoPi = T(2) * std::numbers::pi_v<T>;

    // A zero direction cannot define a rotation axis.
    if (direction.isZero(T(0))) {
        return;
    }

    Vec3 const axis = direction.stableNormalized();

    // Construct Euler parameters using
    // q = (cos(phi / 2), sin(phi / 2) * axis).
    Vec4 ep;
    ep << std::cos(phi / T(2)), std::sin(phi / T(2)) * axis;

    // Represent a full revolution exactly, avoiding rounding in sin(pi).
    if (phi == twoPi) {
        ep << T(-1), T(0), T(0), T(0);
    }

    // Positive scaling must not change the represented rotation.
    ep *= epScale;

    Vec4 const negatedEp = -ep;

    Vec3 const result = epToPrv(ep);
    Vec3 const negatedResult = epToPrv(negatedEp);

    // Verify that both rotation vectors contain only finite values.
    ASSERT_TRUE(result.allFinite());
    ASSERT_TRUE(negatedResult.allFinite());

    // A zero quaternion vector part produces the zero PRV.
    if (ep.template tail<3>().isZero(T(0))) {
        Vec3 const expected = Vec3::Zero();

        EXPECT_EQ(result, expected);
        EXPECT_EQ(negatedResult, expected);
        return;
    }

    // Calculate the analytical PRVs for both quaternion representations.
    // Negating q gives the complementary rotation about the opposite axis.
    Vec3 const analyticalReference = phi * axis;
    Vec3 const negatedAnalyticalReference = (phi - twoPi) * axis;

    T const error = (result - analyticalReference).stableNorm();

    T const negatedError = (negatedResult - negatedAnalyticalReference).stableNorm();

    // Use relative error for PRV norms above 1 and absolute error below 1.
    T const errorScale = std::max(analyticalReference.stableNorm(), T(1));

    T const negatedErrorScale = std::max(negatedAnalyticalReference.stableNorm(), T(1));

    EXPECT_LE(error, tolerance * errorScale);
    EXPECT_LE(negatedError, tolerance * negatedErrorScale);
}

void epToPrvPropertiesFloat(const Eigen::Vector3f& direction, float phi, float epScale) {
    epToPrvProperties(direction, phi, epScale);
}

void epToPrvPropertiesDouble(const Eigen::Vector3d& direction, double phi, double epScale) {
    epToPrvProperties(direction, phi, epScale);
}

// Sample rotations from 0 to 360 degrees about random axes,
// including positively scaled non-unit Euler parameters.
FUZZ_TEST(RigidBodyKinematicsFuzz, epToPrvPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 fuzztest::InRange(0.0F, 2.0F * std::numbers::pi_v<float>),
                 fuzztest::InRange(0.5F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, epToPrvPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-1.0, 1.0),
                 fuzztest::InRange(0.0, 2.0 * std::numbers::pi_v<double>),
                 fuzztest::InRange(0.5, 2.0));

// ---------------------------------------------------------------------------
// dmrp: computes the MRP time derivative from the angular velocity.
// ---------------------------------------------------------------------------
template <typename T>
void dmrpProperties(const Eigen::Vector3<T>& mrp, const Eigen::Vector3<T>& omega) {
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const result = dmrp(mrp, omega);

    // Verify that the MRP rate contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify the vector form of the MRP kinematic equation:
    // sigmaDot = 1/4 [(1 - |sigma|^2) omega
    //                + 2 sigma x omega + 2 sigma (sigma . omega)].
    T const mrpSquaredNorm = mrp.squaredNorm();

    Vec3 const analyticalReference =
        ((T(1) - mrpSquaredNorm) * omega + T(2) * mrp.cross(omega) + T(2) * mrp.dot(omega) * mrp) / T(4);

    EXPECT_TRUE(result.isApprox(analyticalReference, tolerance));

    // Verify the MRP rate magnitude:
    // |sigmaDot| = (1 + |sigma|^2) * |omega| / 4.
    T const expectedNorm = (T(1) + mrpSquaredNorm) * omega.stableNorm() / T(4);

    EXPECT_NEAR(result.stableNorm(), expectedNorm, tolerance * expectedNorm);
}

void dmrpPropertiesFloat(const Eigen::Vector3f& mrp, const Eigen::Vector3f& omega) { dmrpProperties(mrp, omega); }

void dmrpPropertiesDouble(const Eigen::Vector3d& mrp, const Eigen::Vector3d& omega) { dmrpProperties(mrp, omega); }

FUZZ_TEST(RigidBodyKinematicsFuzz, dmrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F), xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, dmrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0), xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// ---------------------------------------------------------------------------
// prvToDcm: converts a principal rotation vector to its direction cosine matrix.
// ---------------------------------------------------------------------------

// Construct the passive DCM using Rodrigues' rotation formula.
template <typename T>
Eigen::Matrix3<T> formulaPrvToDcm(const Eigen::Vector3<T>& prv) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const angle = prv.stableNorm();

    if (angle == T(0)) {
        return Mat3::Identity();
    }

    Vec3 const axis = prv / angle;

    Mat3 tilde;
    tilde << T(0), -axis(2), axis(1), axis(2), T(0), -axis(0), -axis(1), axis(0), T(0);

    T const cosAngle = std::cos(angle);
    T const sinAngle = std::sin(angle);

    return cosAngle * Mat3::Identity() + (T(1) - cosAngle) * axis * axis.transpose() - sinAngle * tilde;
}

template <typename T>
void prvToDcmProperties(const Eigen::Vector3<T>& direction, T rotationAngle) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    // A zero direction or angle gives the identity rotation.
    if (direction.isZero(T(0)) || rotationAngle == T(0)) {
        Vec3 const prv = Vec3::Zero();
        Mat3 const expected = Mat3::Identity();

        EXPECT_EQ(prvToDcm(prv), expected);
        return;
    }

    Vec3 const axis = direction.stableNormalized();
    Vec3 const prv = rotationAngle * axis;

    Mat3 const result = prvToDcm(prv);

    // Verify that the DCM contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Compare against Rodrigues' rotation formula.
    Mat3 const analyticalReference = formulaPrvToDcm(prv);

    EXPECT_TRUE(result.isApprox(analyticalReference, tolerance));
}

void prvToDcmPropertiesFloat(const Eigen::Vector3f& direction, float rotationAngle) {
    prvToDcmProperties(direction, rotationAngle);
}

void prvToDcmPropertiesDouble(const Eigen::Vector3d& direction, double rotationAngle) {
    prvToDcmProperties(direction, rotationAngle);
}

// Sample rotations from 0 to 360 deg about varying axes.
FUZZ_TEST(RigidBodyKinematicsFuzz, prvToDcmPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F), fuzztest::InRange(0.0F, 2.0F * std::numbers::pi_v<float>));

FUZZ_TEST(RigidBodyKinematicsFuzz, prvToDcmPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-1.0, 1.0), fuzztest::InRange(0.0, 2.0 * std::numbers::pi));

// ---------------------------------------------------------------------------
// subMrp: computes the MRP set of frame 1 relative to frame 2.
// ---------------------------------------------------------------------------
template <typename T>
void subMrpProperties(const Eigen::Vector3<T>& mrp1, const Eigen::Vector3<T>& mrp2) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const dcmTolerance = T(30) * std::numeric_limits<T>::epsilon();

    Vec3 const result = subMrp(mrp1, mrp2);

    // Verify that the resulting MRP contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify that the result is the principal MRP set.
    EXPECT_LE(result.stableNorm(), T(1) + tolerance);

    // Construct the passive DCM independently using Eigen AngleAxis:
    // phi = 4 * atan(|sigma|) and axis = sigma / |sigma|.
    auto const toDcm = [](Vec3 const& mrp) -> Mat3 {
        if (mrp.isZero(T(0))) {
            return Mat3::Identity();
        }

        T const angle = T(4) * std::atan(mrp.stableNorm());
        Vec3 const axis = mrp.stableNormalized();

        return Eigen::AngleAxis<T>(angle, axis).toRotationMatrix().transpose();
    };

    // Verify DCM consistency for the relative rotation:
    // C(subMrp(sigma1, sigma2)) = C1 * C2^T.
    Mat3 const dcm1 = toDcm(mrp1);
    Mat3 const dcm2 = toDcm(mrp2);

    Mat3 const analyticalReference = dcm1 * dcm2.transpose();
    Mat3 const resultDcm = mrpToDcm(result);

    EXPECT_TRUE(resultDcm.isApprox(analyticalReference, dcmTolerance));
}

void subMrpPropertiesFloat(const Eigen::Vector3f& mrp1, const Eigen::Vector3f& mrp2) { subMrpProperties(mrp1, mrp2); }

void subMrpPropertiesDouble(const Eigen::Vector3d& mrp1, const Eigen::Vector3d& mrp2) { subMrpProperties(mrp1, mrp2); }

// Sample principal and shadow MRP sets.
FUZZ_TEST(RigidBodyKinematicsFuzz, subMrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F), xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, subMrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0), xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// ---------------------------------------------------------------------------
// addMrp: computes the MRP set of two successive rotations, first mrp1, then mrp2.
// ---------------------------------------------------------------------------
template <typename T>
void addMrpProperties(const Eigen::Vector3<T>& mrp1, const Eigen::Vector3<T>& mrp2) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const dcmTolerance = T(30) * std::numeric_limits<T>::epsilon();

    Vec3 const result = addMrp(mrp1, mrp2);

    // Verify that the resulting MRP contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify that the result is the principal MRP set.
    EXPECT_LE(result.stableNorm(), T(1) + tolerance);

    // Construct the passive DCM independently using Eigen AngleAxis:
    // phi = 4 * atan(|sigma|) and axis = sigma / |sigma|.
    auto const toDcm = [](Vec3 const& mrp) -> Mat3 {
        if (mrp.isZero(T(0))) {
            return Mat3::Identity();
        }

        T const angle = T(4) * std::atan(mrp.stableNorm());
        Vec3 const axis = mrp.stableNormalized();

        return Eigen::AngleAxis<T>(angle, axis).toRotationMatrix().transpose();
    };

    // Verify DCM consistency for two successive rotations:
    // C(addMrp(sigma1, sigma2)) = C2 * C1.
    Mat3 const dcm1 = toDcm(mrp1);
    Mat3 const dcm2 = toDcm(mrp2);

    Mat3 const analyticalReference = dcm2 * dcm1;
    Mat3 const resultDcm = mrpToDcm(result);

    EXPECT_TRUE(resultDcm.isApprox(analyticalReference, dcmTolerance));
}

void addMrpPropertiesFloat(const Eigen::Vector3f& mrp1, const Eigen::Vector3f& mrp2) { addMrpProperties(mrp1, mrp2); }

void addMrpPropertiesDouble(const Eigen::Vector3d& mrp1, const Eigen::Vector3d& mrp2) { addMrpProperties(mrp1, mrp2); }

// Sample principal and shadow MRP sets.
FUZZ_TEST(RigidBodyKinematicsFuzz, addMrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F), xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, addMrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0), xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// ---------------------------------------------------------------------------
// dcmToPrv: converts a DCM to the principal rotation vector of the shortest rotation, angle in [0, pi].
// ---------------------------------------------------------------------------
template <typename T>
void dcmToPrvProperties(const Eigen::Vector3<T>& direction, T angle) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    // The identity DCM has no rotation axis; it is covered by the identity GTest.
    if (direction.isZero(T(0))) {
        return;
    }

    // DCM of the rotation, built independently with Eigen::AngleAxis (the DCM is the transpose of its matrix).
    Vec3 const axis = direction.stableNormalized();
    Mat3 const dcm = Eigen::AngleAxis<T>(angle, axis).toRotationMatrix().transpose();

    Vec3 const resultPrv = dcmToPrv(dcm);
    T const tol = T(10) * std::numeric_limits<T>::epsilon();
    T const pi = std::numbers::pi_v<T>;

    // The rotation vector must contain only finite values.
    ASSERT_TRUE(resultPrv.allFinite());

    // The shortest rotation has an angle of at most pi, up to rounding.
    EXPECT_LE(resultPrv.stableNorm(), pi * (T(1) + tol));

    // A DCM carries the rotation to within a few eps of the rotation angle, so the error is bounded relative to the
    // input angle. Above pi, the shortest rotation is angle - 2 pi about the same axis.
    T const errorBound = tol * angle;
    Vec3 const shortPrv = angle * axis;
    Vec3 const wrappedPrv = (angle - T(2) * pi) * axis;

    if (angle < pi - errorBound) {
        // Rotations under 180 deg are recovered unchanged.
        EXPECT_LE((resultPrv - shortPrv).stableNorm(), errorBound);
    } else if (angle > pi + errorBound) {
        // Rotations over 180 deg are returned as the shorter rotation about the opposite axis.
        EXPECT_LE((resultPrv - wrappedPrv).stableNorm(), errorBound);
    } else {
        // Near 180 deg, rounding can decide the sign of the axis. Accept either.
        EXPECT_TRUE((resultPrv - shortPrv).stableNorm() <= errorBound ||
                    (resultPrv - wrappedPrv).stableNorm() <= errorBound);
    }
}

void dcmToPrvPropertiesFloat(const Eigen::Vector3f& direction, float angle) { dcmToPrvProperties(direction, angle); }

void dcmToPrvPropertiesDouble(const Eigen::Vector3d& direction, double angle) { dcmToPrvProperties(direction, angle); }

// Rotation angles from 0 to 360 deg about random axes; above 180 deg the shorter rotation about the opposite
// axis is expected.
FUZZ_TEST(RigidBodyKinematicsFuzz, dcmToPrvPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),                   // Random X, Y, Z axis components.
                 fuzztest::InRange(0.0F, 2.0F * std::numbers::pi_v<float>));  // Rotation angles from 0 to 360 deg.

FUZZ_TEST(RigidBodyKinematicsFuzz, dcmToPrvPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-1.0, 1.0),          // Random X, Y, Z axis components.
                 fuzztest::InRange(0.0, 2.0 * std::numbers::pi));  // Rotation angles from 0 to 360 deg.

// ---------------------------------------------------------------------------
// bmatMrp: computes [B(sigma)] = (1 - |sigma|^2) I + 2 [sigma~] + 2 sigma sigma^T.
// ---------------------------------------------------------------------------
template <typename T>
void bmatMrpProperties(const Eigen::Vector3<T>& mrp) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Mat3 const bmat = bmatMrp(mrp);
    T const tol = T(10) * std::numeric_limits<T>::epsilon();

    // The matrix must contain only finite values.
    ASSERT_TRUE(bmat.allFinite());

    // Build the expected matrix independently: the columns of [sigma~] are sigma x (unit axis).
    Mat3 mrpTilde;
    mrpTilde << mrp.cross(Vec3::UnitX()), mrp.cross(Vec3::UnitY()), mrp.cross(Vec3::UnitZ());
    T const mrpSquaredNorm = mrp.squaredNorm();
    Mat3 const expected = (T(1) - mrpSquaredNorm) * Mat3::Identity() + T(2) * mrpTilde + T(2) * mrp * mrp.transpose();
    EXPECT_TRUE(bmat.isApprox(expected, tol));

    // [B] [B]^T = (1 + |sigma|^2)^2 I.
    T const scale = (T(1) + mrpSquaredNorm) * (T(1) + mrpSquaredNorm);
    EXPECT_TRUE((bmat * bmat.transpose()).isApprox(scale * Mat3::Identity(), tol));
}

void bmatMrpPropertiesFloat(const Eigen::Vector3f& mrp) { bmatMrpProperties(mrp); }

void bmatMrpPropertiesDouble(const Eigen::Vector3d& mrp) { bmatMrpProperties(mrp); }

FUZZ_TEST(RigidBodyKinematicsFuzz, bmatMrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));  // Random MRP components.

FUZZ_TEST(RigidBodyKinematicsFuzz, bmatMrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0));  // Random MRP components.

// ---------------------------------------------------------------------------
// tildeMatrix: computes the skew-symmetric cross-product matrix, [v~] u = v x u.
// ---------------------------------------------------------------------------
template <typename T>
void tildeMatrixProperties(const Eigen::Vector3<T>& vector1, const Eigen::Vector3<T>& vector2) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Mat3 const result = tildeMatrix(vector1);

    // Verify that the tilde matrix contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify the skew-symmetric property: [v~]^T = -[v~].
    Mat3 const transposedResult = result.transpose();
    Mat3 const expectedTranspose = -result;

    EXPECT_EQ(transposedResult, expectedTranspose);

    T const norm1 = vector1.stableNorm();
    T const norm2 = vector2.stableNorm();

    // Verify the cross-product identity: [v~] u = v x u.
    Vec3 const analyticalReference = vector1.cross(vector2);
    Vec3 const crossResult = result * vector2;

    T const crossError = (crossResult - analyticalReference).stableNorm();

    EXPECT_LE(crossError, tolerance * norm1 * norm2);

    // Verify that the cross product of a vector with itself is zero.
    Vec3 const selfCrossResult = result * vector1;

    T const selfCrossError = selfCrossResult.stableNorm();

    EXPECT_LE(selfCrossError, tolerance * norm1 * norm1);
}

void tildeMatrixPropertiesFloat(const Eigen::Vector3f& vector1, const Eigen::Vector3f& vector2) {
    tildeMatrixProperties(vector1, vector2);
}

void tildeMatrixPropertiesDouble(const Eigen::Vector3d& vector1, const Eigen::Vector3d& vector2) {
    tildeMatrixProperties(vector1, vector2);
}

// Sample vector components in [-2, 2], including zero vectors.
FUZZ_TEST(RigidBodyKinematicsFuzz, tildeMatrixPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F), xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, tildeMatrixPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0), xmera::fuzz::Vector3dInRange(-2.0, 2.0));
}  // namespace

// ---------------------------------------------------------------------------
// eulerAngles321ToMrp: converts 3-2-1 Euler angles to the principal MRP set.
// ---------------------------------------------------------------------------
template <typename T>
void eulerAngles321ToMrpProperties(T yaw, T pitch, T roll) {
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const euler321(yaw, pitch, roll);
    Vec3 const result = eulerAngles321ToMrp(euler321);

    // Verify that the MRP set contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify that the result is the principal MRP set.
    EXPECT_LE(result.stableNorm(), T(1) + tolerance);

    // Construct the individual passive rotation matrices.
    Mat3 const yawDcm = Eigen::AngleAxis<T>(yaw, Vec3::UnitZ()).toRotationMatrix().transpose();

    Mat3 const pitchDcm = Eigen::AngleAxis<T>(pitch, Vec3::UnitY()).toRotationMatrix().transpose();

    Mat3 const rollDcm = Eigen::AngleAxis<T>(roll, Vec3::UnitX()).toRotationMatrix().transpose();

    // Construct the 3-2-1 DCM: M1(roll) * M2(pitch) * M3(yaw).
    Mat3 const analyticalReference = rollDcm * pitchDcm * yawDcm;

    // Recover the DCM from the resulting MRP using its angle and axis.
    Mat3 resultDcm = Mat3::Identity();

    if (!result.isZero(T(0))) {
        T const angle = T(4) * std::atan(result.stableNorm());
        Vec3 const axis = result.stableNormalized();

        resultDcm = Eigen::AngleAxis<T>(angle, axis).toRotationMatrix().transpose();
    }

    EXPECT_TRUE(resultDcm.isApprox(analyticalReference, tolerance));
}

void eulerAngles321ToMrpPropertiesFloat(float yaw, float pitch, float roll) {
    eulerAngles321ToMrpProperties(yaw, pitch, roll);
}

void eulerAngles321ToMrpPropertiesDouble(double yaw, double pitch, double roll) {
    eulerAngles321ToMrpProperties(yaw, pitch, roll);
}

// Sample yaw, pitch and roll angles from approximately -180 to 180 deg.
FUZZ_TEST(RigidBodyKinematicsFuzz, eulerAngles321ToMrpPropertiesFloat)
    .WithDomains(fuzztest::InRange(-3.1416F, 3.1416F),
                 fuzztest::InRange(-3.1416F, 3.1416F),
                 fuzztest::InRange(-3.1416F, 3.1416F));

FUZZ_TEST(RigidBodyKinematicsFuzz, eulerAngles321ToMrpPropertiesDouble)
    .WithDomains(fuzztest::InRange(-3.1416, 3.1416),
                 fuzztest::InRange(-3.1416, 3.1416),
                 fuzztest::InRange(-3.1416, 3.1416));

// ---------------------------------------------------------------------------
// mrpToEp: converts an MRP set to unit Euler parameters (scalar first).
// ---------------------------------------------------------------------------
template <typename T>
void mrpToEpProperties(const Eigen::Vector3<T>& mrp) {
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec4 const result = mrpToEp(mrp);

    // Verify that the Euler parameters contain only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify that the result is a unit quaternion.
    EXPECT_NEAR(result.stableNorm(), T(1), tolerance);

    // The zero MRP set represents the identity rotation.
    if (mrp.isZero(T(0))) {
        Vec4 const expected(T(1), T(0), T(0), T(0));
        EXPECT_EQ(result, expected);
        return;
    }

    // Calculate the rotation angle and unit axis:
    // phi = 4 * atan(|sigma|), axis = sigma / |sigma|.
    T const angle = T(4) * std::atan(mrp.stableNorm());
    Vec3 const axis = mrp.stableNormalized();

    // Construct the Euler parameters independently:
    // q0 = cos(phi / 2), q_vector = axis * sin(phi / 2).
    Vec4 analyticalReference;
    analyticalReference << std::cos(angle / T(2)), std::sin(angle / T(2)) * axis;

    T const absoluteError = (result - analyticalReference).stableNorm();

    EXPECT_LT(absoluteError, tolerance);
}

void mrpToEpPropertiesFloat(const Eigen::Vector3f& mrp) { mrpToEpProperties(mrp); }

void mrpToEpPropertiesDouble(const Eigen::Vector3d& mrp) { mrpToEpProperties(mrp); }

// Sample principal and shadow MRP sets.
FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToEpPropertiesFloat).WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToEpPropertiesDouble).WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// ---------------------------------------------------------------------------
// mrpToPrv: converts an MRP set to the principal rotation vector.
// ---------------------------------------------------------------------------
template <typename T>
void mrpToPrvProperties(const Eigen::Vector3<T>& mrp) {
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const result = mrpToPrv(mrp);

    // Verify that the rotation vector contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify that the zero MRP set gives a zero PRV.
    if (mrp.isZero(T(0))) {
        EXPECT_EQ(result, Vec3::Zero());
        return;
    }

    // Verify the rotation angle: phi = 4 * atan(|sigma|).
    T const expectedAngle = T(4) * std::atan(mrp.stableNorm());
    T const resultAngle = result.stableNorm();

    T const angleError = std::abs(resultAngle - expectedAngle);

    EXPECT_LE(angleError, tolerance * expectedAngle);

    // Verify that the PRV preserves the MRP rotation axis.
    Vec3 const expectedAxis = mrp.stableNormalized();
    Vec3 const resultAxis = result.stableNormalized();

    T const axisError = (resultAxis - expectedAxis).stableNorm();

    EXPECT_LE(axisError, tolerance);
}

void mrpToPrvPropertiesFloat(const Eigen::Vector3f& mrp) { mrpToPrvProperties(mrp); }

void mrpToPrvPropertiesDouble(const Eigen::Vector3d& mrp) { mrpToPrvProperties(mrp); }

// Sample principal and shadow MRP sets.
FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToPrvPropertiesFloat).WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, mrpToPrvPropertiesDouble).WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// ---------------------------------------------------------------------------
// prvToMrp: converts a principal rotation vector to the MRP set.
// ---------------------------------------------------------------------------
template <typename T>
void prvToMrpProperties(const Eigen::Vector3<T>& direction, T angle) {
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    // Exclude zero directions because they do not define rotation axes.
    if (direction.isZero(T(0))) {
        return;
    }

    Vec3 const axis = direction.stableNormalized();
    Vec3 const prv = angle * axis;

    Vec3 const result = prvToMrp(prv);

    // Verify that the MRP set contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify that the zero PRV gives a zero MRP set.
    if (prv.isZero(T(0))) {
        EXPECT_EQ(result, Vec3::Zero());
        return;
    }

    // Verify that the MRP preserves the rotation angle:
    // phi = 4 * atan(|sigma|).
    T const resultAngle = T(4) * std::atan(result.stableNorm());
    T const angleError = std::abs(resultAngle - angle);

    EXPECT_LE(angleError, tolerance * angle);

    // Verify that the MRP preserves the PRV rotation axis.
    Vec3 const expectedAxis = prv.stableNormalized();
    Vec3 const resultAxis = result.stableNormalized();

    T const axisError = (resultAxis - expectedAxis).stableNorm();

    EXPECT_LE(axisError, tolerance);
}

void prvToMrpPropertiesFloat(const Eigen::Vector3f& direction, float angle) { prvToMrpProperties(direction, angle); }

void prvToMrpPropertiesDouble(const Eigen::Vector3d& direction, double angle) { prvToMrpProperties(direction, angle); }

// Sample rotations up to approximately 354 deg,
// avoiding the MRP singularity at 360 deg.
FUZZ_TEST(RigidBodyKinematicsFuzz, prvToMrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F), fuzztest::InRange(0.0F, 6.18F));

FUZZ_TEST(RigidBodyKinematicsFuzz, prvToMrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-1.0, 1.0), fuzztest::InRange(0.0, 6.18));

// ---------------------------------------------------------------------------
// binvMrp: computes B^-1 = B^T / (1 + |sigma|^2)^2.
// ---------------------------------------------------------------------------

// Construct the analytical inverse B-matrix entry by entry,
// independently of bmatMrp and binvMrp.
template <typename T>
Eigen::Matrix3<T> formulaBinvMrp(const Eigen::Vector3<T>& mrp) {
    T const dotProd = mrp.dot(mrp);
    T const denom = (T(1) + dotProd) * (T(1) + dotProd);

    Eigen::Matrix3<T> binv;

    binv(0, 0) = 1 - dotProd + 2 * mrp(0) * mrp(0);
    binv(0, 1) = 2 * (mrp(0) * mrp(1) + mrp(2));
    binv(0, 2) = 2 * (mrp(0) * mrp(2) - mrp(1));

    binv(1, 0) = 2 * (mrp(1) * mrp(0) - mrp(2));
    binv(1, 1) = 1 - dotProd + 2 * mrp(1) * mrp(1);
    binv(1, 2) = 2 * (mrp(1) * mrp(2) + mrp(0));

    binv(2, 0) = 2 * (mrp(2) * mrp(0) + mrp(1));
    binv(2, 1) = 2 * (mrp(2) * mrp(1) - mrp(0));
    binv(2, 2) = 1 - dotProd + 2 * mrp(2) * mrp(2);

    return binv / denom;
}

template <typename T>
void binvMrpProperties(const Eigen::Vector3<T>& mrp) {
    using Mat3 = Eigen::Matrix3<T>;

    T const eps = std::numeric_limits<T>::epsilon();

    Mat3 const binv = binvMrp(mrp);

    // Verify that the inverse B-matrix contains only finite values.
    ASSERT_TRUE(binv.allFinite());

    // Compare the C++ implementation against the analytical reference.
    Mat3 const analyticalReference = formulaBinvMrp(mrp);
    T const formulaTolerance = T(10) * eps;

    T const relativeError = (binv - analyticalReference).norm() / (std::max(analyticalReference.norm(), T(1)) + eps);

    EXPECT_LT(relativeError, formulaTolerance);

    // Verify the inverse property: B^-1 * B = I.
    Mat3 const result = binv * bmatMrp(mrp);
    Mat3 const expected = Mat3::Identity();

    T const inverseTolerance = T(10) * eps;
    T const maxError = (result - expected).cwiseAbs().maxCoeff();

    EXPECT_LT(maxError, inverseTolerance);
}

void binvMrpPropertiesFloat(const Eigen::Vector3f& mrp) { binvMrpProperties(mrp); }

void binvMrpPropertiesDouble(const Eigen::Vector3d& mrp) { binvMrpProperties(mrp); }

// Sample MRP components in [-2, 2] to cover principal
// and shadow MRP sets.
FUZZ_TEST(RigidBodyKinematicsFuzz, binvMrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));  // Random MRP components.

FUZZ_TEST(RigidBodyKinematicsFuzz, binvMrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0));  // Random MRP components.

// ---------------------------------------------------------------------------
// bmatDotMrp: computes the time derivative of [B(sigma)].
// ---------------------------------------------------------------------------

// Analytical time derivative of the B-matrix, independent of bmatDotMrp:
// [dB/dt] = -2 (sigma . sigmaRate) I + 2 [sigmaRate ~]
//           + 2 (sigmaRate sigma^T + sigma sigmaRate^T).
template <typename T>
Eigen::Matrix3<T> formulaBmatDotMrp(const Eigen::Vector3<T>& mrp, const Eigen::Vector3<T>& mrpRate) {
    return T(-2) * mrp.dot(mrpRate) * Eigen::Matrix3<T>::Identity() + T(2) * tildeMatrix(mrpRate) +
           T(2) * (mrpRate * mrp.transpose() + mrp * mrpRate.transpose());
}

template <typename T>
void bmatDotMrpProperties(const Eigen::Vector3<T>& mrp, const Eigen::Vector3<T>& mrpRate) {
    using Mat3 = Eigen::Matrix3<T>;

    T const eps = std::numeric_limits<T>::epsilon();
    T const tolerance = T(10) * eps;

    Mat3 const result = bmatDotMrp(mrp, mrpRate);

    // Verify that the B-matrix derivative contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Compare the C++ implementation against the analytical reference.
    Mat3 const analyticalReference = formulaBmatDotMrp(mrp, mrpRate);

    // Bound the normalization scale below by one to avoid
    // amplifying errors when the analytical reference is near zero.
    T const relativeError = (result - analyticalReference).norm() / (std::max(analyticalReference.norm(), T(1)) + eps);

    EXPECT_LT(relativeError, tolerance);
}

void bmatDotMrpPropertiesFloat(const Eigen::Vector3f& mrp, const Eigen::Vector3f& mrpRate) {
    bmatDotMrpProperties(mrp, mrpRate);
}

void bmatDotMrpPropertiesDouble(const Eigen::Vector3d& mrp, const Eigen::Vector3d& mrpRate) {
    bmatDotMrpProperties(mrp, mrpRate);
}

// Sample principal and shadow MRP sets with positive, negative,
// and zero MRP rate components.
FUZZ_TEST(RigidBodyKinematicsFuzz, bmatDotMrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F),   // MRP components.
                 xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));  // MRP rate components [1/s].

FUZZ_TEST(RigidBodyKinematicsFuzz, bmatDotMrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0),   // MRP components.
                 xmera::fuzz::Vector3dInRange(-2.0, 2.0));  // MRP rate components [1/s].

// ---------------------------------------------------------------------------
// dmrpToOmega: computes the angular velocity from the MRP time derivative.
// ---------------------------------------------------------------------------
template <typename T>
void dmrpToOmegaProperties(const Eigen::Vector3<T>& mrp, const Eigen::Vector3<T>& mrpRate) {
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const result = dmrpToOmega(mrp, mrpRate);

    // Verify that the angular velocity contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Verify the vector form of the inverse MRP kinematic equation.
    T const mrpSquaredNorm = mrp.squaredNorm();
    T const denominator = (T(1) + mrpSquaredNorm) * (T(1) + mrpSquaredNorm);

    Vec3 const analyticalReference =
        T(4) * ((T(1) - mrpSquaredNorm) * mrpRate - T(2) * mrp.cross(mrpRate) + T(2) * mrp.dot(mrpRate) * mrp) /
        denominator;

    EXPECT_TRUE(result.isApprox(analyticalReference, tolerance));

    // Verify the angular velocity magnitude:
    // |omega| = 4 * |sigmaDot| / (1 + |sigma|^2).
    T const expectedNorm = T(4) * mrpRate.stableNorm() / (T(1) + mrpSquaredNorm);

    EXPECT_NEAR(result.stableNorm(), expectedNorm, tolerance * expectedNorm);
}

void dmrpToOmegaPropertiesFloat(const Eigen::Vector3f& mrp, const Eigen::Vector3f& mrpRate) {
    dmrpToOmegaProperties(mrp, mrpRate);
}

void dmrpToOmegaPropertiesDouble(const Eigen::Vector3d& mrp, const Eigen::Vector3d& mrpRate) {
    dmrpToOmegaProperties(mrp, mrpRate);
}

FUZZ_TEST(RigidBodyKinematicsFuzz, dmrpToOmegaPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F), xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, dmrpToOmegaPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0), xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// ---------------------------------------------------------------------------
// ddmrp: computes the second time derivative of the MRP set.
// ---------------------------------------------------------------------------
template <typename T>
void ddmrpProperties(const Eigen::Vector3<T>& mrp, const Eigen::Vector3<T>& omega, const Eigen::Vector3<T>& domega) {
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const mrpSquaredNorm = mrp.squaredNorm();

    // Construct the MRP rate consistent with the angular velocity.
    Vec3 const mrpRate =
        ((T(1) - mrpSquaredNorm) * omega + T(2) * mrp.cross(omega) + T(2) * mrp.dot(omega) * mrp) / T(4);

    Vec3 const result = ddmrp(mrp, mrpRate, omega, domega);

    // Verify that the second MRP derivative contains only finite values.
    ASSERT_TRUE(result.allFinite());

    // Compute B * domega using the expanded vector equation.
    Vec3 const bDomega = (T(1) - mrpSquaredNorm) * domega + T(2) * mrp.cross(domega) + T(2) * mrp.dot(domega) * mrp;

    // Compute Bdot * omega using the expanded vector equation.
    Vec3 const bdotOmega = -T(2) * mrp.dot(mrpRate) * omega + T(2) * mrpRate.cross(omega) +
                           T(2) * mrp.dot(omega) * mrpRate + T(2) * mrpRate.dot(omega) * mrp;

    Vec3 const analyticalReference = (bDomega + bdotOmega) / T(4);

    // Scale the tolerance by upper bounds on the two contributions
    // to account for cancellation in the second MRP derivative.
    T const scale = ((T(1) + mrpSquaredNorm) * domega.stableNorm() +
                     T(2) * (T(1) + T(3) * mrp.stableNorm()) * mrpRate.stableNorm() * omega.stableNorm()) /
                    T(4);

    T const absoluteError = (result - analyticalReference).stableNorm();

    EXPECT_LE(absoluteError, tolerance * scale);
}

void ddmrpPropertiesFloat(const Eigen::Vector3f& mrp, const Eigen::Vector3f& omega, const Eigen::Vector3f& domega) {
    ddmrpProperties(mrp, omega, domega);
}

void ddmrpPropertiesDouble(const Eigen::Vector3d& mrp, const Eigen::Vector3d& omega, const Eigen::Vector3d& domega) {
    ddmrpProperties(mrp, omega, domega);
}

FUZZ_TEST(RigidBodyKinematicsFuzz, ddmrpPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F),
                 xmera::fuzz::Vector3fInRange(-2.0F, 2.0F),
                 xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, ddmrpPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0),
                 xmera::fuzz::Vector3dInRange(-2.0, 2.0),
                 xmera::fuzz::Vector3dInRange(-2.0, 2.0));

// ---------------------------------------------------------------------------
// ddmrpTodOmega: computes the angular acceleration from the first
// and second MRP time derivatives.
// ---------------------------------------------------------------------------
template <typename T>
void ddmrpTodOmegaProperties(const Eigen::Vector3<T>& mrp,
                             const Eigen::Vector3<T>& mrpRate,
                             const Eigen::Vector3<T>& mrpAcceleration) {
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const result = ddmrpTodOmega(mrp, mrpRate, mrpAcceleration);

    // Verify that the angular acceleration contains only finite values.
    ASSERT_TRUE(result.allFinite());

    T const mrpSquaredNorm = mrp.squaredNorm();
    T const onePlusMrpSquared = T(1) + mrpSquaredNorm;
    T const denominator = onePlusMrpSquared * onePlusMrpSquared;

    // Compute angular velocity using the inverse MRP kinematic equation.
    Vec3 const omega = T(4) *
                       ((T(1) - mrpSquaredNorm) * mrpRate - T(2) * mrp.cross(mrpRate) + T(2) * mrp.dot(mrpRate) * mrp) /
                       denominator;

    // Compute angular acceleration by differentiating
    // the inverse MRP kinematic equation.
    Vec3 const analyticalReference =
        T(4) *
            ((T(1) - mrpSquaredNorm) * mrpAcceleration - T(2) * mrp.cross(mrpAcceleration) +
             T(2) * mrp.dot(mrpAcceleration) * mrp + T(2) * mrpRate.squaredNorm() * mrp) /
            denominator -
        T(4) * mrp.dot(mrpRate) * omega / onePlusMrpSquared;

    // Scale the tolerance by bounds on the acceleration and
    // rate-dependent contributions to account for cancellation.
    T const scale = T(4) * mrpAcceleration.stableNorm() / onePlusMrpSquared +
                    T(8) * (T(1) + T(3) * mrp.stableNorm()) * mrpRate.squaredNorm() / denominator;

    T const absoluteError = (result - analyticalReference).stableNorm();

    EXPECT_LE(absoluteError, tolerance * scale);
}

void ddmrpTodOmegaPropertiesFloat(const Eigen::Vector3f& mrp,
                                  const Eigen::Vector3f& mrpRate,
                                  const Eigen::Vector3f& mrpAcceleration) {
    ddmrpTodOmegaProperties(mrp, mrpRate, mrpAcceleration);
}

void ddmrpTodOmegaPropertiesDouble(const Eigen::Vector3d& mrp,
                                   const Eigen::Vector3d& mrpRate,
                                   const Eigen::Vector3d& mrpAcceleration) {
    ddmrpTodOmegaProperties(mrp, mrpRate, mrpAcceleration);
}

FUZZ_TEST(RigidBodyKinematicsFuzz, ddmrpTodOmegaPropertiesFloat)
    .WithDomains(xmera::fuzz::Vector3fInRange(-2.0F, 2.0F),
                 xmera::fuzz::Vector3fInRange(-2.0F, 2.0F),
                 xmera::fuzz::Vector3fInRange(-2.0F, 2.0F));

FUZZ_TEST(RigidBodyKinematicsFuzz, ddmrpTodOmegaPropertiesDouble)
    .WithDomains(xmera::fuzz::Vector3dInRange(-2.0, 2.0),
                 xmera::fuzz::Vector3dInRange(-2.0, 2.0),
                 xmera::fuzz::Vector3dInRange(-2.0, 2.0));
