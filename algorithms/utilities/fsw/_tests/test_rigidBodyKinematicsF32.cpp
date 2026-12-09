#include "architecture/utilities/eigenSupport.h"
#include "architecture/utilities/rigidBodyKinematics.h"
#include "architecture/utilities/tests/rbk_float_wrappers.h"
#include "utilities/fsw/rigidBodyKinematics.hpp"

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <random>
#include <string>
#include <type_traits>

/**
 * @file test_rigidBodyKinematicsF32.cpp
 * @brief Comprehensive regression tests for rigid-body kinematics utilities.
 *
 * @section scope Scope
 * Covers MRP addition and subtraction, PRV addition, the MRP B-matrix variants (B, Binv, Bdot),
 * conversions between DCMs and MRP/EP/PRV sets, cross-representation transforms (EP↔MRP,
 * MRP↔PRV, MRP↔Euler321, etc.), MRP time-derivative helpers, and tilde matrices. Randomized
 * sampling over wide angular ranges exposes singularity behavior and conditioning extremes.
 *
 * @section reference_parity Reference parity
 * Each templated C++ routine is validated against its legacy C implementation by converting
 * the C arrays back into Eigen objects, comparing outputs, and checking secondary invariants such as
 * DCM orthogonality.
 *
 * @section relative_tolerance Tolerances
 * `relativeErrorNorm(actual, expected)` computes `(actual-expected).norm() / (max(expected.norm(), 1) + eps)`, a
 * relative error that becomes absolute below norm 1. Comparisons with the C reference and DCM orthonormality checks
 * bound it by `referenceTolerance<T>()` = 32 eps, set from measurement: the largest error over 3.3 million random
 * inputs per check was 17.4 eps. Other tests use bounds derived for the quantity they check.
 *
 * @section sections Section guide
 * - AdditiveTest: Ensures the MRP/PRV addition and subtraction routines preserve valid states and
 *   match the C references.
 * - BMatrixTypedTest: Validates the MRP B/Binv/Bdot implementations against structural identities
 *   (e.g., `binv * bmat ≈ I`) and reference arrays.
 * - DcmToRepresentationTest & RepresentationTransformTest: Exercise all DCM↔representation paths and
 *   cross-representation conversions while enforcing orthogonality and reference parity.
 * - RepresentationDerivativesTest: Checks MRP differential helpers, MRP switching/shadowing, and
 *   tilde matrices using the relative-error framework.
 */

// Test-wide Helpers
// Run typed tests in both single and double precision.
using FloatingPointTypes = ::testing::Types<float, double>;

// Numerical tolerance for C-reference comparisons and DCM orthogonality checks, in relativeErrorNorm units. It is
// empirical: the largest measured error was 17.4 eps over 3.3 million random inputs per check, in float and double,
// a margin of about 1.8. A check whose output is ill-conditioned adds its own term (see mrpToEulerAngles321).
template <typename T>
constexpr T referenceTolerance() {
    return T(32) * std::numeric_limits<T>::epsilon();
}

// Compute the normalized error between the actual and expected results.
// Below an expected norm of 1, the metric behaves approximately as absolute error.
template <typename DerivedA, typename DerivedB>
typename DerivedA::Scalar relativeErrorNorm(Eigen::MatrixBase<DerivedA> const& actual,
                                            Eigen::MatrixBase<DerivedB> const& expected) {
    using Scalar = typename DerivedA::Scalar;
    static_assert(std::is_same_v<Scalar, typename DerivedB::Scalar>, "Scalar mismatch in relativeErrorNorm");
    Scalar const eps = std::numeric_limits<Scalar>::epsilon();
    Scalar const scale = std::max(expected.norm(), static_cast<Scalar>(1));
    return (actual - expected).norm() / (scale + eps);
}

// Map a legacy C matrix to an Eigen matrix without copying its elements.
template <typename T>
Eigen::Map<Eigen::Matrix<T, 3, 3, Eigen::RowMajor> const> cArray33ToEigenMatrix33(T const (&array)[3][3]) {
    return Eigen::Map<Eigen::Matrix<T, 3, 3, Eigen::RowMajor> const>(&array[0][0]);
}

// Copy an Eigen matrix into a C array for use by the legacy reference functions.
template <typename Derived, typename T>
void eigenMatrix3ToCArray(Eigen::MatrixBase<Derived> const& mat, T out[3][3]) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            out[i][j] = mat(i, j);
        }
    }
}

// Addition and subtraction of kinematic representation tests
// Group the legacy C reference, C++ implementation, and DCM conversion
// required to verify each addition or subtraction operation.
template <typename T>
struct AdditiveTestCase {
    std::string name;
    std::function<void(T*, T*, T*)> cFunc;
    std::function<Eigen::Matrix<T, 3, 1>(Eigen::Matrix<T, 3, 1>, Eigen::Matrix<T, 3, 1>)> cppFunc;
    std::function<Eigen::Matrix<T, 3, 3>(Eigen::Matrix<T, 3, 1>)> dcmFunc;
};

// Provide readable test-case descriptions for GTest output.
template <typename T>
std::ostream& operator<<(std::ostream& os, AdditiveTestCase<T> const& param) {
    os << param.name;
#if defined(__cpp_rtti)
    if constexpr (std::is_same_v<T, float>) {
        os << "_float";
    } else if constexpr (std::is_same_v<T, double>) {
        os << "_double";
    }
#endif
    return os;
}

// Shared fixture for addition and subtraction tests, providing random
// input vectors with components in [-pi, pi].
template <typename T>
class AdditiveTest : public ::testing::TestWithParam<AdditiveTestCase<T>> {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};

    Vec3 randVec3() { return Vec3(dist(generator), dist(generator), dist(generator)); }
};

// Return the scalar precision name for test identification.
template <typename T>
std::string GetTypeName();

template <>
std::string GetTypeName<float>() {
    return "float";
}

template <>
std::string GetTypeName<double>() {
    return "double";
}

// Generate a valid GTest parameter name including the scalar precision.
template <typename T>
std::string MakeNameWithType(AdditiveTestCase<T> const& testCase) {
    std::string name;
    for (char c : testCase.name) {
        if (std::isalnum(c) || c == '_') {
            name += c;
        } else {
            name += '_';
        }
    }
    return name + "_" + GetTypeName<T>();
}

// Convert the legacy PRV result to the shortest equivalent rotation (angle - 2 pi about the same axis when the angle is
// above pi), matching the rotation convention of the C++ addPrv implementation.
template <typename T>
void toShortRotation(T* prv) {
    Eigen::Map<Eigen::Vector3<T>> vector(prv);
    T const angle = vector.stableNorm();
    if (angle > std::numbers::pi_v<T>) {
        vector *= (angle - T(2) * std::numbers::pi_v<T>) / angle;
    }
}

// Generate parameterized test names for single-precision cases.
std::string AdditiveTestNameFloat(::testing::TestParamInfo<AdditiveTestCase<float>> const& info) {
    return MakeNameWithType<float>(info.param);
}

// Generate parameterized test names for double-precision cases.
std::string AdditiveTestNameDouble(::testing::TestParamInfo<AdditiveTestCase<double>> const& info) {
    return MakeNameWithType<double>(info.param);
}

// Compare the C and C++ results using identical inputs and verify
// the orthogonality of the DCM obtained from the C++ result.
template <typename T>
void runAdditiveTest(AdditiveTestCase<T> const& param,
                     Eigen::Matrix<T, 3, 1> const& a,
                     Eigen::Matrix<T, 3, 1> const& b) {
    Eigen::Matrix<T, 3, 1> expected;
    T expectedArray[3] = {};
    param.cFunc(const_cast<T*>(a.data()), const_cast<T*>(b.data()), expectedArray);
    expected = Eigen::Matrix<T, 3, 1>(expectedArray);

    Eigen::Matrix<T, 3, 1> result = param.cppFunc(a, b);
    Eigen::Matrix<T, 3, 3> dcm = param.dcmFunc(result);

    auto const identity = Eigen::Matrix<T, 3, 3>::Identity();
    T const orthoTolerance = referenceTolerance<T>();
    EXPECT_LT(relativeErrorNorm(dcm * dcm.transpose(), identity), orthoTolerance);
    // An orthogonal matrix has a determinant of +1 or -1, and the check above confirms orthogonality.
    // Verify that the determinant is positive to preserve right-handedness (a proper rotation, not a reflection).
    EXPECT_GT(dcm.determinant(), T(0));

    T const valueTolerance = referenceTolerance<T>();
    EXPECT_LT(relativeErrorNorm(result, expected), valueTolerance);
}

// Execute the parameterized additive tests in single precision.
class AdditiveFloatTest : public AdditiveTest<float> {};

TEST_P(AdditiveFloatTest, AdditiveProperties) {
    auto const& param = GetParam();
    Vec3 a = this->randVec3();
    Vec3 b = this->randVec3();
    runAdditiveTest<float>(param, a, b);
}

// Execute the parameterized additive tests in double precision.
class AdditiveDoubleTest : public AdditiveTest<double> {};

TEST_P(AdditiveDoubleTest, AdditiveProperties) {
    auto const& param = GetParam();
    Vec3 a = this->randVec3();
    Vec3 b = this->randVec3();
    runAdditiveTest<double>(param, a, b);
}

// Register the FP32 reference comparisons for addMrp, addPrv, and subMrp.
INSTANTIATE_TEST_SUITE_P(
    FloatAddTests,
    AdditiveFloatTest,
    ::testing::Values(
        AdditiveTestCase<float>{"addMRP",
                                addMRP_float,
                                [](Eigen::Vector3f const& a, Eigen::Vector3f const& b) { return addMrp<float>(a, b); },
                                [](Eigen::Vector3f const& a) { return mrpToDcm<float>(a); }},
        AdditiveTestCase<float>{"addPrvs",
                                [](float* a, float* b, float* out) {
                                    addPRV_float(a, b, out);
                                    toShortRotation(out);
                                },
                                [](Eigen::Vector3f const& a, Eigen::Vector3f const& b) { return addPrv<float>(a, b); },
                                [](Eigen::Vector3f const& a) { return prvToDcm<float>(a); }},
        AdditiveTestCase<float>{"subMRPs",
                                subMRP_float,
                                [](Eigen::Vector3f const& a, Eigen::Vector3f const& b) { return subMrp<float>(a, b); },
                                [](Eigen::Vector3f const& a) { return mrpToDcm<float>(a); }}),
    AdditiveTestNameFloat);

// Register the FP64 reference comparisons for addMrp, addPrv, and subMrp.
INSTANTIATE_TEST_SUITE_P(
    DoubleAddTests,
    AdditiveDoubleTest,
    ::testing::Values(AdditiveTestCase<double>{
                          "addMRP",
                          addMRP,
                          [](Eigen::Vector3d const& a, Eigen::Vector3d const& b) { return addMrp<double>(a, b); },
                          [](Eigen::Vector3d const& a) { return mrpToDcm<double>(a); }},
                      AdditiveTestCase<double>{
                          "addPrvs",
                          [](double* a, double* b, double* out) {
                              addPRV(a, b, out);
                              toShortRotation(out);
                          },
                          [](Eigen::Vector3d const& a, Eigen::Vector3d const& b) { return addPrv<double>(a, b); },
                          [](Eigen::Vector3d const& a) { return prvToDcm<double>(a); }},
                      AdditiveTestCase<double>{
                          "subMRPs",
                          subMRP,
                          [](Eigen::Vector3d const& a, Eigen::Vector3d const& b) { return subMrp<double>(a, b); },
                          [](Eigen::Vector3d const& a) { return mrpToDcm<double>(a); }}),
    AdditiveTestNameDouble);

// ---------------------------------------------------------------------------
// Typed test fixtures. Each one is shared by the functions named in its comment.
// ---------------------------------------------------------------------------
// Shared fixture for verifying the MRP kinematic matrices B, Binv, and Bdot, providing random
// MRP sets with components in [-pi, pi].
template <typename T>
class BMatrixTypedTest : public ::testing::Test {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};

    Vec3 randVec3() { return Vec3(dist(generator), dist(generator), dist(generator)); }
};

// Run every B-matrix test in single and double precision.
TYPED_TEST_SUITE(BMatrixTypedTest, FloatingPointTypes);

// Shared fixture for conversions between DCMs and the MRP and PRV representations, providing random
// angles in [-pi, pi] for building test DCMs and random vectors for the inverse conversions.
template <typename T>
class DcmToRepresentationTest : public ::testing::Test {
   public:
    using Mat3 = Eigen::Matrix<T, 3, 3>;
    using Vec3 = Eigen::Matrix<T, 3, 1>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};
};

// Run every DCM conversion test in single and double precision.
TYPED_TEST_SUITE(DcmToRepresentationTest, FloatingPointTypes);

// Shared fixture for conversions between Euler parameters, MRP, PRV, and 3-2-1 Euler angles, and for
// PRV and MRP composition, providing random values in [-pi, pi].
template <typename T>
class RepresentationTransformTest : public ::testing::Test {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};
};

// Run every representation conversion test in single and double precision.
TYPED_TEST_SUITE(RepresentationTransformTest, FloatingPointTypes);

// Shared fixture for the MRP rate functions, MRP switching and shadowing, and the tilde matrix,
// providing random vectors with components in [-pi, pi].
template <typename T>
class RepresentationDerivativesTest : public ::testing::Test {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};

    Vec3 randVec3() { return Vec3(dist(generator), dist(generator), dist(generator)); }
};

// Run every derivative, switching, shadowing, and tilde-matrix test in single and double precision.
TYPED_TEST_SUITE(RepresentationDerivativesTest, FloatingPointTypes);

// ---------------------------------------------------------------------------
// bmatMrp: computes [B(sigma)] = (1 - |sigma|^2) I + 2 [sigma~] + 2 sigma sigma^T.
// ---------------------------------------------------------------------------
// Verify the B-matrix against the legacy C implementation.
TYPED_TEST(BMatrixTypedTest, bmatMrpMatchesCReference) {
    auto mrp = this->randVec3();
    TypeParam expectedArray[3][3] = {};

    if constexpr (std::is_same_v<TypeParam, float>) {
        BmatMRP_float(mrp.data(), expectedArray);
    } else {
        BmatMRP(mrp.data(), expectedArray);
    }

    auto const expected = cArray33ToEigenMatrix33(expectedArray);
    auto const result = bmatMrp(mrp);

    TypeParam const tolerance = referenceTolerance<TypeParam>();
    TypeParam const eps = std::numeric_limits<TypeParam>::epsilon();

    TypeParam const relativeError = (result - expected).norm() / (expected.norm() + eps);

    EXPECT_LT(relativeError, tolerance);
}

// At the zero MRP set, [B] is the identity.
TYPED_TEST(BMatrixTypedTest, bmatMrpAtZeroIsIdentity) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const zeroMrp = Vec3::Zero();
    EXPECT_EQ(bmatMrp(zeroMrp), Mat3::Identity());
}

// Verify that multiplying B(sigma) by sigma preserves its direction
// and scales its magnitude by (1 + |sigma|^2).
TYPED_TEST(BMatrixTypedTest, bmatMrpTimesMrp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp(T(0.1), T(-0.2), T(0.3));
    Vec3 const expected = (T(1) + mrp.squaredNorm()) * mrp;  // (1 + |sigma|^2) * sigma

    Vec3 const result = bmatMrp(mrp) * mrp;  // B(sigma) * sigma

    EXPECT_TRUE(result.isApprox(expected, T(10) * std::numeric_limits<T>::epsilon()));
}

// Verify the positive sign of the B-matrix cross-product term,
// consistent with the right-hand rule X cross Y = Z.
TYPED_TEST(BMatrixTypedTest, bmatMrpCrossTermSign) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp(T(0.5), T(0), T(0));
    Vec3 const unitY = Vec3::UnitY();

    // For sigma = (0.5, 0, 0), multiplying B(sigma) by (0, 1, 0)
    // selects its second column, which must be (0, 0.75, 1).
    Vec3 const expected(T(0), T(0.75), T(1));
    Vec3 const result = bmatMrp(mrp) * unitY;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify the scaled orthogonality property of the B-matrix:
// B * B^T = (1 + |sigma|^2)^2 I.
TYPED_TEST(BMatrixTypedTest, bmatMrpScaledOrthogonal) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const mrp(T(0.1), T(-0.2), T(0.3));
    Mat3 const bmat = bmatMrp(mrp);

    // Calculate the theoretical scaling factor: (1 + |sigma|^2)^2.
    T const scale = (T(1) + mrp.squaredNorm()) * (T(1) + mrp.squaredNorm());

    Mat3 const expected = scale * Mat3::Identity();  // (1 + |sigma|^2)^2 I
    Mat3 const result = bmat * bmat.transpose();     // B * B^T

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// binvMrp: computes B^-1 = B^T / (1 + |sigma|^2)^2.
// ---------------------------------------------------------------------------
// Construct the analytical inverse B-matrix entry by entry,
// independently of bmatMrp and binvMrp.
template <typename T>
Eigen::Matrix3<T> formulaBinvMrp(const Eigen::Vector3<T>& mrp) {
    T const dotProd = mrp.dot(mrp);
    T const denom = (1 + dotProd) * (1 + dotProd);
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

// Compare binvMrp with the entry-by-entry reference, and check [B]^-1 [B] = I, for random MRP sets with components
// in [-2, 2], so principal and shadow sets are both covered.
TYPED_TEST(BMatrixTypedTest, binvMrpMatchesFormulaReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    std::uniform_real_distribution<T> componentDist(T(-2), T(2));
    for (int i = 0; i < 1000; ++i) {
        Vec3 const mrp(componentDist(this->generator), componentDist(this->generator), componentDist(this->generator));
        auto const analyticalReference = formulaBinvMrp(mrp);
        auto const result = binvMrp(mrp);

        EXPECT_LT(relativeErrorNorm(result, analyticalReference), tolerance);

        // Verify the inverse property: B^-1 * B = I.
        Mat3 const product = result * bmatMrp(mrp);
        Mat3 const expected = Mat3::Identity();

        EXPECT_LT(relativeErrorNorm(product, expected), tolerance);
    }
}

// Verify the C++ inverse B-matrix against the legacy C implementation.
TYPED_TEST(BMatrixTypedTest, binvMrpMatchesCReference) {
    auto mrp = this->randVec3();
    TypeParam cReferenceArray[3][3] = {};

    // Compute the legacy C reference.
    if constexpr (std::is_same_v<TypeParam, float>) {
        BinvMRP_float(mrp.data(), cReferenceArray);
    } else {
        BinvMRP(mrp.data(), cReferenceArray);
    }

    auto const cReference = cArray33ToEigenMatrix33(cReferenceArray);

    // Compute the result using the C++ implementation.
    auto const result = binvMrp(mrp);

    TypeParam const tolerance = referenceTolerance<TypeParam>();
    TypeParam const eps = std::numeric_limits<TypeParam>::epsilon();

    TypeParam const relativeError = (result - cReference).norm() / (cReference.norm() + eps);

    EXPECT_LT(relativeError, tolerance);
}

// At the zero MRP set, [B] = I, so [B]^-1 = I.
TYPED_TEST(BMatrixTypedTest, binvMrpAtZeroIsIdentity) {
    using T = TypeParam;

    EXPECT_EQ(binvMrp(Eigen::Vector3<T>::Zero().eval()), Eigen::Matrix3<T>::Identity());
}

// Verify the inverse B-matrix against a manually calculated
// result for sigma = (0.5, 0, 0).
TYPED_TEST(BMatrixTypedTest, binvMrpKnownValue) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const mrp(T(0.5), T(0), T(0));

    Mat3 expected;
    expected << T(0.8), T(0), T(0), T(0), T(0.48), T(0.64), T(0), T(-0.64), T(0.48);

    Mat3 const result = binvMrp(mrp);
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// bmatDotMrp: computes the time derivative of [B(sigma)].
// ---------------------------------------------------------------------------
// Reference time derivative of [B(sigma)] in matrix form:
// [dB/dt] = -2 (sigma . d(sigma)/dt) I + 2 [d(sigma)/dt ~] + 2 (d(sigma)/dt sigma^T + sigma d(sigma)/dt^T).
template <typename T>
Eigen::Matrix3<T> formulaBmatDotMrp(const Eigen::Vector3<T>& mrp, const Eigen::Vector3<T>& dmrp) {
    return T(-2) * mrp.dot(dmrp) * Eigen::Matrix3<T>::Identity() + T(2) * tildeMatrix(dmrp) +
           T(2) * (dmrp * mrp.transpose() + mrp * dmrp.transpose());
}

// Verify the B-matrix derivative against the analytical formula, built entry by entry
// independently of bmatDotMrp.
TYPED_TEST(BMatrixTypedTest, bmatDotMrpMatchesFormulaReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    std::uniform_real_distribution<T> componentDist(T(-2), T(2));
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    for (int i = 0; i < 1000; ++i) {
        Vec3 const mrp(componentDist(this->generator), componentDist(this->generator), componentDist(this->generator));
        Vec3 const mrpRate(
            componentDist(this->generator), componentDist(this->generator), componentDist(this->generator));

        Mat3 const analyticalReference = formulaBmatDotMrp(mrp, mrpRate);
        Mat3 const result = bmatDotMrp(mrp, mrpRate);

        EXPECT_LT(relativeErrorNorm(result, analyticalReference), tolerance);
    }
}

// Verify the B-matrix derivative against the legacy C implementation.
TYPED_TEST(BMatrixTypedTest, bmatDotMrpMatchesCReference) {
    using T = TypeParam;

    auto mrp = this->randVec3();
    auto mrpRate = this->randVec3();

    T cReferenceArray[3][3] = {};

    if constexpr (std::is_same_v<T, float>) {
        BdotmatMRP_float(mrp.data(), mrpRate.data(), cReferenceArray);
    } else {
        BdotmatMRP(mrp.data(), mrpRate.data(), cReferenceArray);
    }

    auto const cReference = cArray33ToEigenMatrix33(cReferenceArray);
    auto const result = bmatDotMrp(mrp, mrpRate);

    T const tolerance = referenceTolerance<T>();
    T const eps = std::numeric_limits<T>::epsilon();

    T const relativeError = (result - cReference).norm() / (cReference.norm() + eps);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that a zero MRP rate produces a zero B-matrix derivative.
TYPED_TEST(BMatrixTypedTest, bmatDotMrpZeroRateIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const mrp(T(0.3), T(-0.4), T(0.5));
    Vec3 const mrpRate = Vec3::Zero();

    Mat3 const expected = Mat3::Zero();
    Mat3 const result = bmatDotMrp(mrp, mrpRate);

    EXPECT_EQ(result, expected);
}

// At zero MRP, the derivative reduces to dB/dt = 2 [mrpRate~].
TYPED_TEST(BMatrixTypedTest, bmatDotMrpAtZeroMrp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const mrp = Vec3::Zero();
    Vec3 const mrpRate(T(0.1), T(-0.2), T(0.3));

    Mat3 expected;
    expected << T(0), T(-0.6), T(-0.4), T(0.6), T(0), T(-0.2), T(0.4), T(0.2), T(0);

    Mat3 const result = bmatDotMrp(mrp, mrpRate);

    EXPECT_EQ(result, expected);
}

// ---------------------------------------------------------------------------
// dcmToMrp: converts a DCM to the principal MRP set with norm at most 1.
// ---------------------------------------------------------------------------
// Reference DCM-to-MRP conversion. Stanley's method gives the Euler parameters (q0, q1, q2, q3), scalar first, with
// q0 >= 0: the largest of the four squared Euler parameters is found first and the other three are computed from it,
// which avoids dividing by a small number at any rotation angle. The MRP set is then sigma = (q1, q2, q3) / (1 + q0).
template <typename T>
Eigen::Vector3<T> stanleyDcmToMrp(const Eigen::Matrix3<T>& dcm) {
    T const trace = dcm.trace();
    Eigen::Vector4<T> ep;

    ep(0) = (T(1) + trace) / T(4);
    ep(1) = (T(1) + T(2) * dcm(0, 0) - trace) / T(4);
    ep(2) = (T(1) + T(2) * dcm(1, 1) - trace) / T(4);
    ep(3) = (T(1) + T(2) * dcm(2, 2) - trace) / T(4);

    if (T const maxVal = ep.maxCoeff(); maxVal == ep(0)) {
        ep(0) = std::sqrt(ep(0));
        ep(1) = (dcm(1, 2) - dcm(2, 1)) / (T(4) * ep(0));
        ep(2) = (dcm(2, 0) - dcm(0, 2)) / (T(4) * ep(0));
        ep(3) = (dcm(0, 1) - dcm(1, 0)) / (T(4) * ep(0));
    } else if (maxVal == ep(1)) {
        ep(1) = std::sqrt(ep(1));
        ep(0) = (dcm(1, 2) - dcm(2, 1)) / (T(4) * ep(1));
        if (ep(0) < T(0)) {
            ep(1) = -ep(1);
            ep(0) = -ep(0);
        }
        ep(2) = (dcm(0, 1) + dcm(1, 0)) / (T(4) * ep(1));
        ep(3) = (dcm(2, 0) + dcm(0, 2)) / (T(4) * ep(1));
    } else if (maxVal == ep(2)) {
        ep(2) = std::sqrt(ep(2));
        ep(0) = (dcm(2, 0) - dcm(0, 2)) / (T(4) * ep(2));
        if (ep(0) < T(0)) {
            ep(2) = -ep(2);
            ep(0) = -ep(0);
        }
        ep(1) = (dcm(0, 1) + dcm(1, 0)) / (T(4) * ep(2));
        ep(3) = (dcm(1, 2) + dcm(2, 1)) / (T(4) * ep(2));
    } else {
        ep(3) = std::sqrt(ep(3));
        ep(0) = (dcm(0, 1) - dcm(1, 0)) / (T(4) * ep(3));
        if (ep(0) < T(0)) {
            ep(3) = -ep(3);
            ep(0) = -ep(0);
        }
        ep(1) = (dcm(2, 0) + dcm(0, 2)) / (T(4) * ep(3));
        ep(2) = (dcm(1, 2) + dcm(2, 1)) / (T(4) * ep(3));
    }

    return ep.template tail<3>() / (T(1) + ep(0));
}

// Compare dcmToMrp with Stanley's method over random rotations from 0 to 360 deg about random axes, so every
// branch of both methods runs.
TYPED_TEST(DcmToRepresentationTest, dcmToMrpMatchesStanleyReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    std::uniform_real_distribution<T> componentDist(T(-1), T(1));
    std::uniform_real_distribution<T> angleDist(T(0), T(2) * std::numbers::pi_v<T>);
    for (int i = 0; i < 1000; ++i) {
        Vec3 const axis =
            Vec3(componentDist(this->generator), componentDist(this->generator), componentDist(this->generator))
                .stableNormalized();
        // The DCM is the transpose of the Eigen::AngleAxis rotation matrix.
        Mat3 const dcm = Eigen::AngleAxis<T>(angleDist(this->generator), axis).toRotationMatrix().transpose();

        EXPECT_LT(relativeErrorNorm(dcmToMrp(dcm), stanleyDcmToMrp(dcm)), T(10) * std::numeric_limits<T>::epsilon());
    }
}

// Verify the DCM-to-MRP conversion against the legacy C implementation.
TYPED_TEST(DcmToRepresentationTest, dcmToMrpMatchesCReference) {
    using T = TypeParam;
    using Vec3 = typename TestFixture::Vec3;
    using Mat3 = typename TestFixture::Mat3;

    // Construct a passive DCM from three single-axis rotations:
    // [C] = [M3(angle3)][M2(angle2)][M1(angle1)].
    T const angle1 = this->dist(this->generator);
    T const angle2 = this->dist(this->generator);
    T const angle3 = this->dist(this->generator);

    Mat3 const dcm = (Eigen::AngleAxis<T>(angle1, Vec3::UnitX()) * Eigen::AngleAxis<T>(angle2, Vec3::UnitY()) *
                      Eigen::AngleAxis<T>(angle3, Vec3::UnitZ()))
                         .toRotationMatrix()
                         .transpose();

    T dcmArray[3][3];
    eigenMatrix3ToCArray(dcm, dcmArray);

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        C2MRP_float(dcmArray, cReferenceArray);
    } else {
        C2MRP(dcmArray, cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);

    // Verify that the input DCM is orthogonal.
    Mat3 const identity = Mat3::Identity();
    T const orthoTolerance = referenceTolerance<T>();
    T const orthoError = relativeErrorNorm(dcm * dcm.transpose(), identity);

    EXPECT_LT(orthoError, orthoTolerance);

    // Verify that the DCM represents a proper rotation, not a reflection.
    EXPECT_GT(dcm.determinant(), T(0));

    // Compare the C++ implementation against the legacy C reference.
    Vec3 const result = dcmToMrp(dcm);
    T const valueTolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, valueTolerance);
}

// The identity DCM gives the zero MRP.
TYPED_TEST(DcmToRepresentationTest, dcmToMrpIdentityIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Mat3 const identity = Mat3::Identity();
    EXPECT_EQ(dcmToMrp(identity), Vec3::Zero());
}

// Verify DCM-to-MRP conversion for a 90-degree rotation about X.
TYPED_TEST(DcmToRepresentationTest, dcmToMrp90DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tol = T(10) * std::numeric_limits<T>::epsilon();

    // DCM representing a 90-degree rotation about X.
    Mat3 dcm;
    dcm << T(1), T(0), T(0), T(0), T(0), T(1), T(0), T(-1), T(0);

    // Calculate the expected MRP using sigma = axis * tan(phi / 4).
    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(90) * std::numbers::pi_v<T> / T(180);
    Vec3 const expected = axis * std::tan(phi / T(4));

    // Verify the converted MRP against the analytical result.
    Vec3 const result = dcmToMrp(dcm);
    EXPECT_TRUE(result.isApprox(expected, tol));
}

// A 270-degree rotation about X is equivalent to a -90-degree rotation
// about X. dcmToMrp must return the principal (shortest-rotation) MRP set,
// whose norm is at most 1.
TYPED_TEST(DcmToRepresentationTest, dcmToMrp270DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Mat3 dcm270AboutX;
    dcm270AboutX << T(1), T(0), T(0), T(0), T(0), T(-1), T(0), T(1), T(0);

    // Calculate the expected MRP using sigma = axis * tan(phi / 4).
    // The equivalent shortest rotation is 90 degrees about the negative X-axis.
    Vec3 const principalAxis(T(-1), T(0), T(0));
    T const principalAngle = T(90) * std::numbers::pi_v<T> / T(180);
    Vec3 const expectedMrp = principalAxis * std::tan(principalAngle / T(4));

    // Verify that the 270-degree DCM produces the MRP of the equivalent -90-degree rotation.
    Vec3 const result = dcmToMrp(dcm270AboutX);
    EXPECT_TRUE(result.isApprox(expectedMrp, T(10) * std::numeric_limits<T>::epsilon()));
}

// Verify 180-degree rotations about each axis.
TYPED_TEST(DcmToRepresentationTest, dcmToMrp180Degrees) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    Mat3 const dcm180AboutX = Vec3(T(1), T(-1), T(-1)).asDiagonal();
    Mat3 const dcm180AboutY = Vec3(T(-1), T(1), T(-1)).asDiagonal();
    Mat3 const dcm180AboutZ = Vec3(T(-1), T(-1), T(1)).asDiagonal();

    // At 180 degrees, sigma = axis * tan(phi / 4) = +/-axis.
    EXPECT_EQ(dcmToMrp(dcm180AboutX).cwiseAbs(), Vec3::UnitX());
    EXPECT_EQ(dcmToMrp(dcm180AboutY).cwiseAbs(), Vec3::UnitY());
    EXPECT_EQ(dcmToMrp(dcm180AboutZ).cwiseAbs(), Vec3::UnitZ());
}

// Verify that dcmToMrp preserves a very small rotation about the Z-axis.
// At 1e-8 radians, cos(angle) rounds to 1 in float and double, so the
// rotation is mainly represented by the off-diagonal DCM elements.
// The expected MRP is nonzero, approximately [0, 0, 2.5e-9].
TYPED_TEST(DcmToRepresentationTest, dcmToMrpSmallRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    T const angle = T(1e-8);
    Vec3 const axis(T(0), T(0), T(1));

    // Construct the DCM for a small rotation about Z.
    Mat3 dcm;
    dcm << std::cos(angle), std::sin(angle), T(0), -std::sin(angle), std::cos(angle), T(0), T(0), T(0), T(1);

    // Calculate the expected MRP using sigma = axis * tan(angle / 4).
    Vec3 const expected = axis * std::tan(angle / T(4));

    // Verify that the small rotation is preserved instead of returning zero.
    Vec3 const result = dcmToMrp(dcm);
    EXPECT_TRUE(result.isApprox(expected, T(10) * std::numeric_limits<T>::epsilon()));
}

// ---------------------------------------------------------------------------
// mrpToDcm: converts an MRP set to its direction cosine matrix.
// ---------------------------------------------------------------------------
// Reference MRP-to-DCM conversion with the closed-form formula
// [C] = I + (8 [sigma~]^2 - 4 (1 - |sigma|^2) [sigma~]) / (1 + |sigma|^2)^2.
template <typename T>
Eigen::Matrix3<T> formulaMrpToDcm(const Eigen::Vector3<T>& mrp) {
    T const mrpSquared = mrp.squaredNorm();
    Eigen::Matrix3<T> const tilde = tildeMatrix(mrp);
    T const denom = T(1) + mrpSquared;
    Eigen::Matrix3<T> const dcm = (T(8) * tilde * tilde - T(4) * (T(1) - mrpSquared) * tilde) / (denom * denom);

    return dcm + Eigen::Matrix3<T>::Identity();
}

// Compare mrpToDcm with the closed-form formula for random MRP sets with components in [-2, 2], so principal and
// shadow sets are both covered.
TYPED_TEST(DcmToRepresentationTest, mrpToDcmMatchesFormulaReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    std::uniform_real_distribution<T> componentDist(T(-2), T(2));
    for (int i = 0; i < 1000; ++i) {
        Vec3 const mrp(componentDist(this->generator), componentDist(this->generator), componentDist(this->generator));

        EXPECT_LT(relativeErrorNorm(mrpToDcm(mrp), formulaMrpToDcm(mrp)), T(10) * std::numeric_limits<T>::epsilon());
    }
}

TYPED_TEST(DcmToRepresentationTest, mrpToDcmMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Matrix<T, 3, 1>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    Vec3 mrp(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));
    T expectedArray[3][3] = {};
    if constexpr (std::is_same_v<T, float>) {
        MRP2C_float(mrp.data(), expectedArray);
    } else {
        MRP2C(mrp.data(), expectedArray);
    }

    Mat3 expected = cArray33ToEigenMatrix33(expectedArray);
    Mat3 result = mrpToDcm<T>(mrp);

    auto const identity = Mat3::Identity();
    T const orthoTolerance = referenceTolerance<T>();
    EXPECT_LT(relativeErrorNorm(result * result.transpose(), identity), orthoTolerance);
    // An orthogonal matrix has a determinant of +1 or -1, and the check above confirms orthogonality.
    // Verify that the determinant is positive to preserve right-handedness (a proper rotation, not a reflection).
    EXPECT_GT(result.determinant(), T(0));

    T const valueTolerance = referenceTolerance<T>();
    EXPECT_LT(relativeErrorNorm(result, expected), valueTolerance);
}

// The zero MRP gives the identity DCM.
TYPED_TEST(DcmToRepresentationTest, mrpToDcmZeroIsIdentity) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const zeroMrp = Vec3::Zero();
    Mat3 const identity = Mat3::Identity();
    EXPECT_EQ(mrpToDcm(zeroMrp), identity);
}

// Verify MRP-to-DCM conversion for a 90-degree rotation about X.
TYPED_TEST(DcmToRepresentationTest, mrpToDcm90DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    // Calculate the MRP using sigma = axis * tan(phi / 4).
    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(90) * std::numbers::pi_v<T> / T(180);
    Vec3 const mrp = axis * std::tan(phi / T(4));

    // DCM representing a 90-degree rotation about X.
    Mat3 expected;
    expected << T(1), T(0), T(0), T(0), T(0), T(1), T(0), T(-1), T(0);

    EXPECT_TRUE(mrpToDcm(mrp).isApprox(expected, T(10) * std::numeric_limits<T>::epsilon()));
}

// A non-principal MRP (norm above 1) for a 270-degree rotation about X gives the same DCM as the -90-degree rotation.
TYPED_TEST(DcmToRepresentationTest, mrpToDcm270DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    // Calculate the MRP using sigma = axis * tan(phi / 4); its norm tan(67.5 deg) is about 2.414.
    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(270) * std::numbers::pi_v<T> / T(180);
    Vec3 const mrp = axis * std::tan(phi / T(4));

    // DCM representing a 270-degree (equivalently -90-degree) rotation about X.
    Mat3 expected;
    expected << T(1), T(0), T(0), T(0), T(0), T(-1), T(0), T(1), T(0);

    EXPECT_TRUE(mrpToDcm(mrp).isApprox(expected, T(10) * std::numeric_limits<T>::epsilon()));
}

// Verify 180-degree rotations about each principal axis.
TYPED_TEST(DcmToRepresentationTest, mrpToDcm180Degrees) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const mrp180AboutX = Vec3::UnitX();
    Vec3 const mrp180AboutY = Vec3::UnitY();
    Vec3 const mrp180AboutZ = Vec3::UnitZ();

    Mat3 const dcm180AboutX = Vec3(T(1), T(-1), T(-1)).asDiagonal();
    Mat3 const dcm180AboutY = Vec3(T(-1), T(1), T(-1)).asDiagonal();
    Mat3 const dcm180AboutZ = Vec3(T(-1), T(-1), T(1)).asDiagonal();

    EXPECT_EQ(mrpToDcm(mrp180AboutX), dcm180AboutX);
    EXPECT_EQ(mrpToDcm(mrp180AboutY), dcm180AboutY);
    EXPECT_EQ(mrpToDcm(mrp180AboutZ), dcm180AboutZ);
}

// Verify that mrpToDcm preserves a very small rotation about the Z-axis.
// At 1e-8 radians, cos(angle) rounds to 1 in float and double, so the rotation is
// carried only by the off-diagonal DCM elements.
TYPED_TEST(DcmToRepresentationTest, mrpToDcmSmallRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const angle = T(1e-8);
    Vec3 const mrp = Vec3(T(0), T(0), T(1)) * std::tan(angle / T(4));

    // DCM for a small rotation about Z.
    Mat3 expected;
    expected << std::cos(angle), std::sin(angle), T(0), -std::sin(angle), std::cos(angle), T(0), T(0), T(0), T(1);

    // Compare the deviation from the identity, so the small rotation is checked relative to its own size.
    Mat3 const identity = Mat3::Identity();
    EXPECT_TRUE((mrpToDcm(mrp) - identity).isApprox(expected - identity, T(10) * std::numeric_limits<T>::epsilon()));
}

// ---------------------------------------------------------------------------
// dcmToPrv: converts a DCM to the principal rotation vector of the shortest rotation, angle in [0, pi].
// ---------------------------------------------------------------------------
// Reference DCM-to-Euler-parameter conversion with Stanley's method: the largest of the four squared Euler
// parameters is found first and the other three are computed from it, which avoids dividing by a small number at any
// rotation angle. Returns (q0, q1, q2, q3), scalar first, with q0 >= 0.
template <typename T>
Eigen::Vector4<T> stanleyDcmToEp(const Eigen::Matrix3<T>& dcm) {
    T const trace = dcm.trace();
    Eigen::Vector4<T> ep;

    ep(0) = (T(1) + trace) / T(4);
    ep(1) = (T(1) + T(2) * dcm(0, 0) - trace) / T(4);
    ep(2) = (T(1) + T(2) * dcm(1, 1) - trace) / T(4);
    ep(3) = (T(1) + T(2) * dcm(2, 2) - trace) / T(4);

    if (T const maxVal = ep.maxCoeff(); maxVal == ep(0)) {
        ep(0) = std::sqrt(ep(0));
        ep(1) = (dcm(1, 2) - dcm(2, 1)) / (T(4) * ep(0));
        ep(2) = (dcm(2, 0) - dcm(0, 2)) / (T(4) * ep(0));
        ep(3) = (dcm(0, 1) - dcm(1, 0)) / (T(4) * ep(0));
    } else if (maxVal == ep(1)) {
        ep(1) = std::sqrt(ep(1));
        ep(0) = (dcm(1, 2) - dcm(2, 1)) / (T(4) * ep(1));
        if (ep(0) < T(0)) {
            ep(1) = -ep(1);
            ep(0) = -ep(0);
        }
        ep(2) = (dcm(0, 1) + dcm(1, 0)) / (T(4) * ep(1));
        ep(3) = (dcm(2, 0) + dcm(0, 2)) / (T(4) * ep(1));
    } else if (maxVal == ep(2)) {
        ep(2) = std::sqrt(ep(2));
        ep(0) = (dcm(2, 0) - dcm(0, 2)) / (T(4) * ep(2));
        if (ep(0) < T(0)) {
            ep(2) = -ep(2);
            ep(0) = -ep(0);
        }
        ep(1) = (dcm(0, 1) + dcm(1, 0)) / (T(4) * ep(2));
        ep(3) = (dcm(1, 2) + dcm(2, 1)) / (T(4) * ep(2));
    } else {
        ep(3) = std::sqrt(ep(3));
        ep(0) = (dcm(0, 1) - dcm(1, 0)) / (T(4) * ep(3));
        if (ep(0) < T(0)) {
            ep(3) = -ep(3);
            ep(0) = -ep(0);
        }
        ep(1) = (dcm(2, 0) + dcm(0, 2)) / (T(4) * ep(3));
        ep(2) = (dcm(1, 2) + dcm(2, 1)) / (T(4) * ep(3));
    }

    return ep;
}

// Reference DCM-to-PRV conversion. Stanley's method (stanleyDcmToEp above) gives the Euler
// parameters (q0, q1, q2, q3) with q0 >= 0. The angle is 2 * atan2(|(q1, q2, q3)|, q0), which is in [0, pi], and the
// axis is (q1, q2, q3) / |(q1, q2, q3)|. A zero vector part gives the zero rotation vector.
template <typename T>
Eigen::Vector3<T> stanleyDcmToPrv(const Eigen::Matrix3<T>& dcm) {
    Eigen::Vector4<T> const ep = stanleyDcmToEp(dcm);
    Eigen::Vector3<T> const vec = ep.template tail<3>();
    T const vecNorm = vec.stableNorm();
    if (vecNorm == T(0)) {
        return Eigen::Vector3<T>::Zero();
    }
    T const angle = T(2) * std::atan2(vecNorm, ep(0));
    return vec / vecNorm * angle;
}

// Compare dcmToPrv with the Stanley reference over random rotations from 0 to 360 deg about random axes, so every
// branch of both methods runs.
TYPED_TEST(DcmToRepresentationTest, dcmToPrvMatchesStanleyReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    std::uniform_real_distribution<T> componentDist(T(-1), T(1));
    std::uniform_real_distribution<T> angleDist(T(0), T(2) * std::numbers::pi_v<T>);
    for (int i = 0; i < 1000; ++i) {
        Vec3 const axis =
            Vec3(componentDist(this->generator), componentDist(this->generator), componentDist(this->generator))
                .stableNormalized();
        // The DCM is the transpose of the Eigen::AngleAxis rotation matrix.
        Mat3 const dcm = Eigen::AngleAxis<T>(angleDist(this->generator), axis).toRotationMatrix().transpose();

        EXPECT_LT(relativeErrorNorm(dcmToPrv(dcm), stanleyDcmToPrv(dcm)), T(10) * std::numeric_limits<T>::epsilon());
    }
}

// Verify the DCM-to-PRV conversion against the legacy C implementation.
TYPED_TEST(DcmToRepresentationTest, dcmToPrvMatchesCReference) {
    using T = TypeParam;
    using Vec3 = typename TestFixture::Vec3;
    using Mat3 = typename TestFixture::Mat3;

    // Construct a passive DCM from three single-axis rotations:
    // [C] = [M3(angle3)][M2(angle2)][M1(angle1)].
    T const angle1 = this->dist(this->generator);
    T const angle2 = this->dist(this->generator);
    T const angle3 = this->dist(this->generator);

    Mat3 const dcm = (Eigen::AngleAxis<T>(angle1, Vec3::UnitX()) * Eigen::AngleAxis<T>(angle2, Vec3::UnitY()) *
                      Eigen::AngleAxis<T>(angle3, Vec3::UnitZ()))
                         .toRotationMatrix()
                         .transpose();

    T dcmArray[3][3];
    eigenMatrix3ToCArray(dcm, dcmArray);

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        C2PRV_float(dcmArray, cReferenceArray);
    } else {
        C2PRV(dcmArray, cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);

    // Verify that the input DCM is orthogonal.
    Mat3 const identity = Mat3::Identity();
    T const orthoTolerance = referenceTolerance<T>();
    T const orthoError = relativeErrorNorm(dcm * dcm.transpose(), identity);

    EXPECT_LT(orthoError, orthoTolerance);

    // Verify that the DCM represents a proper rotation, not a reflection.
    EXPECT_GT(dcm.determinant(), T(0));

    // Compare the C++ implementation against the legacy C reference.
    Vec3 const result = dcmToPrv(dcm);
    T const valueTolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, valueTolerance);
}

// The identity DCM gives the zero principal rotation vector.
TYPED_TEST(DcmToRepresentationTest, dcmToPrvIdentityIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Mat3 const identity = Mat3::Identity();
    EXPECT_EQ(dcmToPrv(identity), Vec3::Zero());
}

// Verify DCM-to-PRV conversion for a 90-degree rotation about X.
TYPED_TEST(DcmToRepresentationTest, dcmToPrv90DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    // DCM representing a 90-degree rotation about X.
    Mat3 dcm;
    dcm << T(1), T(0), T(0), T(0), T(0), T(1), T(0), T(-1), T(0);

    // Calculate the expected PRV using prv = phi * axis.
    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(90) * std::numbers::pi_v<T> / T(180);

    EXPECT_TRUE(dcmToPrv(dcm).isApprox(phi * axis, T(10) * std::numeric_limits<T>::epsilon()));
}

// A 270-degree rotation about X is equivalent to a -90-degree rotation about X.
// dcmToPrv must return the shortest rotation, with an angle of at most 180 degrees.
TYPED_TEST(DcmToRepresentationTest, dcmToPrv270DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Mat3 dcm270AboutX;
    dcm270AboutX << T(1), T(0), T(0), T(0), T(0), T(-1), T(0), T(1), T(0);

    // The equivalent shortest rotation is 90 degrees about the negative X-axis.
    Vec3 const principalAxis(T(-1), T(0), T(0));
    T const principalAngle = T(90) * std::numbers::pi_v<T> / T(180);

    EXPECT_TRUE(
        dcmToPrv(dcm270AboutX).isApprox(principalAngle * principalAxis, T(10) * std::numeric_limits<T>::epsilon()));
}

// Verify 180-degree rotations about each axis. Either sign of the axis describes the same rotation.
TYPED_TEST(DcmToRepresentationTest, dcmToPrv180Degrees) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tol = T(10) * std::numeric_limits<T>::epsilon();
    T const pi = std::numbers::pi_v<T>;

    Mat3 const dcm180AboutX = Vec3(T(1), T(-1), T(-1)).asDiagonal();
    Mat3 const dcm180AboutY = Vec3(T(-1), T(1), T(-1)).asDiagonal();
    Mat3 const dcm180AboutZ = Vec3(T(-1), T(-1), T(1)).asDiagonal();

    // At 180 degrees, prv = pi * axis.
    EXPECT_TRUE(dcmToPrv(dcm180AboutX).cwiseAbs().isApprox(pi * Vec3::UnitX(), tol));
    EXPECT_TRUE(dcmToPrv(dcm180AboutY).cwiseAbs().isApprox(pi * Vec3::UnitY(), tol));
    EXPECT_TRUE(dcmToPrv(dcm180AboutZ).cwiseAbs().isApprox(pi * Vec3::UnitZ(), tol));
}

// Verify that dcmToPrv preserves a very small rotation about the Z-axis.
// At 1e-8 radians, cos(angle) rounds to 1 in float and double, so the
// rotation is carried only by the off-diagonal DCM elements.
TYPED_TEST(DcmToRepresentationTest, dcmToPrvSmallRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const angle = T(1e-8);

    // Construct the DCM for a small rotation about Z.
    Mat3 dcm;
    dcm << std::cos(angle), std::sin(angle), T(0), -std::sin(angle), std::cos(angle), T(0), T(0), T(0), T(1);

    // Calculate the expected PRV using prv = angle * axis.
    Vec3 const expected(T(0), T(0), angle);

    EXPECT_TRUE(dcmToPrv(dcm).isApprox(expected, T(10) * std::numeric_limits<T>::epsilon()));
}

// ---------------------------------------------------------------------------
// prvToDcm: converts a principal rotation vector to its direction cosine matrix.
// ---------------------------------------------------------------------------
// Reference PRV-to-DCM conversion with the closed-form formula
// [C] = cos(phi) I + (1 - cos(phi)) u u^T - sin(phi) [u~], with phi = |prv| and u = prv / phi. A zero PRV gives the
// identity.
template <typename T>
Eigen::Matrix3<T> formulaPrvToDcm(const Eigen::Vector3<T>& prv) {
    T const angle = prv.stableNorm();
    if (angle == T(0)) {
        return Eigen::Matrix3<T>::Identity();
    }
    Eigen::Vector3<T> const u = prv / angle;
    T const c = std::cos(angle);
    T const s = std::sin(angle);
    return c * Eigen::Matrix3<T>::Identity() + (T(1) - c) * u * u.transpose() - s * tildeMatrix(u);
}

// Verify the PRV-to-DCM conversion against the closed-form
// rotation formula over angles from 0 to 360 degrees.
TYPED_TEST(DcmToRepresentationTest, prvToDcmMatchesFormulaReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    std::uniform_real_distribution<T> componentDist(T(-1), T(1));
    std::uniform_real_distribution<T> angleDist(T(0), T(2) * std::numbers::pi_v<T>);

    for (int i = 0; i < 1000; ++i) {
        Vec3 const direction(
            componentDist(this->generator), componentDist(this->generator), componentDist(this->generator));

        // A zero direction cannot define a rotation axis.
        if (direction.isZero(T(0))) {
            continue;
        }

        Vec3 const axis = direction.stableNormalized();
        Vec3 const prv = angleDist(this->generator) * axis;

        Mat3 const analyticalReference = formulaPrvToDcm(prv);
        Mat3 const result = prvToDcm(prv);

        T const relativeError = relativeErrorNorm(result, analyticalReference);

        EXPECT_LT(relativeError, tolerance);
    }
}

// Verify the PRV-to-DCM conversion against the legacy C implementation.
TYPED_TEST(DcmToRepresentationTest, prvToDcmMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 prv(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    T cReferenceArray[3][3] = {};

    if constexpr (std::is_same_v<T, float>) {
        PRV2C_float(prv.data(), cReferenceArray);
    } else {
        PRV2C(prv.data(), cReferenceArray);
    }

    Mat3 const cReference = cArray33ToEigenMatrix33(cReferenceArray);
    Mat3 const result = prvToDcm(prv);

    // Verify that the resulting DCM is orthogonal.
    Mat3 const identity = Mat3::Identity();
    T const orthoTolerance = referenceTolerance<T>();
    T const orthoError = relativeErrorNorm(result * result.transpose(), identity);

    EXPECT_LT(orthoError, orthoTolerance);

    // Verify that the DCM represents a proper rotation, not a reflection.
    EXPECT_GT(result.determinant(), T(0));

    // Compare the C++ implementation against the legacy C reference.
    T const valueTolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, valueTolerance);
}

// The zero principal rotation vector gives the identity DCM exactly.
TYPED_TEST(DcmToRepresentationTest, prvToDcmZeroIsIdentity) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const prv = Vec3::Zero();
    Mat3 const expected = Mat3::Identity();

    Mat3 const result = prvToDcm(prv);

    EXPECT_EQ(result, expected);
}

// Verify PRV-to-DCM conversion for a 90-degree rotation about X.
TYPED_TEST(DcmToRepresentationTest, prvToDcm90DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    // Calculate the PRV using prv = phi * axis.
    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(90) * std::numbers::pi_v<T> / T(180);
    Vec3 const prv = phi * axis;

    // DCM representing a 90-degree rotation about X.
    Mat3 expected;
    expected << T(1), T(0), T(0), T(0), T(0), T(1), T(0), T(-1), T(0);

    Mat3 const result = prvToDcm(prv);
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// A 270-degree rotation about X gives the same DCM as the -90-degree rotation. prvToDcm accepts any angle.
TYPED_TEST(DcmToRepresentationTest, prvToDcm270DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    // Calculate the PRV using prv = phi * axis.
    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(270) * std::numbers::pi_v<T> / T(180);
    Vec3 const prv = phi * axis;

    // DCM representing a 270-degree (equivalently -90-degree) rotation about X.
    Mat3 expected;
    expected << T(1), T(0), T(0), T(0), T(0), T(-1), T(0), T(1), T(0);

    Mat3 const result = prvToDcm(prv);
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify 180-degree rotations about each principal axis.
TYPED_TEST(DcmToRepresentationTest, prvToDcm180Degrees) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const pi = std::numbers::pi_v<T>;

    Vec3 const prv180AboutX = pi * Vec3::UnitX();
    Vec3 const prv180AboutY = pi * Vec3::UnitY();
    Vec3 const prv180AboutZ = pi * Vec3::UnitZ();

    Mat3 const expectedAboutX = Vec3(T(1), T(-1), T(-1)).asDiagonal();
    Mat3 const expectedAboutY = Vec3(T(-1), T(1), T(-1)).asDiagonal();
    Mat3 const expectedAboutZ = Vec3(T(-1), T(-1), T(1)).asDiagonal();

    Mat3 const resultAboutX = prvToDcm(prv180AboutX);
    Mat3 const resultAboutY = prvToDcm(prv180AboutY);
    Mat3 const resultAboutZ = prvToDcm(prv180AboutZ);
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    // sin(pi) is not exactly 0 in floating point, so the off-diagonal terms are compared within tolerance.
    EXPECT_TRUE(resultAboutX.isApprox(expectedAboutX, tolerance));
    EXPECT_TRUE(resultAboutY.isApprox(expectedAboutY, tolerance));
    EXPECT_TRUE(resultAboutZ.isApprox(expectedAboutZ, tolerance));
}

// Verify that a full revolution about a unit axis produces the identity DCM.
TYPED_TEST(DcmToRepresentationTest, prvToDcm360DegreesIsIdentity) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const axis(T(0.6), T(0), T(0.8));
    T const angle = T(2) * std::numbers::pi_v<T>;
    Vec3 const prv = angle * axis;

    Mat3 const expected = Mat3::Identity();
    Mat3 const result = prvToDcm(prv);

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify that prvToDcm preserves a very small rotation about the Z-axis.
// At 1e-8 radians, cos(angle) rounds to 1 in float and double, so the rotation is
// carried only by the off-diagonal DCM elements.
TYPED_TEST(DcmToRepresentationTest, prvToDcmSmallRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    T const angle = T(1e-8);
    Vec3 const prv(T(0), T(0), angle);

    // Construct the DCM for a small rotation about Z.
    Mat3 expected;
    expected << std::cos(angle), std::sin(angle), T(0), -std::sin(angle), std::cos(angle), T(0), T(0), T(0), T(1);

    Mat3 const result = prvToDcm(prv);
    Mat3 const identity = Mat3::Identity();

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    // Compare deviations from identity to verify small-angle accuracy.
    Mat3 const resultDeviation = result - identity;
    Mat3 const expectedDeviation = expected - identity;

    EXPECT_TRUE(resultDeviation.isApprox(expectedDeviation, tolerance));
}

// ---------------------------------------------------------------------------
// epToMrp: converts Euler parameters to the principal MRP set.
// ---------------------------------------------------------------------------
// Verify the EP-to-MRP conversion against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, epToMrpMatchesCReference) {
    using T = TypeParam;
    using Vec4 = Eigen::Vector4<T>;
    using Vec3 = Eigen::Vector3<T>;

    T const phi = this->dist(this->generator);

    Vec3 const direction(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    ASSERT_FALSE(direction.isZero(T(0)));

    Vec3 const axis = direction.stableNormalized();

    Vec4 ep;
    ep << std::cos(phi / T(2)), std::sin(phi / T(2)) * axis;

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        EP2MRP_float(ep.data(), cReferenceArray);
    } else {
        EP2MRP(ep.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = epToMrp(ep);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// The identity Euler parameters (1, 0, 0, 0) give the zero MRP set.
TYPED_TEST(RepresentationTransformTest, epToMrpIdentityIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec4 const identity(T(1), T(0), T(0), T(0));
    EXPECT_EQ(epToMrp(identity), Vec3::Zero());
}

// Verify EP-to-MRP conversion for a 90-degree rotation about X, given as q and as -q.
TYPED_TEST(RepresentationTransformTest, epToMrp90DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    // Euler parameters of a 90-degree rotation about X: q = (cos(phi / 2), sin(phi / 2) * axis).
    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(90) * std::numbers::pi_v<T> / T(180);
    Vec4 ep;
    ep << std::cos(phi / T(2)), std::sin(phi / T(2)) * axis;

    // Calculate the expected MRP using sigma = axis * tan(phi / 4).
    Vec3 const expected = axis * std::tan(phi / T(4));

    Vec3 const result = epToMrp(ep);
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    // Verify the converted MRP against the analytical result.
    EXPECT_TRUE(result.isApprox(expected, tolerance));

    // -q describes the same rotation, so it must give the same MRP set.
    Vec4 const negatedEp = -ep;
    Vec3 const negatedResult = epToMrp(negatedEp);
    EXPECT_TRUE(negatedResult.isApprox(expected, tolerance));
}

// A 270-degree rotation about X gives q0 = cos(135 deg) < 0. It is equivalent to a -90-degree rotation
// about X, and epToMrp must return that principal (shortest-rotation) MRP set, whose norm is at most 1.
TYPED_TEST(RepresentationTransformTest, epToMrp270DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    // Euler parameters of a 270-degree rotation about X: q = (cos(phi / 2), sin(phi / 2) * axis).
    T const phi = T(270) * std::numbers::pi_v<T> / T(180);
    Vec4 const ep270AboutX(std::cos(phi / T(2)), std::sin(phi / T(2)), T(0), T(0));

    // Calculate the expected MRP using sigma = axis * tan(phi / 4).
    // The equivalent shortest rotation is 90 degrees about the negative X-axis.
    Vec3 const principalAxis(T(-1), T(0), T(0));
    T const principalAngle = T(90) * std::numbers::pi_v<T> / T(180);
    Vec3 const expected = principalAxis * std::tan(principalAngle / T(4));

    Vec3 const result = epToMrp(ep270AboutX);
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    // Verify that the 270-degree Euler parameters produce the MRP of the equivalent -90-degree rotation.
    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify 180-degree rotations about each axis: q0 = 0 and the MRP set equals the rotation axis.
TYPED_TEST(RepresentationTransformTest, epToMrp180Degrees) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec4 const ep180AboutX(T(0), T(1), T(0), T(0));
    Vec4 const ep180AboutY(T(0), T(0), T(1), T(0));
    Vec4 const ep180AboutZ(T(0), T(0), T(0), T(1));

    // At 180 degrees, sigma = axis * tan(phi / 4) = axis.
    EXPECT_EQ(epToMrp(ep180AboutX), Vec3::UnitX());
    EXPECT_EQ(epToMrp(ep180AboutY), Vec3::UnitY());
    EXPECT_EQ(epToMrp(ep180AboutZ), Vec3::UnitZ());
}

// Verify that epToMrp preserves a very small rotation about the Z-axis.
// At 1e-8 radians, q0 = cos(angle / 2) rounds to 1 in float and double, so the
// rotation is carried only by the vector part of the Euler parameters.
TYPED_TEST(RepresentationTransformTest, epToMrpSmallRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const angle = T(1e-8);
    Vec4 const ep(std::cos(angle / T(2)), T(0), T(0), std::sin(angle / T(2)));

    // Calculate the expected MRP using sigma = axis * tan(angle / 4), about 2.5e-9 about Z.
    Vec3 const expected(T(0), T(0), std::tan(angle / T(4)));

    Vec3 const result = epToMrp(ep);
    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// epToPrv: converts Euler parameters to the principal rotation vector,
// preserving the sign of q0.
// ---------------------------------------------------------------------------

// Verify the EP-to-PRV conversion against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, epToPrvMatchesCReference) {
    using T = TypeParam;
    using Vec4 = Eigen::Vector4<T>;
    using Vec3 = Eigen::Vector3<T>;

    T const phi = this->dist(this->generator);

    Vec3 const direction(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    ASSERT_FALSE(direction.isZero(T(0)));

    Vec3 const axis = direction.stableNormalized();

    Vec4 ep;
    ep << std::cos(phi / T(2)), std::sin(phi / T(2)) * axis;

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        EP2PRV_float(ep.data(), cReferenceArray);
    } else {
        EP2PRV(ep.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = epToPrv(ep);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// The identity Euler parameters (1, 0, 0, 0) give the zero PRV.
TYPED_TEST(RepresentationTransformTest, epToPrvIdentityIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec4 const identity(T(1), T(0), T(0), T(0));

    Vec3 const expected = Vec3::Zero();
    Vec3 const result = epToPrv(identity);

    EXPECT_EQ(result, expected);
}

// Verify EP-to-PRV conversion for a 90-degree rotation about X,
// including the equivalent long rotation represented by -q.
TYPED_TEST(RepresentationTransformTest, epToPrv90DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(90) * std::numbers::pi_v<T> / T(180);

    // Construct Euler parameters using
    // q = (cos(phi / 2), sin(phi / 2) * axis).
    Vec4 ep;
    ep << std::cos(phi / T(2)), std::sin(phi / T(2)) * axis;

    Vec4 const negatedEp = -ep;

    // Calculate the expected PRV using prv = phi * axis.
    Vec3 const expected = phi * axis;

    // Negating the Euler parameters gives a 270-degree
    // rotation about the negative X-axis.
    T const longPhi = T(270) * std::numbers::pi_v<T> / T(180);
    Vec3 const negatedExpected = -longPhi * axis;

    Vec3 const result = epToPrv(ep);
    Vec3 const negatedResult = epToPrv(negatedEp);

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
    EXPECT_TRUE(negatedResult.isApprox(negatedExpected, tolerance));
}

// Verify that a 270-degree rotation about X retains its original
// rotation angle rather than being converted to the shortest rotation.
TYPED_TEST(RepresentationTransformTest, epToPrv270DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(270) * std::numbers::pi_v<T> / T(180);

    // Construct Euler parameters using
    // q = (cos(phi / 2), sin(phi / 2) * axis).
    Vec4 ep;
    ep << std::cos(phi / T(2)), std::sin(phi / T(2)) * axis;

    // Calculate the expected PRV using prv = phi * axis.
    Vec3 const expected = phi * axis;
    Vec3 const result = epToPrv(ep);

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify 180-degree rotations about each principal axis.
TYPED_TEST(RepresentationTransformTest, epToPrv180Degrees) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const pi = std::numbers::pi_v<T>;

    Vec4 const ep180AboutX(T(0), T(1), T(0), T(0));
    Vec4 const ep180AboutY(T(0), T(0), T(1), T(0));
    Vec4 const ep180AboutZ(T(0), T(0), T(0), T(1));

    // At 180 degrees, the PRV equals pi times the rotation axis.
    Vec3 const expectedAboutX = pi * Vec3::UnitX();
    Vec3 const expectedAboutY = pi * Vec3::UnitY();
    Vec3 const expectedAboutZ = pi * Vec3::UnitZ();

    Vec3 const resultAboutX = epToPrv(ep180AboutX);
    Vec3 const resultAboutY = epToPrv(ep180AboutY);
    Vec3 const resultAboutZ = epToPrv(ep180AboutZ);

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(resultAboutX.isApprox(expectedAboutX, tolerance));
    EXPECT_TRUE(resultAboutY.isApprox(expectedAboutY, tolerance));
    EXPECT_TRUE(resultAboutZ.isApprox(expectedAboutZ, tolerance));
}

// Verify that epToPrv preserves a very small rotation about Z.
// At 1e-8 radians, q0 rounds to 1, so using acos(q0)
// would lose the rotation.
TYPED_TEST(RepresentationTransformTest, epToPrvSmallRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const angle = T(1e-8);
    Vec3 const axis(T(0), T(0), T(1));

    // Construct Euler parameters using
    // q = (cos(phi / 2), sin(phi / 2) * axis).
    Vec4 ep;
    ep << std::cos(angle / T(2)), std::sin(angle / T(2)) * axis;

    // Calculate the expected PRV using prv = angle * axis.
    Vec3 const expected = angle * axis;
    Vec3 const result = epToPrv(ep);

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify that scaling Euler parameters by a positive factor
// does not change the resulting PRV.
TYPED_TEST(RepresentationTransformTest, epToPrvNonUnitEp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec3 const axis(T(1), T(0), T(0));
    T const phi = T(90) * std::numbers::pi_v<T> / T(180);

    Vec4 ep;
    ep << std::cos(phi / T(2)), std::sin(phi / T(2)) * axis;

    Vec4 const scaledEp = T(2) * ep;

    Vec3 const expected = phi * axis;
    Vec3 const result = epToPrv(scaledEp);

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify that a zero quaternion vector part produces the zero PRV.
// The negative identity quaternion represents a full revolution.
// An all-zero quaternion is invalid but also returns the zero PRV.
TYPED_TEST(RepresentationTransformTest, epToPrvZeroVectorPartIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec4 const ep360(T(-1), T(0), T(0), T(0));
    Vec4 const zeroEp = Vec4::Zero();

    Vec3 const expected = Vec3::Zero();

    Vec3 const result360 = epToPrv(ep360);
    Vec3 const resultZero = epToPrv(zeroEp);

    EXPECT_EQ(result360, expected);
    EXPECT_EQ(resultZero, expected);
}

// ---------------------------------------------------------------------------
// subMrp: computes the MRP set of frame 1 relative to frame 2.
// For example, sigma_BR = subMrp(sigma_BN, sigma_RN).
// ---------------------------------------------------------------------------

// Verify the relative MRP against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, subMrpMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp1(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));
    Vec3 mrp2(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        subMRP_float(mrp1.data(), mrp2.data(), cReferenceArray);
    } else {
        subMRP(mrp1.data(), mrp2.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = subMrp(mrp1, mrp2);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that the relative rotation between identical MRP sets is zero:
// subMrp(sigma, sigma) = 0.
TYPED_TEST(RepresentationTransformTest, subMrpOfSameIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const mrp(T(0.1), T(-0.2), T(0.3));
    Vec3 const result = subMrp(mrp, mrp);

    EXPECT_TRUE(result.isZero(tolerance));
}

// Verify subtraction with the zero MRP set for a principal MRP:
// subMrp(sigma, 0) = sigma.
// subMrp(0, sigma) = -sigma.
TYPED_TEST(RepresentationTransformTest, subMrpWithZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp(T(0.1), T(-0.2), T(0.3));
    Vec3 const zeroMrp = Vec3::Zero();

    Vec3 const result = subMrp(mrp, zeroMrp);
    Vec3 const inverseResult = subMrp(zeroMrp, mrp);
    Vec3 const expectedInverse = -mrp;

    EXPECT_EQ(result, mrp);
    EXPECT_EQ(inverseResult, expectedInverse);
}

// For rotations about the same axis:
// phi_relative = phi1 - phi2 = 90 - 30 = 60 deg.
// sigma_relative = axis * tan(phi_relative / 4).
TYPED_TEST(RepresentationTransformTest, subMrpSameAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis(T(0.48), T(0.36), T(-0.8));

    Vec3 const mrp1 = std::tan(T(90) * degToRad / T(4)) * axis;
    Vec3 const mrp2 = std::tan(T(30) * degToRad / T(4)) * axis;
    Vec3 const expected = std::tan(T(60) * degToRad / T(4)) * axis;

    Vec3 const result = subMrp(mrp1, mrp2);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify the principal relative rotation:
// 150 - (-150) = 300 deg, equivalent to -60 deg.
TYPED_TEST(RepresentationTransformTest, subMrpReturnsPrincipalSet) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis = Vec3::UnitX();

    Vec3 const mrp1 = std::tan(T(150) * degToRad / T(4)) * axis;
    Vec3 const mrp2 = std::tan(T(-150) * degToRad / T(4)) * axis;
    Vec3 const expected = std::tan(T(-60) * degToRad / T(4)) * axis;

    Vec3 const result = subMrp(mrp1, mrp2);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify that subMrp correctly handles the shadow-set branch
// when the denominator is near zero (|d| < 0.1).
TYPED_TEST(RepresentationTransformTest, subMrpShadowBranch) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const mrp1(T(1), T(0), T(0));
    Vec3 const mrp2(T(-0.9), T(0), T(0));

    Vec3 const expected(-T(1) / T(19), T(0), T(0));
    Vec3 const result = subMrp(mrp1, mrp2);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// addMrp: computes the MRP set of two successive rotations, first mrp1, then mrp2.
// For example, sigma_BN = addMrp(sigma_PN, sigma_BP).
// ---------------------------------------------------------------------------

// Verify the combined MRP against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, addMrpMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp1(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    Vec3 mrp2(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        addMRP_float(mrp1.data(), mrp2.data(), cReferenceArray);
    } else {
        addMRP(mrp1.data(), mrp2.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = addMrp(mrp1, mrp2);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that adding the inverse rotation gives the zero MRP set:
// addMrp(sigma, -sigma) = 0.
TYPED_TEST(RepresentationTransformTest, addMrpInverseIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const mrp(T(0.1), T(-0.2), T(0.3));
    Vec3 const inverseMrp = -mrp;

    Vec3 const result = addMrp(mrp, inverseMrp);

    EXPECT_TRUE(result.isZero(tolerance));
}

// Verify addition with the zero MRP set for a principal MRP:
// addMrp(sigma, 0) = sigma.
// addMrp(0, sigma) = sigma.
TYPED_TEST(RepresentationTransformTest, addMrpWithZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp(T(0.1), T(-0.2), T(0.3));
    Vec3 const zeroMrp = Vec3::Zero();

    Vec3 const result = addMrp(mrp, zeroMrp);
    Vec3 const reverseResult = addMrp(zeroMrp, mrp);

    EXPECT_EQ(result, mrp);
    EXPECT_EQ(reverseResult, mrp);
}

// For rotations about the same axis:
// phi_total = phi1 + phi2 = 30 + 60 = 90 deg.
// sigma_total = axis * tan(phi_total / 4).
TYPED_TEST(RepresentationTransformTest, addMrpSameAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis(T(0.48), T(0.36), T(-0.8));

    Vec3 const mrp1 = std::tan(T(30) * degToRad / T(4)) * axis;
    Vec3 const mrp2 = std::tan(T(60) * degToRad / T(4)) * axis;
    Vec3 const expected = std::tan(T(90) * degToRad / T(4)) * axis;

    Vec3 const result = addMrp(mrp1, mrp2);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify the principal total rotation:
// 150 + 150 = 300 deg, equivalent to -60 deg.
TYPED_TEST(RepresentationTransformTest, addMrpReturnsPrincipalSet) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis = Vec3::UnitX();

    Vec3 const mrp = std::tan(T(150) * degToRad / T(4)) * axis;
    Vec3 const expected = std::tan(T(-60) * degToRad / T(4)) * axis;

    Vec3 const result = addMrp(mrp, mrp);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify that addMrp correctly handles the shadow-set branch
// when the denominator is near zero (|d| < 0.1).
TYPED_TEST(RepresentationTransformTest, addMrpShadowBranch) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const mrp1(T(1), T(0), T(0));
    Vec3 const mrp2(T(0.9), T(0), T(0));

    Vec3 const expected(-T(1) / T(19), T(0), T(0));
    Vec3 const result = addMrp(mrp1, mrp2);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// addPrv: computes the PRV of two successive rotations, first prv1, then prv2.
// For example, prv_BN = addPrv(prv_PN, prv_BP).
// ---------------------------------------------------------------------------

// Verify the combined PRV against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, addPrvMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 prv1(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    Vec3 prv2(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        addPRV_float(prv1.data(), prv2.data(), cReferenceArray);
    } else {
        addPRV(prv1.data(), prv2.data(), cReferenceArray);
    }

    Vec3 cReference = Eigen::Map<Vec3>(cReferenceArray);

    // Convert the legacy result to its shortest equivalent rotation.
    T const angle = cReference.stableNorm();

    if (angle > std::numbers::pi_v<T>) {
        cReference *= (angle - T(2) * std::numbers::pi_v<T>) / angle;
    }

    Vec3 const result = addPrv(prv1, prv2);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that adding the inverse rotation gives the zero PRV:
// addPrv(prv, -prv) = 0.
TYPED_TEST(RepresentationTransformTest, addPrvInverseIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const prv(T(0.1), T(-0.2), T(0.3));
    Vec3 const inversePrv = -prv;

    Vec3 const result = addPrv(prv, inversePrv);

    EXPECT_TRUE(result.isZero(tolerance));
}

// Verify addition with the zero PRV for a principal rotation:
// addPrv(prv, 0) = prv.
// addPrv(0, prv) = prv.
TYPED_TEST(RepresentationTransformTest, addPrvWithZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const prv(T(0.1), T(-0.2), T(0.3));
    Vec3 const zeroPrv = Vec3::Zero();

    Vec3 const result = addPrv(prv, zeroPrv);
    Vec3 const reverseResult = addPrv(zeroPrv, prv);

    EXPECT_TRUE(result.isApprox(prv, tolerance));
    EXPECT_TRUE(reverseResult.isApprox(prv, tolerance));
}

// For rotations about the same axis:
// phi_total = phi1 + phi2 = 30 + 60 = 90 deg.
// prv_total = phi_total * axis.
TYPED_TEST(RepresentationTransformTest, addPrvSameAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis(T(0.48), T(0.36), T(-0.8));

    Vec3 const prv1 = T(30) * degToRad * axis;
    Vec3 const prv2 = T(60) * degToRad * axis;
    Vec3 const expected = T(90) * degToRad * axis;

    Vec3 const result = addPrv(prv1, prv2);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify the shortest total rotation:
// 150 + 150 = 300 deg, equivalent to -60 deg.
TYPED_TEST(RepresentationTransformTest, addPrvReturnsShortestRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis = Vec3::UnitX();

    Vec3 const prv = T(150) * degToRad * axis;
    Vec3 const expected = T(-60) * degToRad * axis;

    Vec3 const result = addPrv(prv, prv);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify that nearly cancelling rotations preserve the small residual:
// 1 - (1 - 1e-8) = 1e-8 rad.
TEST(RigidBodyKinematics, addPrvSmallRotations) {
    using Vec3 = Eigen::Vector3d;

    double const tolerance = 10.0 * std::numeric_limits<double>::epsilon();

    Vec3 const axis = Vec3::UnitX();

    double const netAngle = 1e-8;

    Vec3 const prv1 = axis;
    Vec3 const prv2 = -(1.0 - netAngle) * axis;

    Vec3 const expected = netAngle * axis;
    Vec3 const result = addPrv(prv1, prv2);

    double const absoluteError = (result - expected).norm();

    EXPECT_LT(absoluteError, tolerance);
}

// ---------------------------------------------------------------------------
// mrpToEp: converts an MRP set to unit Euler parameters (scalar first).
// ---------------------------------------------------------------------------

// Verify that the zero MRP set gives the identity Euler parameters.
TYPED_TEST(RepresentationTransformTest, mrpToEpIdentity) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec3 const mrp = Vec3::Zero();
    Vec4 const expected(T(1), T(0), T(0), T(0));

    Vec4 const result = mrpToEp(mrp);

    EXPECT_EQ(result, expected);
}

// Verify that principal and shadow MRP sets produce opposite
// Euler parameters representing the same attitude.
TYPED_TEST(RepresentationTransformTest, mrpToEpShadowSet) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const mrp(T(0.5), T(0), T(0));
    Vec3 const shadow(T(-2), T(0), T(0));

    Vec4 const expected(T(0.6), T(0.8), T(0), T(0));
    Vec4 const expectedShadow = -expected;

    Vec4 const result = mrpToEp(mrp);
    Vec4 const shadowResult = mrpToEp(shadow);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
    EXPECT_TRUE(shadowResult.isApprox(expectedShadow, tolerance));
}

// Verify a 90 deg rotation about X:
// sigma = axis * tan(phi / 4).
// q = (cos(phi / 2), axis * sin(phi / 2)).
TYPED_TEST(RepresentationTransformTest, mrpToEp90DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    T const phi = std::numbers::pi_v<T> / T(2);
    Vec3 const axis = Vec3::UnitX();

    Vec3 const mrp = std::tan(phi / T(4)) * axis;

    Vec4 const expected(std::cos(phi / T(2)), std::sin(phi / T(2)), T(0), T(0));

    Vec4 const result = mrpToEp(mrp);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify a 180 deg rotation about X:
// sigma = (1, 0, 0) gives q = (0, 1, 0, 0).
TYPED_TEST(RepresentationTransformTest, mrpToEp180DegX) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    Vec3 const mrp = Vec3::UnitX();
    Vec4 const expected(T(0), T(1), T(0), T(0));

    Vec4 const result = mrpToEp(mrp);

    EXPECT_EQ(result, expected);
}

// ---------------------------------------------------------------------------
// mrpToPrv: converts an MRP set to the principal rotation vector.
// ---------------------------------------------------------------------------

// Verify the conversion against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, mrpToPrvMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        MRP2PRV_float(mrp.data(), cReferenceArray);
    } else {
        MRP2PRV(mrp.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = mrpToPrv(mrp);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that the zero MRP set gives a zero PRV.
TYPED_TEST(RepresentationTransformTest, mrpToPrvIdentityIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = mrpToPrv(mrp);

    EXPECT_EQ(result, expected);
}

// Verify that small rotations are preserved:
// atan(|sigma|) approximates |sigma| for small MRPs,
// therefore prv approximates 4 * sigma.
TYPED_TEST(RepresentationTransformTest, mrpToPrvSmallRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const mrp = T(1e-13) * Vec3::UnitZ();
    Vec3 const expected = T(4) * mrp;

    Vec3 const result = mrpToPrv(mrp);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify known rotations, including the long rotation of a shadow set:
// sigma = axis * tan(phi / 4), prv = phi * axis.
TYPED_TEST(RepresentationTransformTest, mrpToPrvKnownAngles) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis = Vec3::UnitX();

    for (T const deg : {T(90), T(180), T(270)}) {
        T const phi = deg * degToRad;

        Vec3 const mrp = std::tan(phi / T(4)) * axis;
        Vec3 const expected = phi * axis;

        Vec3 const result = mrpToPrv(mrp);

        T const relativeError = relativeErrorNorm(result, expected);

        EXPECT_LT(relativeError, tolerance) << "phi = " << deg << " deg";
    }
}

// ---------------------------------------------------------------------------
// prvToMrp: converts a principal rotation vector to the MRP set.
// ---------------------------------------------------------------------------

// Verify the conversion against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, prvToMrpMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 prv(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        PRV2MRP_float(prv.data(), cReferenceArray);
    } else {
        PRV2MRP(prv.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = prvToMrp(prv);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that the zero PRV gives a zero MRP set.
TYPED_TEST(RepresentationTransformTest, prvToMrpIdentityIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const prv = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = prvToMrp(prv);

    EXPECT_EQ(result, expected);
}

// Verify that small rotations are preserved:
// tan(phi / 4) approximates phi / 4 for small angles,
// therefore sigma approximates prv / 4.
TYPED_TEST(RepresentationTransformTest, prvToMrpSmallRotation) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const prv = T(1e-13) * Vec3::UnitZ();
    Vec3 const expected = prv / T(4);

    Vec3 const result = prvToMrp(prv);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify known rotations, including the shadow set at 270 deg:
// prv = phi * axis, sigma = tan(phi / 4) * axis.
TYPED_TEST(RepresentationTransformTest, prvToMrpKnownAngles) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis = Vec3::UnitX();

    for (T const deg : {T(90), T(180), T(270)}) {
        T const phi = deg * degToRad;

        Vec3 const prv = phi * axis;
        Vec3 const expected = std::tan(phi / T(4)) * axis;

        Vec3 const result = prvToMrp(prv);

        T const relativeError = relativeErrorNorm(result, expected);

        EXPECT_LT(relativeError, tolerance) << "phi = " << deg << " deg";
    }
}

// ---------------------------------------------------------------------------
// eulerAngles321ToMrp: converts 3-2-1 Euler angles to the principal MRP set.
// ---------------------------------------------------------------------------

// Verify the conversion against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, eulerAngles321ToMrpMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 euler321(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        Euler3212MRP_float(euler321.data(), cReferenceArray);
    } else {
        Euler3212MRP(euler321.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = eulerAngles321ToMrp(euler321);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that zero Euler angles give a zero MRP set.
TYPED_TEST(RepresentationTransformTest, eulerAngles321ToMrpIdentityIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const euler321 = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = eulerAngles321ToMrp(euler321);

    EXPECT_EQ(result, expected);
}

// Verify single-axis rotations:
// yaw about Z, pitch about Y, and roll about X.
TYPED_TEST(RepresentationTransformTest, eulerAngles321ToMrpSingleAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const yaw(T(90) * degToRad, T(0), T(0));
    Vec3 const pitch(T(0), T(60) * degToRad, T(0));
    Vec3 const roll(T(0), T(0), T(-90) * degToRad);

    Vec3 const expectedYaw = std::tan(yaw(0) / T(4)) * Vec3::UnitZ();

    Vec3 const expectedPitch = std::tan(pitch(1) / T(4)) * Vec3::UnitY();

    Vec3 const expectedRoll = std::tan(roll(2) / T(4)) * Vec3::UnitX();

    Vec3 const yawResult = eulerAngles321ToMrp(yaw);
    Vec3 const pitchResult = eulerAngles321ToMrp(pitch);
    Vec3 const rollResult = eulerAngles321ToMrp(roll);

    EXPECT_TRUE(yawResult.isApprox(expectedYaw, tolerance));
    EXPECT_TRUE(pitchResult.isApprox(expectedPitch, tolerance));
    EXPECT_TRUE(rollResult.isApprox(expectedRoll, tolerance));
}

// Verify a combined 90 deg yaw and 90 deg roll rotation.
// The Euler parameters are (0.5, 0.5, 0.5, 0.5),
// giving an MRP set of (1/3, 1/3, 1/3).
TYPED_TEST(RepresentationTransformTest, eulerAngles321ToMrpMixedAxes) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const halfPi = std::numbers::pi_v<T> / T(2);

    Vec3 const euler321(halfPi, T(0), halfPi);
    Vec3 const expected(T(1) / T(3), T(1) / T(3), T(1) / T(3));

    Vec3 const result = eulerAngles321ToMrp(euler321);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify that a 270 deg yaw returns the shortest rotation
// of -90 deg about Z, as enforced by epToMrp.
TYPED_TEST(RepresentationTransformTest, eulerAngles321ToMrpPrincipalSet) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const euler321(T(270) * degToRad, T(0), T(0));

    Vec3 const expected = std::tan(T(-90) * degToRad / T(4)) * Vec3::UnitZ();

    Vec3 const result = eulerAngles321ToMrp(euler321);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// mrpToEulerAngles321: converts an MRP set to 3-2-1 Euler angles.
// ---------------------------------------------------------------------------

// Construct scalar-first Euler parameters from 3-2-1 Euler angles.
template <typename T>
Eigen::Vector4<T> eigenEulerAngles321ToEp(const Eigen::Vector3<T>& euler321) {
    using Vec3 = Eigen::Vector3<T>;

    Eigen::Quaternion<T> const q = Eigen::AngleAxis<T>(euler321(0), Vec3::UnitZ()) *
                                   Eigen::AngleAxis<T>(euler321(1), Vec3::UnitY()) *
                                   Eigen::AngleAxis<T>(euler321(2), Vec3::UnitX());

    return Eigen::Vector4<T>(q.w(), q.x(), q.y(), q.z());
}

// Calculate the maximum DCM reconstruction error.
template <typename T>
T eulerAngles321ReconstructionError(const Eigen::Vector4<T>& ep, const Eigen::Vector3<T>& euler321) {
    using Mat3 = Eigen::Matrix3<T>;

    Mat3 const expectedDcm = Eigen::Quaternion<T>(ep(0), ep(1), ep(2), ep(3)).toRotationMatrix().transpose();

    Eigen::Vector4<T> const resultEp = eigenEulerAngles321ToEp(euler321);

    Mat3 const resultDcm =
        Eigen::Quaternion<T>(resultEp(0), resultEp(1), resultEp(2), resultEp(3)).toRotationMatrix().transpose();

    return (resultDcm - expectedDcm).cwiseAbs().maxCoeff();
}

// Verify the conversion against the legacy C implementation.
TYPED_TEST(RepresentationTransformTest, mrpToEulerAngles321MatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        MRP2Euler321_float(mrp.data(), cReferenceArray);
    } else {
        MRP2Euler321(mrp.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = mrpToEulerAngles321(mrp);

    // Account for the ill-conditioning of yaw and roll near
    // pitch = +/-90 deg.
    T const tolerance = referenceTolerance<T>() + T(2) * std::numeric_limits<T>::epsilon() / std::cos(cReference(1));

    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that the zero MRP set gives zero Euler angles.
TYPED_TEST(RepresentationTransformTest, mrpToEulerAngles321IdentityIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = mrpToEulerAngles321(mrp);

    EXPECT_EQ(result, expected);
}

// Verify single-axis rotations:
// yaw about Z, pitch about Y, and roll about X.
TYPED_TEST(RepresentationTransformTest, mrpToEulerAngles321SingleAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    T const yaw = T(90) * degToRad;
    T const pitch = T(60) * degToRad;
    T const roll = T(-90) * degToRad;

    Vec3 const yawMrp = std::tan(yaw / T(4)) * Vec3::UnitZ();
    Vec3 const pitchMrp = std::tan(pitch / T(4)) * Vec3::UnitY();
    Vec3 const rollMrp = std::tan(roll / T(4)) * Vec3::UnitX();

    Vec3 const expectedYaw(yaw, T(0), T(0));
    Vec3 const expectedPitch(T(0), pitch, T(0));
    Vec3 const expectedRoll(T(0), T(0), roll);

    Vec3 const yawResult = mrpToEulerAngles321(yawMrp);
    Vec3 const pitchResult = mrpToEulerAngles321(pitchMrp);
    Vec3 const rollResult = mrpToEulerAngles321(rollMrp);

    EXPECT_TRUE(yawResult.isApprox(expectedYaw, tolerance));
    EXPECT_TRUE(pitchResult.isApprox(expectedPitch, tolerance));
    EXPECT_TRUE(rollResult.isApprox(expectedRoll, tolerance));
}

// Verify a combined 90 deg yaw and 90 deg roll rotation.
// The MRP set (1/3, 1/3, 1/3) represents this rotation.
TYPED_TEST(RepresentationTransformTest, mrpToEulerAngles321MixedAxes) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const halfPi = std::numbers::pi_v<T> / T(2);

    Vec3 const mrp(T(1) / T(3), T(1) / T(3), T(1) / T(3));

    Vec3 const expected(halfPi, T(0), halfPi);

    Vec3 const result = mrpToEulerAngles321(mrp);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify pitch accuracy and attitude reconstruction as
// the pitch approaches +/-90 deg.
TYPED_TEST(RepresentationTransformTest, mrpToEulerAngles321NearGimbalLockReconstruction) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const eps = std::numeric_limits<T>::epsilon();
    T const halfPi = std::numbers::pi_v<T> / T(2);

    T const yaw = T(0.3);
    T const roll = T(-0.2);

    for (T const offset : {T(1e-2), T(1e-3), T(1e-4)}) {
        for (T const sign : {T(1), T(-1)}) {
            T const pitch = sign * (halfPi - offset);

            Vec3 const expected(yaw, pitch, roll);
            Vec4 const ep = eigenEulerAngles321ToEp(expected);

            // Construct the MRP directly from the Euler parameters.
            // The selected rotations have positive q0.
            Vec3 const mrp = ep.template tail<3>() / (T(1) + ep(0));

            Vec3 const result = mrpToEulerAngles321(mrp);

            ASSERT_TRUE(result.allFinite());

            // Verify pitch accuracy.
            EXPECT_NEAR(result(1), pitch, T(4) * eps);

            // Account for the ill-conditioning of yaw and roll
            // when reconstructing the attitude near gimbal lock.
            T const tolerance = (T(8) + T(2) / std::cos(pitch)) * eps;

            T const reconstructionError = eulerAngles321ReconstructionError(ep, result);

            EXPECT_LT(reconstructionError, tolerance) << "pitch offset = " << offset << ", sign = " << sign;
        }
    }
}

// Verify finite output and pitch accuracy at exact gimbal lock.
// Yaw and roll cannot be uniquely determined individually.
TYPED_TEST(RepresentationTransformTest, mrpToEulerAngles321ExactGimbalLockFinite) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Vec4 = Eigen::Vector4<T>;

    T const tolerance = T(4) * std::numeric_limits<T>::epsilon();
    T const halfPi = std::numbers::pi_v<T> / T(2);

    T const yaw = T(0.3);
    T const roll = T(-0.2);

    for (T const sign : {T(1), T(-1)}) {
        T const pitch = sign * halfPi;

        Vec3 const expected(yaw, pitch, roll);
        Vec4 const ep = eigenEulerAngles321ToEp(expected);

        Vec3 const mrp = ep.template tail<3>() / (T(1) + ep(0));

        Vec3 const result = mrpToEulerAngles321(mrp);

        ASSERT_TRUE(result.allFinite());
        EXPECT_NEAR(result(1), pitch, tolerance);
    }
}

// ---------------------------------------------------------------------------
// dmrp: computes the MRP time derivative from the angular velocity.
// ---------------------------------------------------------------------------

// Verify the MRP rate against the legacy C implementation.
TYPED_TEST(RepresentationDerivativesTest, dmrpMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp = this->randVec3();
    Vec3 omega = this->randVec3() / T(10);

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        dMRP_float(mrp.data(), omega.data(), cReferenceArray);
    } else {
        dMRP(mrp.data(), omega.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = dmrp(mrp, omega);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that zero angular velocity gives a zero MRP rate.
TYPED_TEST(RepresentationDerivativesTest, dmrpZeroRateIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp(T(0.1), T(-0.2), T(0.3));
    Vec3 const omega = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = dmrp(mrp, omega);

    EXPECT_EQ(result, expected);
}

// At zero MRP, B is the identity matrix,
// so the MRP rate must be omega / 4.
TYPED_TEST(RepresentationDerivativesTest, dmrpAtZeroMrp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp = Vec3::Zero();
    Vec3 const omega(T(0.4), T(-0.8), T(1.2));
    Vec3 const expected = omega / T(4);

    Vec3 const result = dmrp(mrp, omega);

    EXPECT_EQ(result, expected);
}

// Verify the MRP rate for rotation about a fixed axis:
// sigma = tan(phi / 4) * axis,
// sigmaDot = phiRate / (4 * cos^2(phi / 4)) * axis.
TYPED_TEST(RepresentationDerivativesTest, dmrpRotationAboutFixedAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const axis(T(0.48), T(0.36), T(-0.8));

    T const phi = std::numbers::pi_v<T> / T(2);
    T const phiRate = T(0.3);

    Vec3 const mrp = std::tan(phi / T(4)) * axis;
    Vec3 const omega = phiRate * axis;

    T const cosQuarterPhi = std::cos(phi / T(4));

    Vec3 const expected = phiRate / (T(4) * cosQuarterPhi * cosQuarterPhi) * axis;

    Vec3 const result = dmrp(mrp, omega);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// Verify the cross-product coupling when angular velocity
// is perpendicular to the MRP vector.
TYPED_TEST(RepresentationDerivativesTest, dmrpRatePerpendicularToMrp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    T const s = T(0.5);
    T const w = T(0.2);

    Vec3 const mrp(s, T(0), T(0));
    Vec3 const omega(T(0), w, T(0));

    Vec3 const expected = Vec3(T(0), (T(1) - s * s) * w, T(2) * s * w) / T(4);

    Vec3 const result = dmrp(mrp, omega);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// dmrpToOmega: computes the angular velocity from the MRP time derivative.
// ---------------------------------------------------------------------------

// Verify the angular velocity against the legacy C implementation.
TYPED_TEST(RepresentationDerivativesTest, dmrpToOmegaMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp = this->randVec3();
    Vec3 mrpRate = this->randVec3() / T(10);

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        dMRP2Omega_float(mrp.data(), mrpRate.data(), cReferenceArray);
    } else {
        dMRP2Omega(mrp.data(), mrpRate.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = dmrpToOmega(mrp, mrpRate);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that zero MRP rate gives zero angular velocity.
TYPED_TEST(RepresentationDerivativesTest, dmrpToOmegaZeroRateIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp(T(0.1), T(-0.2), T(0.3));
    Vec3 const mrpRate = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = dmrpToOmega(mrp, mrpRate);

    EXPECT_EQ(result, expected);
}

// At zero MRP, B^-1 is the identity matrix,
// so angular velocity must be 4 * sigmaDot.
TYPED_TEST(RepresentationDerivativesTest, dmrpToOmegaAtZeroMrp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp = Vec3::Zero();
    Vec3 const mrpRate(T(0.1), T(-0.2), T(0.3));
    Vec3 const expected = T(4) * mrpRate;

    Vec3 const result = dmrpToOmega(mrp, mrpRate);

    EXPECT_EQ(result, expected);
}

// Verify angular velocity for rotation about a fixed axis:
// sigma = tan(phi / 4) * axis,
// sigmaDot = phiRate / (4 * cos^2(phi / 4)) * axis,
// omega = phiRate * axis.
TYPED_TEST(RepresentationDerivativesTest, dmrpToOmegaRotationAboutFixedAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis = Vec3(T(1), T(-2), T(0.5)).stableNormalized();
    T const phiRate = T(0.3);

    for (T const deg : {T(30), T(120), T(250)}) {
        T const phi = deg * degToRad;
        T const cosQuarterPhi = std::cos(phi / T(4));

        Vec3 const mrp = std::tan(phi / T(4)) * axis;

        Vec3 const mrpRate = phiRate / (T(4) * cosQuarterPhi * cosQuarterPhi) * axis;

        Vec3 const expected = phiRate * axis;

        Vec3 const result = dmrpToOmega(mrp, mrpRate);

        EXPECT_TRUE(result.isApprox(expected, tolerance)) << "phi = " << deg << " deg";
    }
}

// Verify the cross-product coupling when the MRP rate
// is perpendicular to the MRP vector.
TYPED_TEST(RepresentationDerivativesTest, dmrpToOmegaRatePerpendicularToMrp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    T const s = T(0.5);
    T const rate = T(0.2);

    Vec3 const mrp(s, T(0), T(0));
    Vec3 const mrpRate(T(0), rate, T(0));

    T const denominator = (T(1) + s * s) * (T(1) + s * s);

    Vec3 const expected = T(4) * Vec3(T(0), (T(1) - s * s) * rate, -T(2) * s * rate) / denominator;

    Vec3 const result = dmrpToOmega(mrp, mrpRate);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// ddmrp: computes the second time derivative of the MRP set from the
// angular velocity and angular acceleration.
// ---------------------------------------------------------------------------

TYPED_TEST(RepresentationDerivativesTest, ddmrpMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp = this->randVec3();
    Vec3 omega = this->randVec3() / T(10);
    Vec3 domega = this->randVec3() / T(10);

    // Construct the MRP rate consistent with the angular velocity.
    Vec3 mrpRate = ((T(1) - mrp.squaredNorm()) * omega + T(2) * mrp.cross(omega) + T(2) * mrp.dot(omega) * mrp) / T(4);

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        ddMRP_float(mrp.data(), mrpRate.data(), omega.data(), domega.data(), cReferenceArray);
    } else {
        ddMRP(mrp.data(), mrpRate.data(), omega.data(), domega.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = ddmrp(mrp, mrpRate, omega, domega);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that zero angular velocity and acceleration
// give a zero second MRP derivative.
TYPED_TEST(RepresentationDerivativesTest, ddmrpZeroRatesIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp(T(0.3), T(-0.4), T(0.5));
    Vec3 const mrpRate = Vec3::Zero();
    Vec3 const omega = Vec3::Zero();
    Vec3 const domega = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = ddmrp(mrp, mrpRate, omega, domega);

    EXPECT_EQ(result, expected);
}

// At zero MRP, B = I and Bdot * omega = 0,
// so sigmaDDot = domega / 4.
TYPED_TEST(RepresentationDerivativesTest, ddmrpAtZeroMrp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const mrp = Vec3::Zero();
    Vec3 const omega(T(0.1), T(-0.2), T(0.3));
    Vec3 const domega(T(-0.05), T(0.02), T(0.04));

    Vec3 const mrpRate = omega / T(4);
    Vec3 const expected = domega / T(4);

    Vec3 const result = ddmrp(mrp, mrpRate, omega, domega);

    EXPECT_LT(relativeErrorNorm(result, expected), tolerance);
}

// Verify the second MRP derivative for rotation about a fixed axis:
// sigma = tan(phi / 4) * axis,
// sigmaDot = sec^2(phi / 4) * phiRate / 4 * axis,
// sigmaDDot = sec^2(phi / 4) / 4 *
//             (phiAcceleration + tan(phi / 4) * phiRate^2 / 2) * axis.
// The 250 deg case verifies a shadow MRP set.
TYPED_TEST(RepresentationDerivativesTest, ddmrpRotationAboutFixedAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis = Vec3(T(1), T(-2), T(0.5)).stableNormalized();

    T const phiRate = T(0.3);
    T const phiAcceleration = T(-0.2);

    Vec3 const omega = phiRate * axis;
    Vec3 const domega = phiAcceleration * axis;

    for (T const deg : {T(30), T(120), T(250)}) {
        T const phi = deg * degToRad;
        T const tanQuarterPhi = std::tan(phi / T(4));
        T const secSquaredQuarterPhi = T(1) + tanQuarterPhi * tanQuarterPhi;

        Vec3 const mrp = tanQuarterPhi * axis;

        Vec3 const mrpRate = secSquaredQuarterPhi * phiRate / T(4) * axis;

        Vec3 const expected =
            secSquaredQuarterPhi / T(4) * (phiAcceleration + tanQuarterPhi * phiRate * phiRate / T(2)) * axis;

        Vec3 const result = ddmrp(mrp, mrpRate, omega, domega);

        EXPECT_LT(relativeErrorNorm(result, expected), tolerance) << "phi = " << deg << " deg";
    }
}

// With zero angular velocity, only B * domega contributes
// to the second MRP derivative.
TYPED_TEST(RepresentationDerivativesTest, ddmrpZeroAngularVelocity) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    T const s = T(0.5);
    T const acceleration = T(0.2);

    Vec3 const mrp(s, T(0), T(0));
    Vec3 const mrpRate = Vec3::Zero();
    Vec3 const omega = Vec3::Zero();
    Vec3 const domega(T(0), acceleration, T(0));

    Vec3 const expected = Vec3(T(0), (T(1) - s * s) * acceleration, T(2) * s * acceleration) / T(4);

    Vec3 const result = ddmrp(mrp, mrpRate, omega, domega);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// With zero angular acceleration, only Bdot * omega contributes
// to the second MRP derivative.
TYPED_TEST(RepresentationDerivativesTest, ddmrpZeroAngularAcceleration) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    T const s = T(0.5);
    T const w = T(0.5);

    Vec3 const mrp(s, T(0), T(0));
    Vec3 const omega(T(0), w, T(0));
    Vec3 const domega = Vec3::Zero();

    Vec3 const mrpRate = Vec3(T(0), (T(1) - s * s) * w, T(2) * s * w) / T(4);

    Vec3 const expected(-s * (T(1) + s * s) * w * w / T(8), T(0), T(0));

    Vec3 const result = ddmrp(mrp, mrpRate, omega, domega);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// ddmrpTodOmega: computes the angular acceleration from the first
// and second MRP time derivatives.
// ---------------------------------------------------------------------------
TYPED_TEST(RepresentationDerivativesTest, ddmrpTodOmegaMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp = this->randVec3();
    Vec3 mrpRate = this->randVec3() / T(10);
    Vec3 mrpAcceleration = this->randVec3() / T(100);

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        ddMRP2dOmega_float(mrp.data(), mrpRate.data(), mrpAcceleration.data(), cReferenceArray);
    } else {
        ddMRP2dOmega(mrp.data(), mrpRate.data(), mrpAcceleration.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = ddmrpTodOmega(mrp, mrpRate, mrpAcceleration);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that zero MRP rate and acceleration
// give zero angular acceleration.
TYPED_TEST(RepresentationDerivativesTest, ddmrpTodOmegaZeroRatesIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp(T(0.3), T(-0.4), T(0.5));
    Vec3 const mrpRate = Vec3::Zero();
    Vec3 const mrpAcceleration = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = ddmrpTodOmega(mrp, mrpRate, mrpAcceleration);

    EXPECT_EQ(result, expected);
}

// At zero MRP, B^-1 = I and the Bdot contribution vanishes,
// so domega = 4 * sigmaDDot.
TYPED_TEST(RepresentationDerivativesTest, ddmrpTodOmegaAtZeroMrp) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    Vec3 const mrp = Vec3::Zero();
    Vec3 const mrpRate(T(0.1), T(-0.2), T(0.3));
    Vec3 const mrpAcceleration(T(-0.05), T(0.02), T(0.04));

    Vec3 const expected = T(4) * mrpAcceleration;

    Vec3 const result = ddmrpTodOmega(mrp, mrpRate, mrpAcceleration);

    EXPECT_LT(relativeErrorNorm(result, expected), tolerance);
}

// Verify angular acceleration for rotation about a fixed axis:
// sigma = tan(phi / 4) * axis,
// sigmaDot = sec^2(phi / 4) * phiRate / 4 * axis,
// sigmaDDot = sec^2(phi / 4) / 4 *
//             (phiAcceleration + tan(phi / 4) * phiRate^2 / 2) * axis,
// domega = phiAcceleration * axis.
// The 250 deg case verifies a shadow MRP set.
TYPED_TEST(RepresentationDerivativesTest, ddmrpTodOmegaRotationAboutFixedAxis) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();
    T const degToRad = std::numbers::pi_v<T> / T(180);

    Vec3 const axis = Vec3(T(1), T(-2), T(0.5)).stableNormalized();

    T const phiRate = T(0.3);
    T const phiAcceleration = T(-0.2);

    Vec3 const expected = phiAcceleration * axis;

    for (T const deg : {T(30), T(120), T(250)}) {
        T const phi = deg * degToRad;
        T const tanQuarterPhi = std::tan(phi / T(4));
        T const secSquaredQuarterPhi = T(1) + tanQuarterPhi * tanQuarterPhi;

        Vec3 const mrp = tanQuarterPhi * axis;

        Vec3 const mrpRate = secSquaredQuarterPhi * phiRate / T(4) * axis;

        Vec3 const mrpAcceleration =
            secSquaredQuarterPhi / T(4) * (phiAcceleration + tanQuarterPhi * phiRate * phiRate / T(2)) * axis;

        Vec3 const result = ddmrpTodOmega(mrp, mrpRate, mrpAcceleration);

        EXPECT_LT(relativeErrorNorm(result, expected), tolerance) << "phi = " << deg << " deg";
    }
}

// With zero MRP rate, Bdot = 0,
// so domega = 4 * B^-1 * sigmaDDot.
TYPED_TEST(RepresentationDerivativesTest, ddmrpTodOmegaZeroMrpRate) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    T const s = T(0.5);
    T const acceleration = T(0.2);

    Vec3 const mrp(s, T(0), T(0));
    Vec3 const mrpRate = Vec3::Zero();
    Vec3 const mrpAcceleration(T(0), acceleration, T(0));

    T const denominator = (T(1) + s * s) * (T(1) + s * s);

    Vec3 const expected = T(4) * Vec3(T(0), (T(1) - s * s) * acceleration, -T(2) * s * acceleration) / denominator;

    Vec3 const result = ddmrpTodOmega(mrp, mrpRate, mrpAcceleration);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// With zero MRP acceleration and nonzero MRP rate perpendicular
// to the MRP vector, angular acceleration arises from the changing
// inverse B-matrix.
TYPED_TEST(RepresentationDerivativesTest, ddmrpTodOmegaZeroMrpAcceleration) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    T const tolerance = T(10) * std::numeric_limits<T>::epsilon();

    T const s = T(0.5);
    T const rate = T(0.25);

    Vec3 const mrp(s, T(0), T(0));
    Vec3 const mrpRate(T(0), rate, T(0));
    Vec3 const mrpAcceleration = Vec3::Zero();

    T const denominator = (T(1) + s * s) * (T(1) + s * s);

    Vec3 const expected(T(8) * s * rate * rate / denominator, T(0), T(0));

    Vec3 const result = ddmrpTodOmega(mrp, mrpRate, mrpAcceleration);

    EXPECT_TRUE(result.isApprox(expected, tolerance));
}

// ---------------------------------------------------------------------------
// mrpSwitch: keeps an MRP within the norm limit, otherwise returns its shadow set.
// ---------------------------------------------------------------------------

// Verify the MRP switching operation against the legacy C implementation.
TYPED_TEST(RepresentationDerivativesTest, mrpSwitchMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp = this->randVec3();
    T const mrpNormLimit = T(1);

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        MRPswitch_float(mrp.data(), mrpNormLimit, cReferenceArray);
    } else {
        MRPswitch(mrp.data(), mrpNormLimit, cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = mrpSwitch(mrp, mrpNormLimit);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that a zero MRP remains unchanged after switching.
TYPED_TEST(RepresentationDerivativesTest, mrpSwitchKeepsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp = Vec3::Zero();
    Vec3 const expected = Vec3::Zero();

    Vec3 const result = mrpSwitch(mrp);

    EXPECT_EQ(result, expected);
}

// Verify MRP switching below, at, and above the default norm limit of 1.
TYPED_TEST(RepresentationDerivativesTest, mrpSwitchBoundary) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrpBelowNormLimit(T(0.9), T(0), T(0));
    Vec3 const mrpAtNormLimit(T(1), T(0), T(0));
    Vec3 const mrpAboveNormLimit(T(2), T(0), T(0));

    // Calculate the shadow MRP using sigma_shadow = -sigma / |sigma|^2.
    Vec3 const expectedShadow(T(-0.5), T(0), T(0));

    Vec3 const resultBelowNormLimit = mrpSwitch(mrpBelowNormLimit);
    Vec3 const resultAtNormLimit = mrpSwitch(mrpAtNormLimit);
    Vec3 const resultAboveNormLimit = mrpSwitch(mrpAboveNormLimit);

    EXPECT_EQ(resultBelowNormLimit, mrpBelowNormLimit);
    EXPECT_EQ(resultAtNormLimit, mrpAtNormLimit);
    EXPECT_EQ(resultAboveNormLimit, expectedShadow);
}

// ---------------------------------------------------------------------------
// mrpShadow: maps an MRP set to its shadow set, which describes the same attitude.
// ---------------------------------------------------------------------------

// Verify the MRP shadow transformation against the legacy C implementation.
TYPED_TEST(RepresentationDerivativesTest, mrpShadowMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 mrp = this->randVec3();

    // The shadow transformation is undefined for a zero MRP.
    ASSERT_FALSE(mrp.isZero(T(0)));

    T cReferenceArray[3] = {};

    if constexpr (std::is_same_v<T, float>) {
        MRPshadow_float(mrp.data(), cReferenceArray);
    } else {
        MRPshadow(mrp.data(), cReferenceArray);
    }

    Vec3 const cReference = Eigen::Map<Vec3>(cReferenceArray);
    Vec3 const result = mrpShadow(mrp);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify the shadow transformation and its mathematical properties.
TYPED_TEST(RepresentationDerivativesTest, mrpShadowKnownValues) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const mrp(T(1), T(1), T(0));

    // Calculate the expected shadow using sigma_shadow = -sigma / |sigma|^2.
    Vec3 const expected(T(-0.5), T(-0.5), T(0));
    Vec3 const result = mrpShadow(mrp);

    EXPECT_EQ(result, expected);

    // Applying the shadow transformation twice restores the original MRP.
    Vec3 const recoveredMrp = mrpShadow(result);

    EXPECT_EQ(recoveredMrp, mrp);

    // The product of the squared MRP norms is 1.
    T const squaredNormProduct = mrp.squaredNorm() * result.squaredNorm();

    EXPECT_EQ(squaredNormProduct, T(1));

    // The original and shadow MRP sets represent the same attitude.
    Mat3 const dcmMrp = mrpToDcm(mrp);
    Mat3 const dcmShadow = mrpToDcm(result);

    T const tolerance = referenceTolerance<T>();
    T const relativeError = relativeErrorNorm(dcmShadow, dcmMrp);

    EXPECT_LT(relativeError, tolerance);
}

// Verify the documented singularity at the zero MRP.
TYPED_TEST(RepresentationDerivativesTest, mrpShadowOfZeroIsNonFinite) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const mrp = Vec3::Zero();
    Vec3 const result = mrpShadow(mrp);

    EXPECT_FALSE(result.allFinite());
}

// ---------------------------------------------------------------------------
// tildeMatrix: computes the skew-symmetric cross-product matrix, [v~] u = v x u.
// ---------------------------------------------------------------------------

// Verify the tilde matrix against the legacy C implementation
// and the cross-product identities.
TYPED_TEST(RepresentationDerivativesTest, tildeMatrixMatchesCReference) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 vector = this->randVec3();
    Vec3 const testVector = this->randVec3();

    T cReferenceArray[3][3] = {};

    if constexpr (std::is_same_v<T, float>) {
        tilde_float(vector.data(), cReferenceArray);
    } else {
        tilde(vector.data(), cReferenceArray);
    }

    Mat3 const cReference = cArray33ToEigenMatrix33(cReferenceArray);
    Mat3 const result = tildeMatrix(vector);

    T const tolerance = referenceTolerance<T>();

    // Verify that the cross product of a vector with itself is zero.
    Vec3 const expectedZero = Vec3::Zero();
    Vec3 const selfCrossResult = result * vector;

    T const zeroError = relativeErrorNorm(selfCrossResult, expectedZero);

    EXPECT_LT(zeroError, tolerance);

    // Verify the cross-product identity: [v~] u = v x u.
    Vec3 const expectedCross = vector.cross(testVector);
    Vec3 const crossResult = result * testVector;

    T const crossError = relativeErrorNorm(crossResult, expectedCross);

    EXPECT_LT(crossError, tolerance);

    // Verify the C++ implementation against the legacy C reference.
    T const relativeError = relativeErrorNorm(result, cReference);

    EXPECT_LT(relativeError, tolerance);
}

// Verify that the tilde matrix of the zero vector is the zero matrix.
TYPED_TEST(RepresentationDerivativesTest, tildeMatrixOfZeroIsZero) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const vector = Vec3::Zero();

    Mat3 const expected = Mat3::Zero();
    Mat3 const result = tildeMatrix(vector);

    EXPECT_EQ(result, expected);
}

// Verify the cross-product identity for the principal unit axes:
// X x Y = Z, Y x Z = X, and Z x X = Y.
TYPED_TEST(RepresentationDerivativesTest, tildeMatrixUnitAxes) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;

    Vec3 const unitX = Vec3::UnitX();
    Vec3 const unitY = Vec3::UnitY();
    Vec3 const unitZ = Vec3::UnitZ();

    Vec3 const resultXY = tildeMatrix(unitX) * unitY;
    Vec3 const resultYZ = tildeMatrix(unitY) * unitZ;
    Vec3 const resultZX = tildeMatrix(unitZ) * unitX;

    EXPECT_EQ(resultXY, unitZ);
    EXPECT_EQ(resultYZ, unitX);
    EXPECT_EQ(resultZX, unitY);
}

// Verify the skew-symmetric property: [v~]^T = -[v~].
TYPED_TEST(RepresentationDerivativesTest, tildeMatrixIsSkewSymmetric) {
    using T = TypeParam;
    using Vec3 = Eigen::Vector3<T>;
    using Mat3 = Eigen::Matrix3<T>;

    Vec3 const vector(T(1), T(-2), T(3));

    Mat3 const result = tildeMatrix(vector);
    Mat3 const transposedResult = result.transpose();
    Mat3 const expected = -result;

    EXPECT_EQ(transposedResult, expected);
}

// ---------------------------------------------------------------------------
// Near-identity accuracy, compared against analytic truth.
// Near identity cos(phi/2) rounds to 1.0, so 2*acos(cos(phi/2)) would lose the angle, while
// 2*atan2(|vec|, scalar) keeps it. kCondTol is far tighter than the acos error (~1e-11) and loose
// compared with the atan2 error (~1e-16).
// ---------------------------------------------------------------------------
namespace {
constexpr double kCondTol = 1e-12;
Eigen::Vector3d const kCondAxis = Eigen::Vector3d(1.0, -2.0, 3.0).normalized();
}  // namespace

TEST(ConditioningNearIdentity, EpToPrvSmallAngle) {
    for (double phi : {1e-2, 1e-4, 1e-6, 1e-8}) {
        Eigen::Vector4d ep;
        ep(0) = std::cos(phi / 2);
        ep.tail<3>() = std::sin(phi / 2) * kCondAxis;
        Eigen::Vector3d const expected = phi * kCondAxis;
        EXPECT_LT(relativeErrorNorm(epToPrv<double>(ep), expected), kCondTol) << "phi=" << phi;
    }
}

// ---------------------------------------------------------------------------
// Domain robustness: degenerate inputs must stay finite (no acos-domain NaN, no 0/0).
// ---------------------------------------------------------------------------
TEST(DomainRobustness, EpToPrvSlightlyOffUnit) {
    // q0 just above 1 from integer-decode / renorm rounding: acos -> NaN, atan2 stays finite.
    Eigen::Vector4d const ep(1.0 + 1e-9, 1e-6, -2e-6, 5e-7);
    EXPECT_TRUE(epToPrv<double>(ep).allFinite());
}

// ---------------------------------------------------------------------------
// C/C++ parity at near-identity and near-singular inputs. The C and C++ functions both use
// atan2, so they agree here; an acos or asin version would not.
// ---------------------------------------------------------------------------
TEST(CCppParityNearIdentity, EpToPrvSmallAngle) {
    double const phi = 1e-7;
    Eigen::Vector4d ep;
    ep(0) = std::cos(phi / 2);
    ep.tail<3>() = std::sin(phi / 2) * kCondAxis;
    double cRef[3] = {};
    EP2PRV(ep.data(), cRef);
    EXPECT_LT(relativeErrorNorm(epToPrv<double>(ep), Eigen::Map<Eigen::Vector3d>(cRef)), 1e-12);
}

TEST(CCppParityNearIdentity, AddPrvNearCancellation) {
    double const phi = 1.0;
    double const eps = 1e-7;
    Eigen::Vector3d a = phi * kCondAxis;
    Eigen::Vector3d b = -(phi - eps) * kCondAxis;
    double cRef[3] = {};
    addPRV(a.data(), b.data(), cRef);
    EXPECT_LT(relativeErrorNorm(addPrv<double>(a, b), Eigen::Map<Eigen::Vector3d>(cRef)), 1e-12);
}
