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
#include <vector>

/**
 * @file test_rigidBodyKinematicsF32.cpp
 * @brief Comprehensive regression tests for rigid-body kinematics utilities.
 *
 * @section scope Scope
 * Covers additive attitude operations (MRP/PRV/Euler), holonomic Euler-parameter constraints,
 * every B-matrix variant (B, Binv, Bdot), conversions between DCMs and all supported
 * parameterizations, cross-representation transforms (EP↔MRP, PRV↔Euler321, etc.),
 * time-derivative helpers, rotation-matrix builders, and tilde matrices. Randomized sampling over
 * wide angular ranges exposes singularity behavior and conditioning extremes.
 *
 * @section reference_parity Reference parity
 * Each templated C++ routine is validated against its legacy C implementation by converting
 * the C arrays back into Eigen objects, comparing outputs, and checking secondary invariants such as
 * DCM orthogonality and Euler-parameter holonomic constraints.
 *
 * @section relative_tolerance Relative tolerance strategy
 * Rather than loosening global tolerances, tests rely on `rotationParameterTolerance(param)` to
 * scale machine epsilon by max(‖param‖, 1) and a conditioning term (including a safety factor). The
 * helper `relativeErrorNorm(actual, expected)` computes `(actual-expected).norm() /
 * (max(expected.norm(), 1) + eps)`. Most expectations bound this relative error to keep precision
 * requirements realistic near singular regions while keeping tight checks elsewhere.
 *
 * @section sections Section guide
 * - AdditiveTest/EulerParameterTest: Ensures addition/subtraction routines preserve valid states and
 *   match the C references, including holonomic constraints for Euler parameters.
 * - BMatrixTypedTest: Validates all B/Binv/Bdot implementations against structural identities
 *   (e.g., `binv * bmat ≈ I`) and reference arrays.
 * - DcmToRepresentationTest & RepresentationTransformTest: Exercise all DCM↔representation paths and
 *   cross-representation conversions while enforcing orthogonality and reference parity.
 * - RepresentationDerivativesTest: Checks differential helpers, MRP switching/shadowing, rotation
 *   matrix generation, and tilde matrices using the relative-error framework.
 */

// Test-wide Helpers
using FloatingPointTypes = ::testing::Types<float, double>;

template <typename T>
T kinematicsAccuracy() {
    if constexpr (std::is_same_v<T, float>) {
        return static_cast<T>(1e-7);
    } else {
        return static_cast<T>(1e-15);
    }
}

template <typename Derived>
typename Derived::Scalar rotationParameterTolerance(Eigen::MatrixBase<Derived> const& param) {
    using Scalar = typename Derived::Scalar;
    Scalar const eps = std::numeric_limits<Scalar>::epsilon();
    Scalar const magnitude = std::max<Scalar>(static_cast<Scalar>(1), param.norm());
    Scalar const conditioning = static_cast<Scalar>(1) + magnitude + magnitude * magnitude;
    Scalar const safetyFactor = static_cast<Scalar>(32);
    return safetyFactor * eps * conditioning;
}

template <typename DerivedA, typename DerivedB>
typename DerivedA::Scalar relativeErrorNorm(Eigen::MatrixBase<DerivedA> const& actual,
                                            Eigen::MatrixBase<DerivedB> const& expected) {
    using Scalar = typename DerivedA::Scalar;
    static_assert(std::is_same_v<Scalar, typename DerivedB::Scalar>, "Scalar mismatch in relativeErrorNorm");
    Scalar const eps = std::numeric_limits<Scalar>::epsilon();
    Scalar const scale = std::max(expected.norm(), static_cast<Scalar>(1));
    return (actual - expected).norm() / (scale + eps);
}

template <typename T>
Eigen::Map<Eigen::Matrix<T, 3, 3, Eigen::RowMajor> const> cArray33ToEigenMatrix33(T const (&array)[3][3]) {
    return Eigen::Map<Eigen::Matrix<T, 3, 3, Eigen::RowMajor> const>(&array[0][0]);
}

template <typename T>
Eigen::Map<Eigen::Matrix<T, 3, 4, Eigen::RowMajor> const> cArray34ToEigenMatrix34(T const (&array)[3][4]) {
    return Eigen::Map<Eigen::Matrix<T, 3, 4, Eigen::RowMajor> const>(&array[0][0]);
}

template <typename T>
Eigen::Map<Eigen::Matrix<T, 4, 3, Eigen::RowMajor> const> cArray43ToEigenMatrix43(T const (&array)[4][3]) {
    return Eigen::Map<Eigen::Matrix<T, 4, 3, Eigen::RowMajor> const>(&array[0][0]);
}

template <typename Derived, typename T>
void eigenMatrix3ToCArray(Eigen::MatrixBase<Derived> const& mat, T out[3][3]) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            out[i][j] = mat(i, j);
        }
    }
}

// Addition and subtraction of kinematic representation tests
template <typename T>
struct AdditiveTestCase {
    std::string name;
    std::function<void(T*, T*, T*)> cFunc;
    std::function<Eigen::Matrix<T, 3, 1>(Eigen::Matrix<T, 3, 1>, Eigen::Matrix<T, 3, 1>)> cppFunc;
    std::function<Eigen::Matrix<T, 3, 3>(Eigen::Matrix<T, 3, 1>)> dcmFunc;
};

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

template <typename T>
class AdditiveTest : public ::testing::TestWithParam<AdditiveTestCase<T>> {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};
    T const accuracy = kinematicsAccuracy<T>();

    Vec3 randVec3() { return Vec3(dist(generator), dist(generator), dist(generator)); }
};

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

// Switches a PRV with an angle above pi to the short rotation of the same attitude, angle - 2 pi about the same axis.
// The C addPRV keeps the long rotation and addPrv returns the short one.
template <typename T>
void toShortRotation(T* prv) {
    Eigen::Map<Eigen::Vector3<T>> vector(prv);
    T const angle = vector.stableNorm();
    if (angle > std::numbers::pi_v<T>) {
        vector *= (angle - T(2) * std::numbers::pi_v<T>) / angle;
    }
}

std::string AdditiveTestNameFloat(::testing::TestParamInfo<AdditiveTestCase<float>> const& info) {
    return MakeNameWithType<float>(info.param);
}

std::string AdditiveTestNameDouble(::testing::TestParamInfo<AdditiveTestCase<double>> const& info) {
    return MakeNameWithType<double>(info.param);
}

template <typename T>
void runAdditiveTest(AdditiveTestCase<T> const& param,
                     Eigen::Matrix<T, 3, 1> const& a,
                     Eigen::Matrix<T, 3, 1> const& b,
                     T accuracy) {
    Eigen::Matrix<T, 3, 1> expected;
    T expectedArray[3] = {};
    param.cFunc(const_cast<T*>(a.data()), const_cast<T*>(b.data()), expectedArray);
    expected = Eigen::Matrix<T, 3, 1>(expectedArray);

    Eigen::Matrix<T, 3, 1> result = param.cppFunc(a, b);
    Eigen::Matrix<T, 3, 3> dcm = param.dcmFunc(result);

    auto const identity = Eigen::Matrix<T, 3, 3>::Identity();
    T const orthoTolerance = std::max(rotationParameterTolerance(result), accuracy);
    EXPECT_LT(relativeErrorNorm(dcm * dcm.transpose(), identity), orthoTolerance);

    T const valueTolerance = std::max(rotationParameterTolerance(expected), accuracy);
    EXPECT_LT(relativeErrorNorm(result, expected), valueTolerance);
}

class AdditiveFloatTest : public AdditiveTest<float> {};

TEST_P(AdditiveFloatTest, AdditiveProperties) {
    auto const& param = GetParam();
    Vec3 a = this->randVec3();
    Vec3 b = this->randVec3();
    runAdditiveTest<float>(param, a, b, accuracy);
}

class AdditiveDoubleTest : public AdditiveTest<double> {};

TEST_P(AdditiveDoubleTest, AdditiveProperties) {
    auto const& param = GetParam();
    Vec3 a = this->randVec3();
    Vec3 b = this->randVec3();
    runAdditiveTest<double>(param, a, b, accuracy);
}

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
        AdditiveTestCase<float>{
            "addEulerAngles",
            addEuler321_float,
            [](Eigen::Vector3f const& a, Eigen::Vector3f const& b) { return addEulerAngles321<float>(a, b); },
            [](Eigen::Vector3f const& a) { return eulerAngles321ToDcm<float>(a); }},
        AdditiveTestCase<float>{"subMRPs",
                                subMRP_float,
                                [](Eigen::Vector3f const& a, Eigen::Vector3f const& b) { return subMrp<float>(a, b); },
                                [](Eigen::Vector3f const& a) { return mrpToDcm<float>(a); }},
        AdditiveTestCase<float>{"subPrvs",
                                subPRV_float,
                                [](Eigen::Vector3f const& a, Eigen::Vector3f const& b) { return subPrv<float>(a, b); },
                                [](Eigen::Vector3f const& a) { return prvToDcm<float>(a); }},
        AdditiveTestCase<float>{
            "subEulerAngles",
            subEuler321_float,
            [](Eigen::Vector3f const& a, Eigen::Vector3f const& b) { return subEulerAngles321<float>(a, b); },
            [](Eigen::Vector3f const& a) { return eulerAngles321ToDcm<float>(a); }}),
    AdditiveTestNameFloat);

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
                      AdditiveTestCase<double>{"addEulerAngles",
                                               addEuler321,
                                               [](Eigen::Vector3d const& a, Eigen::Vector3d const& b) {
                                                   return addEulerAngles321<double>(a, b);
                                               },
                                               [](Eigen::Vector3d const& a) { return eulerAngles321ToDcm<double>(a); }},
                      AdditiveTestCase<double>{
                          "subMRPs",
                          subMRP,
                          [](Eigen::Vector3d const& a, Eigen::Vector3d const& b) { return subMrp<double>(a, b); },
                          [](Eigen::Vector3d const& a) { return mrpToDcm<double>(a); }},
                      AdditiveTestCase<double>{
                          "subPrvs",
                          subPRV,
                          [](Eigen::Vector3d const& a, Eigen::Vector3d const& b) { return subPrv<double>(a, b); },
                          [](Eigen::Vector3d const& a) { return prvToDcm<double>(a); }},
                      AdditiveTestCase<double>{
                          "subEulerAngles",
                          subEuler321,
                          [](Eigen::Vector3d const& a, Eigen::Vector3d const& b) {
                              return subEulerAngles321<double>(a, b);
                          },
                          [](Eigen::Vector3d const& a) { return eulerAngles321ToDcm<double>(a); }}),
    AdditiveTestNameDouble);

// Euler Parameters add/subtract tests
template <typename T>
struct EulerTestCase {
    std::string name;
    void (*cFunc)(T*, T*, T*);
    std::function<Eigen::Matrix<T, 4, 1>(Eigen::Matrix<T, 4, 1>, Eigen::Matrix<T, 4, 1>)> cppFunc;
};

template <typename T>
std::ostream& operator<<(std::ostream& os, EulerTestCase<T> const& param) {
    os << param.name;
    return os;
}

template <typename T>
class EulerParameterTest : public ::testing::TestWithParam<EulerTestCase<T>> {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;
    using Vec4 = Eigen::Matrix<T, 4, 1>;

    T const accuracy = kinematicsAccuracy<T>();

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> angleDistribution{-std::numbers::pi, std::numbers::pi};

    Vec4 randomEulerParameter() {
        T phi = angleDistribution(generator);
        Vec3 axis(angleDistribution(generator), angleDistribution(generator), angleDistribution(generator));
        axis.normalize();
        return Vec4(
            std::cos(phi / 2), std::sin(phi / 2) * axis(0), std::sin(phi / 2) * axis(1), std::sin(phi / 2) * axis(2));
    }

    T normConstraintViolation(Vec4 const& ep) { return std::abs(ep.squaredNorm() - static_cast<T>(1)); }

    void runTest(EulerTestCase<T> const& param) {
        Vec4 ep1 = randomEulerParameter();
        Vec4 ep2 = randomEulerParameter();

        EXPECT_LT(normConstraintViolation(ep1), std::max(rotationParameterTolerance(ep1), this->accuracy));
        EXPECT_LT(normConstraintViolation(ep2), std::max(rotationParameterTolerance(ep2), this->accuracy));

        T expectedArray[4] = {};
        param.cFunc(ep1.data(), ep2.data(), expectedArray);
        Vec4 expected = Eigen::Map<Vec4>(expectedArray);

        Vec4 result = param.cppFunc(ep1, ep2);

        EXPECT_LT(normConstraintViolation(result), std::max(rotationParameterTolerance(result), this->accuracy))
            << "Holonomic constraint violated for test: " << param.name;

        T const valueTolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
        EXPECT_LT(relativeErrorNorm(result, expected), valueTolerance) << "C/C++ mismatch for test: " << param.name;
    }
};

using FloatEulerTest = EulerParameterTest<float>;
using DoubleEulerTest = EulerParameterTest<double>;

std::vector<EulerTestCase<float>> getFloatEulerTests() {
    return {
        {"addEulerParameters", addEP_float, addEp<float>},
        {"subEulerParameters", subEP_float, subEp<float>},
    };
}

std::vector<EulerTestCase<double>> getDoubleEulerTests() {
    return {
        {"addEulerParameters", addEP, addEp<double>},
        {"subEulerParameters", subEP, subEp<double>},
    };
}

TEST_P(FloatEulerTest, HolonomicConstraintAndCReferenceMatch) { this->runTest(GetParam()); }

TEST_P(DoubleEulerTest, HolonomicConstraintAndCReferenceMatch) { this->runTest(GetParam()); }

std::string EulerTestNameFloat(::testing::TestParamInfo<EulerTestCase<float>> const& info) {
    std::string name = info.param.name;
    for (char& c : name) {
        if (!std::isalnum(c)) {
            c = '_';
        }
    }
    return name + "_float";
}

std::string EulerTestNameDouble(::testing::TestParamInfo<EulerTestCase<double>> const& info) {
    std::string name = info.param.name;
    for (char& c : name) {
        if (!std::isalnum(c)) {
            c = '_';
        }
    }
    return name + "_double";
}

INSTANTIATE_TEST_SUITE_P(FloatTests, FloatEulerTest, ::testing::ValuesIn(getFloatEulerTests()), EulerTestNameFloat);

INSTANTIATE_TEST_SUITE_P(DoubleTests, DoubleEulerTest, ::testing::ValuesIn(getDoubleEulerTests()), EulerTestNameDouble);

// Bmatrix tests
template <typename T>
class BMatrixTypedTest : public ::testing::Test {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;
    using Vec4 = Eigen::Matrix<T, 4, 1>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;
    using Mat43 = Eigen::Matrix<T, 4, 3>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};
    T const accuracy = kinematicsAccuracy<T>();

    Vec3 randVec3() { return Vec3(dist(generator), dist(generator), dist(generator)); }

    Vec4 randEp() {
        Vec3 axis = randVec3().normalized();
        T phi = dist(generator);
        return Vec4(
            std::cos(phi / 2), std::sin(phi / 2) * axis(0), std::sin(phi / 2) * axis(1), std::sin(phi / 2) * axis(2));
    }
};

TYPED_TEST_SUITE(BMatrixTypedTest, FloatingPointTypes);

TYPED_TEST(BMatrixTypedTest, BinvEp) {
    auto ep = this->randEp();
    TypeParam expectedArray[3][4] = {};
    if constexpr (std::is_same_v<TypeParam, float>) {
        BinvEP_float(ep.data(), expectedArray);
    } else {
        BinvEP(ep.data(), expectedArray);
    }
    auto expected = cArray34ToEigenMatrix34(expectedArray);
    auto const binv = binvEp(ep);
    TypeParam const tolerance = rotationParameterTolerance(ep);
    TypeParam const relativeError =
        (binv - expected).norm() / (expected.norm() + std::numeric_limits<TypeParam>::epsilon());
    EXPECT_LT(relativeError, tolerance);
}

TYPED_TEST(BMatrixTypedTest, BinvMrp) {
    auto mrp = this->randVec3();
    TypeParam expectedArray[3][3] = {};
    if constexpr (std::is_same_v<TypeParam, float>) {
        BinvMRP_float(mrp.data(), expectedArray);
    } else {
        BinvMRP(mrp.data(), expectedArray);
    }
    auto expected = cArray33ToEigenMatrix33(expectedArray);

    TypeParam const tolerance = rotationParameterTolerance(mrp);
    TypeParam const eps = std::numeric_limits<TypeParam>::epsilon();
    Eigen::Matrix<TypeParam, 3, 3> const scaledBinv = (1 + mrp.dot(mrp)) * (1 + mrp.dot(mrp)) * binvMrp(mrp);
    Eigen::Matrix<TypeParam, 3, 3> const transposeBmat = bmatMrp(mrp).transpose();
    TypeParam const scaledRelativeError = (scaledBinv - transposeBmat).norm() / (transposeBmat.norm() + eps);
    EXPECT_LT(scaledRelativeError, tolerance);

    auto m = binvMrp(mrp);
    TypeParam const relativeBinvError = (m - expected).norm() / (expected.norm() + eps);
    EXPECT_LT(relativeBinvError, tolerance);
}

TYPED_TEST(BMatrixTypedTest, BinvPrv) {
    auto prv = this->randVec3();
    TypeParam const relativeTolerance = rotationParameterTolerance(prv);
    TypeParam expectedArray[3][3] = {};
    if constexpr (std::is_same_v<TypeParam, float>) {
        BinvPRV_float(prv.data(), expectedArray);
    } else {
        BinvPRV(prv.data(), expectedArray);
    }
    auto expected = cArray33ToEigenMatrix33(expectedArray);

    Eigen::Matrix<TypeParam, 3, 3> const binv = binvPrv(prv);
    Eigen::Matrix<TypeParam, 3, 3> const bmat = bmatPrv(prv);
    Eigen::Matrix<TypeParam, 3, 3> const product = binv * bmat;

    TypeParam const traceError = std::abs(product.trace() - static_cast<TypeParam>(3.0));
    EXPECT_LT(traceError / static_cast<TypeParam>(3.0), relativeTolerance);

    auto const identity = Eigen::Matrix<TypeParam, 3, 3>::Identity();
    TypeParam const relativeIdentityError = (product - identity).norm() / identity.norm();
    EXPECT_LT(relativeIdentityError, relativeTolerance);

    TypeParam const relativeBinvError =
        (binv - expected).norm() / (expected.norm() + std::numeric_limits<TypeParam>::epsilon());
    EXPECT_LT(relativeBinvError, relativeTolerance);
}

TYPED_TEST(BMatrixTypedTest, BinvEuler321) {
    auto euler = this->randVec3();
    TypeParam expectedArray[3][3] = {};
    if constexpr (std::is_same_v<TypeParam, float>) {
        BinvEuler321_float(euler.data(), expectedArray);
    } else {
        BinvEuler321(euler.data(), expectedArray);
    }
    auto expected = cArray33ToEigenMatrix33(expectedArray);
    auto const binv = binvEulerAngles321(euler);
    TypeParam const tolerance = rotationParameterTolerance(euler);
    TypeParam const relativeError =
        (binv - expected).norm() / (expected.norm() + std::numeric_limits<TypeParam>::epsilon());
    EXPECT_LT(relativeError, tolerance);
}

TYPED_TEST(BMatrixTypedTest, BmatEp) {
    auto ep = this->randEp();
    TypeParam expectedArray[4][3] = {};
    if constexpr (std::is_same_v<TypeParam, float>) {
        BmatEP_float(ep.data(), expectedArray);
    } else {
        BmatEP(ep.data(), expectedArray);
    }
    auto expected = cArray43ToEigenMatrix43(expectedArray);
    auto const bmat = bmatEp(ep);
    TypeParam const tolerance = rotationParameterTolerance(ep);
    TypeParam const eps = std::numeric_limits<TypeParam>::epsilon();
    TypeParam const orthogonalityError = (bmat.transpose() * ep).norm() / (bmat.norm() + eps);
    EXPECT_LT(orthogonalityError, tolerance);
    TypeParam const relativeError = (bmat - expected).norm() / (expected.norm() + eps);
    EXPECT_LT(relativeError, tolerance);
}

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

    TypeParam const tolerance = rotationParameterTolerance(mrp);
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

TYPED_TEST(BMatrixTypedTest, BdotMrp) {
    auto mrp = this->randVec3();
    auto dmrp = this->randVec3();
    TypeParam expectedArray[3][3] = {};
    if constexpr (std::is_same_v<TypeParam, float>) {
        BdotmatMRP_float(mrp.data(), dmrp.data(), expectedArray);
    } else {
        BdotmatMRP(mrp.data(), dmrp.data(), expectedArray);
    }
    auto expected = cArray33ToEigenMatrix33(expectedArray);

    TypeParam const tolerance = std::max(rotationParameterTolerance(mrp), rotationParameterTolerance(dmrp));
    TypeParam const eps = std::numeric_limits<TypeParam>::epsilon();
    TypeParam const relativeError = (bmatDotMrp(mrp, dmrp) - expected).norm() / (expected.norm() + eps);
    EXPECT_LT(relativeError, tolerance);
}

TYPED_TEST(BMatrixTypedTest, BmatPrv) {
    auto prv = this->randVec3();
    TypeParam expectedArray[3][3] = {};
    if constexpr (std::is_same_v<TypeParam, float>) {
        BmatPRV_float(prv.data(), expectedArray);
    } else {
        BmatPRV(prv.data(), expectedArray);
    }
    auto expected = cArray33ToEigenMatrix33(expectedArray);
    auto const bmat = bmatPrv(prv);
    TypeParam const tolerance = rotationParameterTolerance(prv);
    TypeParam const eps = std::numeric_limits<TypeParam>::epsilon();
    TypeParam const relativeError = (bmat - expected).norm() / (expected.norm() + eps);
    EXPECT_LT(relativeError, tolerance);
}

TYPED_TEST(BMatrixTypedTest, BmatEuler321) {
    auto euler = this->randVec3();
    TypeParam expectedArray[3][3] = {};
    if constexpr (std::is_same_v<TypeParam, float>) {
        BmatEuler321_float(euler.data(), expectedArray);
    } else {
        BmatEuler321(euler.data(), expectedArray);
    }
    auto expected = cArray33ToEigenMatrix33(expectedArray);
    auto const bmat = bmatEulerAngles321(euler);
    TypeParam const tolerance = rotationParameterTolerance(euler);
    TypeParam const eps = std::numeric_limits<TypeParam>::epsilon();
    TypeParam const relativeError = (bmat - expected).norm() / (expected.norm() + eps);
    EXPECT_LT(relativeError, tolerance);
}

// DCM to representations test
template <typename T>
class DcmToRepresentationTest : public ::testing::Test {
   public:
    using Mat3 = Eigen::Matrix<T, 3, 3>;
    using Vec3 = Eigen::Matrix<T, 3, 1>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};
    T const accuracy = kinematicsAccuracy<T>();
};

TYPED_TEST_SUITE(DcmToRepresentationTest, FloatingPointTypes);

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
    T const orthoTolerance = std::max(rotationParameterTolerance(dcm), this->accuracy);
    T const orthoError = relativeErrorNorm(dcm * dcm.transpose(), identity);

    EXPECT_LT(orthoError, orthoTolerance);

    // Compare the C++ implementation against the legacy C reference.
    Vec3 const result = dcmToMrp(dcm);
    T const valueTolerance = std::max(rotationParameterTolerance(cReference), this->accuracy);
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
    T const orthoTolerance = std::max(rotationParameterTolerance(result), this->accuracy);
    EXPECT_LT(relativeErrorNorm(result * result.transpose(), identity), orthoTolerance);

    T const valueTolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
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
    T const orthoTolerance = std::max(rotationParameterTolerance(dcm), this->accuracy);
    T const orthoError = relativeErrorNorm(dcm * dcm.transpose(), identity);

    EXPECT_LT(orthoError, orthoTolerance);

    // Compare the C++ implementation against the legacy C reference.
    Vec3 const result = dcmToPrv(dcm);
    T const valueTolerance = std::max(rotationParameterTolerance(cReference), this->accuracy);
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
    T const orthoTolerance = std::max(rotationParameterTolerance(result), this->accuracy);
    T const orthoError = relativeErrorNorm(result * result.transpose(), identity);

    EXPECT_LT(orthoError, orthoTolerance);

    // Compare the C++ implementation against the legacy C reference.
    T const valueTolerance = std::max(rotationParameterTolerance(cReference), this->accuracy);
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

TYPED_TEST(DcmToRepresentationTest, dcmToEuler321) {
    using T = TypeParam;
    Eigen::Matrix<T, 3, 3> dcm = rotationMatrix(this->dist(this->generator), 3) *
                                 rotationMatrix(this->dist(this->generator), 2) *
                                 rotationMatrix(this->dist(this->generator), 1);

    T dcmArray[3][3];
    eigenMatrix3ToCArray(dcm, dcmArray);
    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        C2Euler321_float(dcmArray, expectedArray);
    } else {
        C2Euler321(dcmArray, expectedArray);
    }
    auto expected = Eigen::Map<Eigen::Matrix<T, 3, 1>>(expectedArray);

    auto const identity = TestFixture::Mat3::Identity();
    T const orthoTolerance = std::max(rotationParameterTolerance(dcm), this->accuracy);
    EXPECT_LT(relativeErrorNorm(dcm * dcm.transpose(), identity), orthoTolerance);

    T const valueTolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
    EXPECT_LT(relativeErrorNorm(dcmToEulerAngles321(dcm), expected), valueTolerance);
}

TYPED_TEST(DcmToRepresentationTest, eulerAngles321ToDcm) {
    using T = TypeParam;
    using Vec3 = Eigen::Matrix<T, 3, 1>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    Vec3 euler(this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));
    T expectedArray[3][3] = {};
    if constexpr (std::is_same_v<T, float>) {
        Euler3212C_float(euler.data(), expectedArray);
    } else {
        Euler3212C(euler.data(), expectedArray);
    }

    Mat3 expected = cArray33ToEigenMatrix33(expectedArray);
    Mat3 result = eulerAngles321ToDcm<T>(euler);

    auto const identity = Mat3::Identity();
    T const orthoTolerance = std::max(rotationParameterTolerance(result), this->accuracy);
    EXPECT_LT(relativeErrorNorm(result * result.transpose(), identity), orthoTolerance);

    T const valueTolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
    EXPECT_LT(relativeErrorNorm(result, expected), valueTolerance);
}

TYPED_TEST(DcmToRepresentationTest, dcmToEulerParameter) {
    using T = TypeParam;
    Eigen::Matrix<T, 3, 3> dcm = rotationMatrix(this->dist(this->generator), 3) *
                                 rotationMatrix(this->dist(this->generator), 2) *
                                 rotationMatrix(this->dist(this->generator), 1);

    T dcmArray[3][3];
    eigenMatrix3ToCArray(dcm, dcmArray);
    T expectedArray[4] = {};
    if constexpr (std::is_same_v<T, float>) {
        C2EP_float(dcmArray, expectedArray);
    } else {
        C2EP(dcmArray, expectedArray);
    }
    auto expected = Eigen::Map<Eigen::Matrix<T, 4, 1>>(expectedArray);

    auto const identity = TestFixture::Mat3::Identity();
    T const orthoTolerance = std::max(rotationParameterTolerance(dcm), this->accuracy);
    EXPECT_LT(relativeErrorNorm(dcm * dcm.transpose(), identity), orthoTolerance);

    T const valueTolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
    EXPECT_LT(relativeErrorNorm(dcmToEp(dcm), expected), valueTolerance);
}

TYPED_TEST(DcmToRepresentationTest, eulerParameterToDcm) {
    using T = TypeParam;
    using Vec4 = Eigen::Matrix<T, 4, 1>;
    using Mat3 = Eigen::Matrix<T, 3, 3>;

    T phi = this->dist(this->generator);
    Eigen::Matrix<T, 3, 1> unitVector(
        this->dist(this->generator), this->dist(this->generator), this->dist(this->generator));
    unitVector.normalize();
    Vec4 ep(std::cos(phi / 2),
            std::sin(phi / 2) * unitVector(0),
            std::sin(phi / 2) * unitVector(1),
            std::sin(phi / 2) * unitVector(2));

    T expectedArray[3][3] = {};
    if constexpr (std::is_same_v<T, float>) {
        EP2C_float(ep.data(), expectedArray);
    } else {
        EP2C(ep.data(), expectedArray);
    }

    Mat3 expected = cArray33ToEigenMatrix33(expectedArray);
    Mat3 result = epToDcm(ep);

    auto const identity = Mat3::Identity();
    T const orthoTolerance = std::max(rotationParameterTolerance(result), this->accuracy);
    EXPECT_LT(relativeErrorNorm(result * result.transpose(), identity), orthoTolerance);

    T const valueTolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
    EXPECT_LT(relativeErrorNorm(result, expected), valueTolerance);
}

// Representation-to-representation tests
template <typename T>
class RepresentationTransformTest : public ::testing::Test {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};
    T const accuracy = kinematicsAccuracy<T>();
};

TYPED_TEST_SUITE(RepresentationTransformTest, FloatingPointTypes);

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

    T const tolerance = std::max(rotationParameterTolerance(cReference), TestFixture::accuracy);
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

    T const tolerance = std::max(rotationParameterTolerance(cReference), TestFixture::accuracy);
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

    T const tolerance = std::max(rotationParameterTolerance(cReference), TestFixture::accuracy);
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

    T const tolerance = std::max(rotationParameterTolerance(cReference), TestFixture::accuracy);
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

    T const tolerance = std::max(rotationParameterTolerance(cReference), TestFixture::accuracy);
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

TYPED_TEST(RepresentationTransformTest, epToEulerAngles321) {
    using T = TypeParam;
    using Vec4 = Eigen::Matrix<T, 4, 1>;
    using Vec3 = Eigen::Matrix<T, 3, 1>;

    T phi = TestFixture::dist(TestFixture::generator);
    Vec3 axis(TestFixture::dist(TestFixture::generator),
              TestFixture::dist(TestFixture::generator),
              TestFixture::dist(TestFixture::generator));
    axis.normalize();
    Vec4 ep(std::cos(phi / 2), std::sin(phi / 2) * axis(0), std::sin(phi / 2) * axis(1), std::sin(phi / 2) * axis(2));

    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        EP2Euler321_float(ep.data(), expectedArray);
    } else {
        EP2Euler321(ep.data(), expectedArray);
    }

    Vec3 expected = Eigen::Map<Vec3>(expectedArray);
    Vec3 result = epToEulerAngles321<T>(ep);

    T const tolerance = std::max(rotationParameterTolerance(expected), TestFixture::accuracy);
    EXPECT_LT(relativeErrorNorm(result, expected), tolerance);
}

TYPED_TEST(RepresentationTransformTest, mrpToPrv) {
    using T = TypeParam;
    using Vec3 = typename RepresentationTransformTest<T>::Vec3;
    Vec3 rep(RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator));
    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        MRP2PRV_float(rep.data(), expectedArray);
    } else {
        MRP2PRV(rep.data(), expectedArray);
    }
    Vec3 expected = Eigen::Map<Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), RepresentationTransformTest<T>::accuracy);
    EXPECT_LT(relativeErrorNorm(mrpToPrv<T>(rep), expected), tolerance);
}

TYPED_TEST(RepresentationTransformTest, prvToMrp) {
    using T = TypeParam;
    using Vec3 = typename RepresentationTransformTest<T>::Vec3;
    Vec3 rep(RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator));
    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        PRV2MRP_float(rep.data(), expectedArray);
    } else {
        PRV2MRP(rep.data(), expectedArray);
    }
    Vec3 expected = Eigen::Map<Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), RepresentationTransformTest<T>::accuracy);
    EXPECT_LT(relativeErrorNorm(prvToMrp<T>(rep), expected), tolerance);
}

TYPED_TEST(RepresentationTransformTest, eulerAngles321ToMrp) {
    using T = TypeParam;
    using Vec3 = typename RepresentationTransformTest<T>::Vec3;
    Vec3 rep(RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator));
    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        Euler3212MRP_float(rep.data(), expectedArray);
    } else {
        Euler3212MRP(rep.data(), expectedArray);
    }
    Vec3 expected = Eigen::Map<Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), RepresentationTransformTest<T>::accuracy);
    EXPECT_LT(relativeErrorNorm(eulerAngles321ToMrp<T>(rep), expected), tolerance);
}

TYPED_TEST(RepresentationTransformTest, mrpToEulerAngles321) {
    using T = TypeParam;
    using Vec3 = typename RepresentationTransformTest<T>::Vec3;
    Vec3 rep(RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator));
    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        MRP2Euler321_float(rep.data(), expectedArray);
    } else {
        MRP2Euler321(rep.data(), expectedArray);
    }
    Vec3 expected = Eigen::Map<Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), RepresentationTransformTest<T>::accuracy);
    EXPECT_LT(relativeErrorNorm(mrpToEulerAngles321<T>(rep), expected), tolerance);
}

TYPED_TEST(RepresentationTransformTest, prvToEulerAngles321) {
    using T = TypeParam;
    using Vec3 = typename RepresentationTransformTest<T>::Vec3;
    Vec3 rep(RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator));
    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        PRV2Euler321_float(rep.data(), expectedArray);
    } else {
        PRV2Euler321(rep.data(), expectedArray);
    }
    Vec3 expected = Eigen::Map<Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), RepresentationTransformTest<T>::accuracy);
    EXPECT_LT(relativeErrorNorm(prvToEulerAngles321<T>(rep), expected), tolerance);
}

TYPED_TEST(RepresentationTransformTest, eulerAngles321ToPrv) {
    using T = TypeParam;
    using Vec3 = typename RepresentationTransformTest<T>::Vec3;
    Vec3 rep(RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator),
             RepresentationTransformTest<T>::dist(RepresentationTransformTest<T>::generator));
    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        Euler3212PRV_float(rep.data(), expectedArray);
    } else {
        Euler3212PRV(rep.data(), expectedArray);
    }
    Vec3 expected = Eigen::Map<Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), RepresentationTransformTest<T>::accuracy);
    EXPECT_LT(relativeErrorNorm(eulerAngles321ToPrv<T>(rep), expected), tolerance);
}

// Representation Derivatives Tests
template <typename T>
class RepresentationDerivativesTest : public ::testing::Test {
   public:
    using Vec3 = Eigen::Matrix<T, 3, 1>;

    std::default_random_engine generator{std::random_device{}()};
    std::uniform_real_distribution<T> dist{-std::numbers::pi, std::numbers::pi};
    T const accuracy = kinematicsAccuracy<T>();

    Vec3 randVec3() { return Vec3(dist(generator), dist(generator), dist(generator)); }
};

TYPED_TEST_SUITE(RepresentationDerivativesTest, FloatingPointTypes);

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

    T const tolerance = std::max(rotationParameterTolerance(cReference), TestFixture::accuracy);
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

TYPED_TEST(RepresentationDerivativesTest, dmrpToOmega) {
    using T = TypeParam;
    typename TestFixture::Vec3 rep = this->randVec3();
    typename TestFixture::Vec3 rate = this->randVec3() / 10.0;

    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        dMRP2Omega_float(rep.data(), rate.data(), expectedArray);
    } else {
        dMRP2Omega(rep.data(), rate.data(), expectedArray);
    }

    typename TestFixture::Vec3 expected = Eigen::Map<typename TestFixture::Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
    EXPECT_LT(relativeErrorNorm(dmrpToOmega<T>(rep, rate), expected), tolerance);
}

TYPED_TEST(RepresentationDerivativesTest, dprv) {
    using T = TypeParam;
    typename TestFixture::Vec3 rep = this->randVec3();
    typename TestFixture::Vec3 rate = this->randVec3() / 10.0;

    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        dPRV_float(rep.data(), rate.data(), expectedArray);
    } else {
        dPRV(rep.data(), rate.data(), expectedArray);
    }

    typename TestFixture::Vec3 expected = Eigen::Map<typename TestFixture::Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
    EXPECT_LT(relativeErrorNorm(dprv<T>(rep, rate), expected), tolerance);
}

TYPED_TEST(RepresentationDerivativesTest, deuler321) {
    using T = TypeParam;
    typename TestFixture::Vec3 rep = this->randVec3();
    typename TestFixture::Vec3 rate = this->randVec3() / 10.0;

    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        dEuler321_float(rep.data(), rate.data(), expectedArray);
    } else {
        dEuler321(rep.data(), rate.data(), expectedArray);
    }

    typename TestFixture::Vec3 expected = Eigen::Map<typename TestFixture::Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), this->accuracy);
    EXPECT_LT(relativeErrorNorm(deuler321<T>(rep, rate), expected), tolerance);
}

TYPED_TEST(RepresentationDerivativesTest, ddmrp) {
    using T = TypeParam;
    typename TestFixture::Vec3 mrp = TestFixture::randVec3();
    typename TestFixture::Vec3 dmrp = TestFixture::randVec3();
    typename TestFixture::Vec3 omega = TestFixture::randVec3() / 10.0;
    typename TestFixture::Vec3 domega = TestFixture::randVec3() / 10.0;

    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        ddMRP_float(mrp.data(), dmrp.data(), omega.data(), domega.data(), expectedArray);
    } else {
        ddMRP(mrp.data(), dmrp.data(), omega.data(), domega.data(), expectedArray);
    }

    typename TestFixture::Vec3 expected = Eigen::Map<typename TestFixture::Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), TestFixture::accuracy);
    EXPECT_LT(relativeErrorNorm(ddmrp<T>(mrp, dmrp, omega, domega), expected), tolerance);
}

TYPED_TEST(RepresentationDerivativesTest, ddmrpToOmega) {
    using T = TypeParam;
    typename TestFixture::Vec3 mrp = TestFixture::randVec3();
    typename TestFixture::Vec3 dmrp = TestFixture::randVec3() / 10.0;
    typename TestFixture::Vec3 ddmrp = TestFixture::randVec3() / 100.0;

    T expectedArray[3] = {};
    if constexpr (std::is_same_v<T, float>) {
        ddMRP2dOmega_float(mrp.data(), dmrp.data(), ddmrp.data(), expectedArray);
    } else {
        ddMRP2dOmega(mrp.data(), dmrp.data(), ddmrp.data(), expectedArray);
    }

    typename TestFixture::Vec3 expected = Eigen::Map<typename TestFixture::Vec3>(expectedArray);
    T const tolerance = std::max(rotationParameterTolerance(expected), TestFixture::accuracy);
    EXPECT_LT(relativeErrorNorm(ddmrpTodOmega<T>(mrp, dmrp, ddmrp), expected), tolerance);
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

    T const tolerance = std::max(rotationParameterTolerance(cReference), TestFixture::accuracy);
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

    T const tolerance = std::max(rotationParameterTolerance(cReference), TestFixture::accuracy);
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

    T const tolerance = rotationParameterTolerance(dcmMrp);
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

TYPED_TEST(RepresentationDerivativesTest, rotationMatrix) {
    using T = TypeParam;
    T expectedArray[3][3] = {};

    for (int axis = 1; axis <= 3; ++axis) {
        T angle = TestFixture::dist(TestFixture::generator);
        if constexpr (std::is_same_v<T, float>) {
            Mi_float(angle, axis, expectedArray);
        } else {
            Mi(angle, axis, expectedArray);
        }

        Eigen::Matrix<T, 3, 3> expected = cArray33ToEigenMatrix33(expectedArray);
        T const tolerance = std::max(rotationParameterTolerance(expected), TestFixture::accuracy);
        EXPECT_LT(relativeErrorNorm(rotationMatrix<T>(angle, axis), expected), tolerance);
    }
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

    T const tolerance = std::max({rotationParameterTolerance(vector),
                                  rotationParameterTolerance(testVector),
                                  rotationParameterTolerance(cReference),
                                  TestFixture::accuracy});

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

TEST(ConditioningNearIdentity, SubPrvSmallRelativeRotation) {
    double const phi = 1.0;  // O(1) inputs, tiny relative rotation -> realPart -> 1
    for (double eps : {1e-2, 1e-4, 1e-6, 1e-8}) {
        Eigen::Vector3d const a = phi * kCondAxis;
        Eigen::Vector3d const b = (phi - eps) * kCondAxis;
        Eigen::Vector3d const expected = eps * kCondAxis;
        EXPECT_LT(relativeErrorNorm(subPrv<double>(a, b), expected), kCondTol) << "eps=" << eps;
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

TEST(DomainRobustness, SubPrvIdenticalRotations) {
    // Relative rotation of identical PRVs is identity: must be a finite zero, not 0/0.
    Eigen::Vector3d const a(0.3, -0.4, 0.5);
    Eigen::Vector3d const result = subPrv<double>(a, a);
    EXPECT_TRUE(result.allFinite());
    EXPECT_LT(result.norm(), 1e-9);
}

// ---------------------------------------------------------------------------
// Euler-321 extraction approaching the +-90 deg pitch singularity. The atan2 pitch
// stays finite and accurate where asin(sin) is ill-conditioned / can NaN on a
// rounded-past-1 argument.
// ---------------------------------------------------------------------------
TEST(Euler321NearGimbalLock, ExtractionAccurateApproachingNinety) {
    double const yaw = 0.3;
    double const roll = -0.2;
    for (double pitchDeg : {89.0, 89.9, 89.99}) {
        double const pitch = pitchDeg * std::numbers::pi / 180.0;
        Eigen::Vector3d const eIn(yaw, pitch, roll);
        Eigen::Vector4d const ep = eulerAngles321ToEp<double>(eIn);
        Eigen::Vector3d const eFromEp = epToEulerAngles321<double>(ep);
        Eigen::Vector3d const eFromDcm = dcmToEulerAngles321<double>(epToDcm<double>(ep));
        EXPECT_TRUE(eFromEp.allFinite());
        EXPECT_TRUE(eFromDcm.allFinite());
        EXPECT_LT(relativeErrorNorm(eFromEp, eIn), 1e-9) << "epToEuler pitch=" << pitchDeg;
        EXPECT_LT(relativeErrorNorm(eFromDcm, eIn), 1e-9) << "dcmToEuler pitch=" << pitchDeg;
    }
}

TEST(Euler321NearGimbalLock, ExactNinetyStaysFinite) {
    // sin(pitch) can round just above 1: asin -> NaN, atan2 -> finite pi/2. At exact gimbal
    // lock only the pitch is uniquely recoverable (yaw/roll couple), so only pitch is checked.
    double const pitch = std::numbers::pi / 2.0;
    Eigen::Vector3d const eIn(0.3, pitch, -0.2);
    Eigen::Vector4d const ep = eulerAngles321ToEp<double>(eIn);
    Eigen::Vector3d const eFromEp = epToEulerAngles321<double>(ep);
    Eigen::Vector3d const eFromDcm = dcmToEulerAngles321<double>(epToDcm<double>(ep));
    EXPECT_TRUE(eFromEp.allFinite());
    EXPECT_TRUE(eFromDcm.allFinite());
    EXPECT_NEAR(eFromEp(1), pitch, 1e-9);
    EXPECT_NEAR(eFromDcm(1), pitch, 1e-9);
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

TEST(CCppParityNearIdentity, SubPrvNearIdentity) {
    double const phi = 1.0;
    double const eps = 1e-7;
    Eigen::Vector3d a = phi * kCondAxis;
    Eigen::Vector3d b = (phi - eps) * kCondAxis;
    double cRef[3] = {};
    subPRV(a.data(), b.data(), cRef);
    EXPECT_LT(relativeErrorNorm(subPrv<double>(a, b), Eigen::Map<Eigen::Vector3d>(cRef)), 1e-12);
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

TEST(CCppParityNearIdentity, Euler321NearGimbal) {
    double const pitch = 89.99 * std::numbers::pi / 180.0;
    Eigen::Vector3d const eIn(0.3, pitch, -0.2);
    Eigen::Matrix3d const dcm = epToDcm<double>(eulerAngles321ToEp<double>(eIn));
    double cArr[3][3];
    eigenMatrix3ToCArray(dcm, cArr);
    double cRef[3] = {};
    C2Euler321(cArr, cRef);
    EXPECT_LT(relativeErrorNorm(dcmToEulerAngles321<double>(dcm), Eigen::Map<Eigen::Vector3d>(cRef)), 1e-10);
}
