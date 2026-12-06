// Property-based fuzz tests for SunlineFilterAlgorithm. Each FUZZ_TEST drives one
// of the property helpers in sunlineFilterTestHelpers.hpp over randomized inputs;
// the helpers guard unusable samples with an early return so the harness drops
// them silently.

#include "sunlineFilterTestHelpers.hpp"
#include "utilities/testUtilities/eigenFuzzDomains.hpp"
#include <fuzztest/fuzztest.h>

#include <Eigen/Core>
#include <limits>

namespace {

using filtering::sunlineFilter::MaxCss;
using filtering::sunlineFilter::Vector7;

// A measurement value that is either bounded-finite (the normal case) or one of the non-finite
// specials. It deliberately excludes absurd-magnitude finite values (e.g. 1e308): the filter only
// guarantees that *non-finite* inputs are skipped, not that arbitrarily large finite measurements
// avoid overflow.
inline auto boundedOrNonFinite() {
    return fuzztest::OneOf(fuzztest::InRange(-2.0F, 2.0F),
                           fuzztest::ElementOf<float>({std::numeric_limits<float>::quiet_NaN(),
                                                       std::numeric_limits<float>::infinity(),
                                                       -std::numeric_limits<float>::infinity()}));
}

// Thin free-function wrappers so FUZZ_TEST references an unqualified name (the property
// helpers themselves live in namespace filtering::sunlineFilter).
inline void fuzzUpdateKeepsStateValidAndBounded(Eigen::Vector3f rawRHat_SB_B,
                                                Eigen::Vector3f omega,
                                                float bias,
                                                Vector7 covDiag,
                                                Eigen::Vector<float, MaxCss> cssCos,
                                                Eigen::Vector3f rate,
                                                float dt) {
    filtering::sunlineFilter::propertyUpdateKeepsStateValidAndBounded(
        rawRHat_SB_B, omega, bias, covDiag, cssCos, rate, dt);
}

inline void fuzzArbitraryMeasurementsPreserveState(Eigen::Vector3f rawRHat_SB_B,
                                                   Eigen::Vector3f omega,
                                                   float bias,
                                                   Vector7 covDiag,
                                                   Eigen::Vector<float, MaxCss> cssCos,
                                                   Eigen::Vector3f rate,
                                                   float dt) {
    filtering::sunlineFilter::propertyArbitraryMeasurementsPreserveState(
        rawRHat_SB_B, omega, bias, covDiag, cssCos, rate, dt);
}

inline void fuzzRateMeasurementDoesNotIncreaseCovariance(Eigen::Vector3f rawRHat_SB_B,
                                                         Eigen::Vector3f omega,
                                                         float bias,
                                                         Vector7 covDiag,
                                                         Eigen::Vector3f rate) {
    filtering::sunlineFilter::propertyRateMeasurementDoesNotIncreaseCovariance(
        rawRHat_SB_B, omega, bias, covDiag, rate);
}

inline void fuzzNormalizeHeadingKeepsPredictionAndCovarianceValid(Eigen::Vector3f rawDirection,
                                                                  float length,
                                                                  float bias,
                                                                  Vector7 covDiag,
                                                                  Vector7 correlation) {
    filtering::sunlineFilter::propertyNormalizeHeadingKeepsPredictionAndCovarianceValid(
        rawDirection, length, bias, covDiag, correlation);
}

}  // namespace

// The heading renormalization preserves b * s, returns a unit heading and a valid covariance with no radial heading
// variance, for heading lengths and biases well beyond what one update produces.
FUZZ_TEST(SunlineFilterPropertyFuzz, fuzzNormalizeHeadingKeepsPredictionAndCovarianceValid)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 fuzztest::InRange(0.5F, 1.5F),
                 fuzztest::InRange(-1.5F, 1.5F),
                 xmera::fuzz::EigenVectorOf<float, 7>(fuzztest::InRange(-1.0F, 1.0F)),
                 xmera::fuzz::EigenVectorOf<float, 7>(fuzztest::InRange(-1.0F, 1.0F)));

// Heading direction, body rate, bias, initial-covariance diagonal, CSS cos-values, gyro rate, and
// the propagation time are all finite and bounded. The helper builds a valid config and checks the
// post-update estimate stays finite, unit-norm, bias-bounded, and symmetric.
FUZZ_TEST(SunlineFilterPropertyFuzz, fuzzUpdateKeepsStateValidAndBounded)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 fuzztest::InRange(0.0F, 3.0F),
                 xmera::fuzz::EigenVectorOf<float, 7>(fuzztest::InRange(-1.0F, 1.0F)),
                 xmera::fuzz::EigenVectorOf<float, MaxCss>(fuzztest::InRange(-1.0F, 1.0F)),
                 xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 fuzztest::InRange(0.0F, 100.0F));

// Same finite config inputs, but the CSS cos-values and gyro rate are fully arbitrary (including
// NaN / Inf). A non-finite measurement must be skipped, leaving the estimate finite and unit-norm.
FUZZ_TEST(SunlineFilterPropertyFuzz, fuzzArbitraryMeasurementsPreserveState)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 fuzztest::InRange(0.0F, 3.0F),
                 xmera::fuzz::EigenVectorOf<float, 7>(fuzztest::InRange(-1.0F, 1.0F)),
                 xmera::fuzz::EigenVectorOf<float, MaxCss>(boundedOrNonFinite()),
                 xmera::fuzz::EigenVectorOf<float, 3>(boundedOrNonFinite()),
                 fuzztest::InRange(0.0F, 100.0F));

// A rate measurement folded in with no time propagation never increases the covariance trace.
FUZZ_TEST(SunlineFilterPropertyFuzz, fuzzRateMeasurementDoesNotIncreaseCovariance)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 xmera::fuzz::Vector3fInRange(-1.0F, 1.0F),
                 fuzztest::InRange(0.0F, 3.0F),
                 xmera::fuzz::EigenVectorOf<float, 7>(fuzztest::InRange(-1.0F, 1.0F)),
                 xmera::fuzz::Vector3fInRange(-1.0F, 1.0F));
