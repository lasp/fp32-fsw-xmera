#include "attRefCorrectionTestHelpers.hpp"
#include "utilities/testUtilities/eigenFuzzDomains.hpp"
#include <fuzztest/fuzztest.h>

FUZZ_TEST(AttRefCorrectionAlgorithmFuzz, runRegressionCase)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1e3F, 1e3F),   // sigma_RR0
                 fuzztest::Arbitrary<bool>(),                 // transposed
                 xmera::fuzz::Vector3fInRange(-1e3F, 1e3F),   // sigma_R0N
                 xmera::fuzz::Vector3fInRange(-1e1F, 1e1F),   // omega_R0N_N [rad/s]
                 xmera::fuzz::Vector3fInRange(-1e1F, 1e1F));  // domega_R0N_N [rad/s^2]

FUZZ_TEST(AttRefCorrectionPropertyFuzz, propertySigmaRNNormLessOrEqualToOne)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1e6F, 1e6F),   // sigma_RR0
                 fuzztest::Arbitrary<bool>(),                 // transposed
                 xmera::fuzz::Vector3fInRange(-1e6F, 1e6F));  // sigma_R0N

FUZZ_TEST(AttRefCorrectionPropertyFuzz, propertyTransposedUndoesDirect)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1e3F, 1e3F),   // sigma_RR0
                 xmera::fuzz::Vector3fInRange(-1e3F, 1e3F));  // sigma_R0N

FUZZ_TEST(AttRefCorrectionPropertyFuzz, propertyTransposedEqualsDirectOfNegatedSigma)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1e3F, 1e3F),   // sigma_RR0
                 xmera::fuzz::Vector3fInRange(-1e3F, 1e3F));  // sigma_R0N
