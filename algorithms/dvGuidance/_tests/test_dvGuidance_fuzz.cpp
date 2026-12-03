#include "dvGuidanceTestHelpers.hpp"
#include "utilities/testUtilities/eigenFuzzDomains.hpp"

#include <fuzztest/fuzztest.h>

namespace {

/// Fuzzes the configuration inputs across the full domain. The fuzzed secondary direction secondaryRaw_N is
/// normalized to the unit secondaryDirection_N that create() requires. Configurations that create() rejects
/// (zero-norm requestedDv_N, secondaryDirection_N (anti)parallel to it) are skipped; the rejection itself is covered by
/// explicit edge tests. testDvGuidanceRegression compares against the double-precision reference at
/// 1e-4 tolerance.
void fuzzDvGuidance(const Eigen::Vector3f& requestedDv_N, const Eigen::Vector3f& secondaryRaw_N) {
    const Eigen::Vector3f secondaryDirection_N = secondaryRaw_N.stableNormalized();
    if (!DvGuidanceConfig::isValidRequestedDv(requestedDv_N) ||
        !DvGuidanceConfig::isValidSecondaryDirection(requestedDv_N, secondaryDirection_N)) {
        return;
    }
    testDvGuidanceRegression(requestedDv_N, secondaryDirection_N);
}

void fuzzPropertyOutputIsFinite(const Eigen::Vector3f& requestedDv_N, const Eigen::Vector3f& secondaryRaw_N) {
    const Eigen::Vector3f secondaryDirection_N = secondaryRaw_N.stableNormalized();
    if (!DvGuidanceConfig::isValidRequestedDv(requestedDv_N) ||
        !DvGuidanceConfig::isValidSecondaryDirection(requestedDv_N, secondaryDirection_N)) {
        return;
    }
    propertyOutputIsFinite(requestedDv_N, secondaryDirection_N);
}

void fuzzPropertySigmaNormBounded(const Eigen::Vector3f& requestedDv_N, const Eigen::Vector3f& secondaryRaw_N) {
    const Eigen::Vector3f secondaryDirection_N = secondaryRaw_N.stableNormalized();
    if (!DvGuidanceConfig::isValidRequestedDv(requestedDv_N) ||
        !DvGuidanceConfig::isValidSecondaryDirection(requestedDv_N, secondaryDirection_N)) {
        return;
    }
    propertySigmaNormBounded(requestedDv_N, secondaryDirection_N);
}

void fuzzPropertyFirstAxisAlignedWithDeltaV(const Eigen::Vector3f& requestedDv_N,
                                            const Eigen::Vector3f& secondaryRaw_N) {
    const Eigen::Vector3f secondaryDirection_N = secondaryRaw_N.stableNormalized();
    if (!DvGuidanceConfig::isValidRequestedDv(requestedDv_N) ||
        !DvGuidanceConfig::isValidSecondaryDirection(requestedDv_N, secondaryDirection_N)) {
        return;
    }
    propertyFirstAxisAlignedWithDeltaV(requestedDv_N, secondaryDirection_N);
}

void fuzzPropertySecondAxisTowardSecondaryDirection(const Eigen::Vector3f& requestedDv_N,
                                                    const Eigen::Vector3f& secondaryRaw_N) {
    const Eigen::Vector3f secondaryDirection_N = secondaryRaw_N.stableNormalized();
    if (!DvGuidanceConfig::isValidRequestedDv(requestedDv_N) ||
        !DvGuidanceConfig::isValidSecondaryDirection(requestedDv_N, secondaryDirection_N)) {
        return;
    }
    propertySecondAxisTowardSecondaryDirection(requestedDv_N, secondaryDirection_N);
}

}  // namespace

FUZZ_TEST(DvGuidancePropertyFuzz, fuzzPropertyOutputIsFinite)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0e4F, 1.0e4F), xmera::fuzz::Vector3fInRange(-1.0F, 1.0F));

FUZZ_TEST(DvGuidancePropertyFuzz, fuzzPropertySigmaNormBounded)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0e4F, 1.0e4F), xmera::fuzz::Vector3fInRange(-1.0F, 1.0F));

FUZZ_TEST(DvGuidancePropertyFuzz, fuzzPropertyFirstAxisAlignedWithDeltaV)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0e4F, 1.0e4F), xmera::fuzz::Vector3fInRange(-1.0F, 1.0F));

FUZZ_TEST(DvGuidancePropertyFuzz, fuzzPropertySecondAxisTowardSecondaryDirection)
    .WithDomains(xmera::fuzz::Vector3fInRange(-1.0e4F, 1.0e4F), xmera::fuzz::Vector3fInRange(-1.0F, 1.0F));

FUZZ_TEST(DvGuidanceFuzz, fuzzDvGuidance)
    .WithDomains(
        // requestedDv_N [m/s]: realistic delta-V envelope, unfiltered so near-/zero-norm inputs reach the
        // config validation.
        xmera::fuzz::Vector3fInRange(-1.0e4F, 1.0e4F),
        // secondaryRaw_N: normalized to secondaryDirection_N before use. Unfiltered so (anti)parallel-to-requestedDv_N
        // directions reach the config validation.
        xmera::fuzz::Vector3fInRange(-1.0F, 1.0F));
