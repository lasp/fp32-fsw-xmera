#include "regionsOfInterestPruneTestHelpers.hpp"

#include <fuzztest/fuzztest.h>

// ---------------------------------------------------------------------------
// Fuzz tests
// ---------------------------------------------------------------------------
//
// Frames are built from fuzzed raw arrays (see frameFromRaw): counts in [0, 2] so zeros split the
// arrays into many spans, arbitrary uint32 intensities, tile sizes 1..16 and small lit counts so the
// tile filter both keeps and drops boxes. Arrays are capped at 64 entries to keep iterations fast.
// The reference point (fractional, strictly above the 0 edge) covers the frame and a margin beyond it; alpha covers the
// cost range [-1, 1], distanceScale every positive finite value, distanceExponent [0, MAX_DISTANCE_EXPONENT] (0 turns
// the distance term off), and the cost function is fuzzed both on and bypassed.

namespace {
//! Smallest valid reference coordinate: the first float above the image edge 0.
const float kMinCentralPoint = std::nextafter(0.0F, 1.0F);

void fuzzOutputIsWellFormed(std::vector<uint16_t> rowSums,
                            std::vector<uint16_t> colSums,
                            std::vector<uint32_t> rowIntensities,
                            std::vector<uint32_t> colIntensities,
                            uint32_t regionSize,
                            std::vector<uint32_t> litCounts,
                            float centralPointX,
                            float centralPointY,
                            float alpha,
                            float distanceScale,
                            float distanceExponent,
                            bool bypassCostFunction) {
    const Frame f = frameFromRaw(std::move(rowSums),
                                 std::move(colSums),
                                 std::move(rowIntensities),
                                 std::move(colIntensities),
                                 regionSize,
                                 std::move(litCounts));
    propertyRegionsOfInterestPruneOutputIsWellFormed(
        f, Eigen::Vector2f(centralPointX, centralPointY), alpha, distanceScale, distanceExponent, bypassCostFunction);
}

void fuzzMatchesReference(std::vector<uint16_t> rowSums,
                          std::vector<uint16_t> colSums,
                          std::vector<uint32_t> rowIntensities,
                          std::vector<uint32_t> colIntensities,
                          uint32_t regionSize,
                          std::vector<uint32_t> litCounts,
                          float centralPointX,
                          float centralPointY,
                          float alpha,
                          float distanceScale,
                          float distanceExponent,
                          bool bypassCostFunction) {
    const Frame f = frameFromRaw(std::move(rowSums),
                                 std::move(colSums),
                                 std::move(rowIntensities),
                                 std::move(colIntensities),
                                 regionSize,
                                 std::move(litCounts));
    (void)testRegionsOfInterestPrune(
        f, Eigen::Vector2f(centralPointX, centralPointY), alpha, distanceScale, distanceExponent, bypassCostFunction);
}

auto countsDomain() { return fuzztest::VectorOf(fuzztest::InRange<uint16_t>(0U, 2U)).WithMaxSize(64U); }
auto intensitiesDomain() { return fuzztest::VectorOf(fuzztest::Arbitrary<uint32_t>()).WithMaxSize(64U); }
auto litCountsDomain() { return fuzztest::VectorOf(fuzztest::InRange<uint32_t>(0U, 3U)).WithMaxSize(4096U); }
//! Every value the config accepts: distanceScale above 0 and finite, distanceExponent in [0, MAX_DISTANCE_EXPONENT].
auto distanceScaleDomain() {
    return fuzztest::InRange<float>(std::numeric_limits<float>::min(), std::numeric_limits<float>::max());
}
auto distanceExponentDomain() { return fuzztest::InRange<float>(0.0F, MAX_DISTANCE_EXPONENT); }
}  // namespace

FUZZ_TEST(RegionsOfInterestPruneFuzz, fuzzOutputIsWellFormed)
    .WithDomains(countsDomain(),
                 countsDomain(),
                 intensitiesDomain(),
                 intensitiesDomain(),
                 fuzztest::InRange<uint32_t>(1U, 16U),
                 litCountsDomain(),
                 fuzztest::InRange<float>(kMinCentralPoint, 80.0F),
                 fuzztest::InRange<float>(kMinCentralPoint, 80.0F),
                 fuzztest::InRange<float>(MIN_ALPHA_AREA_PRUNE_SCALING, MAX_ALPHA_AREA_PRUNE_SCALING),
                 distanceScaleDomain(),
                 distanceExponentDomain(),
                 fuzztest::Arbitrary<bool>());

FUZZ_TEST(RegionsOfInterestPruneFuzz, fuzzMatchesReference)
    .WithDomains(countsDomain(),
                 countsDomain(),
                 intensitiesDomain(),
                 intensitiesDomain(),
                 fuzztest::InRange<uint32_t>(1U, 16U),
                 litCountsDomain(),
                 fuzztest::InRange<float>(kMinCentralPoint, 80.0F),
                 fuzztest::InRange<float>(kMinCentralPoint, 80.0F),
                 fuzztest::InRange<float>(MIN_ALPHA_AREA_PRUNE_SCALING, MAX_ALPHA_AREA_PRUNE_SCALING),
                 distanceScaleDomain(),
                 distanceExponentDomain(),
                 fuzztest::Arbitrary<bool>());
