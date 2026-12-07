#include "regionsOfInterestSelectTestHelpers.hpp"

#include <fuzztest/fuzztest.h>

#include <array>
#include <cstdint>

// ---------------------------------------------------------------------------
// Scenario builder
// ---------------------------------------------------------------------------
//
// The window is derived from fractions of the image in 1/FUZZ_FRACTION_SCALE steps, so every fuzzed
// config is valid by construction: width = image * widthFraction / FUZZ_FRACTION_SCALE, and the center
// is placed so the window stays inside the image. The scale equals the largest image size, so every
// window size and position is reachable at 1 px resolution. A zero width or height selects the
// full-image window.

constexpr int32_t FUZZ_MIN_IMAGE_SIZE = 64;
constexpr int32_t FUZZ_MAX_IMAGE_SIZE = 4'096;
constexpr int32_t FUZZ_MAX_SEPARATION = 4'755;  // Float region size matches double below 4756
constexpr int32_t FUZZ_MAX_MIN_DETECTION = 100;
constexpr int32_t FUZZ_FRACTION_SCALE = FUZZ_MAX_IMAGE_SIZE;  // Window fractions are in 1/4096 steps

struct FuzzScenario {
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regions{};
    RefRegionsOfInterestSelectParams params{};
};

inline int32_t windowCenterFor(int32_t imageSize, int32_t windowSize, int32_t centerFraction) {
    const int32_t half = windowSize / 2;
    return half +
           static_cast<int32_t>(static_cast<int64_t>(imageSize - 2 * half) * centerFraction / FUZZ_FRACTION_SCALE);
}

inline FuzzScenario makeScenario(int32_t maxSeparation,
                                 int32_t minDetection,
                                 int32_t imageWidth,
                                 int32_t imageHeight,
                                 int32_t widthFraction,
                                 int32_t heightFraction,
                                 int32_t centerXFraction,
                                 int32_t centerYFraction,
                                 const std::array<int32_t, MAX_NUMBER_REGIONS>& pixels,
                                 const std::array<int32_t, MAX_NUMBER_REGIONS>& xs,
                                 const std::array<int32_t, MAX_NUMBER_REGIONS>& ys) {
    FuzzScenario scenario{};
    const int32_t windowWidth =
        static_cast<int32_t>(static_cast<int64_t>(imageWidth) * widthFraction / FUZZ_FRACTION_SCALE);
    const int32_t windowHeight =
        static_cast<int32_t>(static_cast<int64_t>(imageHeight) * heightFraction / FUZZ_FRACTION_SCALE);
    scenario.params = {maxSeparation,
                       minDetection,
                       Eigen::Vector2i(imageWidth, imageHeight),
                       Eigen::Vector2i(windowCenterFor(imageWidth, windowWidth, centerXFraction),
                                       windowCenterFor(imageHeight, windowHeight, centerYFraction)),
                       Eigen::Vector2i(windowWidth, windowHeight)};
    for (size_t i = 0; i < MAX_NUMBER_REGIONS; ++i) {
        // Distinct time tags make a passed-through region identifiable in the output
        scenario.regions.at(i) = makeRegion(pixels.at(i), xs.at(i), ys.at(i), 1.0 + static_cast<double>(i));
    }
    return scenario;
}

inline RegionsOfInterestSelectAlgorithm makeAlgorithm(const RefRegionsOfInterestSelectParams& p) {
    return RegionsOfInterestSelectAlgorithm{RegionsOfInterestSelectConfig::create(
        p.maxSeparation, p.minDetection, p.imageSize, p.windowCenter, p.windowSize)};
}

// ---------------------------------------------------------------------------
// Differential fuzz test against the reference implementation
// ---------------------------------------------------------------------------

void fuzzMatchesReference(int32_t maxSeparation,
                          int32_t minDetection,
                          int32_t imageWidth,
                          int32_t imageHeight,
                          int32_t widthFraction,
                          int32_t heightFraction,
                          int32_t centerXFraction,
                          int32_t centerYFraction,
                          const std::array<int32_t, MAX_NUMBER_REGIONS>& pixels,
                          const std::array<int32_t, MAX_NUMBER_REGIONS>& xs,
                          const std::array<int32_t, MAX_NUMBER_REGIONS>& ys) {
    const FuzzScenario s = makeScenario(maxSeparation,
                                        minDetection,
                                        imageWidth,
                                        imageHeight,
                                        widthFraction,
                                        heightFraction,
                                        centerXFraction,
                                        centerYFraction,
                                        pixels,
                                        xs,
                                        ys);
    testRegionsOfInterestSelect(s.regions, s.params);
}

// ---------------------------------------------------------------------------
// Property fuzz test
// ---------------------------------------------------------------------------

void fuzzOutputInvariants(int32_t maxSeparation,
                          int32_t minDetection,
                          int32_t imageWidth,
                          int32_t imageHeight,
                          int32_t widthFraction,
                          int32_t heightFraction,
                          int32_t centerXFraction,
                          int32_t centerYFraction,
                          const std::array<int32_t, MAX_NUMBER_REGIONS>& pixels,
                          const std::array<int32_t, MAX_NUMBER_REGIONS>& xs,
                          const std::array<int32_t, MAX_NUMBER_REGIONS>& ys) {
    const FuzzScenario s = makeScenario(maxSeparation,
                                        minDetection,
                                        imageWidth,
                                        imageHeight,
                                        widthFraction,
                                        heightFraction,
                                        centerXFraction,
                                        centerYFraction,
                                        pixels,
                                        xs,
                                        ys);
    const RegionOfInterest out = makeAlgorithm(s.params).update(s.regions);

    // Empty output is all zeros
    if (out.numberOfPixels == 0) {
        EXPECT_EQ(out.timeTag, 0.0);
        EXPECT_TRUE(out.centerOfBrightness.isZero());
        EXPECT_TRUE(out.regionCorner.isZero());
        EXPECT_TRUE(out.regionSize.isZero());
        return;
    }

    // Window corners (exclusive); a zero center or size component selects the full image
    const RefRegionsOfInterestSelectParams& p = s.params;
    const bool fullImage = p.windowCenter.isZero() || p.windowSize.x() == 0 || p.windowSize.y() == 0;
    const Eigen::Vector2i size = fullImage ? p.imageSize : p.windowSize;
    const Eigen::Vector2i center = fullImage ? Eigen::Vector2i(p.imageSize / 2) : p.windowCenter;
    const Eigen::Vector2i topLeft = center - size / 2;
    const Eigen::Vector2i bottomRight = center + size / 2;

    // Non-empty output lies strictly inside the window
    EXPECT_GT(out.centerOfBrightness.x(), topLeft.x());
    EXPECT_GT(out.centerOfBrightness.y(), topLeft.y());
    EXPECT_LT(out.centerOfBrightness.x(), bottomRight.x());
    EXPECT_LT(out.centerOfBrightness.y(), bottomRight.y());

    // Pixel count never exceeds the total of the valid inputs
    int64_t validPixels = 0;
    for (const auto& region : s.regions) {
        if (region.numberOfPixels > minDetection) {
            validPixels += region.numberOfPixels;
        }
    }
    EXPECT_GT(out.numberOfPixels, minDetection);
    EXPECT_LE(out.numberOfPixels, validPixels);

    // Region size is floor(maxSeparation / sqrt(2)): the largest n with 2 n^2 <= maxSeparation^2
    const int64_t n = out.regionSize.x();
    const int64_t sepSquared = static_cast<int64_t>(maxSeparation) * maxSeparation;
    EXPECT_EQ(out.regionSize.x(), out.regionSize.y());
    EXPECT_LE(2 * n * n, sepSquared);
    EXPECT_GT(2 * (n + 1) * (n + 1), sepSquared);

    // Output region is centered on its center of brightness
    EXPECT_EQ(out.regionCorner, out.centerOfBrightness - (out.regionSize / 2));

    // Output is either one input region passed through, or a merge at the barycenter (zero time tag)
    const bool merged = out.timeTag == 0.0;
    bool passedThrough = false;
    for (const auto& region : s.regions) {
        passedThrough =
            passedThrough || (out.timeTag == region.timeTag && out.centerOfBrightness == region.centerOfBrightness &&
                              out.numberOfPixels == region.numberOfPixels);
    }
    EXPECT_TRUE(merged || passedThrough);
}

// ---------------------------------------------------------------------------
// Domains
// ---------------------------------------------------------------------------
//
// Coordinates extend past the largest image (including negatives) so regions outside the window and
// image are exercised. Pixel counts cover the full int range to exercise the int64 barycenter sums.

FUZZ_TEST(RegionsOfInterestSelectFuzz, fuzzMatchesReference)
    .WithDomains(fuzztest::InRange(1, FUZZ_MAX_SEPARATION),                               // maxSeparation
                 fuzztest::InRange(0, FUZZ_MAX_MIN_DETECTION),                            // minDetection
                 fuzztest::InRange(FUZZ_MIN_IMAGE_SIZE, FUZZ_MAX_IMAGE_SIZE),             // imageWidth
                 fuzztest::InRange(FUZZ_MIN_IMAGE_SIZE, FUZZ_MAX_IMAGE_SIZE),             // imageHeight
                 fuzztest::InRange(0, FUZZ_FRACTION_SCALE),                               // widthFraction
                 fuzztest::InRange(0, FUZZ_FRACTION_SCALE),                               // heightFraction
                 fuzztest::InRange(0, FUZZ_FRACTION_SCALE),                               // centerXFraction
                 fuzztest::InRange(0, FUZZ_FRACTION_SCALE),                               // centerYFraction
                 fuzztest::ArrayOf<MAX_NUMBER_REGIONS>(fuzztest::InRange(0, INT32_MAX)),  // pixels
                 fuzztest::ArrayOf<MAX_NUMBER_REGIONS>(fuzztest::InRange(-100, FUZZ_MAX_IMAGE_SIZE + 100)),   // xs
                 fuzztest::ArrayOf<MAX_NUMBER_REGIONS>(fuzztest::InRange(-100, FUZZ_MAX_IMAGE_SIZE + 100)));  // ys

FUZZ_TEST(RegionsOfInterestSelectFuzz, fuzzOutputInvariants)
    .WithDomains(fuzztest::InRange(1, FUZZ_MAX_SEPARATION),                               // maxSeparation
                 fuzztest::InRange(0, FUZZ_MAX_MIN_DETECTION),                            // minDetection
                 fuzztest::InRange(FUZZ_MIN_IMAGE_SIZE, FUZZ_MAX_IMAGE_SIZE),             // imageWidth
                 fuzztest::InRange(FUZZ_MIN_IMAGE_SIZE, FUZZ_MAX_IMAGE_SIZE),             // imageHeight
                 fuzztest::InRange(0, FUZZ_FRACTION_SCALE),                               // widthFraction
                 fuzztest::InRange(0, FUZZ_FRACTION_SCALE),                               // heightFraction
                 fuzztest::InRange(0, FUZZ_FRACTION_SCALE),                               // centerXFraction
                 fuzztest::InRange(0, FUZZ_FRACTION_SCALE),                               // centerYFraction
                 fuzztest::ArrayOf<MAX_NUMBER_REGIONS>(fuzztest::InRange(0, INT32_MAX)),  // pixels
                 fuzztest::ArrayOf<MAX_NUMBER_REGIONS>(fuzztest::InRange(-100, FUZZ_MAX_IMAGE_SIZE + 100)),   // xs
                 fuzztest::ArrayOf<MAX_NUMBER_REGIONS>(fuzztest::InRange(-100, FUZZ_MAX_IMAGE_SIZE + 100)));  // ys
