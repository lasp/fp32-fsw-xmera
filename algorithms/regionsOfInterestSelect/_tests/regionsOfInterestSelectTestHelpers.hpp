#ifndef TEST_REGIONSOFINTERESTSELECT_H
#define TEST_REGIONSOFINTERESTSELECT_H

#include "regionsOfInterestSelectAlgorithm.h"
#include "utilities/fsw/freestandingInvalidArgument.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <vector>

// ---------------------------------------------------------------------------
// Reference implementation
// ---------------------------------------------------------------------------
//
// Independently reimplements RegionsOfInterestSelectAlgorithm::update() with std::vector and double
// math, sharing no code with the algorithm under test.
//
// Exact-match callers must:
//  - avoid a pixel-count tie for the largest windowed region (the algorithm's sort is not stable),
//  - keep maxSeparation below 4756, where the algorithm's float region size can differ from double by 1 px,
//  - keep pixel counts and coordinates small enough that the int32 barycenter sums do not overflow.

struct RefRegionsOfInterestSelectParams {
    int32_t maxSeparation;
    int32_t minDetection;
    Eigen::Vector2i imageSize;
    Eigen::Vector2i windowCenter;
    Eigen::Vector2i windowSize;
};

inline RegionOfInterest referenceRegionsOfInterestSelect(
    const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions,
    const RefRegionsOfInterestSelectParams& p) {
    // Window corners; a zero center or size component selects the full image
    int64_t centerX = p.windowCenter.x();
    int64_t centerY = p.windowCenter.y();
    int64_t width = p.windowSize.x();
    int64_t height = p.windowSize.y();
    if ((centerX == 0 && centerY == 0) || width == 0 || height == 0) {
        width = p.imageSize.x();
        height = p.imageSize.y();
        centerX = width / 2;
        centerY = height / 2;
    }
    const int64_t left = centerX - width / 2;
    const int64_t right = centerX + width / 2;
    const int64_t top = centerY - height / 2;
    const int64_t bottom = centerY + height / 2;

    // Keep regions whose center of brightness is strictly inside the window
    std::vector<RegionOfInterest> windowed;
    for (const auto& region : regions) {
        const int64_t x = region.centerOfBrightness.x();
        const int64_t y = region.centerOfBrightness.y();
        if (left < x && x < right && top < y && y < bottom) {
            windowed.push_back(region);
        }
    }
    std::stable_sort(windowed.begin(), windowed.end(), [](const RegionOfInterest& a, const RegionOfInterest& b) {
        return a.numberOfPixels > b.numberOfPixels;
    });

    // Valid regions exceed the detection threshold
    std::vector<RegionOfInterest> valid;
    std::copy_if(windowed.begin(), windowed.end(), std::back_inserter(valid), [&p](const RegionOfInterest& r) {
        return r.numberOfPixels > p.minDetection;
    });
    if (valid.empty()) {
        return RegionOfInterest{};
    }

    // Pixel-weighted barycenter, truncated like C++ integer division
    int64_t totalPixels = 0;
    int64_t sumX = 0;
    int64_t sumY = 0;
    for (const auto& r : valid) {
        totalPixels += r.numberOfPixels;
        sumX += static_cast<int64_t>(r.numberOfPixels) * r.centerOfBrightness.x();
        sumY += static_cast<int64_t>(r.numberOfPixels) * r.centerOfBrightness.y();
    }
    const Eigen::Vector2i barycenter(static_cast<int32_t>(sumX / totalPixels),
                                     static_cast<int32_t>(sumY / totalPixels));

    // Merge when at least two valid regions lie within maxSeparation of the barycenter
    const auto closeCount = std::count_if(valid.begin(), valid.end(), [&](const RegionOfInterest& r) {
        const double dx = r.centerOfBrightness.x() - barycenter.x();
        const double dy = r.centerOfBrightness.y() - barycenter.y();
        return std::hypot(dx, dy) < p.maxSeparation;
    });

    RegionOfInterest out{};
    if (closeCount < 2) {
        out = windowed.front();
    } else {
        out.centerOfBrightness = barycenter;
        out.regionCenter = barycenter;
        out.numberOfPixels = static_cast<int>(totalPixels);
    }
    const auto sizePx = static_cast<int32_t>(std::floor(p.maxSeparation / std::sqrt(2.0)));
    out.regionSize = Eigen::Vector2i(sizePx, sizePx);
    return out;
}

// ---------------------------------------------------------------------------
// Regression test helper
// ---------------------------------------------------------------------------

/*! @brief Builds a region whose region center is offset from its center of brightness, so the two are
 *  distinguishable in the output */
inline RegionOfInterest makeRegion(int pixels, int32_t cobX, int32_t cobY, double timeTag = 1.0) {
    RegionOfInterest region{};
    region.timeTag = timeTag;
    region.centerOfBrightness << cobX, cobY;
    region.regionCenter << cobX + 1, cobY - 1;
    region.regionSize << 10, 10;
    region.numberOfPixels = pixels;
    return region;
}

// Drive the algorithm and compare every output field to the independent reference
inline void testRegionsOfInterestSelect(const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions,
                                        const RefRegionsOfInterestSelectParams& p) {
    const RegionsOfInterestSelectConfig cfg = RegionsOfInterestSelectConfig::create(
        p.maxSeparation, p.minDetection, p.imageSize, p.windowCenter, p.windowSize);
    const RegionsOfInterestSelectAlgorithm alg{cfg};

    RegionOfInterest out{};
    EXPECT_NO_THROW(out = alg.update(regions));
    const RegionOfInterest ref = referenceRegionsOfInterestSelect(regions, p);

    EXPECT_EQ(out.timeTag, ref.timeTag);
    EXPECT_EQ(out.regionCenter, ref.regionCenter);
    EXPECT_EQ(out.regionSize, ref.regionSize);
    EXPECT_EQ(out.centerOfBrightness, ref.centerOfBrightness);
    EXPECT_EQ(out.numberOfPixels, ref.numberOfPixels);
}

// ---------------------------------------------------------------------------
// Config validation helper
// ---------------------------------------------------------------------------

inline void testRegionsOfInterestSelectSetup() {
    using V = Eigen::Vector2i;
    const V image(1'024, 768);

    // Valid: defaults, zero threshold, full-image sentinels, window touching the image edges
    EXPECT_NO_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V::Zero(), V::Zero()));
    EXPECT_NO_THROW((void)RegionsOfInterestSelectConfig::create(1, 0, image, V::Zero(), V::Zero()));
    EXPECT_NO_THROW((void)RegionsOfInterestSelectConfig::create(1, 0, image, V(512, 384), V(0, 300)));
    EXPECT_NO_THROW((void)RegionsOfInterestSelectConfig::create(1, 0, image, V(512, 384), V(1'024, 768)));

    // Invalid scalars and image size
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(0, 2, image, V::Zero(), V::Zero()), fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(-1, 2, image, V::Zero(), V::Zero()),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, -1, image, V::Zero(), V::Zero()),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, V(0, 768), V::Zero(), V::Zero()),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, V(1'024, -1), V::Zero(), V::Zero()),
                 fsw::invalid_argument);

    // Invalid window: negative components, or extending past any image edge
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(-1, 384), V(10, 10)),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(512, 384), V(-10, 10)),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(512, 384), V(1'026, 768)),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(512, 384), V(1'024, 770)),
                 fsw::invalid_argument);

    // Invalid window extending past exactly one edge
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(50, 384), V(200, 300)),
                 fsw::invalid_argument);  // left
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(512, 50), V(400, 200)),
                 fsw::invalid_argument);  // top
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(900, 384), V(400, 300)),
                 fsw::invalid_argument);  // right
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(512, 700), V(400, 300)),
                 fsw::invalid_argument);  // bottom

    // Round trip
    const RegionsOfInterestSelectConfig cfg =
        RegionsOfInterestSelectConfig::create(250, 7, image, V(400, 300), V(200, 100));
    EXPECT_EQ(cfg.getMaxRoiSeparation(), 250);
    EXPECT_EQ(cfg.getMinimumDetectionSize(), 7);
    EXPECT_EQ(cfg.getImageSize(), image);
    EXPECT_EQ(cfg.getWindowCenter(), V(400, 300));
    EXPECT_EQ(cfg.getWindowSize(), V(200, 100));
}

#endif  // TEST_REGIONSOFINTERESTSELECT_H
