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
// Pixel-count ties keep input order (stable sort), as in the algorithm. Exact-match callers must keep
// maxSeparation below 4756, where the algorithm's float region size can differ from double by 1 px.

struct RefRegionsOfInterestSelectParams {
    int32_t maxSeparation;
    int32_t minDetection;
    Eigen::Vector2i imageSize;
    Eigen::Vector2i windowCorner;
    Eigen::Vector2i windowSize;
};

inline RegionOfInterest referenceRegionsOfInterestSelect(
    const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions,
    const RefRegionsOfInterestSelectParams& p) {
    // Window corners; a zero size component selects the full image
    int64_t left = p.windowCorner.x();
    int64_t top = p.windowCorner.y();
    int64_t width = p.windowSize.x();
    int64_t height = p.windowSize.y();
    if (width == 0 || height == 0) {
        left = 0;
        top = 0;
        width = p.imageSize.x();
        height = p.imageSize.y();
    }
    const int64_t right = left + width;
    const int64_t bottom = top + height;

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
        out.numberOfPixels = static_cast<int>(std::min<int64_t>(totalPixels, INT32_MAX));
    }
    const auto sizePx = static_cast<int32_t>(std::floor(p.maxSeparation / std::sqrt(2.0)));
    out.regionSize = Eigen::Vector2i(sizePx, sizePx);
    // The output region is centered on the center of brightness
    out.regionCorner = out.centerOfBrightness - (out.regionSize / 2);
    return out;
}

// ---------------------------------------------------------------------------
// Regression test helper
// ---------------------------------------------------------------------------

/*! @brief Builds a region whose box center (corner + size / 2) is offset from its center of brightness, so the
 *  test fails if the output keeps the input corner instead of centering the output region on the center of
 *  brightness */
inline RegionOfInterest makeRegion(int pixels, int32_t cobX, int32_t cobY, double timeTag = 1.0) {
    RegionOfInterest region{};
    region.timeTag = timeTag;
    region.centerOfBrightness << cobX, cobY;
    region.regionSize << 10, 10;
    region.regionCorner << cobX + 1 - 5, cobY - 1 - 5;
    region.numberOfPixels = pixels;
    return region;
}

// Drive the algorithm and compare every output field to the independent reference
inline void testRegionsOfInterestSelect(const std::array<RegionOfInterest, MAX_NUMBER_REGIONS>& regions,
                                        const RefRegionsOfInterestSelectParams& p) {
    const RegionsOfInterestSelectConfig cfg = RegionsOfInterestSelectConfig::create(
        p.maxSeparation, p.minDetection, p.imageSize, p.windowCorner, p.windowSize);
    const RegionsOfInterestSelectAlgorithm alg{cfg};

    RegionOfInterest out{};
    EXPECT_NO_THROW(out = alg.update(regions));
    const RegionOfInterest ref = referenceRegionsOfInterestSelect(regions, p);

    EXPECT_EQ(out.timeTag, ref.timeTag);
    EXPECT_EQ(out.regionCorner, ref.regionCorner);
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
    EXPECT_NO_THROW((void)RegionsOfInterestSelectConfig::create(1, 0, image, V::Zero(), V(10, 10)));
    EXPECT_NO_THROW((void)RegionsOfInterestSelectConfig::create(1, 0, image, V::Zero(), V(1'024, 768)));
    EXPECT_NO_THROW((void)RegionsOfInterestSelectConfig::create(1, 0, image, V(1'014, 758), V(10, 10)));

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
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(10, -1), V(10, 10)),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(512, 384), V(-10, 10)),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V::Zero(), V(1'025, 768)),
                 fsw::invalid_argument);
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V::Zero(), V(1'024, 769)),
                 fsw::invalid_argument);

    // Invalid window extending past exactly one edge
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(700, 234), V(400, 300)),
                 fsw::invalid_argument);  // right
    EXPECT_THROW((void)RegionsOfInterestSelectConfig::create(500, 2, image, V(312, 500), V(400, 300)),
                 fsw::invalid_argument);  // bottom

    // Round trip
    const RegionsOfInterestSelectConfig cfg =
        RegionsOfInterestSelectConfig::create(250, 7, image, V(400, 300), V(200, 100));
    EXPECT_EQ(cfg.getMaxRoiSeparation(), 250);
    EXPECT_EQ(cfg.getMinimumDetectionSize(), 7);
    EXPECT_EQ(cfg.getImageSize(), image);
    EXPECT_EQ(cfg.getWindowCorner(), V(400, 300));
    EXPECT_EQ(cfg.getWindowSize(), V(200, 100));
}

#endif  // TEST_REGIONSOFINTERESTSELECT_H
