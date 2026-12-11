#ifndef TEST_REGIONSOFINTERESTPRUNE_H
#define TEST_REGIONSOFINTERESTPRUNE_H

#include "regionsOfInterestPruneAlgorithm.h"
#include "utilities/fsw/freestandingInvalidArgument.h"

#include <gtest/gtest.h>
#include <math.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

// ---------------------------------------------------------------------------
// Test frames
// ---------------------------------------------------------------------------
//
// A Frame holds everything update() consumes for one image: per-row/col above-threshold counts and
// intensities, and the bin grid of per-tile lit counts. makeFrame() builds all of them consistently
// from a list of rectangular objects, so tests describe scenes ("two objects on a diagonal") rather
// than hand-written arrays. Tests that need inconsistent inputs (e.g. a broken grid) edit the fields.

//! A rectangular above-threshold object: every pixel in it is lit with blurred value `value`.
struct TestObject {
    uint32_t row{};
    uint32_t col{};
    uint32_t height{};
    uint32_t width{};
    uint32_t value{};
};

struct Frame {
    uint32_t numRows{};
    uint32_t numCols{};
    std::vector<uint16_t> rowSums;
    std::vector<uint16_t> colSums;
    std::vector<uint32_t> rowIntensities;
    std::vector<uint32_t> colIntensities;
    uint32_t regionSize{};
    uint32_t numRegionRows{};
    uint32_t numRegionCols{};
    std::vector<uint32_t> litCounts;  //!< row-major, numRegionRows * numRegionCols entries

    RoiBinGrid binGrid() const {
        return RoiBinGrid{.regionSize = regionSize,
                          .numRegionRows = numRegionRows,
                          .numRegionCols = numRegionCols,
                          .litCounts = std::span<const uint32_t>(litCounts.data(), litCounts.size())};
    }
};

//! Build a frame of numRows x numCols pixels with the given objects (later objects overwrite earlier ones
//! where they overlap) and a bin grid of regionSize-pixel tiles.
inline Frame makeFrame(uint32_t numRows,
                       uint32_t numCols,
                       uint32_t regionSize,
                       const std::vector<TestObject>& objects) {
    Frame f;
    f.numRows = numRows;
    f.numCols = numCols;
    f.rowSums.assign(numRows, 0U);
    f.colSums.assign(numCols, 0U);
    f.rowIntensities.assign(numRows, 0U);
    f.colIntensities.assign(numCols, 0U);
    f.regionSize = regionSize;
    f.numRegionRows = (numRows + regionSize - 1U) / regionSize;
    f.numRegionCols = (numCols + regionSize - 1U) / regionSize;
    f.litCounts.assign(static_cast<size_t>(f.numRegionRows) * f.numRegionCols, 0U);
    // Only the objects' own pixels are visited, so a few small objects on a full camera frame stay cheap. A pixel
    // belongs to the last object that covers it; an object with value 0 leaves its pixels unlit.
    const auto covers = [](const TestObject& o, uint32_t r, uint32_t c) {
        return r >= o.row && r < o.row + o.height && c >= o.col && c < o.col + o.width;
    };
    for (size_t i = 0; i < objects.size(); ++i) {
        const TestObject& o = objects[i];
        if (o.value == 0U) {
            continue;
        }
        for (uint32_t r = o.row; r < o.row + o.height && r < numRows; ++r) {
            for (uint32_t c = o.col; c < o.col + o.width && c < numCols; ++c) {
                const bool overwritten = std::any_of(objects.begin() + static_cast<std::ptrdiff_t>(i) + 1,
                                                     objects.end(),
                                                     [&](const TestObject& later) { return covers(later, r, c); });
                if (overwritten) {
                    continue;
                }
                ++f.rowSums[r];
                ++f.colSums[c];
                f.rowIntensities[r] += o.value;
                f.colIntensities[c] += o.value;
                ++f.litCounts[(static_cast<size_t>(r / regionSize) * f.numRegionCols) + (c / regionSize)];
            }
        }
    }
    return f;
}

//! Runs one update() of an existing algorithm on a test frame.
inline RoiCandidates runOnFrame(const RegionsOfInterestPruneAlgorithm& algorithm, const Frame& frame) {
    return algorithm.update(Eigen::Vector2<uint32_t>(frame.numCols, frame.numRows),
                            frame.rowSums.data(),
                            frame.rowIntensities.data(),
                            frame.colSums.data(),
                            frame.colIntensities.data(),
                            frame.binGrid());
}

inline RoiCandidates runAlgorithm(const Frame& f,
                                  const Eigen::Vector2f& centralPoint,
                                  float alpha,
                                  float distanceScale = DEFAULT_DISTANCE_SCALE,
                                  float distanceExponent = DEFAULT_DISTANCE_EXPONENT,
                                  bool bypassCostFunction = false) {
    const RegionsOfInterestPruneAlgorithm alg{
        RegionsOfInterestPruneConfig::create(centralPoint, alpha, distanceScale, distanceExponent, bypassCostFunction)};
    return runOnFrame(alg, f);
}

// ---------------------------------------------------------------------------
// Reference implementation
// ---------------------------------------------------------------------------
//
// Independently reimplements the six pipeline steps with std::vector and stable sorts, sharing no
// code with the algorithm under test:
//   1. contiguous non-zero count spans, each summing its counts (pixels) and intensities; keep the
//      ROW_SPANS_MAX / COL_SPANS_MAX whose midpoints are closest to the reference row / col, centralPoint.y() /
//      centralPoint.x(); equally close spans rank by intensity, then pixels, both descending (stable: an earlier
//      span wins a full tie),
//   2. row x col cross-product, intensity = min(row-span intensity, col-span intensity), litPixelCount =
//      min(row-span pixels, col-span pixels); with 2 row and
//      2 col spans, mismatchFactor M = 1 + relative mismatch of the box's row/col span pixels + intensities,
//      otherwise M = 1,
//   3. drop boxes whose covered tiles sum to 0 lit pixels; an unusable grid yields nothing,
//   4. score = intensity / (area^alpha * M * (1 + d / distanceScale)^distanceExponent), d the
//      box-center distance to centralPoint; left at 0 when bypassCostFunction is set,
//   5. stable sort by score descending, then box-center distance to centralPoint ascending (bypass:
//      distance only, so equally close boxes keep the order they were formed in: row span, then col span),
//   6. keep the first ROI_CANDIDATES_OUT_MAX.
// The distance, mismatch and score expressions use the same float operations as the
// algorithm so comparisons can be exact. The reference returns the full ranked list before step 6.

struct RefSpan {
    uint32_t start{};
    uint32_t length{};
    uint64_t pixels{};
    uint64_t intensity{};
    float distance{};
};

inline std::vector<RefSpan> referenceClosestSpans(const std::vector<uint16_t>& counts,
                                                  const std::vector<uint32_t>& intensities,
                                                  float reference,
                                                  uint32_t keep) {
    std::vector<RefSpan> spans;
    uint32_t i = 0;
    while (i < counts.size()) {
        if (counts[i] == 0) {
            ++i;
            continue;
        }
        RefSpan s{.start = i};
        while (i < counts.size() && counts[i] != 0) {
            s.pixels += counts[i];
            s.intensity += intensities[i];
            ++i;
        }
        s.length = i - s.start;
        s.distance = fabsf((static_cast<float>(s.start) + (static_cast<float>(s.length) / 2.0F)) - reference);
        spans.push_back(s);
    }
    // Closer first; equally close: brighter first, then more pixels first; fully tied spans keep scan order.
    std::stable_sort(spans.begin(), spans.end(), [](const RefSpan& a, const RefSpan& b) {
        if (a.distance != b.distance) {
            return a.distance < b.distance;
        }
        if (a.intensity != b.intensity) {
            return a.intensity > b.intensity;
        }
        return a.pixels > b.pixels;
    });
    if (spans.size() > keep) {
        spans.resize(keep);
    }
    return spans;
}

inline float referenceRelativeMismatch(uint64_t a, uint64_t b) {
    const uint64_t larger = std::max(a, b);
    if (larger == 0U) {
        return 0.0F;
    }
    return static_cast<float>(a > b ? a - b : b - a) / static_cast<float>(larger);
}

inline float referencePairMismatch(const RefSpan& row, const RefSpan& col) {
    return referenceRelativeMismatch(row.pixels, col.pixels) + referenceRelativeMismatch(row.intensity, col.intensity);
}

inline float referenceDistance(const RoiCandidateEntry& e, float referenceRow, float referenceCol) {
    const float dRow = (static_cast<float>(e.row) + (static_cast<float>(e.height) / 2.0F)) - referenceRow;
    const float dCol = (static_cast<float>(e.col) + (static_cast<float>(e.width) / 2.0F)) - referenceCol;
    return sqrtf((dRow * dRow) + (dCol * dCol));
}

inline bool referenceGridUsable(const Frame& f) {
    if (f.regionSize == 0U) {
        return false;
    }
    const uint64_t rows = (static_cast<uint64_t>(f.numRows) + f.regionSize - 1U) / f.regionSize;
    const uint64_t cols = (static_cast<uint64_t>(f.numCols) + f.regionSize - 1U) / f.regionSize;
    return f.numRegionRows == rows && f.numRegionCols == cols &&
           static_cast<uint64_t>(f.numRegionRows) * f.numRegionCols == f.litCounts.size();
}

//! Sum of litCounts over the tiles a box covers (grid must be usable); 64-bit, so it cannot wrap.
inline uint64_t referenceLitTileSum(const Frame& f, const RoiCandidateEntry& e) {
    uint64_t sum = 0;
    for (uint32_t tr = e.row / f.regionSize; tr <= (e.row + e.height - 1U) / f.regionSize; ++tr) {
        for (uint32_t tc = e.col / f.regionSize; tc <= (e.col + e.width - 1U) / f.regionSize; ++tc) {
            sum += f.litCounts[(static_cast<size_t>(tr) * f.numRegionCols) + tc];
        }
    }
    return sum;
}

//! Steps 1-5: every surviving candidate, ranked (step 6's cut is applied by the caller).
inline std::vector<RoiCandidateEntry> referenceRegionsOfInterestPrune(
    const Frame& f,
    const Eigen::Vector2f& centralPoint,
    float alpha,
    float distanceScale = DEFAULT_DISTANCE_SCALE,
    float distanceExponent = DEFAULT_DISTANCE_EXPONENT,
    bool bypassCostFunction = false) {
    if (f.numRows > MAX_IMAGE_ROWS || f.numCols > MAX_IMAGE_COLS) {
        return {};
    }
    const float referenceRow = centralPoint.y();
    const float referenceCol = centralPoint.x();
    const auto rowSpans = referenceClosestSpans(f.rowSums, f.rowIntensities, referenceRow, ROW_SPANS_MAX);
    const auto colSpans = referenceClosestSpans(f.colSums, f.colIntensities, referenceCol, COL_SPANS_MAX);
    if (!referenceGridUsable(f)) {
        return {};
    }

    const bool canFormGhosts = rowSpans.size() == 2U && colSpans.size() == 2U;

    std::vector<RoiCandidateEntry> out;
    for (size_t a = 0; a < rowSpans.size(); ++a) {
        for (size_t b = 0; b < colSpans.size(); ++b) {
            const RefSpan& r = rowSpans[a];
            const RefSpan& c = colSpans[b];
            RoiCandidateEntry e{.row = r.start, .col = c.start, .height = r.length, .width = c.length};
            if (referenceLitTileSum(f, e) == 0U) {
                continue;
            }
            e.litPixelCount = static_cast<uint32_t>(std::min(r.pixels, c.pixels));
            e.intensity = std::min(r.intensity, c.intensity);
            e.mismatchFactor = 1.0F + (canFormGhosts ? referencePairMismatch(r, c) : 0.0F);
            if (!bypassCostFunction) {
                const auto area = static_cast<float>(e.width) * static_cast<float>(e.height);
                const float distance = referenceDistance(e, referenceRow, referenceCol);
                const float distancePenalty = powf(1.0F + (distance / distanceScale), distanceExponent);
                e.score = static_cast<float>(e.intensity) / (powf(area, alpha) * e.mismatchFactor * distancePenalty);
            }
            out.push_back(e);
        }
    }
    std::stable_sort(out.begin(), out.end(), [&](const RoiCandidateEntry& a, const RoiCandidateEntry& b) {
        if (!bypassCostFunction && a.score != b.score) {
            return a.score > b.score;
        }
        return referenceDistance(a, referenceRow, referenceCol) < referenceDistance(b, referenceRow, referenceCol);
    });
    return out;
}

// ---------------------------------------------------------------------------
// Regression test helper
// ---------------------------------------------------------------------------

inline bool sameCandidate(const RoiCandidateEntry& a, const RoiCandidateEntry& b) {
    return a.row == b.row && a.col == b.col && a.height == b.height && a.width == b.width &&
           a.litPixelCount == b.litPixelCount && a.intensity == b.intensity && a.mismatchFactor == b.mismatchFactor &&
           a.score == b.score;
}

//! The output must be exactly the reference's first ROI_CANDIDATES_OUT_MAX candidates, in the same order (both
//! rank with a stable sort, so equally ranked boxes keep the order they were formed in), and every slot after
//! numCandidates must be zero.
inline void expectSameCandidates(const RoiCandidates& out, const std::vector<RoiCandidateEntry>& rankedReference) {
    const size_t expectedCount = std::min<size_t>(rankedReference.size(), ROI_CANDIDATES_OUT_MAX);
    ASSERT_EQ(out.numCandidates, expectedCount);
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        const RoiCandidateEntry& got = out.candidates[i];
        const RoiCandidateEntry& want = rankedReference[i];
        EXPECT_TRUE(sameCandidate(got, want)) << "candidate " << i << ": got row " << got.row << " col " << got.col
                                              << " " << got.width << "x" << got.height << ", reference row " << want.row
                                              << " col " << want.col << " " << want.width << "x" << want.height;
    }
    for (uint32_t i = out.numCandidates; i < ROI_CANDIDATES_MAX; ++i) {
        EXPECT_TRUE(sameCandidate(out.candidates[i], RoiCandidateEntry{})) << "slot " << i << " should be zero";
    }
}

//! Run the algorithm on a frame and require it to match the independent reference exactly.
inline RoiCandidates testRegionsOfInterestPrune(const Frame& f,
                                                const Eigen::Vector2f& centralPoint,
                                                float alpha,
                                                float distanceScale = DEFAULT_DISTANCE_SCALE,
                                                float distanceExponent = DEFAULT_DISTANCE_EXPONENT,
                                                bool bypassCostFunction = false) {
    RoiCandidates out{};
    EXPECT_NO_THROW(out = runAlgorithm(f, centralPoint, alpha, distanceScale, distanceExponent, bypassCostFunction));
    expectSameCandidates(
        out,
        referenceRegionsOfInterestPrune(f, centralPoint, alpha, distanceScale, distanceExponent, bypassCostFunction));
    return out;
}

// ---------------------------------------------------------------------------
// Config validation helper
// ---------------------------------------------------------------------------

inline void testRegionsOfInterestPruneSetup() {
    constexpr auto kMaxCol = static_cast<float>(MAX_IMAGE_COLS);
    constexpr auto kMaxRow = static_cast<float>(MAX_IMAGE_ROWS);
    constexpr float kInf = std::numeric_limits<float>::infinity();
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    const Eigen::Vector2f kDefaultCentralPoint{DEFAULT_CENTRAL_POINT_X, DEFAULT_CENTRAL_POINT_Y};
    // centralPoint: anywhere strictly inside the image, fractional included: the nearest floats to the edges, a
    // pixel center and an arbitrary fraction.
    for (const Eigen::Vector2f& good : {Eigen::Vector2f(std::nextafter(0.0F, 1.0F), std::nextafter(0.0F, 1.0F)),
                                        Eigen::Vector2f(std::nextafter(kMaxCol, 0.0F), std::nextafter(kMaxRow, 0.0F)),
                                        Eigen::Vector2f(0.5F, 0.5F),
                                        Eigen::Vector2f(2047.25F, 1499.75F)}) {
        EXPECT_NO_THROW((void)RegionsOfInterestPruneConfig::create(good, 1.0F)) << "centralPoint " << good.transpose();
    }
    // alpha: [-1, 1], with the cost function on or bypassed.
    for (const float alpha : {-1.0F, 0.0F, 1.0F}) {
        for (const bool bypass : {false, true}) {
            EXPECT_NO_THROW((void)RegionsOfInterestPruneConfig::create(
                kDefaultCentralPoint, alpha, DEFAULT_DISTANCE_SCALE, DEFAULT_DISTANCE_EXPONENT, bypass))
                << "alpha " << alpha << " bypass " << bypass;
        }
    }

    // Each coordinate is rejected on the image edges (0 and the image limit), beyond them, at +/-infinity and NaN.
    for (const Eigen::Vector2f& bad : {Eigen::Vector2f(0.0F, DEFAULT_CENTRAL_POINT_Y),
                                       Eigen::Vector2f(DEFAULT_CENTRAL_POINT_X, 0.0F),
                                       Eigen::Vector2f(kMaxCol, DEFAULT_CENTRAL_POINT_Y),
                                       Eigen::Vector2f(DEFAULT_CENTRAL_POINT_X, kMaxRow),
                                       Eigen::Vector2f(kMaxCol + 0.5F, DEFAULT_CENTRAL_POINT_Y),
                                       Eigen::Vector2f(DEFAULT_CENTRAL_POINT_X, kMaxRow + 0.5F),
                                       Eigen::Vector2f(-0.5F, DEFAULT_CENTRAL_POINT_Y),
                                       Eigen::Vector2f(DEFAULT_CENTRAL_POINT_X, -0.5F),
                                       Eigen::Vector2f(kInf, DEFAULT_CENTRAL_POINT_Y),
                                       Eigen::Vector2f(DEFAULT_CENTRAL_POINT_X, kInf),
                                       Eigen::Vector2f(-kInf, DEFAULT_CENTRAL_POINT_Y),
                                       Eigen::Vector2f(DEFAULT_CENTRAL_POINT_X, -kInf),
                                       Eigen::Vector2f(kNaN, DEFAULT_CENTRAL_POINT_Y),
                                       Eigen::Vector2f(DEFAULT_CENTRAL_POINT_X, kNaN)}) {
        EXPECT_THROW((void)RegionsOfInterestPruneConfig::create(bad, 1.0F), fsw::invalid_argument)
            << "centralPoint " << bad.transpose();
    }
    // Any other alpha is rejected, whether the cost function is bypassed or not: below -1, above 1, +/-infinity
    // and NaN.
    for (const float alpha : {1.01F,
                              5.0F,
                              -1.01F,
                              -2.0F,
                              -1000.0F,
                              std::numeric_limits<float>::infinity(),
                              -std::numeric_limits<float>::infinity(),
                              std::numeric_limits<float>::quiet_NaN()}) {
        for (const bool bypass : {false, true}) {
            EXPECT_THROW((void)RegionsOfInterestPruneConfig::create(
                             kDefaultCentralPoint, alpha, DEFAULT_DISTANCE_SCALE, DEFAULT_DISTANCE_EXPONENT, bypass),
                         fsw::invalid_argument)
                << "alpha " << alpha << " bypass " << bypass;
        }
    }

    // distanceScale: above 0 and finite. distanceExponent: in [0, MAX_DISTANCE_EXPONENT], not NaN.
    for (const float distanceScale : {std::numeric_limits<float>::min(), 1.0F, std::numeric_limits<float>::max()}) {
        EXPECT_NO_THROW((void)RegionsOfInterestPruneConfig::create(kDefaultCentralPoint, 1.0F, distanceScale))
            << "distanceScale " << distanceScale;
    }
    for (const float distanceScale : {0.0F, -1.0F, kInf, -kInf, kNaN}) {
        EXPECT_THROW((void)RegionsOfInterestPruneConfig::create(kDefaultCentralPoint, 1.0F, distanceScale),
                     fsw::invalid_argument)
            << "distanceScale " << distanceScale;
    }
    for (const float distanceExponent : {0.0F, 1.0F, MAX_DISTANCE_EXPONENT}) {
        EXPECT_NO_THROW((void)RegionsOfInterestPruneConfig::create(
            kDefaultCentralPoint, 1.0F, DEFAULT_DISTANCE_SCALE, distanceExponent))
            << "distanceExponent " << distanceExponent;
    }
    for (const float distanceExponent : {-0.001F, MAX_DISTANCE_EXPONENT + 0.01F, kInf, -kInf, kNaN}) {
        EXPECT_THROW((void)RegionsOfInterestPruneConfig::create(
                         kDefaultCentralPoint, 1.0F, DEFAULT_DISTANCE_SCALE, distanceExponent),
                     fsw::invalid_argument)
            << "distanceExponent " << distanceExponent;
    }

    const RegionsOfInterestPruneConfig defaults = RegionsOfInterestPruneConfig::create(kDefaultCentralPoint, 1.0F);
    EXPECT_EQ(defaults.getDistanceScale(), DEFAULT_DISTANCE_SCALE);
    EXPECT_EQ(defaults.getDistanceExponent(), DEFAULT_DISTANCE_EXPONENT);
    EXPECT_FALSE(defaults.getBypassCostFunction());

    const RegionsOfInterestPruneConfig cfg =
        RegionsOfInterestPruneConfig::create(Eigen::Vector2f(12.25F, 34.75F), 0.5F, 25.0F, 1.5F, true);
    EXPECT_EQ(cfg.getCentralPoint().x(), 12.25F);
    EXPECT_EQ(cfg.getCentralPoint().y(), 34.75F);
    EXPECT_EQ(cfg.getAlphaAreaPruneScaling(), 0.5F);
    EXPECT_EQ(cfg.getDistanceScale(), 25.0F);
    EXPECT_EQ(cfg.getDistanceExponent(), 1.5F);
    EXPECT_TRUE(cfg.getBypassCostFunction());
}

// ---------------------------------------------------------------------------
// Fuzz-safe property helpers
// ---------------------------------------------------------------------------
//
// Invariants that hold for ANY frame, checked against the frame itself rather than the reference.

template <typename T>
inline uint64_t rangeSum(const std::vector<T>& v, uint32_t start, uint32_t length) {
    uint64_t sum = 0;
    for (uint32_t i = start; i < start + length; ++i) {
        sum += v[i];
    }
    return sum;
}

//! Output is well-formed: at most ROI_CANDIDATES_OUT_MAX boxes, each non-empty and inside the image, each
//! touching a lit tile, with litPixelCount equal to min(row-span, col-span) pixels and intensity equal to
//! min(row-span, col-span) intensity, a mismatchFactor in [1, 3], a finite non-negative score (0 when
//! bypassCostFunction is set), sorted by score descending then distance ascending (bypass: distance
//! only), and every slot after numCandidates zero.
inline void propertyRegionsOfInterestPruneOutputIsWellFormed(const Frame& f,
                                                             const Eigen::Vector2f& centralPoint,
                                                             float alpha,
                                                             float distanceScale,
                                                             float distanceExponent,
                                                             bool bypassCostFunction = false) {
    RoiCandidates out{};
    EXPECT_NO_THROW(out = runAlgorithm(f, centralPoint, alpha, distanceScale, distanceExponent, bypassCostFunction));
    ASSERT_LE(out.numCandidates, ROI_CANDIDATES_OUT_MAX);
    if (out.numCandidates > 0U) {
        ASSERT_TRUE(referenceGridUsable(f)) << "candidates returned for an unusable grid";
    }

    const float refRow = centralPoint.y();
    const float refCol = centralPoint.x();
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        const auto& c = out.candidates[i];
        ASSERT_GT(c.height, 0U) << "candidate " << i;
        ASSERT_GT(c.width, 0U) << "candidate " << i;
        ASSERT_LE(c.row + c.height, f.numRows) << "candidate " << i;
        ASSERT_LE(c.col + c.width, f.numCols) << "candidate " << i;
        EXPECT_GT(c.litPixelCount, 0U) << "candidate " << i;
        EXPECT_GT(referenceLitTileSum(f, c), 0U) << "candidate " << i << " touches no lit tile";
        EXPECT_EQ(c.litPixelCount, std::min(rangeSum(f.rowSums, c.row, c.height), rangeSum(f.colSums, c.col, c.width)))
            << "candidate " << i;
        EXPECT_EQ(c.intensity,
                  std::min(rangeSum(f.rowIntensities, c.row, c.height), rangeSum(f.colIntensities, c.col, c.width)))
            << "candidate " << i;
        EXPECT_GE(c.mismatchFactor, 1.0F) << "candidate " << i;
        EXPECT_LE(c.mismatchFactor, 3.0F) << "candidate " << i;
        EXPECT_TRUE(std::isfinite(c.score)) << "candidate " << i;
        EXPECT_GE(c.score, 0.0F) << "candidate " << i;
        if (bypassCostFunction) {
            EXPECT_EQ(c.score, 0.0F) << "candidate " << i << " (cost bypassed)";
        }
        if (i > 0) {
            const auto& p = out.candidates[i - 1];
            const float distanceP = referenceDistance(p, refRow, refCol);
            const float distanceC = referenceDistance(c, refRow, refCol);
            if (!bypassCostFunction) {
                EXPECT_GE(p.score, c.score) << "candidate " << i;
            }
            if (bypassCostFunction || p.score == c.score) {
                EXPECT_LE(distanceP, distanceC) << "candidate " << i;
            }
        }
    }
    for (uint32_t i = out.numCandidates; i < ROI_CANDIDATES_MAX; ++i) {
        EXPECT_TRUE(sameCandidate(out.candidates[i], RoiCandidateEntry{})) << "slot " << i << " should be zero";
    }
}

//! Build a frame from fuzzed raw arrays: counts decide the spans; intensities and lit counts are
//! resized to match, so any combination of sizes is a valid (if arbitrary) frame.
inline Frame frameFromRaw(std::vector<uint16_t> rowSums,
                          std::vector<uint16_t> colSums,
                          std::vector<uint32_t> rowIntensities,
                          std::vector<uint32_t> colIntensities,
                          uint32_t regionSize,
                          std::vector<uint32_t> litCounts) {
    Frame f;
    f.numRows = static_cast<uint32_t>(rowSums.size());
    f.numCols = static_cast<uint32_t>(colSums.size());
    rowIntensities.resize(rowSums.size(), 0U);
    colIntensities.resize(colSums.size(), 0U);
    f.rowSums = std::move(rowSums);
    f.colSums = std::move(colSums);
    f.rowIntensities = std::move(rowIntensities);
    f.colIntensities = std::move(colIntensities);
    f.regionSize = regionSize;
    f.numRegionRows = (f.numRows + regionSize - 1U) / regionSize;
    f.numRegionCols = (f.numCols + regionSize - 1U) / regionSize;
    litCounts.resize(static_cast<size_t>(f.numRegionRows) * f.numRegionCols, 0U);
    f.litCounts = std::move(litCounts);
    return f;
}

#endif  // TEST_REGIONSOFINTERESTPRUNE_H
