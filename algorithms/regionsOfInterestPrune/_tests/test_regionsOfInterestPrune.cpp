#include "regionsOfInterestPruneTestHelpers.hpp"

#include <set>
#include <utility>

// Most tests use a 100 x 100 frame with 10 px tiles and the reference point at its center.
namespace {
constexpr uint32_t kRows = 100;
constexpr uint32_t kCols = 100;
constexpr uint32_t kTile = 10;
const Eigen::Vector2f kCentralPoint{50.0F, 50.0F};
//! alphaAreaPruneScaling whose area exponent alpha is 0: score is the plain intensity.
constexpr float kIntensityOnly = 0.0F;

//! Published box corners as (row, col) pairs.
std::set<std::pair<uint32_t, uint32_t>> corners(const RoiCandidates& out) {
    std::set<std::pair<uint32_t, uint32_t>> s;
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        s.emplace(out.candidates[i].row, out.candidates[i].col);
    }
    return s;
}

//! Five 2 x 2 objects on the diagonal at rows/cols 10, 30, 50, 70, 90, each in its own tile.
Frame fiveObjectDiagonal() {
    return makeFrame(
        kRows,
        kCols,
        kTile,
        {{10, 10, 2, 2, 100}, {30, 30, 2, 2, 100}, {50, 50, 2, 2, 100}, {70, 70, 2, 2, 100}, {90, 90, 2, 2, 100}});
}

//! A small 2 x 2 box (intensity 400, rows 10-11, cols 70-71) and a large 8 x 8 box (intensity 3200,
//! rows 85-92, cols 25-32) whose centers are exactly the same distance from kCentralPoint: offsets (-39, +21)
//! and (+39, -21). Distance cannot order them, so the score tie-break decides.
Frame equalDistanceSmallAndLarge() { return makeFrame(kRows, kCols, kTile, {{10, 70, 2, 2, 100}, {85, 25, 8, 8, 50}}); }
constexpr uint32_t kSmallRow = 10;
constexpr uint32_t kLargeRow = 85;
}  // namespace

// ---------------------------------------------------------------------------
// Regression: one object end to end
// ---------------------------------------------------------------------------

// A 5 x 6 object of value 100 crossing a tile border: one candidate with intensity 5*6*100 and
// litPixelCount equal to its 30 lit pixels.
TEST(RegionsOfInterestPruneTest, SingleObjectIsFound) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{40, 45, 5, 6, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 1U);
    const auto& c = out.candidates[0];
    EXPECT_EQ(c.row, 40U);
    EXPECT_EQ(c.col, 45U);
    EXPECT_EQ(c.height, 5U);
    EXPECT_EQ(c.width, 6U);
    EXPECT_EQ(c.intensity, 3000U);
    EXPECT_EQ(c.score, 3000.0F);
    EXPECT_EQ(c.litPixelCount, 30U);  // min(row-span pixels, col-span pixels) = min(30, 30)
}

// ---------------------------------------------------------------------------
// Step 1: closest spans
// ---------------------------------------------------------------------------

// Five spans per axis, reference at the center object: the two closest (30 at distance 19, 50 at 1) are
// kept; 70 (distance 21), 10 and 90 are not.
TEST(RegionsOfInterestPruneTest, ClosestSpansAreKept) {
    const RoiCandidates out = testRegionsOfInterestPrune(fiveObjectDiagonal(), kCentralPoint, kIntensityOnly);
    const std::set<std::pair<uint32_t, uint32_t>> expected{{30, 30}, {50, 50}};
    EXPECT_EQ(corners(out), expected);
}

// Moving the reference point to a corner (the corner pixels' centers) changes which spans are closest.
TEST(RegionsOfInterestPruneTest, ReferencePointSelectsSpans) {
    const Frame f = fiveObjectDiagonal();
    const std::set<std::pair<uint32_t, uint32_t>> topLeft{{10, 10}, {30, 30}};
    const std::set<std::pair<uint32_t, uint32_t>> bottomRight{{70, 70}, {90, 90}};
    EXPECT_EQ(corners(testRegionsOfInterestPrune(f, Eigen::Vector2f(0.5F, 0.5F), kIntensityOnly)), topLeft);
    EXPECT_EQ(corners(testRegionsOfInterestPrune(f, Eigen::Vector2f(99.0F, 99.0F), kIntensityOnly)), bottomRight);
}

// Distance ties at the cutoff: row spans at distances 0, 10, 10 (and 20, 20) from centralPoint.y() = 50, all on
// one col span. The second slot is a tie between the span at row 39 (earlier) and the span at row 59 (later).

// Equally close: the brighter span wins, even with fewer lit pixels. Row 39: 2x4 at 50 (8 px, intensity 400);
// row 59: 2x2 at 200 (4 px, intensity 800).
TEST(RegionsOfInterestPruneTest, BrighterSpanWinsDistanceTie) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{49, 10, 2, 2, 100}, {39, 10, 2, 4, 50}, {59, 10, 2, 2, 200}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    const std::set<std::pair<uint32_t, uint32_t>> expected{{49, 10}, {59, 10}};
    EXPECT_EQ(corners(out), expected);
}

// Equally close and equally bright: the span with more lit pixels wins. Row 39: 2x2 at 100 (4 px, intensity 400);
// row 59: 2x4 at 50 (8 px, intensity 400).
TEST(RegionsOfInterestPruneTest, LargerSpanWinsDistanceAndIntensityTie) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{49, 10, 2, 2, 100}, {39, 10, 2, 2, 100}, {59, 10, 2, 4, 50}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    const std::set<std::pair<uint32_t, uint32_t>> expected{{49, 10}, {59, 10}};
    EXPECT_EQ(corners(out), expected);
}

// Equal distance, intensity and pixel count (identical 2x2 objects): the earlier span (row 39) is kept.
TEST(RegionsOfInterestPruneTest, EarlierSpanWinsFullTieAtCutoff) {
    const Frame f = makeFrame(
        kRows,
        kCols,
        kTile,
        {{49, 10, 2, 2, 100}, {39, 10, 2, 2, 100}, {59, 10, 2, 2, 100}, {29, 10, 2, 2, 100}, {69, 10, 2, 2, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    const std::set<std::pair<uint32_t, uint32_t>> expected{{39, 10}, {49, 10}};
    EXPECT_EQ(corners(out), expected);
}

// A fractional reference point breaks the tie above: identical 2x2 objects with row-span midpoints 40, 50, 60.
// At centralPoint.y() = 50 the spans at 40 and 60 tie (the earlier is kept); half a pixel up or down makes one of
// them strictly closer (9.5 vs 10.5).
TEST(RegionsOfInterestPruneTest, FractionalReferencePointSelectsSpans) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{49, 10, 2, 2, 100}, {39, 10, 2, 2, 100}, {59, 10, 2, 2, 100}});
    const std::set<std::pair<uint32_t, uint32_t>> upper{{39, 10}, {49, 10}};
    const std::set<std::pair<uint32_t, uint32_t>> lower{{49, 10}, {59, 10}};
    EXPECT_EQ(corners(testRegionsOfInterestPrune(f, Eigen::Vector2f(50.0F, 49.5F), kIntensityOnly)), upper);
    EXPECT_EQ(corners(testRegionsOfInterestPrune(f, Eigen::Vector2f(50.0F, 50.5F), kIntensityOnly)), lower);
}

// ---------------------------------------------------------------------------
// Step 2: mismatch factor (ghost penalty)
// ---------------------------------------------------------------------------
//
// The scenes put both objects in one lit tile, so the tile filter cannot remove the ghosts: no box is removed,
// and the ghosts lose only through their mismatch factor M, which divides their cost.

// Diagonal pairing is real: object B (2x2) is closest on both axes, object A (3x3) second on both. The real
// boxes get M = 1; the ghosts pair B's rows with A's cols (4 vs 9 pixels, 400 vs 900 intensity), so M > 2 and
// their cost drops below both real boxes'. The brighter real box A ranks first.
TEST(RegionsOfInterestPruneTest, GhostPenaltyRanksDiagonalRealBoxesFirst) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{41, 41, 3, 3, 100}, {46, 46, 2, 2, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(std::make_pair(out.candidates[0].row, out.candidates[0].col), std::make_pair(41U, 41U));
    EXPECT_EQ(std::make_pair(out.candidates[1].row, out.candidates[1].col), std::make_pair(46U, 46U));
    EXPECT_EQ(out.candidates[0].mismatchFactor, 1.0F);
    EXPECT_EQ(out.candidates[1].mismatchFactor, 1.0F);
}

// Anti-diagonal pairing is real: object A (3x3) has the closest rows but the farther cols, object B (2x2)
// the reverse. The ghost (A's rows x B's cols) is the box closest to the reference, but its M > 2 ranks it
// below both real boxes.
TEST(RegionsOfInterestPruneTest, GhostPenaltyRanksAntiDiagonalRealBoxesFirst) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{47, 41, 3, 3, 100}, {42, 46, 2, 2, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(std::make_pair(out.candidates[0].row, out.candidates[0].col), std::make_pair(47U, 41U));
    EXPECT_EQ(std::make_pair(out.candidates[1].row, out.candidates[1].col), std::make_pair(42U, 46U));
    EXPECT_EQ(out.candidates[0].mismatchFactor, 1.0F);
    EXPECT_EQ(out.candidates[1].mismatchFactor, 1.0F);
}

// Known limit: two identical objects in the same tile. Their spans match either pairing equally, so every box
// gets M = 1 and the ghosts lie in the same lit tile, so the tile filter keeps them too. All four boxes have the
// same cost and are ordered by distance: R1 is the real object closest to the reference; R2 is a ghost, ahead of
// the other real object.
TEST(RegionsOfInterestPruneTest, IdenticalObjectsInOneTileKeepGhosts) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{20, 20, 3, 3, 100}, {26, 26, 3, 3, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(std::make_pair(out.candidates[0].row, out.candidates[0].col), std::make_pair(26U, 26U));
    const auto r2 = std::make_pair(out.candidates[1].row, out.candidates[1].col);
    EXPECT_TRUE(r2 == std::make_pair(20U, 26U) || r2 == std::make_pair(26U, 20U))
        << "R2 at (" << r2.first << ", " << r2.second << ") should be a ghost";
}

// M = 1 + |P_r - P_c| / max(P_r, P_c) + |I_r - I_c| / max(I_r, I_c), checked exactly. Two 1x1 objects at (49, 49)
// and (60, 60) in one tile, with the span pixel counts edited (intensities stay equal at 100, so only pixels
// mismatch): rows 1 and 4, cols 2 and 4.
//   (60, 60): 4 vs 4 -> M = 1,    cost 100
//   (49, 49): 1 vs 2 -> M = 1.5,  cost 100 / 1.5
//   (60, 49): 4 vs 2 -> M = 1.5,  cost 100 / 1.5  (ghost, same cost as (49, 49) but farther from the reference)
//   (49, 60): 1 vs 4 -> M = 1.75
TEST(RegionsOfInterestPruneTest, MismatchFactorMatchesFormula) {
    Frame f = makeFrame(kRows, kCols, kRows, {{49, 49, 1, 1, 100}, {60, 60, 1, 1, 100}});
    f.rowSums[49] = 1U;
    f.rowSums[60] = 4U;
    f.colSums[49] = 2U;
    f.colSums[60] = 4U;
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(std::make_pair(out.candidates[0].row, out.candidates[0].col), std::make_pair(60U, 60U));
    EXPECT_EQ(out.candidates[0].mismatchFactor, 1.0F);
    EXPECT_EQ(std::make_pair(out.candidates[1].row, out.candidates[1].col), std::make_pair(49U, 49U));
    EXPECT_EQ(out.candidates[1].mismatchFactor, 1.5F);
}

// With fewer than 2 spans on an axis no ghost can form, so M = 1: two objects on the same rows (1 row span x
// 2 col spans) or the same cols (2 x 1) both survive with M = 1, although their spans' pixel counts and
// intensities differ.
TEST(RegionsOfInterestPruneTest, MismatchFactorIsOneBelowTwoByTwoSpans) {
    const Frame sameRows = makeFrame(kRows, kCols, kTile, {{45, 40, 4, 4, 100}, {45, 55, 4, 2, 50}});
    const RoiCandidates rowsOut = testRegionsOfInterestPrune(sameRows, kCentralPoint, kIntensityOnly);
    const std::set<std::pair<uint32_t, uint32_t>> rowsExpected{{45, 40}, {45, 55}};
    EXPECT_EQ(corners(rowsOut), rowsExpected);

    const Frame sameCols = makeFrame(kRows, kCols, kTile, {{40, 45, 4, 4, 100}, {55, 45, 2, 4, 50}});
    const RoiCandidates colsOut = testRegionsOfInterestPrune(sameCols, kCentralPoint, kIntensityOnly);
    const std::set<std::pair<uint32_t, uint32_t>> colsExpected{{40, 45}, {55, 45}};
    EXPECT_EQ(corners(colsOut), colsExpected);

    for (const RoiCandidates* out : {&rowsOut, &colsOut}) {
        for (uint32_t i = 0; i < out->numCandidates; ++i) {
            EXPECT_EQ(out->candidates[i].mismatchFactor, 1.0F) << "candidate " << i;
        }
    }
}

// ---------------------------------------------------------------------------
// Step 3: lit-tile filter
// ---------------------------------------------------------------------------

// Two objects on a diagonal give four boxes; the two ghost boxes cover only unlit tiles and are dropped.
TEST(RegionsOfInterestPruneTest, GhostBoxesOnUnlitTilesAreDropped) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{20, 20, 4, 4, 100}, {70, 70, 4, 4, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    const std::set<std::pair<uint32_t, uint32_t>> expected{{20, 20}, {70, 70}};
    EXPECT_EQ(corners(out), expected);
}

// A box crossing a tile border is kept when any covered tile is lit, and dropped when only an
// unrelated tile is lit. The tile counts only decide this: litPixelCount still comes from the spans (16).
TEST(RegionsOfInterestPruneTest, FilterChecksOnlyTheCoveredTiles) {
    Frame f = makeFrame(kRows, kCols, kTile, {{18, 30, 4, 4, 100}});  // tile rows 1 and 2, tile col 3
    std::fill(f.litCounts.begin(), f.litCounts.end(), 0U);
    f.litCounts[(2 * f.numRegionCols) + 3] = 5U;
    RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 1U);
    EXPECT_EQ(out.candidates[0].litPixelCount, 16U);

    std::fill(f.litCounts.begin(), f.litCounts.end(), 0U);
    f.litCounts[(8 * f.numRegionCols) + 8] = 5U;
    out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    EXPECT_EQ(out.numCandidates, 0U);
}

TEST(RegionsOfInterestPruneTest, NoLitTilesYieldsNoCandidates) {
    Frame f = makeFrame(kRows, kCols, kTile, {{20, 20, 4, 4, 100}});
    std::fill(f.litCounts.begin(), f.litCounts.end(), 0U);
    EXPECT_EQ(testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly).numCandidates, 0U);
}

// A grid that does not match the image (zero tile size, wrong tile rows/cols, wrong count length, or a
// tile size inconsistent with the grid dimensions) cannot confirm any box.
TEST(RegionsOfInterestPruneTest, UnusableGridYieldsNoCandidates) {
    const Frame good = makeFrame(kRows, kCols, kTile, {{20, 20, 4, 4, 100}});
    ASSERT_EQ(testRegionsOfInterestPrune(good, kCentralPoint, kIntensityOnly).numCandidates, 1U);

    Frame f = good;
    f.regionSize = 0U;
    EXPECT_EQ(testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly).numCandidates, 0U) << "regionSize 0";

    f = good;
    f.numRegionRows += 1U;
    EXPECT_EQ(testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly).numCandidates, 0U) << "extra tile row";

    f = good;
    f.numRegionCols -= 1U;
    EXPECT_EQ(testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly).numCandidates, 0U) << "missing tile col";

    f = good;
    f.litCounts.pop_back();
    EXPECT_EQ(testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly).numCandidates, 0U) << "short litCounts";

    f = good;
    f.regionSize = 20U;
    EXPECT_EQ(testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly).numCandidates, 0U) << "tile size vs grid";
}

// An image larger than the full camera image (MAX_IMAGE_COLS x MAX_IMAGE_ROWS) yields no candidates. update()
// returns before reading the arrays, so the small test arrays are never read past their end.
TEST(RegionsOfInterestPruneTest, OversizedImageYieldsNoCandidates) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{20, 20, 4, 4, 100}});
    const RegionsOfInterestPruneAlgorithm alg{RegionsOfInterestPruneConfig::create(kCentralPoint, kIntensityOnly)};
    const auto run = [&f, &alg](uint32_t numCols, uint32_t numRows) {
        return alg.update(Eigen::Vector2<uint32_t>(numCols, numRows),
                          f.rowSums.data(),
                          f.rowIntensities.data(),
                          f.colSums.data(),
                          f.colIntensities.data(),
                          f.binGrid());
    };
    EXPECT_EQ(run(MAX_IMAGE_COLS + 1U, kRows).numCandidates, 0U) << "too wide";
    EXPECT_EQ(run(kCols, MAX_IMAGE_ROWS + 1U).numCandidates, 0U) << "too tall";
}

// litPixelCount = min(row-span pixels, col-span pixels), not the covered-tile sum: a 1-pixel object in the same
// tile (4,4) as a 4x4 object does not add to the 4x4 box (the tile sum would give 17).
TEST(RegionsOfInterestPruneTest, LitPixelCountIgnoresOtherObjectsInTheTile) {
    const Frame shared = makeFrame(kRows, kCols, kTile, {{42, 42, 4, 4, 100}, {47, 47, 1, 1, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(shared, kCentralPoint, kIntensityOnly);
    ASSERT_GT(out.numCandidates, 0U);
    bool foundObject = false;
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        if (out.candidates[i].row == 42U && out.candidates[i].col == 42U) {
            EXPECT_EQ(out.candidates[i].litPixelCount, 16U);
            foundObject = true;
        }
    }
    EXPECT_TRUE(foundObject) << "the 4x4 object's box should be published";

    // A box over the corner of four tiles counts only its own 16 pixels.
    const Frame corner = makeFrame(kRows, kCols, kTile, {{48, 48, 4, 4, 100}});
    const RoiCandidates c = testRegionsOfInterestPrune(corner, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(c.numCandidates, 1U);
    EXPECT_EQ(c.candidates[0].litPixelCount, 16U);
}

// Two objects on the same rows give one row span holding both (16 + 8 pixels) and two col spans. Each box takes
// the smaller count, its own col span: 16 and 8, not the 24 of the shared row span.
TEST(RegionsOfInterestPruneTest, LitPixelCountTakesTheSmallerSpan) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{45, 40, 4, 4, 100}, {45, 60, 4, 2, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        const uint32_t expected = (out.candidates[i].col == 40U) ? 16U : 8U;
        EXPECT_EQ(out.candidates[i].litPixelCount, expected) << "candidate " << i;
    }
}

// Very large tile counts only decide the lit-tile check; they do not reach litPixelCount.
TEST(RegionsOfInterestPruneTest, LitPixelCountIgnoresTileCounts) {
    Frame f = makeFrame(kRows, kCols, kTile, {{48, 48, 4, 4, 100}});
    std::fill(f.litCounts.begin(), f.litCounts.end(), std::numeric_limits<uint32_t>::max());
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 1U);
    EXPECT_EQ(out.candidates[0].litPixelCount, 16U);
}

// ---------------------------------------------------------------------------
// Step 4: scaled intensity
// ---------------------------------------------------------------------------

// alpha 0: the area has no effect, so score is the plain intensity.
TEST(RegionsOfInterestPruneTest, AlphaZeroScoreEqualsIntensity) {
    const RoiCandidates out = testRegionsOfInterestPrune(fiveObjectDiagonal(), kCentralPoint, kIntensityOnly);
    ASSERT_GT(out.numCandidates, 0U);
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        EXPECT_EQ(out.candidates[i].score, static_cast<float>(out.candidates[i].intensity));
    }
}

// Alpha only matters when two boxes are equally far from the reference. Small 2x2 box (intensity 400) vs
// large 8x8 box (intensity 3200) at the same distance: alpha 0 (area ignored) and -1 (multiplies by the area:
// 1600 vs 204800) rank the large box first; alpha 1 divides by the area (100 vs 50) and ranks the small box
// first.
TEST(RegionsOfInterestPruneTest, AlphaBreaksDistanceTies) {
    const Frame f = equalDistanceSmallAndLarge();
    for (const float alpha : {kIntensityOnly, -1.0F}) {
        const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, alpha);
        ASSERT_EQ(out.numCandidates, 2U);
        EXPECT_EQ(out.candidates[0].row, kLargeRow) << "alpha " << alpha;
    }
    const RoiCandidates atMinusOne = testRegionsOfInterestPrune(f, kCentralPoint, -1.0F);
    EXPECT_EQ(atMinusOne.candidates[0].score, 204800.0F);
    EXPECT_EQ(atMinusOne.candidates[1].score, 1600.0F);

    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, 1.0F);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].row, kSmallRow);
    EXPECT_EQ(out.candidates[0].score, 100.0F);
    EXPECT_EQ(out.candidates[1].score, 50.0F);
}

// Alpha sweep over [-1, 1] on the equal-distance scene. The two boxes score 400 / 4^alpha and 3200 / 64^alpha,
// equal where 16^alpha = 8, i.e. alpha = 0.75: below it the large box is R1, above it the small box. At exactly
// 0.75 the scores tie and the boxes keep the order
// they were formed in, which is a span-order detail rather than a cost result, so it is not checked here.
TEST(RegionsOfInterestPruneTest, AlphaSweepSwitchesToSmallBoxAboveCrossover) {
    const Frame f = equalDistanceSmallAndLarge();
    for (const float alpha : {-1.0F, -0.75F, -0.5F, -0.25F, 0.0F, 0.25F, 0.5F, 0.7F}) {
        const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, alpha);
        ASSERT_EQ(out.numCandidates, 2U) << "alpha " << alpha;
        EXPECT_EQ(out.candidates[0].row, kLargeRow) << "alpha " << alpha;
    }
    for (const float alpha : {0.8F, 0.9F, 1.0F}) {
        const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, alpha);
        ASSERT_EQ(out.numCandidates, 2U) << "alpha " << alpha;
        EXPECT_EQ(out.candidates[0].row, kSmallRow) << "alpha " << alpha;
    }
}

// Bypass: bypassCostFunction switches the cost function off. On the equal-distance scene, where the cost
// decides with alpha in [-1, 1], the boxes now keep the order they were formed in. The row spans tie on
// distance, so Step 1's tie-break puts the brighter one (the large box's, row 85, intensity 3200 vs 400) first,
// and the large box is formed and ranked first. score is not computed (0).
TEST(RegionsOfInterestPruneTest, BypassFlagSkipsCostFunction) {
    const Frame f = equalDistanceSmallAndLarge();
    const RoiCandidates out = testRegionsOfInterestPrune(
        f, kCentralPoint, kIntensityOnly, DEFAULT_DISTANCE_SCALE, DEFAULT_DISTANCE_EXPONENT, true);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].row, kLargeRow);
    EXPECT_EQ(out.candidates[1].row, kSmallRow);
    EXPECT_EQ(out.candidates[0].score, 0.0F);
    EXPECT_EQ(out.candidates[1].score, 0.0F);
}

// Bypass changes only the tie-break: boxes at different distances are still ranked closest first.
TEST(RegionsOfInterestPruneTest, BypassStillRanksClosestFirst) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{10, 10, 4, 4, 300}, {40, 40, 4, 4, 200}, {70, 70, 4, 4, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(
        f, Eigen::Vector2f(72.0F, 72.0F), kIntensityOnly, DEFAULT_DISTANCE_SCALE, DEFAULT_DISTANCE_EXPONENT, true);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].row, 70U);
    EXPECT_EQ(out.candidates[1].row, 40U);
}

// Boxes with lit counts but zero intensity get a score of exactly 0 (never NaN) for any alpha, and in
// bypass.
TEST(RegionsOfInterestPruneTest, ZeroIntensityGivesZeroScore) {
    Frame f = makeFrame(kRows, kCols, kTile, {{20, 20, 4, 4, 100}});
    std::fill(f.rowIntensities.begin(), f.rowIntensities.end(), 0U);
    std::fill(f.colIntensities.begin(), f.colIntensities.end(), 0U);
    for (const float alpha : {-1.0F, 0.0F, 1.0F}) {
        for (const bool bypass : {false, true}) {
            const RoiCandidates out = testRegionsOfInterestPrune(
                f, kCentralPoint, alpha, DEFAULT_DISTANCE_SCALE, DEFAULT_DISTANCE_EXPONENT, bypass);
            ASSERT_EQ(out.numCandidates, 1U);
            EXPECT_EQ(out.candidates[0].intensity, 0U);
            EXPECT_EQ(out.candidates[0].score, 0.0F) << "alpha " << alpha << " bypass " << bypass;
        }
    }
}

// Span intensity sums above 2^32 do not wrap: a 3x3 object at 1.4e9 per pixel (sum 1.26e10) still
// outranks a 2x2 one (sum 5.6e9); a 32-bit sum would reverse them.
TEST(RegionsOfInterestPruneTest, IntensitySumsDoNotWrap) {
    constexpr uint32_t kValue = 1'400'000'000U;
    const Frame f = makeFrame(kRows, kCols, kTile, {{10, 10, 2, 2, kValue}, {60, 60, 3, 3, kValue}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].row, 60U);
    EXPECT_EQ(out.candidates[0].intensity, 9ULL * kValue);
    EXPECT_EQ(out.candidates[1].intensity, 4ULL * kValue);
}

// ---------------------------------------------------------------------------
// Step 4: distance term (1 + d / distanceScale)^distanceExponent
// ---------------------------------------------------------------------------

// distanceExponent 0 turns the distance term off: whatever distanceScale is, every cost equals the plain cost.
TEST(RegionsOfInterestPruneTest, DistanceExponentZeroLeavesCostUnchanged) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{10, 10, 4, 4, 300}, {40, 40, 4, 4, 200}, {70, 70, 4, 4, 100}});
    const RoiCandidates plain = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    for (const float distanceScale : {1.0F, 50.0F, 1000.0F}) {
        const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly, distanceScale, 0.0F);
        ASSERT_EQ(out.numCandidates, plain.numCandidates) << "distanceScale " << distanceScale;
        for (uint32_t i = 0; i < out.numCandidates; ++i) {
            EXPECT_EQ(out.candidates[i].score, plain.candidates[i].score)
                << "distanceScale " << distanceScale << ", candidate " << i;
        }
    }
}

// The RankedByCost scene with the distance term on (distanceScale 50). The box at 70 (intensity 1600) is centered on
// the reference point, so its penalty is exactly 1; the brighter box at 40 (intensity 3200) is 30 * sqrt(2) ~ 42.4 px
// away, penalty (1 + 42.4 / 50)^g:
//   g = 1: 3200 / 1.85 ~ 1731 > 1600 -> the brighter box still ranks first;
//   g = 2: 3200 / 3.42 ~  936 < 1600 -> the box on the reference point ranks first.
TEST(RegionsOfInterestPruneTest, DistanceExponentPenalisesFarBoxes) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{10, 10, 4, 4, 300}, {40, 40, 4, 4, 200}, {70, 70, 4, 4, 100}});
    const Eigen::Vector2f reference{72.0F, 72.0F};
    constexpr float kDistanceScale = 50.0F;

    const RoiCandidates gOne = testRegionsOfInterestPrune(f, reference, kIntensityOnly, kDistanceScale, 1.0F);
    ASSERT_EQ(gOne.numCandidates, 2U);
    EXPECT_EQ(gOne.candidates[0].row, 40U);
    EXPECT_EQ(gOne.candidates[1].row, 70U);
    EXPECT_EQ(gOne.candidates[1].score, 1600.0F);  // d = 0: penalty exactly 1

    const RoiCandidates gTwo = testRegionsOfInterestPrune(f, reference, kIntensityOnly, kDistanceScale, 2.0F);
    ASSERT_EQ(gTwo.numCandidates, 2U);
    EXPECT_EQ(gTwo.candidates[0].row, 70U);
    EXPECT_EQ(gTwo.candidates[1].row, 40U);
}

// MAX_DISTANCE_EXPONENT itself is accepted and the ranking still matches the reference.
TEST(RegionsOfInterestPruneTest, DistanceExponentAtMaximumIsUsable) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{10, 10, 4, 4, 300}, {40, 40, 4, 4, 200}, {70, 70, 4, 4, 100}});
    const RoiCandidates out =
        testRegionsOfInterestPrune(f, Eigen::Vector2f(72.0F, 72.0F), kIntensityOnly, 50.0F, MAX_DISTANCE_EXPONENT);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].row, 70U);
}

// The distance term is not used when the cost function is bypassed: score stays 0 and the order is the
// same as without it.
TEST(RegionsOfInterestPruneTest, DistanceTermIgnoredInBypass) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{10, 10, 4, 4, 300}, {40, 40, 4, 4, 200}, {70, 70, 4, 4, 100}});
    const RoiCandidates plain = testRegionsOfInterestPrune(
        f, kCentralPoint, kIntensityOnly, DEFAULT_DISTANCE_SCALE, DEFAULT_DISTANCE_EXPONENT, true);
    const RoiCandidates out =
        testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly, 10.0F, MAX_DISTANCE_EXPONENT, true);
    ASSERT_EQ(out.numCandidates, plain.numCandidates);
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        EXPECT_EQ(out.candidates[i].row, plain.candidates[i].row) << "candidate " << i;
        EXPECT_EQ(out.candidates[i].score, 0.0F) << "candidate " << i;
    }
}

// ---------------------------------------------------------------------------
// Step 5: ranking
// ---------------------------------------------------------------------------

// Ranked by cost, not distance: the reference point sits on the dimmest object, but the brighter object at 40
// ranks first (the brightest, at 10, is not among the closest spans).
TEST(RegionsOfInterestPruneTest, RankedByCost) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{10, 10, 4, 4, 300}, {40, 40, 4, 4, 200}, {70, 70, 4, 4, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, Eigen::Vector2f(72.0F, 72.0F), kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].row, 40U);
    EXPECT_EQ(out.candidates[1].row, 70U);
}

// Equal score: the box closer to the reference point comes first.
TEST(RegionsOfInterestPruneTest, EqualScoreCloserIsFirst) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{10, 10, 2, 2, 100}, {48, 60, 2, 2, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].score, out.candidates[1].score);
    EXPECT_EQ(out.candidates[0].row, 48U);
}

// Box size is not a tie-break: a large close box and a small far box with equal intensity (400) are
// ordered by distance alone.
TEST(RegionsOfInterestPruneTest, BoxSizeIsNotATieBreak) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{46, 46, 4, 4, 25}, {10, 80, 2, 2, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].row, 46U);
    EXPECT_EQ(out.candidates[1].row, 10U);
}

// ---------------------------------------------------------------------------
// Edge cases
// ---------------------------------------------------------------------------

TEST(RegionsOfInterestPruneTest, EmptyFrameYieldsNoCandidates) {
    const Frame f = makeFrame(0U, 0U, kTile, {});
    EXPECT_EQ(testRegionsOfInterestPrune(f, Eigen::Vector2f(0.5F, 0.5F), kIntensityOnly).numCandidates, 0U);
}

TEST(RegionsOfInterestPruneTest, DarkFrameYieldsNoCandidates) {
    const Frame f = makeFrame(kRows, kCols, kTile, {});
    EXPECT_EQ(testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly).numCandidates, 0U);
}

TEST(RegionsOfInterestPruneTest, EntireFrameLit) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{0, 0, kRows, kCols, 7}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 1U);
    EXPECT_EQ(out.candidates[0].height, kRows);
    EXPECT_EQ(out.candidates[0].width, kCols);
    EXPECT_EQ(out.candidates[0].litPixelCount, kRows * kCols);
}

// Objects touching the image edges: boxes start at row/col 0 and end on the last row/col.
TEST(RegionsOfInterestPruneTest, ObjectsOnImageBorder) {
    const Frame f = makeFrame(kRows, kCols, kTile, {{0, 0, 3, 3, 100}, {kRows - 3, kCols - 3, 3, 3, 100}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, kCentralPoint, kIntensityOnly);
    const std::set<std::pair<uint32_t, uint32_t>> expected{{0, 0}, {kRows - 3, kCols - 3}};
    EXPECT_EQ(corners(out), expected);
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        EXPECT_EQ(out.candidates[i].height, 3U) << "candidate " << i;
        EXPECT_EQ(out.candidates[i].width, 3U) << "candidate " << i;
    }
}

TEST(RegionsOfInterestPruneTest, SinglePixelFrame) {
    const Frame f = makeFrame(1U, 1U, 64U, {{0, 0, 1, 1, 9}});
    const RoiCandidates out = testRegionsOfInterestPrune(f, Eigen::Vector2f(0.5F, 0.5F), kIntensityOnly);
    ASSERT_EQ(out.numCandidates, 1U);
    EXPECT_EQ(out.candidates[0].litPixelCount, 1U);
}

// A 5x5 grid of objects: the 2 x 2 closest spans form 4 real boxes, and only the first
// ROI_CANDIDATES_OUT_MAX are returned (the helper checks the cut slots are zero).
TEST(RegionsOfInterestPruneTest, AtMostTwoCandidatesReturned) {
    std::vector<TestObject> objects;
    for (const uint32_t r : {10U, 30U, 50U, 70U, 90U}) {
        for (const uint32_t c : {10U, 30U, 50U, 70U, 90U}) {
            objects.push_back({r, c, 2, 2, 100});
        }
    }
    const RoiCandidates out =
        testRegionsOfInterestPrune(makeFrame(kRows, kCols, kTile, objects), kCentralPoint, kIntensityOnly);
    EXPECT_EQ(out.numCandidates, ROI_CANDIDATES_OUT_MAX);
}

// ---------------------------------------------------------------------------
// Flyby scenes: is the target R1?
// ---------------------------------------------------------------------------
//
// Small scenes in the A1 camera window (682 x 500 px, 64 px tiles, reference at its center) with an
// 11 x 11 target near the reference, as in the A1 flyby. R1 may be larger than the target (merged spans
// stretch it); downstream only uses its center and pixel count, so it is correct as long as the
// target's center is inside it.

namespace {
constexpr uint32_t kSceneRows = 500;
constexpr uint32_t kSceneCols = 682;
constexpr uint32_t kSceneTile = 64;
const Eigen::Vector2f kSceneCentralPoint{341.0F, 250.0F};
constexpr float kSceneAlpha = 1.0F;  // intensity / area

//! The target's center lies inside R1.
::testing::AssertionResult targetIsR1(const RoiCandidates& out, const TestObject& target) {
    const uint32_t row = target.row + (target.height / 2U);
    const uint32_t col = target.col + (target.width / 2U);
    if (out.numCandidates > 0U) {
        const RoiCandidateEntry& r1 = out.candidates[0];
        if (row >= r1.row && row < r1.row + r1.height && col >= r1.col && col < r1.col + r1.width) {
            return ::testing::AssertionSuccess();
        }
    }
    auto failure = ::testing::AssertionFailure();
    failure << "target center (row " << row << ", col " << col << ") is not inside R1";
    for (uint32_t i = 0; i < out.numCandidates; ++i) {
        const RoiCandidateEntry& e = out.candidates[i];
        failure << "\n  R" << (i + 1) << ": row " << e.row << " col " << e.col << " " << e.width << "x" << e.height;
    }
    return failure;
}

RoiCandidates runScene(const std::vector<TestObject>& objects) {
    return testRegionsOfInterestPrune(
        makeFrame(kSceneRows, kSceneCols, kSceneTile, objects), kSceneCentralPoint, kSceneAlpha);
}
}  // namespace

TEST(RegionsOfInterestPruneTest, SceneTargetAtReference) {
    const TestObject target{245, 336, 11, 11, 200};
    EXPECT_TRUE(targetIsR1(runScene({target}), target));
}

// Target 20 px left of the reference; a streak far away on other rows and columns.
TEST(RegionsOfInterestPruneTest, SceneOffCenterTargetWithFarStreak) {
    const TestObject target{241, 315, 11, 11, 200};
    const TestObject streak{100, 450, 9, 80, 200};
    EXPECT_TRUE(targetIsR1(runScene({target, streak}), target));
}

// Known limit: a horizontal streak above the target covers its columns, so the col spans merge and the target's
// box is stretched to the streak's width (11 x 81). With alpha = 1 its cost is 200 * 121 / 891 ~ 27, while the
// streak's own box keeps 200 per pixel, so the streak is R1 and the target's box R2 (the target is inside R2).
TEST(RegionsOfInterestPruneTest, SceneStreakStretchesBoxAndOutranksTarget) {
    const TestObject target{245, 336, 11, 11, 200};
    const TestObject streak{150, 300, 9, 81, 200};
    const RoiCandidates out = runScene({target, streak});
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(std::make_pair(out.candidates[0].row, out.candidates[0].col), std::make_pair(150U, 300U));
    EXPECT_EQ(std::make_pair(out.candidates[1].row, out.candidates[1].col), std::make_pair(245U, 300U));
}

// The same scene with the distance term on (distanceScale 50, distanceExponent 2): the streak's box is ~95 px from the
// reference, penalty (1 + 95.5 / 50)^2 ~ 8.5, while the target's stretched box is centered within 1 px of it. That
// outweighs the streak's ~7.4x cost advantage, so the target's box is R1 again.
TEST(RegionsOfInterestPruneTest, SceneStreakDistanceTermRestoresTarget) {
    const TestObject target{245, 336, 11, 11, 200};
    const TestObject streak{150, 300, 9, 81, 200};
    const Frame f = makeFrame(kSceneRows, kSceneCols, kSceneTile, {target, streak});
    EXPECT_TRUE(targetIsR1(testRegionsOfInterestPrune(f, kSceneCentralPoint, kSceneAlpha, 50.0F, 2.0F), target));
}

// ---------------------------------------------------------------------------
// Config
// ---------------------------------------------------------------------------

TEST(RegionsOfInterestPruneTest, SetupTest) { testRegionsOfInterestPruneSetup(); }

// An alpha outside [-1, 1] (e.g. 5, 1.01, -1.01, -5) or NaN cannot make a config, so the algorithm never runs with
// it: create() throws, and an algorithm keeps the last valid config it was given. A negative alpha no longer
// bypasses the cost function; bypassCostFunction does (BypassFlagSkipsCostFunction).
TEST(RegionsOfInterestPruneTest, AlphaOutOfRangeIsRejected) {
    for (const float alpha : {5.0F,
                              1.01F,
                              -1.01F,
                              -5.0F,
                              std::numeric_limits<float>::infinity(),
                              -std::numeric_limits<float>::infinity(),
                              std::numeric_limits<float>::quiet_NaN()}) {
        EXPECT_THROW((void)RegionsOfInterestPruneConfig::create(kCentralPoint, alpha), fsw::invalid_argument)
            << "alpha " << alpha;
    }
    RegionsOfInterestPruneAlgorithm alg{RegionsOfInterestPruneConfig::create(kCentralPoint, 1.0F)};
    EXPECT_THROW(alg.setConfig(RegionsOfInterestPruneConfig::create(kCentralPoint, 5.0F)), fsw::invalid_argument);
    const Frame f = equalDistanceSmallAndLarge();
    const RoiCandidates out = alg.update(Eigen::Vector2<uint32_t>(f.numCols, f.numRows),
                                         f.rowSums.data(),
                                         f.rowIntensities.data(),
                                         f.colSums.data(),
                                         f.colIntensities.data(),
                                         f.binGrid());
    ASSERT_EQ(out.numCandidates, 2U);
    EXPECT_EQ(out.candidates[0].row, kSmallRow) << "alpha 1 should still be in effect";
}

// setConfig() changes the reference point and alpha used by the next update().
TEST(RegionsOfInterestPruneTest, SetConfigUpdatesReferencePointAndAlpha) {
    const Frame diagonal = fiveObjectDiagonal();
    RegionsOfInterestPruneAlgorithm alg{
        RegionsOfInterestPruneConfig::create(Eigen::Vector2f(0.5F, 0.5F), kIntensityOnly)};
    const auto run = [&alg](const Frame& f) {
        return alg.update(Eigen::Vector2<uint32_t>(f.numCols, f.numRows),
                          f.rowSums.data(),
                          f.rowIntensities.data(),
                          f.colSums.data(),
                          f.colIntensities.data(),
                          f.binGrid());
    };
    EXPECT_EQ(corners(run(diagonal)).count({90U, 90U}), 0U);
    alg.setConfig(RegionsOfInterestPruneConfig::create(Eigen::Vector2f(99.0F, 99.0F), kIntensityOnly));
    EXPECT_EQ(corners(run(diagonal)).count({90U, 90U}), 1U);
    EXPECT_EQ(corners(run(diagonal)).count({10U, 10U}), 0U);

    const Frame sizes = equalDistanceSmallAndLarge();
    alg.setConfig(RegionsOfInterestPruneConfig::create(kCentralPoint, kIntensityOnly));
    EXPECT_EQ(run(sizes).candidates[0].row, kLargeRow);
    alg.setConfig(RegionsOfInterestPruneConfig::create(kCentralPoint, 1.0F));
    EXPECT_EQ(run(sizes).candidates[0].row, kSmallRow);
}

// ---------------------------------------------------------------------------
// Property tests on fixed frames
// ---------------------------------------------------------------------------

TEST(RegionsOfInterestPruneTest, OutputIsWellFormedOnSampleFrames) {
    std::vector<TestObject> grid;
    for (const uint32_t r : {5U, 37U, 61U, 88U}) {
        for (const uint32_t c : {3U, 44U, 59U, 97U}) {
            grid.push_back({r, c, 3, 2, (r * 7U) + c});
        }
    }
    const std::vector<Frame> frames{
        fiveObjectDiagonal(),
        makeFrame(kRows, kCols, kTile, {{20, 20, 3, 3, 100}, {26, 26, 3, 3, 100}}),
        makeFrame(kRows, kCols, kTile, grid),
        makeFrame(kRows, kCols, 7U, grid),
        makeFrame(kRows, kCols, 1U, grid),
    };
    // (distanceScale, distanceExponent): the default (distance term off) and the distance term on.
    const std::vector<std::pair<float, float>> distanceSettings{{DEFAULT_DISTANCE_SCALE, DEFAULT_DISTANCE_EXPONENT},
                                                                {50.0F, 2.0F}};
    for (const Frame& f : frames) {
        for (const float alpha : {-1.0F, -0.5F, 0.0F, 0.5F, 1.0F}) {
            for (const auto& [distanceScale, distanceExponent] : distanceSettings) {
                for (const bool bypass : {false, true}) {
                    propertyRegionsOfInterestPruneOutputIsWellFormed(
                        f, kCentralPoint, alpha, distanceScale, distanceExponent, bypass);
                    propertyRegionsOfInterestPruneOutputIsWellFormed(f,
                                                                     Eigen::Vector2f(0.5F, static_cast<float>(kRows)),
                                                                     alpha,
                                                                     distanceScale,
                                                                     distanceExponent,
                                                                     bypass);
                }
            }
        }
    }
}
