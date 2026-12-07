#include "regionsOfInterestPruneAlgorithm.h"

#include <math.h>
#include <algorithm>
#include <limits>

RegionsOfInterestPruneAlgorithm::RegionsOfInterestPruneAlgorithm(const RegionsOfInterestPruneConfig& config)
    : cfg(config) {
    setConfig(config);
}

void RegionsOfInterestPruneAlgorithm::setConfig(const RegionsOfInterestPruneConfig& config) { this->cfg = config; }

/*! Update method for the regions-of-interest pruning algorithm.  Orchestrates
 *  the pipeline steps and returns a fully populated RoiCandidates.
 @return RoiCandidates  At most ROI_CANDIDATES_OUT_MAX candidates, sorted by score (descending, higher first),
                        ties broken by distance from the box center to the reference point (ascending). When
                        bypassCostFunction is set: sorted by distance (ascending), ties
                        kept in formation order.
 @param imageSize       [px] Image the arrays describe: x() = numCols (width), y() = numRows (height).
 @param rowSums         Pointer to the per-row above-threshold pixel sums (length numRows).
 @param rowIntensities  Pointer to the per-row intensity sums (length numRows).
 @param colSums         Pointer to the per-column above-threshold pixel sums (length numCols).
 @param colIntensities  Pointer to the per-column intensity sums (length numCols).
 @param binGrid         Bin grid of lit tiles covering the same image; candidates touching no lit tile are dropped.
*/
RoiCandidates RegionsOfInterestPruneAlgorithm::update(const Eigen::Vector2<uint32_t>& imageSize,
                                                      const uint16_t* rowSums,
                                                      const uint32_t* rowIntensities,
                                                      const uint16_t* colSums,
                                                      const uint32_t* colIntensities,
                                                      const RoiBinGrid& binGrid) const {
    const uint32_t numRows = imageSize.y();
    const uint32_t numCols = imageSize.x();
    // An image larger than the full camera image is rejected: the arrays hold at most that many entries, and
    // MAX_SPAN_LIT_PIXELS (litPixelCount fits in 32 bits) relies on it.
    if (numRows > MAX_IMAGE_ROWS || numCols > MAX_IMAGE_COLS) {
        return RoiCandidates{};
    }

    // Reference point (centralPoint.x() = col, centralPoint.y() = row).
    const Eigen::Vector2i centralPoint = this->cfg.getCentralPoint();
    const auto referenceRow = static_cast<float>(centralPoint.y());
    const auto referenceCol = static_cast<float>(centralPoint.x());

    // Step 1: locate contiguous non-zero spans, keeping only the spans closest to the reference point
    // to bound the cross-product size.
    const RowClosestSpans rowSpans = findClosestSpans<ROW_SPANS_MAX>(
        std::span<const uint16_t>(rowSums, numRows), std::span<const uint32_t>(rowIntensities, numRows), referenceRow);
    const ColClosestSpans colSpans = findClosestSpans<COL_SPANS_MAX>(
        std::span<const uint16_t>(colSums, numCols), std::span<const uint32_t>(colIntensities, numCols), referenceCol);

    // Step 2: form bounding boxes from the cross-product of the kept spans; with 2 row x 2 col spans each box gets
    // the mismatch factor M of its row and col span, which lowers the cost of ghost boxes in Step 4.
    const RoiCandidates allCandidates = buildCandidates(rowSpans, colSpans);

    // Step 3: keep only boxes that overlap at least one lit tile. A grid that does not cover this image cannot
    // confirm any box, so it yields no candidates.
    if (!isBinGridUsable(binGrid, imageSize)) {
        return RoiCandidates{};
    }
    RoiCandidates rankedCandidates = filterByLitTiles(allCandidates, binGrid);

    // Step 4: cost = intensity / (area^alpha * M * (1 + d / d0)^g), unless bypassCostFunction is set.
    const bool bypassCost = this->cfg.getBypassCostFunction();
    if (!bypassCost) {
        computeCost(rankedCandidates, this->cfg, referenceRow, referenceCol);
    }

    // Step 5: sort by cost descending, ties by distance to the reference point; in bypass by distance, ties kept in
    // formation order.
    rankCandidates(rankedCandidates, referenceRow, referenceCol, bypassCost);

    // Step 6: keep only the top ROI_CANDIDATES_OUT_MAX ranked candidates; clear the slots that are cut.
    for (uint32_t i = ROI_CANDIDATES_OUT_MAX; i < rankedCandidates.numCandidates; ++i) {
        rankedCandidates.candidates[i] = RoiCandidateEntry{};
    }
    rankedCandidates.numCandidates = std::min(rankedCandidates.numCandidates, ROI_CANDIDATES_OUT_MAX);
    return rankedCandidates;
}

namespace {
/*! Relative mismatch |a - b| / max(a, b) in [0, 1]; 0 when both are zero.
 @return Relative mismatch of a and b.
 @param a  First non-negative value.
 @param b  Second non-negative value.
*/
float relativeMismatch(uint64_t a, uint64_t b) {
    const uint64_t larger = std::max(a, b);
    if (larger == 0U) {
        return 0.0F;
    }
    const uint64_t difference = (a > b) ? (a - b) : (b - a);
    return static_cast<float>(difference) / static_cast<float>(larger);
}

/*! Euclidean distance from a candidate box's center to the reference point. The cost's distance term and the
 *  tie-break in rankCandidates both use this distance.
 @return [px] Distance from the candidate's box center to (referenceRow, referenceCol).
 @param candidate    Candidate box.
 @param referenceRow Reference point row coordinate.
 @param referenceCol Reference point column coordinate.
*/
// NOLINTBEGIN(bugprone-easily-swappable-parameters) -- referenceRow/referenceCol are a legitimately
// paired 2-D point (the reference point); this shape is intentional.
float distanceToReference(const RoiCandidateEntry& candidate, float referenceRow, float referenceCol) {
    const float candidateCenterRow = static_cast<float>(candidate.row) + (static_cast<float>(candidate.height) / 2.0F);
    const float candidateCenterCol = static_cast<float>(candidate.col) + (static_cast<float>(candidate.width) / 2.0F);
    const float dRow = candidateCenterRow - referenceRow;
    const float dCol = candidateCenterCol - referenceCol;
    return sqrtf((dRow * dRow) + (dCol * dCol));
}
// NOLINTEND(bugprone-easily-swappable-parameters)
}  // namespace

/*! Scans a 1-D count array for contiguous non-zero spans and keeps the Capacity spans whose midpoints
 *  (start + length/2) are closest to the reference coordinate, in a single forward pass.  Each
 *  finished span is insertion-sorted into a fixed-capacity buffer (O(N * Capacity)). Spans are ranked by
 *  distance ascending; equally close spans by intensity descending, then by lit pixel count descending; spans
 *  equal on all three keep their scan order (the earlier span wins). When the buffer is full, a span replaces
 *  the current last one only if it ranks strictly before it.  Spans are found from the counts; each span also
 *  sums the matching intensities.
 @return ClosestSpans holding at most Capacity spans, sorted by distance ascending.
 @param counts       Span over the 1-D above-threshold pixel count array.
 @param intensities  Span over the 1-D intensity array, same length as counts.
 @param reference  [px] Reference coordinate along this axis (reference row or reference col).
*/
template <uint32_t Capacity>
RegionsOfInterestPruneAlgorithm::ClosestSpans<Capacity> RegionsOfInterestPruneAlgorithm::findClosestSpans(
    std::span<const uint16_t> counts,
    std::span<const uint32_t> intensities,
    float reference) {
    // Closer first; equally close: brighter first, then more lit pixels first.
    const auto ranksBefore = [](const SpanEntry& a, const SpanEntry& b) {
        if (a.distance < b.distance || b.distance < a.distance) {
            return a.distance < b.distance;
        }
        if (a.intensity != b.intensity) {
            return a.intensity > b.intensity;
        }
        return a.litPixels > b.litPixels;
    };

    ClosestSpans<Capacity> closest;
    const auto n = static_cast<uint32_t>(counts.size());
    uint32_t pos = 0;
    while (pos < n) {
        if (counts[pos] == 0) {
            ++pos;
            continue;
        }

        const uint32_t spanStart = pos;
        uint64_t litPixels = 0;
        uint64_t intensity = 0;  // 64-bit: a span of many rows can exceed uint32_t
        while (pos < n && counts[pos] != 0) {
            litPixels += counts[pos];
            intensity += intensities[pos];
            ++pos;
        }
        const uint32_t length = pos - spanStart;
        const float midpoint = static_cast<float>(spanStart) + (static_cast<float>(length) / 2.0F);
        const float distance = fabsf(midpoint - reference);
        const SpanEntry span{
            .start = spanStart, .length = length, .litPixels = litPixels, .intensity = intensity, .distance = distance};

        // Append if there is room, otherwise overwrite the last kept span if this one ranks before it.
        uint32_t slot = 0;
        if (closest.count < Capacity) {
            slot = closest.count++;
        } else if (ranksBefore(span, closest.data[Capacity - 1])) {
            slot = Capacity - 1;
        } else {
            continue;
        }
        // Insert the new span after every kept span that does not rank after it, so data[0..count) stays sorted and
        // fully tied spans keep their scan order. upper_bound finds that place; shift_right moves the later spans one
        // slot right (dropping the last when the list was full).
        const std::span<SpanEntry> kept{closest.data};
        const auto insertAt = std::upper_bound(kept.begin(), kept.begin() + slot, span, ranksBefore);
        std::shift_right(insertAt, kept.begin() + slot + 1, 1);
        *insertAt = span;
    }
    return closest;
}

/*! Forms bounding-box candidates from the cross-product of the closest row and col spans.
 *  The estimated intensity for each box is min(row-span intensity, col-span intensity) — the tightest
 *  upper bound obtainable from 1-D projections alone. The lit pixel count is bounded the same way:
 *  litPixelCount = min(row-span lit pixels, col-span lit pixels), at most MAX_SPAN_LIT_PIXELS. It is exact for an
 *  object that shares no rows and no columns with another lit pixel. score is set later by computeCost.
 *
 *  Each box also gets a mismatch factor M. Two objects A and B whose rows and columns do not overlap give
 *  2 row spans and 2 col spans, and the cross-product forms 4 boxes: the 2 real ones plus 2 "ghosts" that pair
 *  A's rows with B's columns and vice versa. A real box's row span and col span project the same object, so
 *  their above-threshold pixel counts agree, and so do their intensity sums; a ghost box pairs two different
 *  objects. With 2 x 2 spans each box therefore gets
 *      M = 1 + |P_r - P_c| / max(P_r, P_c) + |I_r - I_c| / max(I_r, I_c)   in [1, 3],
 *  which divides the box's cost in Step 4: a perfect match keeps its cost, a ghost loses up to 2/3 of it. No box
 *  is removed. With any other span layout (1 x 1, 1 x 2, 2 x 1) no ghost can form, and a span holding two objects
 *  would mismatch a real box, so M = 1.
 @return RoiCandidates with one entry per (row span × col span) pair.
 @param rowSpans  Closest row spans selected by findClosestSpans (Step 1).
 @param colSpans  Closest col spans selected by findClosestSpans (Step 1).
*/
RoiCandidates RegionsOfInterestPruneAlgorithm::buildCandidates(const RowClosestSpans& rowSpans,
                                                               const ColClosestSpans& colSpans) {
    RoiCandidates candidates{};
    const bool canFormGhosts = (rowSpans.count == 2U) && (colSpans.count == 2U);
    for (uint32_t rowIdx = 0; rowIdx < rowSpans.count; ++rowIdx) {
        const SpanEntry& rowSpan = rowSpans.data[rowIdx];
        for (uint32_t colIdx = 0; colIdx < colSpans.count; ++colIdx) {
            const SpanEntry& colSpan = colSpans.data[colIdx];
            const float mismatch = canFormGhosts ? relativeMismatch(rowSpan.litPixels, colSpan.litPixels) +
                                                       relativeMismatch(rowSpan.intensity, colSpan.intensity)
                                                 : 0.0F;
            candidates.candidates[candidates.numCandidates++] = {
                .row = rowSpan.start,
                .col = colSpan.start,
                .height = rowSpan.length,
                .width = colSpan.length,
                .litPixelCount = static_cast<uint32_t>(std::min(rowSpan.litPixels, colSpan.litPixels)),
                .intensity = std::min(rowSpan.intensity, colSpan.intensity),
                .mismatchFactor = 1.0F + mismatch};
        }
    }
    return candidates;
}

/*! Checks that the bin grid covers the image the candidates were built from: a non-zero tile size,
 *  ceil(imageSize.y() / regionSize) tile rows, ceil(imageSize.x() / regionSize) tile columns, and exactly one
 *  lit count per tile. Every candidate box then lies inside the grid, so the overlap lookup stays in bounds.
 @return true when the grid matches the image.
 @param binGrid    Bin grid to check.
 @param imageSize  [px] Image the sums were taken over: x() = width (numCols), y() = height (numRows).
*/
bool RegionsOfInterestPruneAlgorithm::isBinGridUsable(const RoiBinGrid& binGrid,
                                                      const Eigen::Vector2<uint32_t>& imageSize) {
    if (binGrid.regionSize == 0U) {
        return false;
    }
    // 64-bit so the ceil-division cannot wrap for any regionSize.
    const uint64_t expectedRows = (static_cast<uint64_t>(imageSize.y()) + binGrid.regionSize - 1U) / binGrid.regionSize;
    const uint64_t expectedCols = (static_cast<uint64_t>(imageSize.x()) + binGrid.regionSize - 1U) / binGrid.regionSize;
    const uint64_t numTiles = static_cast<uint64_t>(binGrid.numRegionRows) * binGrid.numRegionCols;
    return binGrid.numRegionRows == expectedRows && binGrid.numRegionCols == expectedCols &&
           numTiles == binGrid.litCounts.size();
}

/*! Checks whether a candidate box overlaps at least one lit tile (a tile with a non-zero lit count). Only the
 *  tiles the box covers are visited (rows row/regionSize .. (row+height-1)/regionSize, same for columns), and the
 *  search stops at the first lit one. Tiles at the box edge usually extend past it, so a lit tile can hold lit
 *  pixels outside the box itself.
 @return true if any covered tile has a non-zero lit count.
 @param candidate  Candidate box (non-empty, inside the grid; see isBinGridUsable).
 @param binGrid    Usable bin grid.
*/
bool RegionsOfInterestPruneAlgorithm::touchesLitTile(const RoiCandidateEntry& candidate, const RoiBinGrid& binGrid) {
    const uint32_t firstTileRow = candidate.row / binGrid.regionSize;
    const uint32_t lastTileRow = (candidate.row + candidate.height - 1U) / binGrid.regionSize;
    const uint32_t firstTileCol = candidate.col / binGrid.regionSize;
    const uint32_t lastTileCol = (candidate.col + candidate.width - 1U) / binGrid.regionSize;
    for (uint32_t tileRow = firstTileRow; tileRow <= lastTileRow; ++tileRow) {
        for (uint32_t tileCol = firstTileCol; tileCol <= lastTileCol; ++tileCol) {
            if (binGrid.litCounts[(tileRow * binGrid.numRegionCols) + tileCol] > 0U) {
                return true;
            }
        }
    }
    return false;
}

/*! Drops candidates whose box overlaps no lit tile (see touchesLitTile), keeping the survivors in their original
 *  order and unchanged. The tile counts are used only for this check; litPixelCount comes from the spans (Step 2).
 @return RoiCandidates holding only the candidates that touch a lit tile.
 @param candidates  Candidates from buildCandidates (Step 2).
 @param binGrid     Usable bin grid (see isBinGridUsable).
*/
RoiCandidates RegionsOfInterestPruneAlgorithm::filterByLitTiles(const RoiCandidates& candidates,
                                                                const RoiBinGrid& binGrid) {
    RoiCandidates kept{};
    for (uint32_t i = 0; i < candidates.numCandidates; ++i) {
        if (touchesLitTile(candidates.candidates[i], binGrid)) {
            kept.candidates[kept.numCandidates++] = candidates.candidates[i];
        }
    }
    return kept;
}

/*! Sets each candidate's cost
 *      score = intensity / (area^alpha * M * (1 + d / d0)^g)
 *  with area = width * height (always >= 1, since every span has at least one entry), M the mismatch factor from
 *  buildCandidates (>= 1), d the distance from the box center to the reference point, d0 = distanceScale (> 0) and
 *  g = distanceExponent (in [0, MAX_DISTANCE_EXPONENT]). The exponent alpha lies in [-1, 1]: alpha = 0 ignores
 *  the area, 1 divides by it, -1 multiplies by it. The distance penalty (1 + d / d0)^g is >= 1 and equals 1 on the
 *  reference point; g = 0 makes it exactly 1, leaving the cost unchanged. Not called when bypassCostFunction is set.
 @param candidates    Candidates to update in place.
 @param config        Validated configuration: alphaAreaPruneScaling in [-1, 1], distanceScale, distanceExponent.
 @param referenceRow  [px] Reference point row coordinate (centralPoint.y()).
 @param referenceCol  [px] Reference point column coordinate (centralPoint.x()).
*/
// NOLINTBEGIN(bugprone-easily-swappable-parameters) -- referenceRow/referenceCol are a legitimately
// paired 2-D point; this shape is intentional.
void RegionsOfInterestPruneAlgorithm::computeCost(RoiCandidates& candidates,
                                                  const RegionsOfInterestPruneConfig& config,
                                                  float referenceRow,
                                                  float referenceCol) {
    const float areaExponent = config.getAlphaAreaPruneScaling();
    const float distanceScale = config.getDistanceScale();
    const float distanceExponent = config.getDistanceExponent();
    for (uint32_t i = 0; i < candidates.numCandidates; ++i) {
        RoiCandidateEntry& candidate = candidates.candidates[i];
        const auto area = static_cast<float>(candidate.width) * static_cast<float>(candidate.height);
        const float distance = distanceToReference(candidate, referenceRow, referenceCol);
        const float distancePenalty = powf(1.0F + (distance / distanceScale), distanceExponent);
        candidate.score = static_cast<float>(candidate.intensity) /
                          (powf(area, areaExponent) * candidate.mismatchFactor * distancePenalty);
    }
}
// NOLINTEND(bugprone-easily-swappable-parameters)

/*! Sorts candidates in place by score (descending — higher score wins). Candidates with equal score
 *  are ordered by distance from the box center to the reference point (ascending — closer wins). When the
 *  cost function is bypassed, candidates are sorted by distance alone. The sort is a stable insertion sort
 *  (std::upper_bound + std::shift_right, no allocation), so candidates equal on every key keep the order
 *  buildCandidates formed them in (closer row span first, then closer col span); the list holds at most
 *  ROI_CANDIDATES_MAX entries.
 @param candidates    Candidate list (score set unless bypassed); sorted in place.
 @param referenceRow  [px] Reference point row coordinate (centralPoint.y()).
 @param referenceCol  [px] Reference point column coordinate (centralPoint.x()).
 @param bypassCost    true when bypassCostFunction is set: rank by distance only.
*/
// NOLINTBEGIN(bugprone-easily-swappable-parameters) -- referenceRow/referenceCol are a legitimately
// paired 2-D point; this shape is intentional.
void RegionsOfInterestPruneAlgorithm::rankCandidates(RoiCandidates& candidates,
                                                     float referenceRow,
                                                     float referenceCol,
                                                     bool bypassCost) {
    const auto rankedBefore = [referenceRow, referenceCol, bypassCost](const RoiCandidateEntry& a,
                                                                       const RoiCandidateEntry& b) {
        if (!bypassCost && a.score != b.score) {
            return a.score > b.score;
        }
        return distanceToReference(a, referenceRow, referenceCol) < distanceToReference(b, referenceRow, referenceCol);
    };
    // Insertion sort: upper_bound finds the place after every entry that ranks before or ties with the new one, so
    // ties keep their order; shift_right moves the entries after it one slot right to make room.
    const std::span<RoiCandidateEntry> list{candidates.candidates};
    for (uint32_t i = 1; i < candidates.numCandidates; ++i) {
        const RoiCandidateEntry entry = list[i];
        const auto insertAt = std::upper_bound(list.begin(), list.begin() + i, entry, rankedBefore);
        std::shift_right(insertAt, list.begin() + i + 1, 1);
        *insertAt = entry;
    }
}
// NOLINTEND(bugprone-easily-swappable-parameters)
