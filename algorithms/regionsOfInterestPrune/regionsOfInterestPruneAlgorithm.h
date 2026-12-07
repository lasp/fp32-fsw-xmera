#ifndef F32XMERA_REGIONS_OF_INTEREST_PRUNE_ALGORITHM_H
#define F32XMERA_REGIONS_OF_INTEREST_PRUNE_ALGORITHM_H

#include "utilities/fsw/freestandingInvalidArgument.h"

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <limits>
#include <span>

static constexpr uint32_t ROW_SPANS_MAX = 2;  //!< Number of row spans kept (closest to the reference row)
static constexpr uint32_t COL_SPANS_MAX = 2;  //!< Number of col spans kept (closest to the reference col)

//!< Capacity of RoiCandidates: the full row-span x col-span cross-product, so no candidate is ever dropped for
//!< lack of room. update() returns at most ROI_CANDIDATES_OUT_MAX of them.
static constexpr uint32_t ROI_CANDIDATES_MAX = ROW_SPANS_MAX * COL_SPANS_MAX;

//!< Number of ranked candidates update() returns: the list is cut to the first ROI_CANDIDATES_OUT_MAX after ranking.
static constexpr uint32_t ROI_CANDIDATES_OUT_MAX = 2;
static_assert(ROI_CANDIDATES_OUT_MAX <= ROI_CANDIDATES_MAX, "cannot return more candidates than are formed");

static constexpr uint32_t MAX_IMAGE_ROWS = 3000;  //!< [px] Full camera image height
static constexpr uint32_t MAX_IMAGE_COLS = 4096;  //!< [px] Full camera image width

//!< [-] Largest lit-pixel sum a span can have: one count per row or column of the full image (update() rejects a
//!< larger image), each at most UINT16_MAX. It fits in uint32_t, so litPixelCount needs no runtime cap.
static constexpr uint64_t MAX_SPAN_LIT_PIXELS =
    static_cast<uint64_t>(MAX_IMAGE_COLS > MAX_IMAGE_ROWS ? MAX_IMAGE_COLS : MAX_IMAGE_ROWS) *
    std::numeric_limits<uint16_t>::max();
static_assert(MAX_SPAN_LIT_PIXELS <= std::numeric_limits<uint32_t>::max(), "litPixelCount must fit in uint32_t");

//!< [px] Default reference column (image center).
static constexpr float DEFAULT_CENTRAL_POINT_X = static_cast<float>(MAX_IMAGE_COLS) / 2.0F;
//!< [px] Default reference row (image center).
static constexpr float DEFAULT_CENTRAL_POINT_Y = static_cast<float>(MAX_IMAGE_ROWS) / 2.0F;

//!< alphaAreaPruneScaling: in [-1, 1], the area exponent alpha in the cost. Any other value, NaN included, is
//!< rejected. The cost function is switched off with bypassCostFunction, not with alpha.
static constexpr float MIN_ALPHA_AREA_PRUNE_SCALING = -1.0F;     //!< [-] Lowest accepted value: multiplies by area
static constexpr float MAX_ALPHA_AREA_PRUNE_SCALING = 1.0F;      //!< [-] Highest accepted value: divides by area
static constexpr float DEFAULT_ALPHA_AREA_PRUNE_SCALING = 0.0F;  //!< [-] Default: area ignored

//!< Distance term of the cost: the cost is divided by (1 + d / distanceScale)^distanceExponent, with d the distance
//!< from the box center to the reference point. distanceScale is the distance at which (with exponent 1) a box keeps
//!< half its cost; distanceExponent sets how strongly distance counts, 0 turning the term off.
static constexpr float DEFAULT_DISTANCE_SCALE = 50.0F;    //!< [px] Default distanceScale
static constexpr float DEFAULT_DISTANCE_EXPONENT = 0.0F;  //!< [-] Default distanceExponent: distance term off
static constexpr float MAX_DISTANCE_EXPONENT = 5.0F;      //!< [-] Highest accepted distanceExponent

/*! @brief Bounding-box candidate: corner, size, lit pixel count, intensity, mismatch factor and score. */
struct RoiCandidateEntry {
    uint32_t row{};            //!< [px] Top-left row of the bounding box
    uint32_t col{};            //!< [px] Top-left column of the bounding box
    uint32_t height{};         //!< [px] Height of the bounding box
    uint32_t width{};          //!< [px] Width of the bounding box
    uint32_t litPixelCount{};  //!< [-] Lit pixels: min(row-span lit pixels, col-span lit pixels)
    uint64_t intensity{};      //!< [-] Estimated intensity: min(row-span intensity sum, col-span intensity sum)
    float mismatchFactor{};    //!< [-] M = 1 + m(row span, col span) in [1, 3] with 2 x 2 spans; 1 otherwise
    //!< [-] Ranking score, higher wins: intensity / (area^alpha * M * (1 + d / d0)^g); 0 in bypass
    float score{};
};

/*! @brief Bin grid of ROI tiles covering the image, used to drop candidates that touch no lit tile.
 *
 *  Tiles are regionSize x regionSize pixels in row-major order; tiles at the right and bottom edges
 *  can be smaller. litCounts[tileRow * numRegionCols + tileCol] is the number of above-threshold
 *  pixels in that tile. The grid must cover the image passed to update(): numRegionRows =
 *  ceil(numRows / regionSize), numRegionCols = ceil(numCols / regionSize), and litCounts holds
 *  exactly numRegionRows * numRegionCols entries. Otherwise update() treats the grid as unusable and
 *  returns no candidates.
 */
struct RoiBinGrid {
    uint32_t regionSize{};                //!< [px] Tile edge length
    uint32_t numRegionRows{};             //!< [-]  Number of tile rows
    uint32_t numRegionCols{};             //!< [-]  Number of tile columns
    std::span<const uint32_t> litCounts;  //!< [-]  Above-threshold pixel count per tile, row-major
};

/*! @brief Fixed-capacity candidate list: candidates[0..numCandidates) are valid.
 *
 *  Used through the whole pipeline (built, tile-filtered, costed, ranked in place, then cut).
 *  update() returns at most ROI_CANDIDATES_OUT_MAX, with the cut slots zeroed, sorted by score
 *  descending, ties broken by distance to the reference point ascending (with bypassCostFunction: by
 *  distance ascending, ties keeping the order the boxes were formed in).
 */
struct RoiCandidates {
    uint32_t numCandidates{};                                        //!< [-] Number of valid entries
    std::array<RoiCandidateEntry, ROI_CANDIDATES_MAX> candidates{};  //!< [-] Candidate boxes
};

/*! @brief Validated configuration for the regions-of-interest pruning algorithm.
 *
 *  The reference point used for span selection and candidate ranking is the absolute pixel
 *  position centralPoint: centralPoint.x() is the column, centralPoint.y() the row, in full-image pixels.
 *  It is a fractional position on the pixel edges (pixel p covers [p, p + 1], its center is p + 0.5, the image
 *  spans [0, MAX_IMAGE_COLS] x [0, MAX_IMAGE_ROWS] edge to edge), the same as the box centers
 *  (corner + size / 2) it is compared with, so it can be placed anywhere inside the image, between pixel centers
 *  included. The published cornerX/cornerY are pixel numbers instead (0 to MAX_IMAGE_COLS - 1). Defaults to the
 *  full-image center (DEFAULT_CENTRAL_POINT_X, DEFAULT_CENTRAL_POINT_Y).
 *
 *  bypassCostFunction selects how boxes are ranked:
 *    - true: the cost function is bypassed. Boxes are ranked by distance alone, equally close boxes keep the
 *      order they were formed in (closer row span first, then closer col span), and score is 0.
 *    - false (default): boxes are ranked by the cost
 *          score = intensity / (area^alpha * M * (1 + d / distanceScale)^distanceExponent),
 *      with alpha in [-1, 1]; equal costs are ordered by distance. alpha 0 ignores the area, 1 divides by it
 *      (favors smaller boxes), -1 multiplies by it (larger). d is the distance from the box center to
 *      the reference point: distanceExponent 0 ignores it, larger values favor boxes closer to the reference point.
 *  alphaAreaPruneScaling, distanceScale and distanceExponent are not used in bypass, but are still validated.
 *
 *  An instance can only exist if centralPoint is strictly inside the image, 0 < centralPoint.x() < MAX_IMAGE_COLS
 *  and 0 < centralPoint.y() < MAX_IMAGE_ROWS (the image edges are excluded), alphaAreaPruneScaling is in
 *  [MIN_ALPHA_AREA_PRUNE_SCALING, MAX_ALPHA_AREA_PRUNE_SCALING], distanceScale is above 0 and finite, and
 *  distanceExponent is in [0, MAX_DISTANCE_EXPONENT]. Construct via RegionsOfInterestPruneConfig::create(...);
 *  distanceScale and distanceExponent default to DEFAULT_DISTANCE_SCALE and DEFAULT_DISTANCE_EXPONENT (distance
 *  term off), and bypassCostFunction to false (cost used).
 */
class RegionsOfInterestPruneConfig final {
   public:
    static RegionsOfInterestPruneConfig create(const Eigen::Vector2f& centralPoint,
                                               float alphaAreaPruneScaling,
                                               float distanceScale = DEFAULT_DISTANCE_SCALE,
                                               float distanceExponent = DEFAULT_DISTANCE_EXPONENT,
                                               bool bypassCostFunction = false) {
        if (!isValidCentralPointX(centralPoint.x())) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestPrune: centralPoint.x must be in (0, MAX_IMAGE_COLS)");
        }
        if (!isValidCentralPointY(centralPoint.y())) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestPrune: centralPoint.y must be in (0, MAX_IMAGE_ROWS)");
        }
        if (!isValidAlphaAreaPruneScaling(alphaAreaPruneScaling)) {
            FSW_THROW_INVALID_ARGUMENT(
                "regionsOfInterestPrune: alphaAreaPruneScaling must be in [-1, 1] (use bypassCostFunction to bypass "
                "the cost function)");
        }
        if (!isValidDistanceScale(distanceScale)) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestPrune: distanceScale must be above 0 and finite");
        }
        if (!isValidDistanceExponent(distanceExponent)) {
            FSW_THROW_INVALID_ARGUMENT("regionsOfInterestPrune: distanceExponent must be in [0, 5]");
        }
        return {centralPoint, alphaAreaPruneScaling, distanceScale, distanceExponent, bypassCostFunction};
    }

    // Strictly inside the image: the edges 0 and MAX_IMAGE_COLS / MAX_IMAGE_ROWS are rejected. NaN fails both
    // comparisons, and +/-infinity is out of range.
    static bool isValidCentralPointX(float x) { return x > 0.0F && x < static_cast<float>(MAX_IMAGE_COLS); }
    static bool isValidCentralPointY(float y) { return y > 0.0F && y < static_cast<float>(MAX_IMAGE_ROWS); }
    // NaN fails both comparisons, and +/-infinity is out of range.
    static bool isValidAlphaAreaPruneScaling(float alpha) {
        return alpha >= MIN_ALPHA_AREA_PRUNE_SCALING && alpha <= MAX_ALPHA_AREA_PRUNE_SCALING;
    }
    // NaN fails both comparisons; +infinity is above the largest finite float.
    static bool isValidDistanceScale(float distanceScale) {
        return distanceScale > 0.0F && distanceScale <= std::numeric_limits<float>::max();
    }
    // NaN fails both comparisons.
    static bool isValidDistanceExponent(float distanceExponent) {
        return distanceExponent >= 0.0F && distanceExponent <= MAX_DISTANCE_EXPONENT;
    }

    Eigen::Vector2f getCentralPoint() const { return centralPoint; }
    float getAlphaAreaPruneScaling() const { return alphaAreaPruneScaling; }
    float getDistanceScale() const { return distanceScale; }
    float getDistanceExponent() const { return distanceExponent; }
    bool getBypassCostFunction() const { return bypassCostFunction; }

   private:
    // Private; only reached through the validated create().
    RegionsOfInterestPruneConfig(const Eigen::Vector2f& centralPoint,
                                 float alphaAreaPruneScaling,
                                 float distanceScale,
                                 float distanceExponent,
                                 bool bypassCostFunction)
        : centralPoint(centralPoint),
          alphaAreaPruneScaling(alphaAreaPruneScaling),
          distanceScale(distanceScale),
          distanceExponent(distanceExponent),
          bypassCostFunction(bypassCostFunction) {}

    Eigen::Vector2f centralPoint;  //!< [px] Reference point (x() = column, y() = row)
    float alphaAreaPruneScaling;   //!< [-] In [-1, 1]; the area exponent in the cost
    float distanceScale;           //!< [px] d0 in the distance term (1 + d / d0)^g
    float distanceExponent;        //!< [-] g in the distance term; 0 turns it off
    bool bypassCostFunction;       //!< [-] true: rank by distance only, the cost function is not used
};

/*! @brief algorithm for the regions-of-interest pruning stage.
 *
 *  Accepts the row/col above-threshold pixel sums, the row/col intensity sums and the bin grid of one image,
 *  and returns a RoiCandidates.  Pipeline stages:
 *    1. Single pass over rowSums / colSums: find contiguous non-zero spans, accumulate per-span
 *       pixel counts and intensities, and keep the ROW_SPANS_MAX / COL_SPANS_MAX spans whose
 *       midpoints are closest to the reference row / col (equally close: higher intensity, then more lit
 *       pixels, then the earlier span).
 *    2. Cross-product of the kept spans → bounding boxes with intensity = min(row, col span intensity) and,
 *       with 2 row and 2 col spans, mismatch factor M = 1 + m(row span, col span), so a ghost box whose spans
 *       disagree gets a larger M (see buildCandidates); M = 1 for any other span layout.
 *    3. Drop boxes that overlap no lit bin-grid tile.
 *    4. Score = intensity / (area^alpha * M * (1 + d / distanceScale)^distanceExponent), d the
 *       distance from the box center to the reference point; skipped (0) when bypassCostFunction is set.
 *    5. Sort by cost descending; ties by distance to the reference point ascending. In bypass, sort by
 *       distance ascending, ties keeping the order the boxes were formed in.
 *    6. Return the first ROI_CANDIDATES_OUT_MAX.
 */
class RegionsOfInterestPruneAlgorithm final {
   public:
    explicit RegionsOfInterestPruneAlgorithm(const RegionsOfInterestPruneConfig& config);

    void setConfig(const RegionsOfInterestPruneConfig& config);

    // imageSize: x() = numCols, y() = numRows. Row arrays have numRows entries, column arrays numCols.
    RoiCandidates update(const Eigen::Vector2<uint32_t>& imageSize,
                         const uint16_t* rowSums,
                         const uint32_t* rowIntensities,
                         const uint16_t* colSums,
                         const uint32_t* colIntensities,
                         const RoiBinGrid& binGrid) const;

   private:
    RegionsOfInterestPruneConfig cfg;

    //!< Contiguous non-zero run in a 1-D count array.
    struct SpanEntry {
        uint32_t start{};      //!< [px] First index of the span
        uint32_t length{};     //!< [px] Number of entries in the span
        uint64_t litPixels{};  //!< [-] Accumulated above-threshold pixel count over the span
        uint64_t intensity{};  //!< [-] Accumulated intensity over the span
        float distance{};      //!< [px] |span midpoint - reference coordinate|
    };
    //!< Fixed-capacity closest-K span list: data[0..count) are valid, sorted by distance ascending (ties: intensity,
    //!< then lit pixels, both descending).
    template <uint32_t Capacity>
    struct ClosestSpans {
        uint32_t count{};
        std::array<SpanEntry, Capacity> data{};
    };
    using RowClosestSpans = ClosestSpans<ROW_SPANS_MAX>;
    using ColClosestSpans = ClosestSpans<COL_SPANS_MAX>;

    // Step 1: find contiguous non-zero spans and keep the Capacity closest to `reference` in a single pass,
    // summing each span's counts and intensities.
    template <uint32_t Capacity>
    static ClosestSpans<Capacity> findClosestSpans(std::span<const uint16_t> counts,
                                                   std::span<const uint32_t> intensities,
                                                   float reference);

    // Step 2: cross-product of closest row/col spans → bounding-box candidates with their mismatch factor M.
    static RoiCandidates buildCandidates(const RowClosestSpans& rowSpans, const ColClosestSpans& colSpans);

    // Step 3: drop candidates that overlap no lit tile of the bin grid.
    static RoiCandidates filterByLitTiles(const RoiCandidates& candidates, const RoiBinGrid& binGrid);
    static bool isBinGridUsable(const RoiBinGrid& binGrid, const Eigen::Vector2<uint32_t>& imageSize);
    static bool touchesLitTile(const RoiCandidateEntry& candidate, const RoiBinGrid& binGrid);

    // Step 4: set each candidate's score = intensity / (area^alpha * M * (1 + d / d0)^g).
    static void computeCost(RoiCandidates& candidates,
                            const RegionsOfInterestPruneConfig& config,
                            float referenceRow,
                            float referenceCol);

    // Step 5: sort candidates in place by cost descending, ties by distance to the reference point ascending; in
    // bypass by distance ascending, ties kept in formation order.
    static void rankCandidates(RoiCandidates& candidates, float referenceRow, float referenceCol, bool bypassCost);
};

#endif
