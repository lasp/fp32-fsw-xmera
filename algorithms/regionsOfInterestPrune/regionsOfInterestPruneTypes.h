#ifndef F32XMERA_REGIONS_OF_INTEREST_PRUNE_TYPES_H
#define F32XMERA_REGIONS_OF_INTEREST_PRUNE_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Capacity of RoiCandidates_c.candidates; update() fills at most ROI_CANDIDATES_OUT_MAX (2) of them. Must
   match ROI_CANDIDATES_MAX in regionsOfInterestPruneAlgorithm.h (enforced by a static_assert in the
   C shim). */
#define REGIONS_OF_INTEREST_PRUNE_ROI_CANDIDATES_MAX 4

/**
 * @brief Plain-old-data mirror of the C++ RoiCandidateEntry.
 *  - row, col       [px] top-left corner of the bounding box
 *  - height, width  [px] bounding box size
 *  - litPixelCount  [-]  lit pixels of the box: min(row-span lit pixels, col-span lit pixels)
 *  - intensity      [-]  estimated intensity, min(row-span intensity sum, col-span intensity sum)
 *  - mismatchFactor [-]  M = 1 + span mismatch, in [1, 3] with 2 row x 2 col spans; 1 otherwise
 *  - score [-] ranking score (higher wins), intensity / ((width * height)^alphaAreaPruneScaling * M
 *                        * (1 + d / distanceScale)^distanceExponent), d the distance from the box center to the
 *                        reference point; 0 when bypassed
 */
typedef struct {
    uint32_t row;
    uint32_t col;
    uint32_t height;
    uint32_t width;
    uint32_t litPixelCount;
    uint64_t intensity;
    float mismatchFactor;
    float score;
} RoiCandidateEntry_c;

/**
 * @brief Plain-old-data mirror of the C++ RoiCandidates.
 *  - numCandidates carries the number of valid entries in candidates
 *  - candidates[i] for i < numCandidates is sorted by score descending, ties broken by
 *    distance to the reference point ascending (when the cost function is bypassed: by distance ascending,
 *    ties kept in formation order); trailing slots are zero
 */
typedef struct {
    uint32_t numCandidates;
    RoiCandidateEntry_c candidates[REGIONS_OF_INTEREST_PRUNE_ROI_CANDIDATES_MAX];
} RoiCandidates_c;

/**
 * @brief Plain-old-data mirror of the C++ RoiBinGrid.
 *  - regionSize     [px] tile edge length
 *  - numRegionRows  [-]  number of tile rows, = ceil(numRows / regionSize)
 *  - numRegionCols  [-]  number of tile columns, = ceil(numCols / regionSize)
 *  - litCounts      [-]  above-threshold pixel count per tile, row-major (numLitCounts entries)
 *  - numLitCounts   [-]  must equal numRegionRows * numRegionCols, otherwise no candidates are returned
 */
typedef struct {
    uint32_t regionSize;
    uint32_t numRegionRows;
    uint32_t numRegionCols;
    const uint32_t* litCounts;
    uint32_t numLitCounts;
} RoiBinGrid_c;

/**
 * @brief POD representation of a float 2-vector (Eigen::Vector2f): x is the column, y the row [px].
 */
typedef struct {
    float x;
    float y;
} Vector2f_c;

/**
 * @brief Plain-old-data mirror of the C++ RegionsOfInterestPruneConfig.
 *  - centralPoint [px]: absolute reference point (x = column, y = row) as a fractional position on the pixel
 *    edges: pixel p covers [p, p + 1], so its center is p + 0.5 (cornerX/cornerY are pixel numbers). Must be
 *    strictly inside the image, 0 < centralPoint.x < MAX_IMAGE_COLS (4096) and
 *    0 < centralPoint.y < MAX_IMAGE_ROWS (3000) (regionsOfInterestPruneAlgorithm.h); NaN is rejected.
 *  - alphaAreaPruneScaling [-]: in [-1, 1]; the area exponent in the cost. Any other
 *    value is rejected.
 *  - distanceScale [px]: above 0 and finite; d0 in the cost's distance term (1 + d / d0)^g. Default 50
 *    (DEFAULT_DISTANCE_SCALE).
 *  - distanceExponent [-]: in [0, 5] (MAX_DISTANCE_EXPONENT), not NaN; g in the distance term, 0 turns it off.
 *    Default 0 (DEFAULT_DISTANCE_EXPONENT).
 *  - bypassCostFunction [-]: true ranks the boxes by distance only, without the cost function. Default false.
 *  alphaAreaPruneScaling, distanceScale and distanceExponent are not used when the cost function is bypassed,
 *  but are still validated.
 */
typedef struct {
    Vector2f_c centralPoint;
    float alphaAreaPruneScaling;
    float distanceScale;
    float distanceExponent;
    bool bypassCostFunction;
} RegionsOfInterestPruneConfig_c;

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // F32XMERA_REGIONS_OF_INTEREST_PRUNE_TYPES_H
