#ifndef F32XMERA_REGIONS_OF_INTEREST_PRUNE_ALGORITHM_C_H
#define F32XMERA_REGIONS_OF_INTEREST_PRUNE_ALGORITHM_C_H

#include "regionsOfInterestPruneTypes.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Opaque handle to the C++ RegionsOfInterestPruneAlgorithm instance.
 */
typedef struct RegionsOfInterestPruneAlgorithmHandle RegionsOfInterestPruneAlgorithmHandle;

/**
 * @brief Get the REGIONS_OF_INTEREST_PRUNE_ROI_CANDIDATES_MAX constant for Ada validation.
 * @return The capacity of RoiCandidates_c.candidates; update() fills at most ROI_CANDIDATES_OUT_MAX (2) of them.
 */
uint32_t RegionsOfInterestPruneAlgorithm_getMaxCandidatesCount(void);

/**
 * @brief Report whether a configuration would be accepted by create/setConfig.
 * @param config Pointer to the configuration to validate.
 * @return true when the configuration is valid. Never throws, so it can guard the
 *         throwing create/setConfig from an invalid configuration.
 */
bool RegionsOfInterestPruneAlgorithm_validateConfig(const RegionsOfInterestPruneConfig_c* config);

/**
 * @brief Construct a new RegionsOfInterestPruneAlgorithm instance from the supplied configuration.
 * @param config Pointer to the configuration to apply (validated; throws on invalid input).
 * @return Pointer to a new RegionsOfInterestPruneAlgorithm (must be destroyed).
 * Validate the config with validateConfig first; invalid input throws.
 */
RegionsOfInterestPruneAlgorithmHandle* RegionsOfInterestPruneAlgorithm_create(
    const RegionsOfInterestPruneConfig_c* config);

/**
 * @brief Destroy a previously created RegionsOfInterestPruneAlgorithm.
 * @param self Pointer to the instance to destroy.
 */
void RegionsOfInterestPruneAlgorithm_destroy(RegionsOfInterestPruneAlgorithmHandle* self);

/**
 * @brief Replace the algorithm's configuration at runtime.
 * @param self   Pointer to the instance.
 * @param config Pointer to the configuration to apply (validated; throws on invalid input).
 */
void RegionsOfInterestPruneAlgorithm_setConfig(RegionsOfInterestPruneAlgorithmHandle* self,
                                               const RegionsOfInterestPruneConfig_c* config);

/**
 * @brief Find and rank bounding-box candidates from the row/column above-threshold pixel sums.
 * @param self     Pointer to the instance.
 * @param rowSums  Pointer to the per-row above-threshold pixel sums (length numRows).
 * @param numRows  Number of rows in rowSums.
 * @param colSums  Pointer to the per-column above-threshold pixel sums (length numCols).
 * @param numCols  Number of columns in colSums.
 * @param rowIntensities  Pointer to the per-row intensity sums (length numRows).
 * @param colIntensities  Pointer to the per-column intensity sums (length numCols).
 * @param binGrid  Pointer to the bin grid of the same image; candidates touching no lit tile are dropped.
 * @return At most ROI_CANDIDATES_OUT_MAX (2) candidates sorted by cost (scaledIntensity) descending, ties broken
 *         by distance to the reference point ascending (when the cost function is bypassed: by distance
 *         ascending, ties kept in formation order); trailing slots are zero.
 */
RoiCandidates_c RegionsOfInterestPruneAlgorithm_update(const RegionsOfInterestPruneAlgorithmHandle* self,
                                                       const uint16_t* rowSums,
                                                       uint32_t numRows,
                                                       const uint16_t* colSums,
                                                       uint32_t numCols,
                                                       const uint32_t* rowIntensities,
                                                       const uint32_t* colIntensities,
                                                       const RoiBinGrid_c* binGrid);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // F32XMERA_REGIONS_OF_INTEREST_PRUNE_ALGORITHM_C_H
