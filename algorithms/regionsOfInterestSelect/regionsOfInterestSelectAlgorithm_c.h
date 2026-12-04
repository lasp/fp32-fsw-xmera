#ifndef F32XMERA_REGIONS_OF_INTEREST_SELECT_ALGORITHM_C_H
#define F32XMERA_REGIONS_OF_INTEREST_SELECT_ALGORITHM_C_H

#include "regionsOfInterestSelectTypes.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Opaque handle to the C++ RegionsOfInterestSelectAlgorithm instance.
 */
typedef struct RegionsOfInterestSelectAlgorithmHandle RegionsOfInterestSelectAlgorithmHandle;

/**
 * @brief Bounded array of detected regions, one entry per region slot.
 */
typedef struct {
    RegionOfInterest_c regions[MAX_NUMBER_REGIONS];
} RegionOfInterestArray_c;

/**
 * @brief Get the MAX_NUMBER_REGIONS constant for Ada validation.
 * @return The number of region slots in RegionOfInterestArray_c.
 */
uint32_t RegionsOfInterestSelectAlgorithm_getMaxNumberRegions(void);

/**
 * @brief Report whether a configuration would be accepted by create/setConfig.
 * @param config Pointer to the configuration to validate.
 * @return true when the configuration is valid. Never throws, so it can guard the
 *         throwing create/setConfig from an invalid configuration.
 */
bool RegionsOfInterestSelectAlgorithm_validateConfig(const RegionsOfInterestSelectConfig_c* config);

/**
 * @brief Construct a new RegionsOfInterestSelectAlgorithm instance from the supplied configuration.
 * @param config Pointer to the configuration to apply (validated; throws on invalid input).
 * @return Pointer to a new RegionsOfInterestSelectAlgorithm handle (must be destroyed).
 */
RegionsOfInterestSelectAlgorithmHandle* RegionsOfInterestSelectAlgorithm_create(
    const RegionsOfInterestSelectConfig_c* config);

/**
 * @brief Destroy a previously created RegionsOfInterestSelectAlgorithm.
 * @param self Pointer to the handle to destroy.
 */
void RegionsOfInterestSelectAlgorithm_destroy(RegionsOfInterestSelectAlgorithmHandle* self);

/**
 * @brief Replace the algorithm's configuration at runtime.
 * @param self   Pointer to the handle.
 * @param config Pointer to the configuration to apply (validated; throws on invalid input).
 */
void RegionsOfInterestSelectAlgorithm_setConfig(RegionsOfInterestSelectAlgorithmHandle* self,
                                                const RegionsOfInterestSelectConfig_c* config);

/**
 * @brief Select the key region of interest from the detected regions.
 * @param self    Pointer to the handle.
 * @param regions Pointer to the detected regions.
 * @return The selected region; all fields zero when no region qualifies.
 */
RegionOfInterest_c RegionsOfInterestSelectAlgorithm_update(const RegionsOfInterestSelectAlgorithmHandle* self,
                                                           const RegionOfInterestArray_c* regions);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // F32XMERA_REGIONS_OF_INTEREST_SELECT_ALGORITHM_C_H
