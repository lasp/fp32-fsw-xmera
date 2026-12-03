#ifndef F32XMERA_ATT_REF_CORRECTION_ALGORITHM_C_H
#define F32XMERA_ATT_REF_CORRECTION_ALGORITHM_C_H

#include "attRefCorrectionTypes.h"
#include "utilities/fsw/plainCAlgorithmDataTypes.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Opaque handle to the C++ AttRefCorrectionAlgorithm instance.
 */
typedef struct AttRefCorrectionAlgorithmHandle AttRefCorrectionAlgorithmHandle;

/**
 * @brief Report whether a configuration would be accepted by create/setConfig.
 * @param sigma_RR0 [-] fixed rotation of R wrt R0; must be finite.
 * @param direction [-] must be CORRECTION_DIRECTION_DIRECT_C or CORRECTION_DIRECTION_TRANSPOSED_C.
 * @return true when the configuration is valid. Never throws, so it can guard the throwing
 *         create/setConfig from an invalid configuration.
 */
bool AttRefCorrectionAlgorithm_validateConfig(const Vector3f_c* sigma_RR0, CorrectionDirection_c direction);

/**
 * @brief Construct a new AttRefCorrectionAlgorithm instance from the supplied configuration.
 * @param sigma_RR0 [-] fixed rotation of R wrt R0; must be finite.
 * @param direction [-] DIRECT applies sigma_RR0, TRANSPOSED applies the transpose of its DCM.
 * @return Pointer to a new AttRefCorrectionAlgorithm (must be destroyed).
 * Validate the configuration with validateConfig first; invalid input throws.
 */
AttRefCorrectionAlgorithmHandle* AttRefCorrectionAlgorithm_create(const Vector3f_c* sigma_RR0,
                                                                  CorrectionDirection_c direction);

/**
 * @brief Destroy a previously created AttRefCorrectionAlgorithm.
 * @param self Pointer to the instance to destroy.
 */
void AttRefCorrectionAlgorithm_destroy(AttRefCorrectionAlgorithmHandle* self);

/**
 * @brief Replace the algorithm's configuration at runtime. The new rotation applies at the next update.
 * @param self      Pointer to the instance.
 * @param sigma_RR0 [-] fixed rotation of R wrt R0; must be finite.
 * @param direction [-] DIRECT applies sigma_RR0, TRANSPOSED applies the transpose of its DCM.
 * Validate the configuration with validateConfig first; invalid input throws.
 */
void AttRefCorrectionAlgorithm_setConfig(AttRefCorrectionAlgorithmHandle* self,
                                         const Vector3f_c* sigma_RR0,
                                         CorrectionDirection_c direction);

/**
 * @brief Apply the fixed rotation to the input reference.
 * @param self   Pointer to the instance.
 * @param attRef Input reference attitude / rate / acceleration (mirrors AttRefMsgF32Payload).
 * @return AttRefCorrectionAttRef_c Output reference attitude / rate / acceleration.
 */
AttRefCorrectionAttRef_c AttRefCorrectionAlgorithm_update(const AttRefCorrectionAlgorithmHandle* self,
                                                          const AttRefCorrectionAttRef_c* attRef);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // F32XMERA_ATT_REF_CORRECTION_ALGORITHM_C_H
