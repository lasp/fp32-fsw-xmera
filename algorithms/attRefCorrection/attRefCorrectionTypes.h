#ifndef F32XMERA_ATT_REF_CORRECTION_TYPES_H
#define F32XMERA_ATT_REF_CORRECTION_TYPES_H

#include "utilities/fsw/plainCAlgorithmDataTypes.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief C mirror of the C++ CorrectionDirection enum class. The values must match attRefCorrectionAlgorithm.h.
 */
typedef enum { CORRECTION_DIRECTION_DIRECT_C = 0, CORRECTION_DIRECTION_TRANSPOSED_C = 1 } CorrectionDirection_c;

/**
 * @brief Plain-old-data mirror of the C++ AttRefCorrectionAttRef fields, shaped like AttRefMsgF32Payload.
 * Used for both the input reference and the corrected reference.
 *  - sigma_RN    [-]       reference MRP attitude wrt inertial N
 *  - omega_RN_N  [rad/s]   reference angular velocity in N-frame components
 *  - domega_RN_N [rad/s^2] reference angular acceleration in N-frame components
 */
typedef struct {
    Vector3f_c sigma_RN;
    Vector3f_c omega_RN_N;
    Vector3f_c domega_RN_N;
} AttRefCorrectionAttRef_c;

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // F32XMERA_ATT_REF_CORRECTION_TYPES_H
