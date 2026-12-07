#ifndef F32XMERA_REGIONS_OF_INTEREST_SELECT_TYPES_H
#define F32XMERA_REGIONS_OF_INTEREST_SELECT_TYPES_H

#include "msgPayloadDef/definitions.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief POD representation of an integer 2-vector (Eigen::Vector2i), e.g. pixel coordinates.
 */
typedef struct {
    int32_t data[2];
} Vector2i_c;

/**
 * @brief Plain-old-data mirror of the C++ RegionOfInterest.
 */
typedef struct {
    double timeTag;                /*!< [s] time tag of the image which provided the region */
    Vector2i_c regionCorner;       /*!< [px] top-left corner pixel coordinate (x, y) */
    Vector2i_c regionSize;         /*!< [px] width and height of the region */
    Vector2i_c centerOfBrightness; /*!< [px] center of brightness coordinate (x, y) */
    int32_t numberOfPixels;        /*!< [-] number of pixels in the region */
} RegionOfInterest_c;

/**
 * @brief Plain-old-data mirror of the C++ RegionsOfInterestSelectConfig.
 *  - maxRoiSeparation must be > 0 and minimumDetectionSize >= 0
 *  - imageSize components must be > 0; windowCenter and windowSize components >= 0
 *  - a zero windowCenter, or a zero windowSize component, selects the full-image window;
 *    otherwise the window must lie inside the image
 */
typedef struct {
    int32_t maxRoiSeparation;     /*!< [px] max distance to barycenter for merging */
    int32_t minimumDetectionSize; /*!< [-] regions at or below this pixel count are ignored */
    Vector2i_c imageSize;         /*!< [px] image (width, height) */
    Vector2i_c windowCenter;      /*!< [px] window center (x, y) */
    Vector2i_c windowSize;        /*!< [px] window (width, height) */
} RegionsOfInterestSelectConfig_c;

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // F32XMERA_REGIONS_OF_INTEREST_SELECT_TYPES_H
