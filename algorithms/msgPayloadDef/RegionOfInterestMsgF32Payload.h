#ifndef REGION_OF_INTEREST_F32_H
#define REGION_OF_INTEREST_F32_H

/*! @brief Regions of interest */
typedef struct {
    double timeTag;           //!< [sec] time tag of the image which provided the region(s)
    int cornerX;              //!< [pix] top-left corner pixel coordinate x
    int cornerY;              //!< [pix] top-left corner pixel coordinate y
    int width;                //!< [pix] region width
    int height;               //!< [pix] region height
    int numberOfPixels;       //!< [-] number of pixels in the region
    int centerOfBrightnessX;  //!< [pix] center brightness pixel coordinate x
    int centerOfBrightnessY;  //!< [pix] center brightness pixel coordinate y
} RegionOfInterestMsgF32Payload;

#endif
