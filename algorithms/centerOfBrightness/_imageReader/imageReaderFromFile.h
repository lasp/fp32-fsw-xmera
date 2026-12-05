#ifndef _IMAGE_READER_FROM_FILE_H_
#define _IMAGE_READER_FROM_FILE_H_

#include "../imageReaderInterface.h"
#include "msgPayloadDef/CameraImageMsgF32Payload.h"
#include <opencv2/core/mat.hpp>
#include <opencv2/opencv.hpp>

class ImageReaderFromFile : public ImageReaderInterface {
   public:
    ImageReaderFromFile() = default;
    ~ImageReaderFromFile() override = default;
    cv::Mat getImage() final;
    int64_t getCurrentImageTimeTag(int64_t previousImageTimeTag) final;

    void setBlurSize(int blur);
    int getBlurSize() const;
    void setPixelThreshold(float threshold);
    float getPixelThreshold() const;
    void setFileName(const std::string& fileName);
    std::string getFileName() const;

   private:
    cv::Mat readImageFromFile();

    std::string fileName{};  //!< Filename to read an image directly
    float pixelThreshold{};  //!< [-] minimum pixel brightness threshold used for detecting bright pixels
    int32_t blurSize{};      //!< [px] Size of the blurring box in pixels
};

#endif
