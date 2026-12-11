#include "imageReaderFromFile.h"
#include "imageReaderUtilities.h"

/*! Get the time tag of the current image. File-based reader always returns 1 (no freshness tracking).
 * @param int64_t previousImageTimeTag - the time tag of the latest image
 * @return int64_t the time tag of the new image (non-zero if present)
 */
int64_t ImageReaderFromFile::getCurrentImageTimeTag(int64_t previousImageTimeTag) { return 1; }

cv::Mat ImageReaderFromFile::readImageFromFile() {
    cv::Mat imageCV;
    if (!this->fileName.empty()) {
        imageCV = cv::imread(this->fileName, cv::IMREAD_COLOR);
    } else {
        throw std::invalid_argument("No filename provided for when requesting a file image read");
    }
    return imageCV;
}

/*! Read the image file and return the thresholded image (CV_8UC1).
 */
cv::Mat ImageReaderFromFile::getImage() {
    return thresholdImage(this->readImageFromFile(), this->blurSize, this->pixelThreshold);
}

void ImageReaderFromFile::setBlurSize(int blur) { this->blurSize = blur; }
int ImageReaderFromFile::getBlurSize() const { return this->blurSize; }
void ImageReaderFromFile::setPixelThreshold(float threshold) { this->pixelThreshold = threshold; }
float ImageReaderFromFile::getPixelThreshold() const { return this->pixelThreshold; }
void ImageReaderFromFile::setFileName(const std::string& fileNameInput) { this->fileName = fileNameInput; }
std::string ImageReaderFromFile::getFileName() const { return this->fileName; }
