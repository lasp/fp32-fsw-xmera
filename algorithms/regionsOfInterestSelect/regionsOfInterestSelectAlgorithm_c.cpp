#include "regionsOfInterestSelectAlgorithm_c.h"
#include "regionsOfInterestSelectAlgorithm.h"
#include "utilities/fsw/opaqueHandle.h"

namespace {
Eigen::Vector2i vector2iFromC(const Vector2i_c& c) { return {c.data[0], c.data[1]}; }

Vector2i_c vector2iToC(const Eigen::Vector2i& v) { return {{v.x(), v.y()}}; }

RegionsOfInterestSelectConfig configFromC(const RegionsOfInterestSelectConfig_c& c) {
    return RegionsOfInterestSelectConfig::create(c.maxRoiSeparation,
                                                 c.minimumDetectionSize,
                                                 vector2iFromC(c.imageSize),
                                                 vector2iFromC(c.windowCorner),
                                                 vector2iFromC(c.windowSize));
}

RegionOfInterest regionFromC(const RegionOfInterest_c& c) {
    RegionOfInterest region{};
    region.timeTag = c.timeTag;
    region.regionCorner = vector2iFromC(c.regionCorner);
    region.regionSize = vector2iFromC(c.regionSize);
    region.centerOfBrightness = vector2iFromC(c.centerOfBrightness);
    region.numberOfPixels = c.numberOfPixels;
    return region;
}

RegionOfInterest_c regionToC(const RegionOfInterest& region) {
    RegionOfInterest_c result{};
    result.timeTag = region.timeTag;
    result.regionCorner = vector2iToC(region.regionCorner);
    result.regionSize = vector2iToC(region.regionSize);
    result.centerOfBrightness = vector2iToC(region.centerOfBrightness);
    result.numberOfPixels = region.numberOfPixels;
    return result;
}
}  // namespace

uint32_t RegionsOfInterestSelectAlgorithm_getMaxNumberRegions(void) { return MAX_NUMBER_REGIONS; }

bool RegionsOfInterestSelectAlgorithm_validateConfig(const RegionsOfInterestSelectConfig_c* config) {
    try {
        (void)configFromC(*config);
        return true;
    } catch (const fsw::invalid_argument&) {
        return false;
    }
}

RegionsOfInterestSelectAlgorithmHandle* RegionsOfInterestSelectAlgorithm_create(
    const RegionsOfInterestSelectConfig_c* config) {
    return fsw::createHandle<::RegionsOfInterestSelectAlgorithm, RegionsOfInterestSelectAlgorithmHandle>(
        configFromC(*config));
}

void RegionsOfInterestSelectAlgorithm_destroy(RegionsOfInterestSelectAlgorithmHandle* self) {
    fsw::deleteHandle<::RegionsOfInterestSelectAlgorithm>(self);
}

void RegionsOfInterestSelectAlgorithm_setConfig(RegionsOfInterestSelectAlgorithmHandle* self,
                                                const RegionsOfInterestSelectConfig_c* config) {
    fsw::fromHandle<::RegionsOfInterestSelectAlgorithm>(self)->setConfig(configFromC(*config));
}

RegionOfInterest_c RegionsOfInterestSelectAlgorithm_update(const RegionsOfInterestSelectAlgorithmHandle* self,
                                                           const RegionOfInterestArray_c* regions) {
    std::array<RegionOfInterest, MAX_NUMBER_REGIONS> regionsInput{};
    for (size_t index = 0; index < MAX_NUMBER_REGIONS; ++index) {
        regionsInput.at(index) = regionFromC(regions->regions[index]);
    }
    const RegionOfInterest out = fsw::fromHandle<const ::RegionsOfInterestSelectAlgorithm>(self)->update(regionsInput);
    return regionToC(out);
}
