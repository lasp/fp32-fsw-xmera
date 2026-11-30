%module regionsOfInterestSelectF32
%{
   #include "regionsOfInterestSelect.h"
%}

%include <attribute.i>
%attribute(RegionsOfInterestSelect, int32_t, maxRoiSeparation, getMaxRoiSeparation, setMaxRoiSeparation)
%attribute(RegionsOfInterestSelect, Eigen::Vector2i, windowCenter, getWindowCenter, setWindowCenter)
%attribute(RegionsOfInterestSelect, Eigen::Vector2i, windowSize, getWindowSize, setWindowSize)
%attribute(RegionsOfInterestSelect, Eigen::Vector2i, imageSize, getImageSize, setImageSize)
%attribute(RegionsOfInterestSelect, int32_t, minimumDetectionSize, getMinimumDetectionSize, setMinimumDetectionSize)

%include <stdint.i>
%include <std_string.i>
%include <architecture/_GeneralModuleFiles/swig_eigen.i>
%include <architecture/_GeneralModuleFiles/sys_model.i>
%include <architecture/_GeneralModuleFiles/swig_conly_data.i>

%include "regionsOfInterestSelect.h"

%include <architecture/msgPayloadDef/RegionsIdentifiedMsgPayload.h>
%include <architecture/msgPayloadDef/RegionOfInterestMsgPayload.h>
