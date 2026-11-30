%module regionsOfInterestSelectF32
%{
   #include "regionsOfInterestSelect.h"
%}

%include <stdint.i>
%include <std_string.i>
%include <architecture/_GeneralModuleFiles/swig_eigen.i>
%include <architecture/_GeneralModuleFiles/sys_model.i>
%include <architecture/_GeneralModuleFiles/swig_conly_data.i>

%include "regionsOfInterestSelect.h"

%include <architecture/msgPayloadDef/RegionsIdentifiedMsgPayload.h>
%include <architecture/msgPayloadDef/RegionOfInterestMsgPayload.h>
