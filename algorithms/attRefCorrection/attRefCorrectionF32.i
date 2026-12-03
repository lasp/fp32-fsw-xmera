%module attRefCorrectionF32
%{
   #include "attRefCorrection.h"
%}

%include <architecture/_GeneralModuleFiles/sys_model.i>
%include <architecture/_GeneralModuleFiles/swig_conly_data.i>
%include <architecture/_GeneralModuleFiles/swig_eigen.i>

%include "attRefCorrectionAlgorithm.h"
%include "attRefCorrection.h"

%include "msgPayloadDef/AttRefMsgF32Payload.h"
