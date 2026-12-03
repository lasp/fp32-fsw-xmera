#include "attRefCorrectionAlgorithm_c.h"
#include "attRefCorrectionAlgorithm.h"
#include "attRefCorrectionTypes.h"
#include "utilities/fsw/eigenSupport.h"
#include "utilities/fsw/freestandingInvalidArgument.h"
#include "utilities/fsw/opaqueHandle.h"

#include <Eigen/Core>

namespace {
AttRefCorrectionConfig configFromC(const Vector3f_c& sigma_RR0, const CorrectionDirection_c direction) {
    return AttRefCorrectionConfig::create(cArrayToEigenVector3<float>(sigma_RR0.data),
                                          static_cast<CorrectionDirection>(direction));
}

AttRefCorrectionAttRef attRefFromC(const AttRefCorrectionAttRef_c& c) {
    return AttRefCorrectionAttRef{
        cArrayToEigenVector3<float>(c.sigma_RN.data),
        cArrayToEigenVector3<float>(c.omega_RN_N.data),
        cArrayToEigenVector3<float>(c.domega_RN_N.data),
    };
}

AttRefCorrectionAttRef_c attRefToC(const AttRefCorrectionAttRef& out) {
    AttRefCorrectionAttRef_c result{};
    eigenVectorToCArray(out.sigma_RN, result.sigma_RN.data);
    eigenVectorToCArray(out.omega_RN_N, result.omega_RN_N.data);
    eigenVectorToCArray(out.domega_RN_N, result.domega_RN_N.data);
    return result;
}
}  // namespace

bool AttRefCorrectionAlgorithm_validateConfig(const Vector3f_c* sigma_RR0, const CorrectionDirection_c direction) {
    try {
        (void)configFromC(*sigma_RR0, direction);
        return true;
    } catch (const fsw::invalid_argument&) {
        return false;
    }
}

AttRefCorrectionAlgorithmHandle* AttRefCorrectionAlgorithm_create(const Vector3f_c* sigma_RR0,
                                                                  const CorrectionDirection_c direction) {
    return fsw::createHandle<::AttRefCorrectionAlgorithm, AttRefCorrectionAlgorithmHandle>(
        configFromC(*sigma_RR0, direction));
}

void AttRefCorrectionAlgorithm_destroy(AttRefCorrectionAlgorithmHandle* self) {
    fsw::deleteHandle<::AttRefCorrectionAlgorithm>(self);
}

void AttRefCorrectionAlgorithm_setConfig(AttRefCorrectionAlgorithmHandle* self,
                                         const Vector3f_c* sigma_RR0,
                                         const CorrectionDirection_c direction) {
    fsw::fromHandle<::AttRefCorrectionAlgorithm>(self)->setConfig(configFromC(*sigma_RR0, direction));
}

AttRefCorrectionAttRef_c AttRefCorrectionAlgorithm_update(const AttRefCorrectionAlgorithmHandle* self,
                                                          const AttRefCorrectionAttRef_c* attRef) {
    return attRefToC(fsw::fromHandle<const ::AttRefCorrectionAlgorithm>(self)->update(attRefFromC(*attRef)));
}
