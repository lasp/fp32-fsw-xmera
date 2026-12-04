#include "attRefCorrection.h"
#include "utilities/fsw/eigenSupport.h"
#include "utilities/xmera/xmeraLifecycleException.h"

#include <stdexcept>

/*! @brief Check that the input message is linked, then build the algorithm from the public properties.
 @param callTime The clock time at which the function was called (nanoseconds).
 */
void AttRefCorrection::reset(const uint64_t callTime) {
    if (!this->attRefInMsg.isLinked()) {
        throw std::invalid_argument("attRefCorrection.attRefInMsg wasn't connected.");
    }
    this->algorithm = std::make_unique<AttRefCorrectionAlgorithm>(this->toConfig());
}

AttRefCorrectionConfig AttRefCorrection::toConfig() const {
    return AttRefCorrectionConfig::create(this->sigma_RR0, this->direction);
}

/*! @brief Apply the current public properties to the algorithm. */
void AttRefCorrection::reconfigure() const {
    if (!this->algorithm) {
        throw XmeraLifecycleException("AttRefCorrection reset() has not been called.");
    }
    this->algorithm->setConfig(this->toConfig());
}

/*! @brief Read the input reference, apply the fixed rotation and write the output reference.
 @param callTime The clock time at which the function was called (nanoseconds).
 */
void AttRefCorrection::updateState(const uint64_t callTime) {
    if (!this->algorithm) {
        throw XmeraLifecycleException("AttRefCorrection reset() has not been called.");
    }

    const AttRefMsgF32Payload attRefIn = this->attRefInMsg();
    const AttRefCorrectionAttRef attRef{
        cArrayToEigenVector(attRefIn.sigma_RN),
        cArrayToEigenVector(attRefIn.omega_RN_N),
        cArrayToEigenVector(attRefIn.domega_RN_N),
    };

    const AttRefCorrectionAttRef out = this->algorithm->update(attRef);

    AttRefMsgF32Payload attRefOut{};
    eigenVectorToCArray(out.sigma_RN, attRefOut.sigma_RN);
    eigenVectorToCArray(out.omega_RN_N, attRefOut.omega_RN_N);
    eigenVectorToCArray(out.domega_RN_N, attRefOut.domega_RN_N);
    this->attRefOutMsg.write(attRefOut, this->moduleID, callTime);
}
