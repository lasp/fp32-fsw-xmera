#include "sunlineFilterAlgorithm.h"

#include "utilities/fsw/freestandingInvalidArgument.h"
#include "utilities/fsw/validPSDCheck.h"

#include <utility>
#include <variant>

namespace filtering::sunlineFilter {

namespace {

using State = SunlineFilterAlgorithm::State;

/*! CSS observation = bias * H * s_hat. Satisfies the Measurement
 *  concept for use inside the SRuKF. */
class CssMeasurementModel {
   public:
    static constexpr int size = MaxCss;

    CssMeasurementModel(Eigen::Vector<float, size> observation,
                        Eigen::Matrix<float, size, 3> hMatrix,
                        Eigen::Matrix<float, size, size> noise)
        : observed(std::move(observation)), hMatrix(std::move(hMatrix)), measNoise(std::move(noise)) {}

    Eigen::Vector<float, size> observation() const { return this->observed; }
    Eigen::Vector<float, size> model(State const& state) const {
        float const bias = state.get<filtering::Bias<1>>()(0);
        Eigen::Vector3f const rHat_SB_B = state.get<filtering::Position<3>>();
        return bias * (this->hMatrix * rHat_SB_B);
    }
    Eigen::Matrix<float, size, size> noise() const { return this->measNoise; }
    static Eigen::Vector<float, size> subtract(Eigen::Vector<float, size> const& a,
                                               Eigen::Vector<float, size> const& b) {
        return a - b;
    }

   private:
    Eigen::Vector<float, size> observed;
    Eigen::Matrix<float, size, 3> hMatrix;
    Eigen::Matrix<float, size, size> measNoise;
};

/*! Predicted gyro observation = omega_BN_B. Satisfies the Measurement concept. */
class RateMeasurementModel {
   public:
    static constexpr int size = 3;

    RateMeasurementModel(Eigen::Vector3f observation, Eigen::Matrix3f noise)
        : observed(std::move(observation)), measNoise(std::move(noise)) {}

    Eigen::Vector3f observation() const { return this->observed; }
    static Eigen::Vector3f model(State const& state) { return state.get<filtering::Velocity<3>>(); }
    Eigen::Matrix3f noise() const { return this->measNoise; }
    static Eigen::Vector3f subtract(Eigen::Vector3f const& a, Eigen::Vector3f const& b) { return a - b; }

   private:
    Eigen::Vector3f observed;
    Eigen::Matrix3f measNoise;
};

static_assert(filtering::Measurement<CssMeasurementModel, State>);
static_assert(filtering::Measurement<RateMeasurementModel, State>);

}  // namespace

/*! Renormalize the heading s to unit length and fold its length into the bias b. The CSS model b H s and the
 *  dynamics ds/dt = s x omega are linear in s, so (s, b) -> (s / |s|, b |s|) changes no prediction. The
 *  covariance goes through the same map's Jacobian T: P -> T P T^T, with, for s_hat = s / |s|,
 *    ds_hat/ds = (I - s_hat s_hat^T) / |s|,   d(b |s|)/ds = b s_hat^T,   d(b |s|)/db = |s|,
 *  and the rate untouched. T annihilates the scaling (s, 0, -b) that the sensors cannot resolve, so the mapped
 *  covariance carries no radial heading variance and keeps only the uncertainty of b s. The result is symmetrized
 *  against rounding. A zero heading has no direction and is returned unchanged.
 *  @return the renormalized state and its covariance
 *  @param state      [-] state to renormalize
 *  @param covariance [-] its covariance */
SunlineFilterAlgorithm::StateAndCovariance SunlineFilterAlgorithm::normalizeHeading(State const& state,
                                                                                    StateMatrix const& covariance) {
    Eigen::Vector3f const heading = state.get<filtering::Position<3>>();
    float const length = heading.stableNorm();
    if (!(length > 0.0F)) {
        return {.state = state, .covariance = covariance};
    }
    Eigen::Vector3f const headingHat = heading / length;
    float const bias = state.get<filtering::Bias<1>>()(0);

    constexpr int headingOffset = State::offsetOf<filtering::Position<3>>();
    constexpr int biasOffset = State::offsetOf<filtering::Bias<1>>();
    StateMatrix T = StateMatrix::Identity();
    T.block<3, 3>(headingOffset, headingOffset) =
        (Eigen::Matrix3f::Identity() - headingHat * headingHat.transpose()) / length;
    T.block<1, 3>(biasOffset, headingOffset) = bias * headingHat.transpose();
    T(biasOffset, biasOffset) = length;
    StateMatrix const mapped = T * covariance * T.transpose();

    StateAndCovariance normalized{.state = state, .covariance = 0.5F * (mapped + mapped.transpose())};
    normalized.state.set<filtering::Position<3>>(headingHat);
    normalized.state.set<filtering::Bias<1>>(Eigen::Vector<float, 1>(length * bias));
    return normalized;
}

/*! Construct from a validated configuration and seed the filter runtime state.
 *  @param config [-] validated SunlineFilterConfig */
SunlineFilterAlgorithm::SunlineFilterAlgorithm(const SunlineFilterConfig& config) : cfg(config) {
    this->setConfig(config);
    this->reInitialize();
}

/*! Store the configuration and push the constant filter parameters into the SRuKF.
 *  @param config [-] validated SunlineFilterConfig */
void SunlineFilterAlgorithm::setConfig(SunlineFilterConfig const& config) {
    this->cfg = config;
    this->srukf.setAlpha(config.getAlpha());
    this->srukf.setBeta(config.getBeta());
    this->srukf.setProcessNoise(config.getProcessNoise());
    this->srukf.setInitialState(config.getInitialState());
    this->srukf.setInitialCovariance(config.getInitialCovariance());
    this->srukf.dynamics = SunlineDynamics{};
    this->srukf.configure();
    this->measurements.setDelay(config.getMeasurementDelay());
}

/*! Clear the internal runtime state (pending measurements and residual snapshots); the filter state
 *  and covariance are preserved.
 *  @return void */
void SunlineFilterAlgorithm::reInitializeExceptPersistentStates() {
    this->measurements.clear();
    this->lastCssResiduals = CssResidualsOutput{};
    this->lastRateResiduals = RateResidualsOutput{};
}

/*! reInitializeExceptPersistentStates() and additionally re-seed the filter state and covariance from the
 * configuration.
 *  @return void */
void SunlineFilterAlgorithm::reInitialize() {
    this->reInitializeExceptPersistentStates();
    this->srukf.reInitialize();
}

/*! Main entrypoint. Enqueues whichever measurements are present, empties
 *  the queue through the SRuKF, then sanitizes the state.
 *  @return Snapshot of post-update filter state and residuals.
 *  @param currentSeconds [s] simulation time the filter is advancing to
 *  @param cssData        [-] CSS array reading + time tag
 *  @param rateData       [-] gyro reading + time tag */
SunlineFilterOutput SunlineFilterAlgorithm::update(double currentSeconds,
                                                   CssData const& cssData,
                                                   RateData const& rateData) {
    this->lastCssResiduals.valid = false;
    this->lastRateResiduals.valid = false;

    if (cssData.timeTag > 0) {
        this->measurements.enqueue(cssData.timeTag, this->packCssMeasurement(cssData));
    }
    if (rateData.timeTag > 0) {
        this->measurements.enqueue(rateData.timeTag, this->packRateMeasurement(rateData));
    }
    applySequentialRobust(this->measurements, *this, currentSeconds);
    this->regularize();
    this->resetBiasOutsideBounds();

    return SunlineFilterOutput{
        .filterState = this->getFilterOutput(),
        .cssResiduals = this->lastCssResiduals,
        .rateResiduals = this->lastRateResiduals,
    };
}

/*! Propagate the state from the last-measurement anchor by dt.
 *  @return false if the propagated state/covariance is non-finite
 *  @param dt [s] elapsed time since the last measurement */
bool SunlineFilterAlgorithm::timeUpdate(float dt) { return this->srukf.timeUpdate(dt); }

/*! Fold a single measurement into the filter; dispatches per-kind.
 *  @return false if the resulting state/covariance is non-finite
 *  @param measurement [-] CSS- or rate-kind measurement to apply */
bool SunlineFilterAlgorithm::measurementUpdate(Measurement const& measurement) {
    return std::visit([this](auto const& meas) { return this->applyMeasurement(meas); }, measurement);
}

/*! Restore the filter to its last good (last-measurement) state after a bad update. */
void SunlineFilterAlgorithm::clear() {
    this->srukf.clear();
    this->lastCssResiduals.valid = false;
    this->lastRateResiduals.valid = false;
}

/*! Apply a CSS measurement and record its residuals. The SRuKF returns the residuals only on a
 *  good update; an unsuccessful update yields no value and returns false to applySequential.
 *  @return true iff the update was applied (state/covariance finite)
 *  @param measurement [-] packed CSS measurement (cosValues, H, noise) */
bool SunlineFilterAlgorithm::applyMeasurement(CssMeasurement const& measurement) {
    CssMeasurementModel const model{measurement.cssCosValues, measurement.hMatrix, measurement.covar};

    auto const result = this->srukf.measurementUpdate(model);
    this->lastCssResiduals.numberOfActiveCss = measurement.numberOfActiveCss;
    this->lastCssResiduals.observation = model.observation();
    if (result.has_value()) {
        this->lastCssResiduals.valid = measurement.valid;
        this->lastCssResiduals.preFit = result->preFit;
        this->lastCssResiduals.postFit = result->postFit;
    }
    return result.has_value();
}

/*! Apply a rate measurement and record its residuals. See applyMeasurement(CssMeasurement)
 *  for the bad-update handling.
 *  @return true iff the update was applied (state/covariance finite)
 *  @param measurement [-] packed rate measurement (omega, noise) */
bool SunlineFilterAlgorithm::applyMeasurement(RateMeasurement const& measurement) {
    RateMeasurementModel const model{measurement.omega_BN_B, measurement.covar};

    auto const result = this->srukf.measurementUpdate(model);
    this->lastRateResiduals.observation = model.observation();
    if (result.has_value()) {
        this->lastRateResiduals.valid = measurement.valid;
        this->lastRateResiduals.preFit = result->preFit;
        this->lastRateResiduals.postFit = result->postFit;
    }
    return result.has_value();
}

/*! Pack CSS readings into a CssMeasurement: active rows
 *  (cosValue > sensorUseThresh) populate the first `active` slots; H rows
 *  carry CBias * nHat vectors.
 *  @return CssMeasurement (valid = active > 0)
 *  @param cssData [-] raw CSS cos-values and time tag */
CssMeasurement SunlineFilterAlgorithm::packCssMeasurement(CssData const& cssData) const {
    float const cssMeasNoiseStd = this->cfg.getCssMeasurementNoiseStd();
    CssMeasurement packed;
    packed.timeTag = cssData.timeTag;
    packed.covar = (cssMeasNoiseStd * cssMeasNoiseStd) * Eigen::Matrix<float, MaxCss, MaxCss>::Identity();

    int active = 0;
    for (uint32_t i = 0; i < MaxCss; ++i) {
        if (cssData.cosValues(i) <= this->cfg.getSensorThreshold()) {
            continue;
        }
        packed.cssCosValues(active) = cssData.cosValues(i);
        packed.hMatrix.row(active) = this->cfg.getCssScaleFactor()(i) * this->cfg.getCssNHat().row(i);
        active += 1;
    }
    packed.numberOfActiveCss = active;
    packed.valid = active > 0;
    return packed;
}

/*! Pack a raw gyro reading into a RateMeasurement with diagonal noise covar.
 *  @return RateMeasurement (always valid)
 *  @param rateData [-] raw rate vector and time tag */
RateMeasurement SunlineFilterAlgorithm::packRateMeasurement(RateData const& rateData) const {
    RateMeasurement packed;
    packed.timeTag = rateData.timeTag;
    packed.omega_BN_B = rateData.rate;
    float const gyroMeasNoiseStd = this->cfg.getGyroMeasurementNoiseStd();
    packed.covar = (gyroMeasNoiseStd * gyroMeasNoiseStd) * Eigen::Matrix3f::Identity();
    packed.valid = true;
    return packed;
}

/*! Renormalize the heading (normalizeHeading) in the working state and in the last-measurement anchor
 *  (which the next propagation starts from), each with its covariance, so that neither changes a prediction. */
void SunlineFilterAlgorithm::regularize() {
    StateAndCovariance const working = normalizeHeading(this->srukf.getState(), this->srukf.getCovariance());
    this->srukf.setState(working.state);
    this->srukf.setCovariance(working.covariance);
    StateAndCovariance const anchor =
        normalizeHeading(this->srukf.getStateAtLastMeasurement(), this->srukf.getCovarianceAtLastMeasurement());
    this->srukf.setStateLastMeasurement(anchor.state);
    this->srukf.setCovarianceLastMeasurement(anchor.covariance);
}

/*! Re-seed the bias from the initial conditions when it left [biasLowerBound, biasUpperBound] in the working
 *  state or in the last-measurement anchor (which the next propagation starts from): its value returns to the
 *  initial bias and its variance to the initial variance, uncorrelated with the heading and rate, which keep
 *  their estimate and covariance. */
void SunlineFilterAlgorithm::resetBiasOutsideBounds() {
    float const lowerBound = this->cfg.getBiasLowerBound();
    float const upperBound = this->cfg.getBiasUpperBound();
    float const bias = this->srukf.getState().get<filtering::Bias<1>>()(0);
    float const anchorBias = this->srukf.getStateAtLastMeasurement().get<filtering::Bias<1>>()(0);

    bool const biasIsWithinBounds = bias >= lowerBound && bias <= upperBound;
    bool const anchorBiasIsWithinBounds = anchorBias >= lowerBound && anchorBias <= upperBound;
    if (!(biasIsWithinBounds && anchorBiasIsWithinBounds)) {
        this->srukf.reInitializeComponent<filtering::Bias<1>>();
    }
}

/*! Bundle the SRuKF's current state and covariance into the output POD.
 *  @return FilterStateOutput */
FilterStateOutput SunlineFilterAlgorithm::getFilterOutput() const {
    FilterStateOutput filterOutput;
    filterOutput.state = this->srukf.getState().raw();
    filterOutput.covariance = this->srukf.getCovariance();
    return filterOutput;
}

/*! @return const reference to the latest CSS residuals snapshot */
CssResidualsOutput const& SunlineFilterAlgorithm::getLastCssResiduals() const { return this->lastCssResiduals; }
/*! @return const reference to the latest rate residuals snapshot */
RateResidualsOutput const& SunlineFilterAlgorithm::getLastRateResiduals() const { return this->lastRateResiduals; }

/*! @return current filter state (post-sanitization) */
SunlineFilterAlgorithm::State SunlineFilterAlgorithm::getState() const { return this->srukf.getState(); }
/*! @return current full covariance */
Eigen::Matrix<float, SunlineFilterAlgorithm::N, SunlineFilterAlgorithm::N> SunlineFilterAlgorithm::getCovariance()
    const {
    return this->srukf.getCovariance();
}

}  // namespace filtering::sunlineFilter
