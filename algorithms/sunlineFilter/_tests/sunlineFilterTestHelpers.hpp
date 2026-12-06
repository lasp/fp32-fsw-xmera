#ifndef F32XMERA_SUNLINEFILTER_TEST_HELPERS_H
#define F32XMERA_SUNLINEFILTER_TEST_HELPERS_H

// Shared builders, a fuzzable config factory, and property-check helpers for the
// SunlineFilter tests. The property helpers each assert one filter invariant that
// must hold for any valid configuration and bounded inputs; every helper guards
// unusable inputs with an early return so the fuzz harness drops them silently.
// Both test_sunlineFilter.cpp (fixed inputs) and test_sunlineFilter_fuzz.cpp
// (fuzzed inputs) call the same helpers.

#include "sunlineFilterAlgorithm.h"
#include "sunlineFilterSpecs.h"

#include <gtest/gtest.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include <vector>

namespace filtering::sunlineFilter {

/*! Test-only access to SunlineFilterAlgorithm's private heading renormalization (declared friend there), so the
 *  tests can check the map on any state and covariance rather than only on what update() produces. */
struct SunlineFilterTestAccess {
    using StateAndCovariance = SunlineFilterAlgorithm::StateAndCovariance;
    static StateAndCovariance normalizeHeading(SunlineState const& state, StateMatrix const& covariance) {
        return SunlineFilterAlgorithm::normalizeHeading(state, covariance);
    }
};

// Bound for comparing two float computations of the same quantity: a few operations of roundoff
// with a 3-10x margin (10 * epsilon ~ 1.2e-6).
inline constexpr float kRoundoffTol = 10.0F * std::numeric_limits<float>::epsilon();

using TestState = SunlineFilterAlgorithm::State;
using Vector7 = Eigen::Matrix<float, 7, 1>;
using Matrix7 = Eigen::Matrix<float, 7, 7>;

inline constexpr float kAlpha = 0.02;
inline constexpr float kBeta = 2.0;
inline constexpr float kBiasLowerBound = 0.5;
inline constexpr float kBiasUpperBound = 1.5;

inline TestState makeState(Eigen::Vector3f const& rHat_SB_B, Eigen::Vector3f const& omega, float bias) {
    TestState s;
    s.set<filtering::Position<3>>(rHat_SB_B);
    s.set<filtering::Velocity<3>>(omega);
    Eigen::Vector<float, 1> b;
    b(0) = bias;
    s.set<filtering::Bias<1>>(b);
    return s;
}

inline Matrix7 diagCovariance(float posStd, float velStd, float biasStd) {
    Vector7 d;
    d << posStd * posStd, posStd * posStd, posStd * posStd, velStd * velStd, velStd * velStd, velStd * velStd,
        biasStd * biasStd;
    return d.asDiagonal();
}

inline Matrix7 smallProcessNoise() {
    float const q = 1E-5;
    Vector7 d;
    d << q, q, q, q, q, q, q;
    return d.asDiagonal();
}

// Fill every row from `firstRow` on with a unit boresight. Every CSS slot is a real sensor, so every row must be
// unit length; a slot that reads a zero cos value is below the sensor threshold and stays inactive.
inline void fillUnusedNHatRows(Eigen::Matrix<float, MaxCss, 3>& nHat, int firstRow) {
    for (int i = firstRow; i < MaxCss; ++i) {
        nHat.row(i) = Eigen::RowVector3f::Zero();
        nHat(i, i % 3) = (i % 2 == 0) ? 1.0F : -1.0F;
    }
}

// Three-CSS geometry: the boresights in rows 0..2 are the ones the tests drive; the remaining rows get filler
// boresights from fillUnusedNHatRows.
inline Eigen::Matrix<float, MaxCss, 3> threeCssNHat() {
    Eigen::Matrix<float, MaxCss, 3> nHat;
    nHat.row(0) = Eigen::RowVector3f(0.707, -0.5, 0.5);
    nHat.row(1) = Eigen::RowVector3f(0.707, 0.5, 0.5);
    nHat.row(2) = Eigen::RowVector3f(-0.707, 0.0, 0.707);
    fillUnusedNHatRows(nHat, 3);
    return nHat;
}

// Single-boresight CSS geometry for rate-only tests; the remaining rows get filler boresights.
inline Eigen::Matrix<float, MaxCss, 3> oneCssNHat() {
    Eigen::Matrix<float, MaxCss, 3> nHat;
    nHat.row(0) = Eigen::RowVector3f(0.0, 0.0, 1.0);
    fillUnusedNHatRows(nHat, 1);
    return nHat;
}

// Validated config with a single (unused) CSS sensor; for dynamics / timeUpdate / rate-only tests.
inline SunlineFilterConfig rateOnlyConfig(TestState const& initial, Matrix7 const& P) {
    return SunlineFilterConfig::create(kAlpha,
                                       kBeta,
                                       smallProcessNoise(),
                                       initial,
                                       P,
                                       kBiasLowerBound,
                                       kBiasUpperBound,
                                       oneCssNHat(),
                                       Eigen::Vector<float, MaxCss>::Ones(),
                                       0.0,
                                       1E-2,
                                       1E-3);
}

// rateOnlyConfig with an explicit process noise (for exercising process-noise-driven covariance growth).
inline SunlineFilterConfig rateOnlyConfigWithProcessNoise(TestState const& initial,
                                                          Matrix7 const& P,
                                                          Matrix7 const& processNoise) {
    return SunlineFilterConfig::create(kAlpha,
                                       kBeta,
                                       processNoise,
                                       initial,
                                       P,
                                       kBiasLowerBound,
                                       kBiasUpperBound,
                                       oneCssNHat(),
                                       Eigen::Vector<float, MaxCss>::Ones(),
                                       0.0,
                                       1E-2,
                                       1E-3);
}

// Validated config with the three-CSS geometry, scale factor = 1, and the given sensor threshold.
inline SunlineFilterConfig threeCssConfig(TestState const& initial, Matrix7 const& P, float sensorThreshold) {
    return SunlineFilterConfig::create(kAlpha,
                                       kBeta,
                                       smallProcessNoise(),
                                       initial,
                                       P,
                                       kBiasLowerBound,
                                       kBiasUpperBound,
                                       threeCssNHat(),
                                       Eigen::Vector<float, MaxCss>::Ones(),
                                       sensorThreshold,
                                       1E-2,
                                       1E-3);
}

// A complete set of valid Config inputs; individual validation tests override one field to
// drive a specific validation branch.
struct ConfigInputs {
    float alpha = kAlpha;
    float beta = kBeta;
    Matrix7 processNoise = smallProcessNoise();
    TestState initialState = makeState(Eigen::Vector3f(0.0, 0.0, 1.0), Eigen::Vector3f::Zero(), 1.0);
    Matrix7 initialCovariance = diagCovariance(1E-2, 1E-3, 1E-2);
    float biasLowerBound = kBiasLowerBound;
    float biasUpperBound = kBiasUpperBound;
    Eigen::Matrix<float, MaxCss, 3> cssNHat = threeCssNHat();
    Eigen::Vector<float, MaxCss> cssScaleFactor = Eigen::Vector<float, MaxCss>::Ones();
    float sensorThreshold = 0.0;
    float cssMeasStd = 1E-2;
    float gyroStd = 1E-3;
    float measurementDelay = 0.0;
};

inline SunlineFilterConfig buildConfig(ConfigInputs const& in) {
    return SunlineFilterConfig::create(in.alpha,
                                       in.beta,
                                       in.processNoise,
                                       in.initialState,
                                       in.initialCovariance,
                                       in.biasLowerBound,
                                       in.biasUpperBound,
                                       in.cssNHat,
                                       in.cssScaleFactor,
                                       in.sensorThreshold,
                                       in.cssMeasStd,
                                       in.gyroStd,
                                       in.measurementDelay);
}

// ---------------------------------------------------------------------------
// Fuzzable config factory. Builds a valid three-CSS config from raw
// initial-condition inputs: it normalizes the heading (dropping degenerate
// near-zero directions), makes the covariance strictly positive definite, and
// keeps the remaining parameters at fixed valid constants. Returns nullopt for
// unusable inputs so the fuzz harness skips them.
// ---------------------------------------------------------------------------
inline std::optional<SunlineFilterConfig> tryFuzzConfig(Eigen::Vector3f const& rawRHat_SB_B,
                                                        Eigen::Vector3f const& omega,
                                                        float bias,
                                                        Vector7 const& covDiagRaw) {
    if (!rawRHat_SB_B.allFinite() || rawRHat_SB_B.stableNorm() < 1E-3 || !omega.allFinite() || !std::isfinite(bias) ||
        !covDiagRaw.allFinite()) {
        return std::nullopt;
    }
    // A strictly positive diagonal is symmetric positive definite, so the covariance always validates, and
    // the initial bias is clamped into the bounds the config requires.
    Vector7 const covDiag = covDiagRaw.cwiseAbs() + Vector7::Constant(1E-6);
    float const initialBias = std::clamp(bias, kBiasLowerBound, kBiasUpperBound);
    return threeCssConfig(makeState(rawRHat_SB_B.stableNormalized(), omega, initialBias), covDiag.asDiagonal(), 0.0);
}

// Drives one update() with the given (possibly non-finite) CSS cos-values and rate at a shared
// measurement time, propagating dt to the output time.
inline void driveUpdate(SunlineFilterAlgorithm& algo,
                        Eigen::Vector<float, MaxCss> const& cssCos,
                        Eigen::Vector3f const& rate,
                        float dt) {
    CssData css;
    css.timeTag = 1.0;
    css.cosValues = cssCos;
    RateData r;
    r.timeTag = 1.0;
    r.rate = rate;
    algo.update(1.0 + dt, css, r);
}

// ---------------------------------------------------------------------------
// Property helpers.
// ---------------------------------------------------------------------------

// For any valid config and finite, bounded inputs, one update() leaves the estimate physically
// meaningful: the state and covariance are finite, the heading is a unit vector (regularize
// renormalizes it), the CSS bias is inside its configured bounds (a bias outside is reset), and the
// covariance stays symmetric.
inline void propertyUpdateKeepsStateValidAndBounded(Eigen::Vector3f rawRHat_SB_B,
                                                    Eigen::Vector3f omega,
                                                    float bias,
                                                    Vector7 covDiagRaw,
                                                    Eigen::Vector<float, MaxCss> cssCos,
                                                    Eigen::Vector3f rate,
                                                    float dt) {
    std::optional<SunlineFilterConfig> const cfg = tryFuzzConfig(rawRHat_SB_B, omega, bias, covDiagRaw);
    if (!cfg || !cssCos.allFinite() || !rate.allFinite() || !std::isfinite(dt) || dt < 0.0) {
        return;
    }
    SunlineFilterAlgorithm algo(*cfg);
    driveUpdate(algo, cssCos, rate, dt);

    TestState const s = algo.getState();
    Matrix7 const P = algo.getCovariance();
    EXPECT_TRUE(s.raw().allFinite());
    EXPECT_TRUE(P.allFinite());
    EXPECT_NEAR(s.get<filtering::Position<3>>().stableNorm(), 1.0, 1E-6);
    float const biasOut = s.get<filtering::Bias<1>>()(0);
    EXPECT_GE(biasOut, kBiasLowerBound - 1E-6);
    EXPECT_LE(biasOut, kBiasUpperBound + 1E-6);
    EXPECT_LE((P - P.transpose()).norm(), 1E-5 * (1.0 + P.norm()));
}

// A bad measurement can never corrupt the estimate: even with non-finite CSS cos-values or rate,
// the SRUKF skips the update (its finite-input guard) so the state stays finite and the heading
// stays a unit vector. The config inputs are finite; only the measurement data is arbitrary.
inline void propertyArbitraryMeasurementsPreserveState(Eigen::Vector3f rawRHat_SB_B,
                                                       Eigen::Vector3f omega,
                                                       float bias,
                                                       Vector7 covDiagRaw,
                                                       Eigen::Vector<float, MaxCss> cssCos,
                                                       Eigen::Vector3f rate,
                                                       float dt) {
    std::optional<SunlineFilterConfig> const cfg = tryFuzzConfig(rawRHat_SB_B, omega, bias, covDiagRaw);
    if (!cfg || !std::isfinite(dt) || dt < 0.0) {
        return;
    }
    SunlineFilterAlgorithm algo(*cfg);
    driveUpdate(algo, cssCos, rate, dt);

    TestState const s = algo.getState();
    EXPECT_TRUE(s.raw().allFinite());
    EXPECT_TRUE(algo.getCovariance().allFinite());
    EXPECT_NEAR(s.get<filtering::Position<3>>().stableNorm(), 1.0, 1E-6);
}

// Folding in a measurement never increases the total uncertainty: with no time propagation between
// them (timeUpdate(0) adds no process noise), the covariance trace after a rate measurementUpdate is
// no larger than before. This is the defining information-gain property of a Kalman-family update.
inline void propertyRateMeasurementDoesNotIncreaseCovariance(Eigen::Vector3f rawRHat_SB_B,
                                                             Eigen::Vector3f omega,
                                                             float bias,
                                                             Vector7 covDiagRaw,
                                                             Eigen::Vector3f rate) {
    std::optional<SunlineFilterConfig> const cfg = tryFuzzConfig(rawRHat_SB_B, omega, bias, covDiagRaw);
    if (!cfg || !rate.allFinite()) {
        return;
    }
    SunlineFilterAlgorithm algo(*cfg);
    float const traceBefore = algo.getCovariance().trace();

    algo.timeUpdate(0.0);
    RateMeasurement r;
    r.timeTag = 0.0;
    r.omega_BN_B = rate;
    r.covar = (1E-3 * 1E-3) * Eigen::Matrix3f::Identity();
    r.valid = true;
    algo.measurementUpdate(r);

    float const traceAfter = algo.getCovariance().trace();
    EXPECT_LE(traceAfter, traceBefore + 1E-5 * (1.0 + traceBefore));
}

// The heading renormalization never changes a prediction and leaves a valid covariance: for any heading length
// and bias and any covariance, the renormalized heading is a unit vector, the product b * s the sensors see is
// unchanged, and the mapped covariance is finite, symmetric and positive semi-definite with no radial heading
// variance. The covariance is a positive diagonal plus a rank-1 correlation, so it is always valid.
inline void propertyNormalizeHeadingKeepsPredictionAndCovarianceValid(Eigen::Vector3f rawDirection,
                                                                      float length,
                                                                      float bias,
                                                                      Vector7 covDiagRaw,
                                                                      Vector7 correlation) {
    if (!rawDirection.allFinite() || rawDirection.stableNorm() < 1E-3 || !std::isfinite(length) || length <= 0.0F ||
        !std::isfinite(bias) || !covDiagRaw.allFinite() || !correlation.allFinite()) {
        return;
    }
    Eigen::Vector3f const heading = length * rawDirection.stableNormalized();
    TestState const state = makeState(heading, Eigen::Vector3f(0.01F, -0.02F, 0.03F), bias);
    Matrix7 const P = Matrix7(covDiagRaw.cwiseAbs().asDiagonal()) + Matrix7::Identity() * 1E-6F +
                      0.1F * (correlation * correlation.transpose());

    SunlineFilterTestAccess::StateAndCovariance const out = SunlineFilterTestAccess::normalizeHeading(state, P);
    Eigen::Vector3f const s = out.state.get<filtering::Position<3>>();
    float const b = out.state.get<filtering::Bias<1>>()(0);
    EXPECT_NEAR(s.stableNorm(), 1.0F, kRoundoffTol);
    EXPECT_TRUE(((b * s) - (bias * heading)).isZero(kRoundoffTol * std::fabs(bias) * length));
    EXPECT_TRUE(isValidCovariance<7>(out.covariance));
    float const radial = s.dot(out.covariance.topLeftCorner<3, 3>() * s);
    float const scale = P.topLeftCorner<3, 3>().trace() / (length * length);
    EXPECT_LE(std::fabs(radial), 1E-5F * scale);
}

// ---------------------------------------------------------------------------
// Closed-loop scenarios with measurement noise. A truth sun direction rotates in the body frame at a constant
// body rate; every step feeds noisy CSS cos-values (eight-CSS geometry) and a noisy gyro rate to update() and
// records the estimate, its covariance and whether the bias was reset.
// ---------------------------------------------------------------------------

// Reproducible standard normal samples: Box-Muller on the raw std::mt19937 output, which the standard fixes.
// std::normal_distribution is implementation-defined, so it would give different noise on each platform.
class Gaussian {
   public:
    explicit Gaussian(unsigned seed) : engine(seed) {}
    double operator()() {
        double const u1 = uniform();
        double const u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * M_PI * u2);
    }

   private:
    double uniform() { return (static_cast<double>(this->engine()) + 0.5) / 4294967296.0; }
    std::mt19937 engine;
};

// Eight-CSS geometry of the module's reference (Python) test: four boresights tilted toward +x and four toward -x,
// so a sun direction lights three to five of them. The remaining rows get filler boresights and read zero.
inline Eigen::Matrix<float, MaxCss, 3> eightCssNHat() {
    float const a = 0.70710678F;
    Eigen::Matrix<float, MaxCss, 3> nHat;
    nHat.row(0) = Eigen::RowVector3f(a, -0.5F, 0.5F);
    nHat.row(1) = Eigen::RowVector3f(a, -0.5F, -0.5F);
    nHat.row(2) = Eigen::RowVector3f(a, 0.5F, -0.5F);
    nHat.row(3) = Eigen::RowVector3f(a, 0.5F, 0.5F);
    nHat.row(4) = Eigen::RowVector3f(-a, 0.0F, a);
    nHat.row(5) = Eigen::RowVector3f(-a, a, 0.0F);
    nHat.row(6) = Eigen::RowVector3f(-a, 0.0F, -a);
    nHat.row(7) = Eigen::RowVector3f(-a, -a, 0.0F);
    for (int i = 0; i < 8; ++i) {
        nHat.row(i).normalize();
    }
    fillUnusedNHatRows(nHat, 8);
    return nHat;
}

// Filter tuning: the measurement noise the filter is told, its initial variances and its process noise.
struct NoiseTuning {
    float cssStd;
    float gyroStd;
    Vector7 initialVariance;
    Vector7 processNoise;
};

// Initial bias standard deviation: its 3-sigma range around the truth 1 fits inside the bounds [0.5, 1.5].
inline constexpr float kInitialBiasStd = 0.15F;

// A tuning matched to the CSS and gyro noise the filter gets: it is told that noise, and the process-noise standard
// deviation per 1 s step is a tenth of it for the heading (CSS) and the rate (gyro), with a slow bias drift of 1e-5
// per step. Enough process noise keeps the filter adapting after a poor start instead of locking onto it, and
// scaling it with the sensor noise keeps the estimate consistent at every noise level.
inline NoiseTuning tunedForNoise(float cssStd, float gyroStd, float initialHeadingVariance, float initialRateVariance) {
    NoiseTuning tuning{.cssStd = cssStd, .gyroStd = gyroStd, .initialVariance = {}, .processNoise = {}};
    tuning.initialVariance << initialHeadingVariance, initialHeadingVariance, initialHeadingVariance,
        initialRateVariance, initialRateVariance, initialRateVariance, kInitialBiasStd * kInitialBiasStd;
    float const headingProcessNoise = (0.1F * cssStd) * (0.1F * cssStd);
    float const rateProcessNoise = (0.1F * gyroStd) * (0.1F * gyroStd);
    tuning.processNoise << headingProcessNoise, headingProcessNoise, headingProcessNoise, rateProcessNoise,
        rateProcessNoise, rateProcessNoise, 1E-10F;
    return tuning;
}

// The component and reference-test tuning (sunline report "test tuning"): CSS noise 1e-4, gyro noise 1e-5. Matches
// setup_filter_data in test_sunlineFilter.py.
inline NoiseTuning referenceTuning() { return tunedForNoise(1E-4F, 1E-5F, 1E-4F, 1E-4F); }

// The example tuning in the module documentation (sunline report "documentation tuning"): CSS noise 1e-2, gyro
// noise 1e-3. Matches the example in sunlineFilter.rst.
inline NoiseTuning documentationTuning() { return tunedForNoise(1E-2F, 1E-3F, 0.1F, 1E-3F); }

struct Scenario {
    Eigen::Vector3f sunTrue0;      //!< [-] truth sun direction at t = 0, body frame
    Eigen::Vector3f omegaTrue;     //!< [rad/s] constant truth body rate
    Eigen::Vector3f sunInitial;    //!< [-] filter's initial heading
    Eigen::Vector3f omegaInitial;  //!< [rad/s] filter's initial rate
    float biasInitial;             //!< [-] filter's initial bias (truth bias is 1)
    int steps;                     //!< number of 1 s filter steps
};

// Started on the truth, rotating at 0.01 rad/s about the body z axis.
inline Scenario steadyScenario() {
    Eigen::Vector3f const sun = Eigen::Vector3f(0.6F, 0.0F, 0.8F).stableNormalized();
    Eigen::Vector3f const omega(0.0F, 0.0F, 0.01F);
    return {.sunTrue0 = sun,
            .omegaTrue = omega,
            .sunInitial = sun,
            .omegaInitial = omega,
            .biasInitial = 1.0F,
            .steps = 100};
}

// Started on the truth, rotating about a skew axis so the set of lit sensors keeps changing.
inline Scenario tumbleScenario() {
    Eigen::Vector3f const sun = Eigen::Vector3f(0.6F, 0.0F, 0.8F).stableNormalized();
    Eigen::Vector3f const omega(0.02F, -0.015F, 0.01F);
    return {.sunTrue0 = sun,
            .omegaTrue = omega,
            .sunInitial = sun,
            .omegaInitial = omega,
            .biasInitial = 1.0F,
            .steps = 2000};
}

// The steady rotation, started with the heading 90 degrees off, a wrong rate and a bias of 0.6.
inline Scenario wrongStartScenario() {
    Scenario scenario = steadyScenario();
    scenario.sunInitial = scenario.sunTrue0.cross(Eigen::Vector3f::UnitY()).stableNormalized();
    scenario.omegaInitial = Eigen::Vector3f(0.005F, 0.005F, 0.0F);
    scenario.biasInitial = 0.6F;
    scenario.steps = 300;
    return scenario;
}

struct StepRecord {
    TestState state;
    Matrix7 covariance;
    Eigen::Vector3f sunTrue;
    bool biasReset;  //!< the bias and its variance are exactly back to their initial values
};

// A filter for a scenario: eight-CSS geometry, the given alpha and tuning, started at the scenario's initial estimate.
inline SunlineFilterAlgorithm makeScenarioFilter(float alpha, NoiseTuning const& tuning, Scenario const& scenario) {
    return SunlineFilterAlgorithm(
        SunlineFilterConfig::create(alpha,
                                    kBeta,
                                    tuning.processNoise.asDiagonal(),
                                    makeState(scenario.sunInitial, scenario.omegaInitial, scenario.biasInitial),
                                    tuning.initialVariance.asDiagonal(),
                                    kBiasLowerBound,
                                    kBiasUpperBound,
                                    eightCssNHat(),
                                    Eigen::Vector<float, MaxCss>::Ones(),
                                    0.0F,
                                    tuning.cssStd,
                                    tuning.gyroStd));
}

// Noisy CSS cos-values for a truth heading, eight-CSS geometry.
inline Eigen::Vector<float, MaxCss> noisyCosValues(Eigen::Vector3f const& sunTrue, float noiseStd, Gaussian& gaussian) {
    Eigen::Matrix<float, MaxCss, 3> const nHat = eightCssNHat();
    Eigen::Vector<float, MaxCss> cosValues = Eigen::Vector<float, MaxCss>::Zero();
    for (int i = 0; i < 8; ++i) {
        cosValues(i) = nHat.row(i).dot(sunTrue) + noiseStd * static_cast<float>(gaussian());
    }
    return cosValues;
}

// Noisy gyro rate for a truth body rate.
inline Eigen::Vector3f noisyRate(Eigen::Vector3f const& omegaTrue, float noiseStd, Gaussian& gaussian) {
    Eigen::Vector3f rate;
    for (int i = 0; i < 3; ++i) {
        rate(i) = omegaTrue(i) + noiseStd * static_cast<float>(gaussian());
    }
    return rate;
}

// The truth heading at time t: ds/dt = s x omega = -omega x s turns it by -|omega| t about the rate axis.
inline Eigen::Vector3f truthHeading(Scenario const& scenario, double t) {
    float const rateNorm = scenario.omegaTrue.stableNorm();
    if (!(rateNorm > 0.0F)) {
        return scenario.sunTrue0;
    }
    return Eigen::AngleAxisf(-rateNorm * static_cast<float>(t), scenario.omegaTrue / rateNorm) * scenario.sunTrue0;
}

// Run a scenario with the given filter alpha and tuning; the measurement noise injected is noiseMultiple times
// the noise the filter is told (0 for noise-free readings).
inline std::vector<StepRecord> runScenario(float alpha,
                                           NoiseTuning const& tuning,
                                           Scenario const& scenario,
                                           float noiseMultiple,
                                           unsigned seed) {
    Matrix7 const initialCovariance = tuning.initialVariance.asDiagonal();
    SunlineFilterAlgorithm algo = makeScenarioFilter(alpha, tuning, scenario);
    Gaussian gaussian(seed);
    algo.update(0.0, CssData{}, RateData{});  // synchronize the filter time at t = 0

    std::vector<StepRecord> records;
    records.reserve(scenario.steps);
    for (int k = 1; k <= scenario.steps; ++k) {
        double const t = k;
        Eigen::Vector3f const sunTrue = truthHeading(scenario, t);
        CssData const css{.timeTag = t, .cosValues = noisyCosValues(sunTrue, noiseMultiple * tuning.cssStd, gaussian)};
        RateData const rate{.timeTag = t,
                            .rate = noisyRate(scenario.omegaTrue, noiseMultiple * tuning.gyroStd, gaussian)};
        algo.update(t, css, rate);

        TestState const state = algo.getState();
        Matrix7 const covariance = algo.getCovariance();
        bool const biasReset =
            state.get<filtering::Bias<1>>()(0) == scenario.biasInitial && covariance(6, 6) == initialCovariance(6, 6);
        records.push_back({.state = state, .covariance = covariance, .sunTrue = sunTrue, .biasReset = biasReset});
    }
    return records;
}

// Error of the estimate against the truth, expressed in a 6-dimensional space the sensors resolve: the heading
// error in the plane tangent to the estimated heading (2), the rate error (3) and the bias error (1, truth 1).
// The heading's length is not estimated, so its radial error and variance are left out.
struct ProjectedError {
    Eigen::Matrix<float, 6, 1> error;
    Eigen::Matrix<float, 6, 6> covariance;
};

inline ProjectedError projectedError(StepRecord const& record, Eigen::Vector3f const& omegaTrue) {
    Eigen::Vector3f const sHat = record.state.get<filtering::Position<3>>().stableNormalized();
    Eigen::Vector3f const t1 = sHat.unitOrthogonal();
    Eigen::Vector3f const t2 = sHat.cross(t1);
    Eigen::Matrix<float, 6, 7> J = Eigen::Matrix<float, 6, 7>::Zero();
    J.block<1, 3>(0, 0) = t1.transpose();
    J.block<1, 3>(1, 0) = t2.transpose();
    J.block<3, 3>(2, 3) = Eigen::Matrix3f::Identity();
    J(5, 6) = 1.0F;
    Vector7 truth;
    truth << record.sunTrue, omegaTrue, 1.0F;
    return {.error = J * (truth - record.state.raw()), .covariance = J * record.covariance * J.transpose()};
}

// Normalized estimation error squared per block (heading tangent: 2 dof, rate: 3 dof, bias: 1 dof), averaged over
// the given steps. For a filter whose covariance matches its real error each average is close to its dof; well
// above means overconfident, well below means pessimistic.
struct BlockNees {
    double heading = 0.0;
    double rate = 0.0;
    double bias = 0.0;
    int samples = 0;
};

inline void accumulateNees(BlockNees& nees, StepRecord const& record, Eigen::Vector3f const& omegaTrue) {
    ProjectedError const pe = projectedError(record, omegaTrue);
    Eigen::Matrix<double, 6, 1> const e = pe.error.cast<double>();
    Eigen::Matrix<double, 6, 6> const P = pe.covariance.cast<double>();
    nees.heading += e.head<2>().dot(P.topLeftCorner<2, 2>().ldlt().solve(e.head<2>()));
    nees.rate += e.segment<3>(2).dot(P.block<3, 3>(2, 2).ldlt().solve(e.segment<3>(2)));
    nees.bias += e(5) * e(5) / P(5, 5);
    nees.samples += 1;
}

}  // namespace filtering::sunlineFilter

#endif  // F32XMERA_SUNLINEFILTER_TEST_HELPERS_H
