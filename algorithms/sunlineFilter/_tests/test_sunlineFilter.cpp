// Unit tests for SunlineFilterAlgorithm and the SRUKF numerical helpers.
//
// Organized like the other modules:
// - Setup: construction seeds the filter from the validated config.
// - Property: invariants that hold for any valid config and bounded inputs
//   (shared with the fuzz harness via sunlineFilterTestHelpers.hpp).
// - Edge cases: dynamics/timeUpdate/measurementUpdate boundary behaviors.
// - Regression: a fixed end-to-end scenario the filter must reproduce.
// - Config: factory validation, static validators, and round-trip.
// - SrukfDetail: the SRUKF static numerical helpers.

#include "sunlineFilterTestHelpers.hpp"

#include <filteringCore/srukf.hpp>

#include <gtest/gtest.h>

#include <Eigen/Dense>

#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace filtering::sunlineFilter {
namespace {

using State = SunlineFilterAlgorithm::State;

// Alias for invoking the numerical helpers (static methods on the SRuKF class
// template). The State/Dynamics arguments don't affect the helpers' behavior;
// any valid instantiation works.
using SRuKF = ::filtering::SRuKF<SunlineState, SunlineDynamics>;

}  // namespace

// ============================================================================
// Setup: construction runs the two-phase init — the filter state and covariance
// are seeded from the validated config, and the config round-trips.
// ============================================================================

TEST(SunlineFilterAlgorithmSetup, ConstructionSeedsStateAndCovarianceFromConfig) {
    State const initial = makeState(Eigen::Vector3f(0.0, 0.0, 1.0), Eigen::Vector3f(0.01, -0.02, 0.0), 1.1);
    Matrix7 const P0 = diagCovariance(1E-2, 1E-3, 1E-2);
    SunlineFilterConfig const cfg = threeCssConfig(initial, P0, 0.0);

    SunlineFilterAlgorithm const algo(cfg);

    EXPECT_TRUE(algo.getState().raw().isApprox(initial.raw()));
    EXPECT_TRUE(algo.getCovariance().isApprox(P0));
    EXPECT_FALSE(algo.getLastCssResiduals().valid);
    EXPECT_FALSE(algo.getLastRateResiduals().valid);
}

// ============================================================================
// Property tests: each drives a shared helper (see sunlineFilterTestHelpers.hpp)
// with fixed inputs. The fuzz harness re-runs the same helpers over random
// inputs.
// ============================================================================

TEST(SunlineFilterAlgorithmProperty, UpdateKeepsStateValidAndBounded) {
    propertyUpdateKeepsStateValidAndBounded(Eigen::Vector3f(0.2, -0.3, 0.9),
                                            Eigen::Vector3f(0.01, 0.0, -0.02),
                                            1.2,
                                            (Vector7() << 1E-2, 1E-2, 1E-2, 1E-3, 1E-3, 1E-3, 1E-2).finished(),
                                            (Eigen::Vector<float, MaxCss>() << 0.6, 0.5, 0.7, 0, 0, 0, 0, 0).finished(),
                                            Eigen::Vector3f(0.01, 0.0, -0.02),
                                            0.5);
}

TEST(SunlineFilterAlgorithmProperty, ArbitraryMeasurementsPreserveState) {
    float const nan = std::numeric_limits<float>::quiet_NaN();
    float const inf = std::numeric_limits<float>::infinity();
    // Non-finite CSS cos-values and rate must be skipped, not folded in.
    propertyArbitraryMeasurementsPreserveState(
        Eigen::Vector3f(0.0, 0.0, 1.0),
        Eigen::Vector3f(0.01, 0.0, 0.0),
        1.0,
        (Vector7() << 1E-2, 1E-2, 1E-2, 1E-3, 1E-3, 1E-3, 1E-2).finished(),
        (Eigen::Vector<float, MaxCss>() << nan, 0.5, 0.7, 0, 0, 0, 0, 0).finished(),
        Eigen::Vector3f(inf, 0.0, 0.0),
        0.5);
}

TEST(SunlineFilterAlgorithmProperty, RateMeasurementDoesNotIncreaseCovariance) {
    propertyRateMeasurementDoesNotIncreaseCovariance(Eigen::Vector3f(0.0, 0.0, 1.0),
                                                     Eigen::Vector3f(0.01, 0.01, 0.01),
                                                     1.0,
                                                     (Vector7() << 1E-2, 1E-2, 1E-2, 1E-1, 1E-1, 1E-1, 1E-1).finished(),
                                                     Eigen::Vector3f(0.012, 0.008, 0.011));
}

// ============================================================================
// Edge cases.
// ============================================================================

// Dynamics: |s_hat| is a conserved quantity under ds/dt = s × omega.
//
// Pure analytical check: the derivative the dynamics functor returns must be
// orthogonal to s (so d/dt(s·s) = 2 s·(ds/dt) = 0), and omega/bias derivatives
// must be zero. No integrator involved — this isolates the dynamics from any
// numerical concerns in propagate().
TEST(SunlineFilterAlgorithmDynamics, DerivativeIsOrthogonalToHeading) {
    Eigen::Vector3f const rHat_SB_B = Eigen::Vector3f(0.4, -0.7, 0.6).stableNormalized();
    Eigen::Vector3f const omega = Eigen::Vector3f(0.02, -0.005, 0.01);
    State s = makeState(rHat_SB_B, omega, 0.6);

    State const dot = SunlineDynamics{}(0.0, s);

    Eigen::Vector3f const dsdt = dot.get<filtering::Position<3>>();
    EXPECT_NEAR(rHat_SB_B.dot(dsdt), 0.0, kRoundoffTol);

    EXPECT_TRUE(dot.get<filtering::Velocity<3>>().isApprox(Eigen::Vector3f::Zero(), 1E-12));
    EXPECT_FLOAT_EQ(dot.get<filtering::Bias<1>>()(0), 0.0);
}

// Integrated check: a short timeUpdate must preserve |s| to RK4 precision.
// `srukf::timeUpdate` calls `propagate(dynamics, state, {0, dt}, dt)`, which
// does a SINGLE RK4 step of size dt — accurate only for small dt. Anything
// long-horizon would trip on integrator error, not the dynamics' invariant.
TEST(SunlineFilterAlgorithmDynamics, HeadingMagnitudePreservedOverSmallTimeUpdate) {
    Eigen::Vector3f const rHat_SB_B0 = Eigen::Vector3f(0.0, 0.0, 1.0);
    Eigen::Vector3f const omega0 = Eigen::Vector3f(0.02, -0.005, 0.01);

    SunlineFilterAlgorithm algo(rateOnlyConfig(makeState(rHat_SB_B0, omega0, 0.6), diagCovariance(1E-2, 1E-3, 1E-2)));

    algo.timeUpdate(1.0);

    Eigen::Vector3f const rHat_SB_B = algo.getState().get<filtering::Position<3>>();
    EXPECT_NEAR(rHat_SB_B.stableNorm(), rHat_SB_B0.stableNorm(), 1E-8);
}

// With omega = 0 the heading must not move.
TEST(SunlineFilterAlgorithmTimeUpdate, ZeroRateLeavesHeadingFixed) {
    Eigen::Vector3f const rHat_SB_B0 = Eigen::Vector3f(0.0, 1.0, 0.0).stableNormalized();
    SunlineFilterAlgorithm algo(
        rateOnlyConfig(makeState(rHat_SB_B0, Eigen::Vector3f::Zero(), 1.0), diagCovariance(1E-2, 1E-3, 1E-2)));

    algo.timeUpdate(10.0);
    Eigen::Vector3f const rHat_SB_B = algo.getState().get<filtering::Position<3>>();
    EXPECT_TRUE(rHat_SB_B.isApprox(rHat_SB_B0, 1E-9));
}

// dt == 0 short-circuit: the state must equal the anchor on return, with no
// dynamics evolution applied.
TEST(SunlineFilterAlgorithmTimeUpdate, ZeroDtCollapsesToAnchor) {
    Eigen::Vector3f const rHat_SB_B0 = Eigen::Vector3f(0.0, 0.0, 1.0);
    Eigen::Vector3f const omega0 = Eigen::Vector3f(0.1, 0.0, 0.0);

    SunlineFilterAlgorithm algo(rateOnlyConfig(makeState(rHat_SB_B0, omega0, 1.0), diagCovariance(1E-2, 1E-3, 1E-2)));

    algo.timeUpdate(0.0);
    State const s = algo.getState();
    EXPECT_TRUE(s.get<filtering::Position<3>>().isApprox(rHat_SB_B0, 1E-12));
    EXPECT_TRUE(s.get<filtering::Velocity<3>>().isApprox(omega0, 1E-12));
    EXPECT_FLOAT_EQ(s.get<filtering::Bias<1>>()(0), 1.0);
}

TEST(SunlineFilterAlgorithmTimeUpdate, NaNDtReturnsTrueAndLeavesStateUnchanged) {
    Eigen::Vector3f const rHat_SB_B0 = Eigen::Vector3f(0.0, 0.0, 1.0);
    Eigen::Vector3f const omega0 = Eigen::Vector3f(0.01, 0.0, -0.02);
    SunlineFilterAlgorithm algo(rateOnlyConfig(makeState(rHat_SB_B0, omega0, 1.0), diagCovariance(1E-2, 1E-3, 1E-2)));
    State const before = algo.getState();

    EXPECT_TRUE(algo.timeUpdate(std::numeric_limits<float>::quiet_NaN()))
        << "a NaN dt is a no-op (zero sub-steps), so timeUpdate stays valid";
    EXPECT_TRUE(algo.getState().raw().isApprox(before.raw(), 1E-12)) << "a NaN dt should leave the state unchanged";
}

TEST(SunlineFilterAlgorithmTimeUpdate, ZeroDtLeavesCovarianceUnchanged) {
    Matrix7 const P0 = diagCovariance(1E-2, 1E-3, 1E-2);
    SunlineFilterAlgorithm algo(rateOnlyConfigWithProcessNoise(
        makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0), P0, Matrix7::Identity() * 1E-2));

    EXPECT_TRUE(algo.timeUpdate(0.0));
    EXPECT_TRUE(algo.getCovariance().isApprox(P0, 1E-10));
}

TEST(SunlineFilterAlgorithmTimeUpdate, GrowsCovarianceWithProcessNoise) {
    Matrix7 const P0 = diagCovariance(1E-2, 1E-3, 1E-2);
    SunlineFilterAlgorithm algo(rateOnlyConfigWithProcessNoise(
        makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0), P0, Matrix7::Identity() * 1E-2));

    EXPECT_TRUE(algo.timeUpdate(1.0));
    Matrix7 const P = algo.getCovariance();
    EXPECT_GT(P.trace(), P0.trace()) << "process noise should grow covariance";
    EXPECT_TRUE(P.isApprox(P.transpose(), kRoundoffTol)) << "covariance not symmetric";
    EXPECT_TRUE(isValidCovariance<7>(P)) << "covariance not a valid covariance";
}

// A single rate measurement shrinks the rate-block of P. Drives the
// SequentialFilter pair directly (timeUpdate + measurementUpdate) rather than
// going through the queue-driven update() — keeps the test focused on the SRUKF
// math, independent of the pack/queue plumbing.
TEST(SunlineFilterAlgorithmMeasurementUpdate, RateMeasurementShrinksRateCovariance) {
    Eigen::Vector3f const rHat_SB_B0 = Eigen::Vector3f(0.0, 0.0, 1.0);
    Eigen::Vector3f const omega0 = Eigen::Vector3f(0.01, 0.01, 0.01);

    SunlineFilterAlgorithm algo(rateOnlyConfig(makeState(rHat_SB_B0, omega0, 1.0), diagCovariance(1E-2, 1E-1, 1E-1)));

    Matrix7 const covar0 = algo.getCovariance();

    // timeUpdate(0) rewinds to the anchor and populates sigma points around
    // it — required precondition for measurementUpdate to have fresh sigma
    // points to compute residuals against.
    algo.timeUpdate(0.0);

    RateMeasurement r;
    r.timeTag = 0.0;
    r.omega_BN_B = Eigen::Vector3f(0.012, 0.008, 0.011);
    r.covar = (1E-3 * 1E-3) * Eigen::Matrix3f::Identity();
    r.valid = true;
    algo.measurementUpdate(r);

    Matrix7 const covarN = algo.getCovariance();
    for (int i = 3; i < 6; ++i) {
        EXPECT_LT(covarN(i, i), covar0(i, i)) << "rate cov diag index " << i;
    }
    EXPECT_TRUE(algo.getLastRateResiduals().valid);
}

// A non-finite rate measurement is skipped by the SRUKF: the estimate is left
// untouched and no residual is reported valid (exercises the std::optional
// no-value path in applyMeasurement).
TEST(SunlineFilterAlgorithmMeasurementUpdate, NonFiniteRateMeasurementIsSkipped) {
    Eigen::Vector3f const rHat_SB_B0 = Eigen::Vector3f(0.0, 0.0, 1.0);
    SunlineFilterAlgorithm algo(
        rateOnlyConfig(makeState(rHat_SB_B0, Eigen::Vector3f::Zero(), 1.0), diagCovariance(1E-2, 1E-1, 1E-1)));
    algo.timeUpdate(0.0);
    Matrix7 const covarBefore = algo.getCovariance();
    Vector7 const stateBefore = algo.getState().raw();

    RateMeasurement r;
    r.timeTag = 0.0;
    r.omega_BN_B = Eigen::Vector3f(std::numeric_limits<float>::quiet_NaN(), 0.0, 0.0);
    r.covar = (1E-3 * 1E-3) * Eigen::Matrix3f::Identity();
    r.valid = true;
    EXPECT_FALSE(algo.measurementUpdate(r)) << "a non-finite measurement update must report false";

    EXPECT_TRUE(algo.getState().raw().isApprox(stateBefore));
    EXPECT_TRUE(algo.getCovariance().isApprox(covarBefore));
    EXPECT_FALSE(algo.getLastRateResiduals().valid);
}

// With the measurement covariance R >> the state covariance P, the rate update is nearly
// uninformative: the state barely moves and the post-fit residual approximates the pre-fit.
TEST(SunlineFilterAlgorithmMeasurementUpdate, HighMeasurementNoiseLeavesStateNearlyUnchanged) {
    SunlineFilterAlgorithm algo(rateOnlyConfig(makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0),
                                               diagCovariance(1E-2, 1E-2, 1E-2)));
    EXPECT_TRUE(algo.timeUpdate(0.0));
    State const before = algo.getState();

    RateMeasurement r;
    r.timeTag = 0.0;
    r.omega_BN_B = Eigen::Vector3f(0.5, 0.0, 0.0);  // far from the prior
    r.covar = 1E8 * Eigen::Matrix3f::Identity();    // R >> P
    r.valid = true;
    EXPECT_TRUE(algo.measurementUpdate(r));

    EXPECT_LT((algo.getState().raw() - before.raw()).stableNorm(), 1E-5) << "state moved despite R >> P";
    RateResidualsOutput const res = algo.getLastRateResiduals();
    EXPECT_TRUE(res.postFit.isApprox(res.preFit, 1E-4)) << "postFit should approx preFit when R >> P";
}

// ============================================================================
// Measurement packing + application (through the public update() path) and
// residual recording.
// ============================================================================

// An informative rate update pulls the estimate toward the measurement, so the post-fit
// residual is smaller than the pre-fit.
TEST(SunlineFilterAlgorithmMeasurements, InformativeMeasurementReducesResidual) {
    SunlineFilterAlgorithm algo(rateOnlyConfig(makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0),
                                               diagCovariance(1E-2, 1E-1, 1E-2)));
    EXPECT_TRUE(algo.timeUpdate(0.0));

    RateMeasurement r;
    r.timeTag = 0.0;
    r.omega_BN_B = Eigen::Vector3f(0.05, -0.05, 0.05);
    r.covar = (1E-3 * 1E-3) * Eigen::Matrix3f::Identity();
    r.valid = true;
    EXPECT_TRUE(algo.measurementUpdate(r));

    RateResidualsOutput const res = algo.getLastRateResiduals();
    EXPECT_TRUE(res.valid);
    EXPECT_LT(res.postFit.stableNorm(), res.preFit.stableNorm());
}

// A rate reading fires a residual only when fresh (timeTag > 0); a stale/empty reading is
// dropped and the recorded observation echoes the input rate.
TEST(SunlineFilterAlgorithmMeasurements, RateDataFiresResidualOnlyWhenFresh) {
    SunlineFilterAlgorithm algo(rateOnlyConfig(makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0),
                                               diagCovariance(1E-2, 1E-1, 1E-2)));

    SunlineFilterOutput const stale = algo.update(1.0, CssData{}, RateData{});
    EXPECT_FALSE(stale.rateResiduals.valid);

    RateData rate;
    rate.timeTag = 2.0;
    rate.rate = Eigen::Vector3f(0.02, -0.01, 0.015);
    SunlineFilterOutput const fresh = algo.update(2.0, CssData{}, rate);
    EXPECT_TRUE(fresh.rateResiduals.valid);
    EXPECT_TRUE(fresh.rateResiduals.observation.isApprox(rate.rate, 1E-12));
}

// A CSS reading fires a residual only when fresh (timeTag > 0); a stale/empty reading is dropped.
TEST(SunlineFilterAlgorithmMeasurements, CssDataFiresResidualOnlyWhenFresh) {
    SunlineFilterAlgorithm algo(threeCssConfig(
        makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0), diagCovariance(1E-2, 1E-2, 1E-1), 0.0));

    SunlineFilterOutput const stale = algo.update(1.0, CssData{}, RateData{});
    EXPECT_FALSE(stale.cssResiduals.valid);

    CssData css;
    css.timeTag = 2.0;
    css.cosValues(0) = 0.5;
    css.cosValues(1) = 0.5;
    css.cosValues(2) = 0.707;
    SunlineFilterOutput const fresh = algo.update(2.0, css, RateData{});
    EXPECT_TRUE(fresh.cssResiduals.valid);
    EXPECT_EQ(fresh.cssResiduals.numberOfActiveCss, 3);
}

// Packing threads the configured gyro-noise std into the measurement covariance: a larger std
// makes the rate update less informative, so the rate block of the covariance shrinks less.
TEST(SunlineFilterAlgorithmMeasurements, LargerMeasurementNoiseStdShrinksCovarianceLess) {
    auto const rateBlockTrace = [](Matrix7 const& P) { return P(3, 3) + P(4, 4) + P(5, 5); };

    ConfigInputs base;
    base.initialState = makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0);
    base.initialCovariance = diagCovariance(1E-2, 1E-1, 1E-2);

    RateData rate;
    rate.timeTag = 1.0;
    rate.rate = Eigen::Vector3f(0.01, 0.0, 0.0);

    ConfigInputs sharpIn = base;
    sharpIn.gyroStd = 1E-3;
    SunlineFilterAlgorithm sharp(buildConfig(sharpIn));
    sharp.update(0.0, CssData{}, RateData{});  // synchronize the filter time at t = 0
    sharp.update(1.0, CssData{}, rate);

    ConfigInputs looseIn = base;
    looseIn.gyroStd = 1E-1;
    SunlineFilterAlgorithm loose(buildConfig(looseIn));
    loose.update(0.0, CssData{}, RateData{});  // synchronize the filter time at t = 0
    loose.update(1.0, CssData{}, rate);

    EXPECT_LT(rateBlockTrace(sharp.getCovariance()), rateBlockTrace(loose.getCovariance()));
    EXPECT_LT(rateBlockTrace(loose.getCovariance()), rateBlockTrace(base.initialCovariance));
}

// Queue-driven path: both per-kind residual slots in the returned
// SunlineFilterOutput end valid when both kinds carry data — the regression case
// that motivated splitting Residuals into per-kind storage.
TEST(SunlineFilterAlgorithmUpdate, UpdateWithRateAndCssExposesBothResiduals) {
    Eigen::Vector3f const rHat_SB_B0 = Eigen::Vector3f(0.0, 0.0, 1.0);
    SunlineFilterAlgorithm algo(threeCssConfig(
        makeState(rHat_SB_B0, Eigen::Vector3f(0.01, 0.0, 0.0), 1.0), diagCovariance(1E-2, 1E-2, 1E-1), 0.0));
    algo.update(0.0, CssData{}, RateData{});  // synchronize the filter time at t = 0

    CssData css;
    css.timeTag = 1.0;
    css.cosValues(0) = 0.5;
    css.cosValues(1) = 0.5;
    css.cosValues(2) = 0.707;

    RateData rate;
    rate.timeTag = 1.0;
    rate.rate = Eigen::Vector3f(0.01, 0.0, 0.0);

    SunlineFilterOutput const out = algo.update(2.0, css, rate);

    EXPECT_EQ(out.cssResiduals.numberOfActiveCss, 3);
}

// CSS readings all below the configured threshold must produce a `valid = false`
// CSS residual (the pack method's threshold gate), while the rate channel —
// which has no threshold — still fires.
TEST(SunlineFilterAlgorithmUpdate, CssBelowThresholdNotProcessed) {
    SunlineFilterAlgorithm algo(threeCssConfig(
        makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(0.01, 0, 0), 1.0), diagCovariance(1E-2, 1E-2, 1E-1), 0.5));

    CssData css;
    css.timeTag = 1.0;
    css.cosValues(0) = 0.1;  // below threshold
    css.cosValues(1) = 0.2;
    css.cosValues(2) = 0.3;

    RateData rate;
    rate.timeTag = 1.0;
    rate.rate = Eigen::Vector3f(0.01, 0.0, 0.0);

    SunlineFilterOutput const out = algo.update(2.0, css, rate);

    EXPECT_EQ(out.cssResiduals.numberOfActiveCss, 0);
}

// Through the queue-driven update(), a bad CSS reading is rejected by applySequentialRobust
// (which calls clear()) and the filter recovers: the residual is invalid, the state stays finite,
// and a normal update right after is processed cleanly.
TEST(SunlineFilterAlgorithmUpdate, BadMeasurementIsRejectedAndFilterRecovers) {
    SunlineFilterAlgorithm algo(threeCssConfig(
        makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(0.01, 0, 0), 1.0), diagCovariance(1E-1, 1E-2, 1E-1), 0.0));

    // A good update first, to establish a finite anchor.
    CssData good;
    good.timeTag = 1.0;
    good.cosValues(0) = 0.5;
    good.cosValues(1) = 0.5;
    good.cosValues(2) = 0.707;
    algo.update(1.0, good, RateData{});

    // A NaN CSS reading must not corrupt the filter.
    CssData bad;
    bad.timeTag = 2.0;
    bad.cosValues(0) = std::numeric_limits<float>::quiet_NaN();
    bad.cosValues(1) = 0.5;
    bad.cosValues(2) = 0.707;
    SunlineFilterOutput const out = algo.update(2.0, bad, RateData{});

    EXPECT_FALSE(out.cssResiduals.valid) << "bad measurement must not produce a valid residual";
    EXPECT_TRUE(algo.getState().raw().allFinite()) << "filter state must stay finite after a bad update";
    EXPECT_TRUE(algo.getCovariance().allFinite()) << "filter covariance must stay finite after a bad update";

    // A normal update right after the bad one must be processed cleanly -- confirming clear() left
    // no NaNs behind: the residual is valid and the state/residuals stay finite.
    CssData recover;
    recover.timeTag = 3.0;
    recover.cosValues(0) = 0.5;
    recover.cosValues(1) = 0.5;
    recover.cosValues(2) = 0.707;
    SunlineFilterOutput const recovered = algo.update(3.0, recover, RateData{});

    EXPECT_TRUE(recovered.cssResiduals.valid) << "the post-recovery measurement must be applied";
    EXPECT_TRUE(recovered.cssResiduals.postFit.allFinite()) << "residuals must be finite after recovery";
    EXPECT_TRUE(algo.getState().raw().allFinite()) << "state must be finite after recovery";
}

// Each update() with empty measurements re-propagates from the unchanged anchor to
// currentSeconds, so with process noise the covariance trace grows with currentSeconds.
TEST(SunlineFilterAlgorithmUpdate, WithoutMeasurementsGrowsCovarianceMonotonically) {
    Matrix7 const P0 = diagCovariance(1E-2, 1E-3, 1E-2);
    SunlineFilterAlgorithm algo(rateOnlyConfigWithProcessNoise(
        makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0), P0, Matrix7::Identity() * 1E-3));
    algo.update(0.0, CssData{}, RateData{});  // synchronize the filter time at t = 0

    algo.update(1.0, CssData{}, RateData{});
    float const trace1 = algo.getCovariance().trace();
    algo.update(4.0, CssData{}, RateData{});
    float const trace4 = algo.getCovariance().trace();
    algo.update(9.0, CssData{}, RateData{});
    float const trace9 = algo.getCovariance().trace();

    EXPECT_GT(trace1, P0.trace());
    EXPECT_GT(trace4, trace1);
    EXPECT_GT(trace9, trace4);
}

// The first update() at a call time well ahead of 0 only synchronizes the filter time: the covariance does not grow
// over the gap from 0, and later calls give the same estimate as a filter synchronized at 0 and shifted by 1000 s.
TEST(SunlineFilterAlgorithmSynchronization, FirstCallFarAheadOfZeroSetsTheFilterTime) {
    Matrix7 const P0 = diagCovariance(1E-2, 1E-3, 1E-2);
    State const initial = makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(0.01, 0, 0), 1.0);
    auto const config = rateOnlyConfigWithProcessNoise(initial, P0, Matrix7::Identity() * 1E-3);

    SunlineFilterAlgorithm late(config);
    late.update(1000.0, CssData{}, RateData{});
    // Every update() renormalizes the heading, which moves P0's radial heading variance into the bias.
    EXPECT_TRUE(late.getCovariance().isApprox(SunlineFilterTestAccess::normalizeHeading(initial, P0).covariance))
        << "no propagation over the 1000 s before the first call";

    SunlineFilterAlgorithm early(config);
    early.update(0.0, CssData{}, RateData{});

    RateData lateRate;
    lateRate.timeTag = 1002.0;
    lateRate.rate = Eigen::Vector3f(0.01, 0.0, 0.0);
    RateData earlyRate = lateRate;
    earlyRate.timeTag = 2.0;

    late.update(1001.0, CssData{}, RateData{});
    early.update(1.0, CssData{}, RateData{});
    EXPECT_GT(late.getCovariance().trace(), P0.trace()) << "the second call propagates";
    EXPECT_TRUE(late.getCovariance().isApprox(early.getCovariance())) << "propagated over 1 s, not 1001 s";

    EXPECT_TRUE(late.update(1004.0, CssData{}, lateRate).rateResiduals.valid);
    early.update(4.0, CssData{}, earlyRate);
    EXPECT_TRUE(late.getState().raw().isApprox(early.getState().raw()));
    EXPECT_TRUE(late.getCovariance().isApprox(early.getCovariance()));
}

TEST(SunlineFilterAlgorithmReInit, ReInitializeExceptPersistentStatesPreservesEstimateReInitializeResetsIt) {
    State const initialState = makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(0.01, 0, 0), 1.0);
    Matrix7 const initialCovariance = diagCovariance(1E-2, 1E-2, 1E-1);
    SunlineFilterAlgorithm algo(threeCssConfig(initialState, initialCovariance, 0.0));
    algo.update(0.0, CssData{}, RateData{});  // synchronize the filter time at t = 0

    CssData css;
    css.timeTag = 1.0;
    css.cosValues(0) = 0.5;
    css.cosValues(1) = 0.5;
    css.cosValues(2) = 0.707;
    RateData rate;
    rate.timeTag = 1.0;
    rate.rate = Eigen::Vector3f(0.01, 0.0, 0.0);
    algo.update(2.0, css, rate);

    State const movedState = algo.getState();
    Matrix7 const movedCovariance = algo.getCovariance();
    ASSERT_FALSE(movedCovariance.isApprox(initialCovariance));
    EXPECT_TRUE(algo.getLastCssResiduals().valid);

    algo.reInitializeExceptPersistentStates();
    EXPECT_TRUE(algo.getState().raw().isApprox(movedState.raw()));
    EXPECT_TRUE(algo.getCovariance().isApprox(movedCovariance));
    EXPECT_FALSE(algo.getLastCssResiduals().valid);

    algo.reInitialize();
    EXPECT_TRUE(algo.getState().raw().isApprox(initialState.raw()));
    EXPECT_TRUE(algo.getCovariance().isApprox(initialCovariance));
}

// A filter reconfigured to a larger process noise must behave like one constructed with it.
TEST(SunlineFilterAlgorithmReInit, SetConfigReDerivesProcessNoise) {
    State const initial = makeState(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f::Zero(), 1.0);
    Matrix7 const P0 = diagCovariance(1E-2, 1E-2, 1E-1);
    Matrix7 const smallProcessNoise = Matrix7::Identity() * 1E-12;
    Matrix7 const largeProcessNoise = Matrix7::Identity() * 1E-2;
    constexpr float dt = 1.0;

    SunlineFilterAlgorithm reference(rateOnlyConfigWithProcessNoise(initial, P0, largeProcessNoise));
    reference.timeUpdate(dt);

    SunlineFilterAlgorithm smallOnly(rateOnlyConfigWithProcessNoise(initial, P0, smallProcessNoise));
    smallOnly.timeUpdate(dt);
    ASSERT_FALSE(smallOnly.getCovariance().isApprox(reference.getCovariance()));

    SunlineFilterAlgorithm algo(rateOnlyConfigWithProcessNoise(initial, P0, smallProcessNoise));
    algo.setConfig(rateOnlyConfigWithProcessNoise(initial, P0, largeProcessNoise));
    algo.timeUpdate(dt);
    EXPECT_TRUE(algo.getCovariance().isApprox(reference.getCovariance()));
}

// ============================================================================
// Regression: a fixed, deterministic scenario. With three CSS boresights
// observing a constant sun direction (scale factor 1, so cos_i = nHat_i · sTrue)
// and a zero body rate, repeated updates must drive the heading estimate from a
// wrong initial guess to the true sun direction.
// ============================================================================

TEST(SunlineFilterAlgorithmRegression, ConvergesToConstantSunDirection) {
    Eigen::Matrix<float, MaxCss, 3> const nHat = threeCssNHat();
    Eigen::Vector3f const sTrue = Eigen::Vector3f(0.2, -0.1, 1.0).stableNormalized();

    // Start the estimate away from the truth.
    Eigen::Vector3f const sGuess = Eigen::Vector3f(-0.3, 0.4, 0.85).stableNormalized();
    SunlineFilterAlgorithm algo(
        threeCssConfig(makeState(sGuess, Eigen::Vector3f::Zero(), 1.0), diagCovariance(3E-1, 1E-3, 1E-2), 0.0));

    float const angleBefore = std::acos(std::clamp(sGuess.dot(sTrue), -1.0F, 1.0F));

    // Noise-free CSS cos-values consistent with the true sun direction.
    CssData css;
    css.timeTag = 0.0;
    for (int i = 0; i < 3; ++i) {
        css.cosValues(i) = nHat.row(i).dot(sTrue.transpose());
    }
    RateData const noRate;  // timeTag 0 -> not enqueued; pure CSS updates

    double t = 0.0;
    for (int step = 0; step < 40; ++step) {
        t += 1.0;
        css.timeTag = t;
        algo.update(t, css, noRate);
    }

    Eigen::Vector3f const sEst = algo.getState().get<filtering::Position<3>>();
    float const angleAfter = std::acos(std::clamp(sEst.dot(sTrue), -1.0F, 1.0F));

    EXPECT_LT(angleAfter, angleBefore);
    EXPECT_LT(angleAfter, 1E-2) << "estimate did not converge to the true sun direction";
    EXPECT_NEAR(sEst.stableNorm(), 1.0, 1E-6);
}

// CSS readings much brighter (or dimmer) than the initial bias predicts pull the bias estimate past a bound.
// It must then restart from its initial value and variance, uncorrelated with the heading and rate, in both
// the working estimate and the anchor the next update starts from.
TEST(SunlineFilterAlgorithmEdgeCases, BiasOutsideBoundsIsResetToItsInitialValueAndVariance) {
    Eigen::Matrix<float, MaxCss, 3> const nHat = threeCssNHat();
    Eigen::Vector3f const rHat_SB_B(0.0, 0.0, 1.0);
    State const initial = makeState(rHat_SB_B, Eigen::Vector3f::Zero(), 1.0);
    Matrix7 const P0 = diagCovariance(1E-2, 1E-3, 1.0);
    RateData const noRate;  // timeTag 0 -> not enqueued

    for (float const intensity : {3.0F, 0.2F}) {
        SunlineFilterAlgorithm algo(threeCssConfig(initial, P0, 0.0));
        algo.update(0.0, CssData{}, noRate);  // synchronize the filter time at t = 0
        CssData css;
        css.timeTag = 1.0;
        for (int i = 0; i < 3; ++i) {
            css.cosValues(i) = intensity * nHat.row(i).dot(rHat_SB_B.transpose());
        }
        algo.update(1.0, css, noRate);
        ASSERT_TRUE(algo.getLastCssResiduals().valid) << "intensity " << intensity;

        State const state = algo.getState();
        Matrix7 const P = algo.getCovariance();
        EXPECT_EQ(state.get<filtering::Bias<1>>()(0), 1.0F) << "intensity " << intensity;
        EXPECT_EQ(P(6, 6), P0(6, 6)) << "intensity " << intensity;
        EXPECT_TRUE(P.row(6).head<6>().isZero(0.0F)) << "intensity " << intensity;
        EXPECT_TRUE(P.col(6).head<6>().isZero(0.0F)) << "intensity " << intensity;
        EXPECT_TRUE(P.allFinite());

        // Readings consistent with the reset bias fit with no innovation only if the anchor was reset too.
        css.timeTag = 2.0;
        for (int i = 0; i < 3; ++i) {
            css.cosValues(i) = nHat.row(i).dot(algo.getState().get<filtering::Position<3>>());
        }
        algo.update(2.0, css, noRate);
        ASSERT_TRUE(algo.getLastCssResiduals().valid) << "intensity " << intensity;
        EXPECT_LT(algo.getLastCssResiduals().preFit.head<3>().norm(), 1E-3) << "intensity " << intensity;
    }
}

// ============================================================================
// Heading renormalization. The CSS model b * H * s and the dynamics ds/dt = s x omega are linear in s, so
// (s, b) -> (s / lambda, lambda * b) changes no prediction: the sensors see only b * s. Renormalizing the heading
// must therefore fold its length into the bias, and map the covariance through the same transform, or the next
// update sees a false innovation on every lit sensor and the bias runs away (sunline bias-instability report).
// ============================================================================

namespace {

// Random symmetric positive-definite 7x7 covariance with entries of order 1e-3.
Matrix7 randomCovariance(unsigned seed) {
    std::mt19937 engine(seed);
    std::uniform_real_distribution<float> uniform(-1.0F, 1.0F);
    Matrix7 A;
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            A(i, j) = uniform(engine);
        }
    }
    return 1E-3F * (A * A.transpose()) + 1E-4F * Matrix7::Identity();
}

// The renormalization map f(s, omega, b) = (s / |s|, omega, b |s|) in double, for finite-difference Jacobians.
Eigen::Matrix<double, 7, 1> renormalizationMap(Eigen::Matrix<double, 7, 1> const& x) {
    Eigen::Matrix<double, 7, 1> y = x;
    double const length = x.head<3>().norm();
    y.head<3>() = x.head<3>() / length;
    y(6) = x(6) * length;
    return y;
}

// The scaling direction the sensors cannot resolve: lengthening s while shortening b keeps b * s fixed.
Vector7 unobservableScaling(TestState const& state) {
    Vector7 v = Vector7::Zero();
    v.head<3>() = state.get<filtering::Position<3>>();
    v(6) = -state.get<filtering::Bias<1>>()(0);
    return v;
}

float radialHeadingVariance(TestState const& state, Matrix7 const& P) {
    Eigen::Vector3f const sHat = state.get<filtering::Position<3>>().stableNormalized();
    return sHat.dot(P.topLeftCorner<3, 3>() * sHat);
}

}  // namespace

TEST(SunlineFilterHeadingRenormalization, KeepsThePredictedReadingsAndGivesAUnitHeading) {
    Eigen::Vector3f const direction = Eigen::Vector3f(0.3F, -0.4F, 0.86F).stableNormalized();
    Eigen::Vector3f const omega(0.01F, -0.02F, 0.03F);
    Eigen::Matrix<float, MaxCss, 3> const H = eightCssNHat();
    for (float const length : {0.9F, 1.0F, 1.1F}) {
        for (float const bias : {0.7F, 1.3F}) {
            TestState const state = makeState(length * direction, omega, bias);
            SunlineFilterTestAccess::StateAndCovariance const out =
                SunlineFilterTestAccess::normalizeHeading(state, randomCovariance(1));

            Eigen::Vector3f const s = out.state.get<filtering::Position<3>>();
            float const b = out.state.get<filtering::Bias<1>>()(0);
            EXPECT_NEAR(s.norm(), 1.0F, kRoundoffTol) << "length " << length << " bias " << bias;
            EXPECT_TRUE(((b * s) - (bias * length * direction)).isZero(bias * kRoundoffTol))
                << "the product b * s the sensors see changed; length " << length << " bias " << bias;
            EXPECT_TRUE(((b * (H * s)) - (bias * (H * state.get<filtering::Position<3>>()))).isZero(kRoundoffTol))
                << "the predicted CSS readings changed; length " << length << " bias " << bias;
            EXPECT_EQ(out.state.get<filtering::Velocity<3>>(), omega);
        }
    }
}

TEST(SunlineFilterHeadingRenormalization, MapsTheCovarianceThroughTheJacobian) {
    Eigen::Vector3f const direction = Eigen::Vector3f(0.3F, -0.4F, 0.86F).stableNormalized();
    for (float const length : {0.9F, 1.0F, 1.1F}) {
        TestState const state = makeState(length * direction, Eigen::Vector3f(0.01F, -0.02F, 0.03F), 1.2F);
        Matrix7 const P = randomCovariance(2);
        Matrix7 const mapped = SunlineFilterTestAccess::normalizeHeading(state, P).covariance;

        // Central-difference Jacobian of the renormalization map, in double.
        Eigen::Matrix<double, 7, 1> const x = state.raw().cast<double>();
        Eigen::Matrix<double, 7, 7> T;
        double const h = 1E-6;
        for (int j = 0; j < 7; ++j) {
            Eigen::Matrix<double, 7, 1> dx = Eigen::Matrix<double, 7, 1>::Zero();
            dx(j) = h;
            T.col(j) = (renormalizationMap(x + dx) - renormalizationMap(x - dx)) / (2.0 * h);
        }
        Eigen::Matrix<double, 7, 7> const expected = T * P.cast<double>() * T.transpose();

        EXPECT_LE((mapped.cast<double>() - expected).cwiseAbs().maxCoeff(), 1E-5 * expected.cwiseAbs().maxCoeff())
            << "length " << length;
        EXPECT_TRUE(isValidCovariance<7>(mapped)) << "length " << length;
    }
}

TEST(SunlineFilterHeadingRenormalization, RemovesTheUnobservableScalingFromTheCovariance) {
    Eigen::Vector3f const direction = Eigen::Vector3f(0.3F, -0.4F, 0.86F).stableNormalized();
    for (float const length : {0.9F, 1.0F, 1.1F}) {
        TestState const state = makeState(length * direction, Eigen::Vector3f(0.01F, -0.02F, 0.03F), 1.2F);
        Matrix7 const P = randomCovariance(3);
        Vector7 const v = unobservableScaling(state);
        Matrix7 const mapped = SunlineFilterTestAccess::normalizeHeading(state, P).covariance;
        Matrix7 const mappedWithScaling =
            SunlineFilterTestAccess::normalizeHeading(state, P + 1E-2F * (v * v.transpose())).covariance;

        EXPECT_LE((mappedWithScaling - mapped).cwiseAbs().maxCoeff(), 1E-5F * mapped.cwiseAbs().maxCoeff())
            << "uncertainty along the unobservable scaling survived the renormalization; length " << length;
        float const radial = radialHeadingVariance(SunlineFilterTestAccess::normalizeHeading(state, P).state, mapped);
        float const headingTrace = mapped.topLeftCorner<3, 3>().trace();
        EXPECT_LE(radial, 1E-5F * headingTrace) << "the unit heading kept a radial variance; length " << length;
    }
}

// Both the working covariance and the last-measurement anchor (which the next propagation starts from) are
// renormalized: after update(), neither carries a radial heading variance.
TEST(SunlineFilterHeadingRenormalization, AppliesToTheWorkingEstimateAndTheAnchor) {
    NoiseTuning const tuning = referenceTuning();
    Scenario scenario = steadyScenario();
    scenario.steps = 5;
    std::vector<StepRecord> const records = runScenario(kAlpha, tuning, scenario, 1.0F, 1);
    StepRecord const& last = records.back();
    float const workingRadial = radialHeadingVariance(last.state, last.covariance);
    float const workingTrace = last.covariance.topLeftCorner<3, 3>().trace();
    EXPECT_LE(workingRadial, 1E-5F * workingTrace) << "working covariance";

    // Rebuild the same filter and collapse onto its anchor with a zero-dt time update.
    Eigen::Matrix<float, MaxCss, 3> const nHat = eightCssNHat();
    SunlineFilterAlgorithm algo(
        SunlineFilterConfig::create(kAlpha,
                                    kBeta,
                                    tuning.processNoise.asDiagonal(),
                                    makeState(scenario.sunInitial, scenario.omegaInitial, scenario.biasInitial),
                                    tuning.initialVariance.asDiagonal(),
                                    kBiasLowerBound,
                                    kBiasUpperBound,
                                    nHat,
                                    Eigen::Vector<float, MaxCss>::Ones(),
                                    0.0F,
                                    tuning.cssStd,
                                    tuning.gyroStd));
    algo.update(0.0, CssData{}, RateData{});
    CssData css;
    css.timeTag = 1.0;
    for (int i = 0; i < 8; ++i) {
        css.cosValues(i) = 1.0003F * nHat.row(i).dot(scenario.sunTrue0);  // slightly bright: the update changes |s|
    }
    algo.update(1.0, css, RateData{});
    ASSERT_TRUE(algo.timeUpdate(0.0));
    Matrix7 const anchorCovariance = algo.getCovariance();
    float const anchorRadial = radialHeadingVariance(algo.getState(), anchorCovariance);
    float const anchorTrace = anchorCovariance.topLeftCorner<3, 3>().trace();
    EXPECT_LE(anchorRadial, 1E-5F * anchorTrace) << "anchor covariance";
}

// With readings exactly consistent with the truth, the bias must stay at its truth from start to end.
TEST(SunlineFilterBiasStability, NoiseFreeReadingsKeepTheBiasAtItsTruth) {
    std::vector<StepRecord> const records = runScenario(kAlpha, referenceTuning(), steadyScenario(), 0.0F, 1);
    for (std::size_t k = 0; k < records.size(); ++k) {
        ASSERT_FALSE(records[k].biasReset) << "bias reset at step " << k + 1;
        ASSERT_NEAR(records[k].state.get<filtering::Bias<1>>()(0), 1.0F, 1E-3F) << "step " << k + 1;
    }
}

namespace {

struct NoiseCase {
    char const* name;
    NoiseTuning tuning;
};

struct ScenarioCase {
    char const* name;
    Scenario scenario;
    unsigned seeds;
};

std::vector<ScenarioCase> startedOnTruthScenarios() {
    return {{"steady", steadyScenario(), 20}, {"tumble", tumbleScenario(), 10}};
}

std::vector<float> const kAlphas = {0.02F, 0.1F, 0.2F, 0.5F, 1.0F};

// No bias reset and no heading pointing away from the sun, at any step of any run.
void expectNoResetAndNeverPointingAway(NoiseTuning const& tuning) {
    for (ScenarioCase const& sc : startedOnTruthScenarios()) {
        for (float const alpha : kAlphas) {
            int runsWithReset = 0;
            int runsPointingAway = 0;
            for (unsigned seed = 1; seed <= sc.seeds; ++seed) {
                std::vector<StepRecord> const records = runScenario(alpha, tuning, sc.scenario, 1.0F, seed);
                runsWithReset +=
                    std::any_of(records.begin(), records.end(), [](StepRecord const& r) { return r.biasReset; });
                runsPointingAway += std::any_of(records.begin(), records.end(), [](StepRecord const& r) {
                    return r.state.get<filtering::Position<3>>().dot(r.sunTrue) < 0.0F;
                });
            }
            EXPECT_EQ(runsWithReset, 0) << sc.name << " alpha " << alpha << ": runs with a bias reset, of " << sc.seeds;
            EXPECT_EQ(runsPointingAway, 0) << sc.name << " alpha " << alpha << ": runs pointing away, of " << sc.seeds;
        }
    }
}

// The real error over the second half of each run matches the reported covariance, block by block: the averaged
// normalized error squared is within a factor of 3 of each block's dimension.
void expectConsistentEstimate(NoiseTuning const& tuning) {
    for (ScenarioCase const& sc : startedOnTruthScenarios()) {
        for (float const alpha : kAlphas) {
            BlockNees nees;
            for (unsigned seed = 1; seed <= sc.seeds; ++seed) {
                std::vector<StepRecord> const records = runScenario(alpha, tuning, sc.scenario, 1.0F, seed);
                for (std::size_t k = records.size() / 2; k < records.size(); ++k) {
                    accumulateNees(nees, records[k], sc.scenario.omegaTrue);
                }
            }
            double const heading = nees.heading / nees.samples;
            double const rate = nees.rate / nees.samples;
            double const bias = nees.bias / nees.samples;
            EXPECT_TRUE(heading > 2.0 / 3.0 && heading < 2.0 * 3.0)
                << sc.name << " alpha " << alpha << ": heading NEES " << heading << " (dof 2)";
            EXPECT_TRUE(rate > 3.0 / 3.0 && rate < 3.0 * 3.0)
                << sc.name << " alpha " << alpha << ": rate NEES " << rate << " (dof 3)";
            EXPECT_TRUE(bias > 1.0 / 3.0 && bias < 1.0 * 3.0)
                << sc.name << " alpha " << alpha << ": bias NEES " << bias << " (dof 1)";
        }
    }
}

}  // namespace

TEST(SunlineFilterBiasStability, ConfiguredNoiseNeverResetsTheBias) {
    for (NoiseCase const& nc : {NoiseCase{"reference", referenceTuning()}, NoiseCase{"doc", documentationTuning()}}) {
        SCOPED_TRACE(nc.name);
        expectNoResetAndNeverPointingAway(nc.tuning);
    }
}

TEST(SunlineFilterBiasStability, ConfiguredNoiseEstimateMatchesItsCovariance) {
    for (NoiseCase const& nc : {NoiseCase{"reference", referenceTuning()}, NoiseCase{"doc", documentationTuning()}}) {
        SCOPED_TRACE(nc.name);
        expectConsistentEstimate(nc.tuning);
    }
}

// Ten times the reference noise, with the filter tuned for it.
TEST(SunlineFilterBiasStability, HigherNoiseWithAMatchedTuning) {
    NoiseTuning const reference = referenceTuning();
    NoiseTuning const tuning = tunedForNoise(10.0F * reference.cssStd,
                                             10.0F * reference.gyroStd,
                                             reference.initialVariance(0),
                                             reference.initialVariance(3));
    expectNoResetAndNeverPointingAway(tuning);
    expectConsistentEstimate(tuning);
}

// Started 90 degrees off with a wrong rate and a bias of 0.6, far outside the initial uncertainty. The first update
// can drive the bias out of its bounds, and a reset during that transient is expected. After it the filter must
// converge gradually and, over the second half of the run, its error must match its reported covariance.
TEST(SunlineFilterBiasStability, WrongStartConvergesAndThenMatchesItsCovariance) {
    constexpr int kTransientSteps = 10;
    Scenario const scenario = wrongStartScenario();
    for (NoiseCase const& nc : {NoiseCase{"reference", referenceTuning()}, NoiseCase{"doc", documentationTuning()}}) {
        for (float const alpha : kAlphas) {
            BlockNees nees;
            for (unsigned seed = 1; seed <= 20; ++seed) {
                std::vector<StepRecord> const records = runScenario(alpha, nc.tuning, scenario, 1.0F, seed);
                for (std::size_t k = kTransientSteps; k < records.size(); ++k) {
                    ASSERT_FALSE(records[k].biasReset) << nc.name << " alpha " << alpha << " seed " << seed
                                                       << ": bias reset after the transient, step " << k + 1;
                }
                for (std::size_t k = records.size() / 2; k < records.size(); ++k) {
                    accumulateNees(nees, records[k], scenario.omegaTrue);
                }
            }
            double const heading = nees.heading / nees.samples;
            double const rate = nees.rate / nees.samples;
            double const bias = nees.bias / nees.samples;
            EXPECT_TRUE(heading > 2.0 / 3.0 && heading < 2.0 * 3.0)
                << nc.name << " alpha " << alpha << ": heading NEES " << heading << " (dof 2)";
            EXPECT_TRUE(rate > 3.0 / 3.0 && rate < 3.0 * 3.0)
                << nc.name << " alpha " << alpha << ": rate NEES " << rate << " (dof 3)";
            EXPECT_TRUE(bias > 1.0 / 3.0 && bias < 1.0 * 3.0)
                << nc.name << " alpha " << alpha << ": bias NEES " << bias << " (dof 1)";
        }
    }
}

// ============================================================================
// Rank-deficient covariance: after the heading renormalization the covariance has no variance along the unobservable
// scaling, so it is positive semidefinite with rank 6 until the next propagation adds process noise.
// ============================================================================

namespace {

// Which reading arrives one call late, time-tagged at the previous call's last measurement time.
enum class LateReading { Css, Rate };

// Alternate the two readings between calls so that, every other call, one reading is applied with a zero-dt time
// update on the renormalized (rank-6) last-measurement covariance: call k delivers one reading at t_k, call k + 1
// delivers the other reading at t_k and the first at t_{k+1}. Every late reading must be applied (its residuals
// valid) and leave a finite, symmetric, positive semidefinite covariance.
void expectLateReadingsApplied(NoiseTuning const& tuning, float alpha, LateReading late, unsigned seed) {
    Scenario const scenario = steadyScenario();
    SunlineFilterAlgorithm algo = makeScenarioFilter(alpha, tuning, scenario);
    Gaussian gaussian(seed);
    algo.update(0.0, CssData{}, RateData{});

    auto cssAt = [&](double t) {
        return CssData{.timeTag = t, .cosValues = noisyCosValues(truthHeading(scenario, t), tuning.cssStd, gaussian)};
    };
    auto rateAt = [&](double t) {
        return RateData{.timeTag = t, .rate = noisyRate(scenario.omegaTrue, tuning.gyroStd, gaussian)};
    };

    // Call 1: only the on-time reading at t = 1.
    if (late == LateReading::Css) {
        algo.update(1.0, CssData{}, rateAt(1.0));
    } else {
        algo.update(1.0, cssAt(1.0), RateData{});
    }
    for (int k = 2; k <= scenario.steps; ++k) {
        double const t = k;
        double const previous = t - 1.0;
        SunlineFilterOutput const out = (late == LateReading::Css) ? algo.update(t, cssAt(previous), rateAt(t))
                                                                   : algo.update(t, cssAt(t), rateAt(previous));
        bool const lateApplied = (late == LateReading::Css) ? out.cssResiduals.valid : out.rateResiduals.valid;
        ASSERT_TRUE(lateApplied) << "late reading rejected at call " << k;
        ASSERT_TRUE(isValidCovariance<7>(algo.getCovariance())) << "call " << k;
    }
}

}  // namespace

// A reading time-tagged at the last measurement time but delivered one call later (for example a gyro sample that
// arrives after the CSS sample with the same time tag) is applied on the renormalized covariance directly, with no
// process noise in between. That update must succeed.
TEST(SunlineFilterRankDeficientCovariance, ReadingAtTheLastMeasurementTimeIsApplied) {
    for (NoiseCase const& nc : {NoiseCase{"reference", referenceTuning()}, NoiseCase{"doc", documentationTuning()}}) {
        for (float const alpha : kAlphas) {
            for (LateReading const late : {LateReading::Css, LateReading::Rate}) {
                for (unsigned seed = 1; seed <= 5; ++seed) {
                    SCOPED_TRACE(::testing::Message()
                                 << nc.name << " alpha " << alpha << " late "
                                 << (late == LateReading::Css ? "CSS" : "rate") << " seed " << seed);
                    expectLateReadingsApplied(nc.tuning, alpha, late, seed);
                }
            }
        }
    }
}

// With the heading on a body axis, that axis's heading variance is the radial variance the renormalization removes,
// zero up to rounding. The reported covariance must still have a finite, non-negative diagonal, so a consumer can
// take its square root, and be a valid (positive semidefinite) covariance.
TEST(SunlineFilterRankDeficientCovariance, HeadingOnABodyAxisKeepsANonNegativeDiagonal) {
    std::vector<Eigen::Vector3f> const axes = {Eigen::Vector3f::UnitX(),
                                               Eigen::Vector3f::UnitY(),
                                               Eigen::Vector3f::UnitZ(),
                                               -Eigen::Vector3f::UnitX(),
                                               -Eigen::Vector3f::UnitY(),
                                               -Eigen::Vector3f::UnitZ()};
    for (NoiseCase const& nc : {NoiseCase{"reference", referenceTuning()}, NoiseCase{"doc", documentationTuning()}}) {
        for (float const alpha : kAlphas) {
            for (std::size_t a = 0; a < axes.size(); ++a) {
                // Not rotating, so the truth heading stays on the axis.
                Scenario scenario = steadyScenario();
                scenario.sunTrue0 = axes[a];
                scenario.sunInitial = axes[a];
                scenario.omegaTrue = Eigen::Vector3f::Zero();
                scenario.omegaInitial = Eigen::Vector3f::Zero();
                scenario.steps = 50;
                for (unsigned seed = 1; seed <= 5; ++seed) {
                    std::vector<StepRecord> const records = runScenario(alpha, nc.tuning, scenario, 1.0F, seed);
                    for (std::size_t k = 0; k < records.size(); ++k) {
                        Matrix7 const& P = records[k].covariance;
                        ASSERT_TRUE(P.diagonal().allFinite() && P.diagonal().minCoeff() >= 0.0F)
                            << nc.name << " alpha " << alpha << " axis " << a << " seed " << seed << " step " << k + 1
                            << ": diagonal " << P.diagonal().transpose();
                        ASSERT_TRUE(isValidCovariance<7>(P))
                            << nc.name << " alpha " << alpha << " axis " << a << " seed " << seed << " step " << k + 1;
                    }
                }
            }
        }
    }
}

// ============================================================================
// SRuKF static helpers: numerical helpers.
// ============================================================================

TEST(SrukfDetail, ForwardSubstitutionSolvesLowerTriangular) {
    Eigen::Matrix3f L;
    L << 2.0, 0.0, 0.0, 1.0, 3.0, 0.0, 0.5, 1.0, 4.0;
    Eigen::Vector3f const xTruth(1.0, 2.0, 3.0);
    Eigen::Matrix<float, 3, 1> const b = L * xTruth;

    Eigen::Matrix<float, 3, 1> const x = SRuKF::forwardSubstitution<3, 1>(L, b);
    EXPECT_TRUE(x.col(0).isApprox(xTruth, kRoundoffTol));
}

TEST(SrukfDetail, BackSubstitutionSolvesUpperTriangular) {
    Eigen::Matrix3f U;
    U << 2.0, 1.0, 0.5, 0.0, 3.0, 1.0, 0.0, 0.0, 4.0;
    Eigen::Vector3f const xTruth(1.0, 2.0, 3.0);
    Eigen::Matrix<float, 3, 1> const b = U * xTruth;

    Eigen::Matrix<float, 3, 1> const x = SRuKF::backSubstitution<3, 1>(U, b);
    EXPECT_TRUE(x.col(0).isApprox(xTruth, kRoundoffTol));
}

TEST(SrukfDetail, CholeskyDecompositionReconstructsP) {
    Eigen::Matrix3f P;
    P << 4.0, 2.0, 0.5, 2.0, 5.0, 1.0, 0.5, 1.0, 6.0;
    Eigen::Matrix3f const L = SRuKF::choleskyDecomposition<3>(P);
    EXPECT_TRUE((L * L.transpose()).isApprox(P, kRoundoffTol));

    // Returned factor should be lower-triangular.
    for (int i = 0; i < L.rows(); ++i) {
        for (int j = i + 1; j < L.cols(); ++j) {
            EXPECT_NEAR(L(i, j), 0.0, 1E-12) << "(" << i << "," << j << ")";
        }
    }
}

// SRUKF feeds qrDecompositionJustR a wider-than-tall A and expects back a
// square N×N factor such that R * R^T == A * A^T. The function transposes its
// internal R, so the returned matrix is lower-triangular.
TEST(SrukfDetail, QrDecompositionJustRPreservesNormalEquations) {
    Eigen::Matrix<float, 3, 9> A;
    A << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 2.0, -1.0, 0.0, 1.0,
        2.0, 3.0, 4.0, 5.0, 6.0;

    Eigen::Matrix3f const R = SRuKF::qrDecompositionJustR<3, 9>(A);

    for (int i = 0; i < R.rows(); ++i) {
        for (int j = i + 1; j < R.cols(); ++j) {
            EXPECT_NEAR(R(i, j), 0.0, 1E-10) << "(" << i << "," << j << ")";
        }
    }
    EXPECT_TRUE((R * R.transpose()).isApprox(A * A.transpose(), kRoundoffTol));
}

TEST(SrukfDetail, CholeskyUpDownDateMatchesExplicitUpdate) {
    Eigen::Matrix3f P0;
    P0 << 4.0, 1.0, 0.0, 1.0, 3.0, 0.5, 0.0, 0.5, 2.0;
    Eigen::Matrix3f const S0 = SRuKF::choleskyDecomposition<3>(P0);

    Eigen::Vector3f const v(0.1, -0.2, 0.3);

    // Up-date with +coef and down-date with -coef must reconstruct P0 ± coef v vᵀ.
    {
        float const coef = 0.5;
        Eigen::Matrix3f const S1 = SRuKF::choleskyUpDownDate<3>(S0, v, coef).value();
        Eigen::Matrix3f const P1 = P0 + coef * v * v.transpose();
        EXPECT_TRUE((S1 * S1.transpose()).isApprox(P1, kRoundoffTol));
    }
    {
        float const coef = -0.5;
        Eigen::Matrix3f const S1 = SRuKF::choleskyUpDownDate<3>(S0, v, coef).value();
        Eigen::Matrix3f const P1 = P0 - 0.5 * v * v.transpose();
        EXPECT_TRUE((S1 * S1.transpose()).isApprox(P1, kRoundoffTol));
    }
}

// ============================================================================
// SunlineFilterConfig: factory validation, static validators, and round-trip.
// ============================================================================

TEST(SunlineFilterConfig, ValidInputsDoNotThrow) { EXPECT_NO_THROW(buildConfig({})); }

TEST(SunlineFilterConfig, RejectsAlphaOutsideHalfOpenUnitInterval) {
    for (float bad : {0.0, -0.1, 1.5}) {  // (0, 1]: zero and anything above one are rejected
        ConfigInputs in;
        in.alpha = bad;
        EXPECT_THROW(buildConfig(in), fsw::invalid_argument) << "alpha=" << bad;
    }

    // alpha = 1 is the inclusive upper bound: the sigma points sit one standard deviation out.
    ConfigInputs unitAlpha;
    unitAlpha.alpha = 1.0;
    EXPECT_NO_THROW(buildConfig(unitAlpha));
}

TEST(SunlineFilterConfig, RejectsBetaOutsideRange) {
    for (float bad : {-0.1, 2.5}) {  // [0, 2] closed interval
        ConfigInputs in;
        in.beta = bad;
        EXPECT_THROW(buildConfig(in), fsw::invalid_argument) << "beta=" << bad;
    }
}

TEST(SunlineFilterConfig, RejectsNonPositiveSemiDefiniteProcessNoise) {
    ConfigInputs in;
    in.processNoise = -Matrix7::Identity();  // negative definite
    EXPECT_THROW(buildConfig(in), fsw::invalid_argument);
}

TEST(SunlineFilterConfig, RejectsNonPositiveSemiDefiniteCovariance) {
    ConfigInputs in;
    in.initialCovariance = -Matrix7::Identity();  // negative definite
    EXPECT_THROW(buildConfig(in), fsw::invalid_argument);
}

// A non-finite, asymmetric or indefinite Q or P0 fails isValidCovariance, with a message that names the matrix.
TEST(SunlineFilterConfig, NamesWhichCovarianceIsInvalid) {
    auto const messageOf = [](ConfigInputs const& in) -> std::string {
        try {
            (void)buildConfig(in);
        } catch (fsw::invalid_argument const& error) {
            return error.what();
        }
        return "no throw";
    };
    Matrix7 nonFinite = Matrix7::Identity();
    nonFinite(1, 1) = std::numeric_limits<float>::quiet_NaN();
    Matrix7 asymmetric = Matrix7::Identity();
    asymmetric(0, 1) = 1E-3F;  // the lower triangle keeps 0
    Matrix7 const negative = -Matrix7::Identity();

    for (Matrix7 const& matrix : {nonFinite, asymmetric, negative}) {
        ConfigInputs processNoiseCase;
        processNoiseCase.processNoise = matrix;
        EXPECT_EQ(messageOf(processNoiseCase),
                  std::string("sunlineFilter: process noise must be finite, symmetric and positive semi-definite"));
        ConfigInputs covarianceCase;
        covarianceCase.initialCovariance = matrix;
        EXPECT_EQ(
            messageOf(covarianceCase),
            std::string("sunlineFilter: initial covariance must be finite, symmetric and positive semi-definite"));
    }
}

TEST(SunlineFilterConfig, RejectsNonFiniteInitialState) {
    ConfigInputs in;
    in.initialState =
        makeState(Eigen::Vector3f(std::numeric_limits<float>::quiet_NaN(), 0.0, 1.0), Eigen::Vector3f::Zero(), 1.0);
    EXPECT_THROW(buildConfig(in), fsw::invalid_argument);
}

TEST(SunlineFilterConfig, RejectsNonPositiveBiasBounds) {
    ConfigInputs lower;
    lower.biasLowerBound = 0.0;
    EXPECT_THROW(buildConfig(lower), fsw::invalid_argument);

    ConfigInputs upper;
    upper.biasUpperBound = -1.0;
    EXPECT_THROW(buildConfig(upper), fsw::invalid_argument);
}

TEST(SunlineFilterConfig, RejectsNonUnitCssNHat) {
    ConfigInputs in;
    in.cssNHat.row(0) = Eigen::RowVector3f(0.5, 0.0, 0.0);  // norm 0.5, outside 1e-3 of unit
    EXPECT_THROW(buildConfig(in), fsw::invalid_argument);
}

TEST(SunlineFilterConfig, RejectsNegativeCssScaleFactor) {
    ConfigInputs in;
    in.cssScaleFactor(1) = -0.1;
    EXPECT_THROW(buildConfig(in), fsw::invalid_argument);
}

TEST(SunlineFilterConfig, RejectsNegativeThresholdAndNonPositiveNoiseStds) {
    ConfigInputs threshold;
    threshold.sensorThreshold = -1E-3;
    EXPECT_THROW(buildConfig(threshold), fsw::invalid_argument);

    ConfigInputs cssStd;
    cssStd.cssMeasStd = -1E-3;
    EXPECT_THROW(buildConfig(cssStd), fsw::invalid_argument);

    ConfigInputs gyroStd;
    gyroStd.gyroStd = -1E-3;
    EXPECT_THROW(buildConfig(gyroStd), fsw::invalid_argument);

    ConfigInputs zeroCssStd;
    zeroCssStd.cssMeasStd = 0.0;
    EXPECT_THROW(buildConfig(zeroCssStd), fsw::invalid_argument);

    ConfigInputs zeroGyroStd;
    zeroGyroStd.gyroStd = 0.0;
    EXPECT_THROW(buildConfig(zeroGyroStd), fsw::invalid_argument);
}

TEST(SunlineFilterConfig, MeasurementDelayDefaultsToZeroAndIsValidated) {
    EXPECT_FLOAT_EQ(buildConfig({}).getMeasurementDelay(), 0.0F);

    ConfigInputs delayed;
    delayed.measurementDelay = 3.0;
    EXPECT_FLOAT_EQ(buildConfig(delayed).getMeasurementDelay(), 3.0F);

    ConfigInputs negative;
    negative.measurementDelay = -1.0;
    EXPECT_THROW(buildConfig(negative), fsw::invalid_argument);
}

// A gyro reading delivered 2.5 s after its time tag, one call after the CSS reading of the same cycle. Without a
// measurement delay the CSS reading has already moved the anchor past it, so it is dropped; with a 3 s delay it is
// applied, in time order, once the call time reaches its time tag plus the delay.
TEST(SunlineFilterAlgorithmScheduler, MeasurementDelayAppliesALateGyroReading) {
    auto const lateGyroIsApplied = [](float delay) {
        ConfigInputs in;
        in.measurementDelay = delay;
        SunlineFilterAlgorithm algo(buildConfig(in));
        algo.update(0.0, CssData{}, RateData{});  // synchronize the filter time at t = 0

        Eigen::Vector<float, MaxCss> cos = Eigen::Vector<float, MaxCss>::Zero();
        cos.head<3>() = threeCssNHat().topRows<3>() * Eigen::Vector3f(0.0, 0.0, 1.0);
        CssData css;
        css.timeTag = 10.0;
        css.cosValues = cos;
        algo.update(10.0, css, RateData{});

        RateData lateRate;
        lateRate.timeTag = 8.5;  // latency of 2.5 s at call 11
        bool applied = algo.update(11.0, CssData{}, lateRate).rateResiduals.valid;
        for (double callTime = 12.0; callTime <= 15.0; callTime += 1.0) {
            applied = applied || algo.update(callTime, CssData{}, RateData{}).rateResiduals.valid;
        }
        return applied;
    };

    EXPECT_FALSE(lateGyroIsApplied(0.0F)) << "without a delay the late gyro reading is behind the anchor";
    EXPECT_TRUE(lateGyroIsApplied(3.0F)) << "a 3 s delay covers the 2.5 s latency";
}

TEST(SunlineFilterConfig, RejectsBiasLowerBoundNotLessThanUpper) {
    ConfigInputs equal;
    equal.biasLowerBound = 1.0;
    equal.biasUpperBound = 1.0;
    EXPECT_THROW(buildConfig(equal), fsw::invalid_argument);

    ConfigInputs inverted;
    inverted.biasLowerBound = 1.5;
    inverted.biasUpperBound = 0.5;
    EXPECT_THROW(buildConfig(inverted), fsw::invalid_argument);
}

TEST(SunlineFilterConfig, RejectsInitialBiasOutsideBounds) {
    for (float const bias : {kBiasLowerBound - 0.1F, kBiasUpperBound + 0.1F}) {
        ConfigInputs in;
        in.initialState = makeState(Eigen::Vector3f(0.0, 0.0, 1.0), Eigen::Vector3f::Zero(), bias);
        EXPECT_THROW(buildConfig(in), fsw::invalid_argument) << "bias=" << bias;
    }
    for (float const bias : {kBiasLowerBound, kBiasUpperBound}) {
        ConfigInputs in;
        in.initialState = makeState(Eigen::Vector3f(0.0, 0.0, 1.0), Eigen::Vector3f::Zero(), bias);
        EXPECT_NO_THROW(buildConfig(in)) << "the bounds are inclusive, bias=" << bias;
    }
}

TEST(SunlineFilterConfig, RejectsZeroCssNHatRow) {
    ConfigInputs in;
    in.cssNHat.row(MaxCss - 1) = Eigen::RowVector3f::Zero();
    EXPECT_THROW(buildConfig(in), fsw::invalid_argument);
}

TEST(SunlineFilterConfig, StaticValidatorsCheckBoundaries) {
    EXPECT_TRUE(SunlineFilterConfig::isValidBiasBounds(0.5, 1.5));
    EXPECT_FALSE(SunlineFilterConfig::isValidBiasBounds(1.5, 0.5));
    EXPECT_FALSE(SunlineFilterConfig::isValidBiasBounds(1.0, 1.0));
    State const biasOne = makeState(Eigen::Vector3f(0.0, 0.0, 1.0), Eigen::Vector3f::Zero(), 1.0);
    EXPECT_TRUE(SunlineFilterConfig::isValidInitialBias(biasOne, 0.5, 1.5));
    EXPECT_FALSE(SunlineFilterConfig::isValidInitialBias(biasOne, 1.1, 1.5));
    EXPECT_FALSE(SunlineFilterConfig::isValidInitialBias(biasOne, 0.5, 0.9));
    EXPECT_TRUE(SunlineFilterConfig::isValidCssNHat(threeCssNHat()));
    Eigen::Matrix<float, MaxCss, 3> zeroLastRow = threeCssNHat();
    zeroLastRow.row(MaxCss - 1) = Eigen::RowVector3f::Zero();
    EXPECT_FALSE(SunlineFilterConfig::isValidCssNHat(zeroLastRow));
    EXPECT_TRUE(SunlineFilterConfig::isValidBiasLowerBound(1E-9));
    EXPECT_FALSE(SunlineFilterConfig::isValidBiasLowerBound(0.0));
    EXPECT_TRUE(SunlineFilterConfig::isValidSensorThreshold(0.0));
    EXPECT_FALSE(SunlineFilterConfig::isValidSensorThreshold(-1E-9));
    EXPECT_TRUE(SunlineFilterConfig::isValidCssMeasurementNoiseStd(1E-9));
    EXPECT_FALSE(SunlineFilterConfig::isValidCssMeasurementNoiseStd(0.0));
    EXPECT_TRUE(SunlineFilterConfig::isValidGyroMeasurementNoiseStd(1E-9));
    EXPECT_FALSE(SunlineFilterConfig::isValidGyroMeasurementNoiseStd(-1E-9));
}

TEST(SunlineFilterConfig, GettersRoundTripAndNormalizeNHat) {
    SunlineFilterConfig const cfg = buildConfig({});
    EXPECT_FLOAT_EQ(cfg.getAlpha(), kAlpha);
    EXPECT_FLOAT_EQ(cfg.getBeta(), kBeta);
    EXPECT_FLOAT_EQ(cfg.getBiasLowerBound(), kBiasLowerBound);
    EXPECT_FLOAT_EQ(cfg.getBiasUpperBound(), kBiasUpperBound);
    EXPECT_FLOAT_EQ(cfg.getCssMeasurementNoiseStd(), 1E-2);
    EXPECT_FLOAT_EQ(cfg.getGyroMeasurementNoiseStd(), 1E-3);
    // Boresights are stored normalized.
    for (int i = 0; i < MaxCss; ++i) {
        EXPECT_NEAR(cfg.getCssNHat().row(i).stableNorm(), 1.0, kRoundoffTol);
    }
}

TEST(SunlineFilterConfig, SetConfigSwapsConfiguration) {
    SunlineFilterAlgorithm algo(buildConfig({}));
    ConfigInputs other;
    other.cssNHat = oneCssNHat();
    EXPECT_NO_THROW(algo.setConfig(buildConfig(other)));
}

}  // namespace filtering::sunlineFilter
