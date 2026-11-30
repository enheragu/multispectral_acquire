/**
 * @file    test_timestamp_calibration.cpp
 * @brief   Offline tests of TimestampCalibration (software calibration of a
 *          camera clock to host time) with a simulated 1 Hz Basler: host clock
 *          steps (reported by CLOCK_REALTIME - CLOCK_MONOTONIC or not), late
 *          samples, slope clamp.
 *
 * Build/run: catkin_make run_tests_multiespectral_acquire_gtest_test_timestamp_calibration
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <vector>

#include "core/utils/timestamp_calibration.h"

namespace {

constexpr int64_t kMs = 1000000LL;
constexpr int64_t kSec = 1000000000LL;
constexpr int64_t kTickFreq = 125000000LL;   // Basler GevTimestampTickFrequency

/** A software-triggered camera on an uptime clock and the host it is calibrated to. */
struct Sim {
    int64_t cam0 = 12345LL * kSec;                // camera uptime at t = 0
    int64_t host0 = 1795781375LL * kSec;          // host UTC at t = 0
    int64_t monotonic_offset = host0 - 600 * kSec;  // CLOCK_REALTIME - CLOCK_MONOTONIC
    double drift_ppm = 20.0;                      // camera crystal vs host
    double jitter_ms = 0.3;                       // host time estimator jitter
    int64_t host_step = 0;                        // host clock steps so far
    bool steps_reported = true;                   // seen in realtime - monotonic
    std::mt19937 rng{7};

    int64_t ticks(int64_t t) const { return (cam0 + t) / (kSec / kTickFreq); }
    /** Host time of camera instant t in the CURRENT host timeline */
    int64_t host(int64_t t) const {
        return host0 + t + static_cast<int64_t>(std::llround(t * drift_ppm * 1e-6)) + host_step;
    }
    int64_t sample(int64_t t) {
        std::normal_distribution<double> j(0.0, jitter_ms * kMs);
        return host(t) + static_cast<int64_t>(j(rng));
    }
    int64_t clockOffset() const { return monotonic_offset + (steps_reported ? host_step : 0); }

    TimestampCalibration calibrate() {
        std::vector<int64_t> c, h;
        for (int i = 0; i < 30; ++i) {
            const int64_t t = i * 250 * kMs;
            c.push_back(ticks(t));
            h.push_back(sample(t));
        }
        return performInitialCalibration(c, h, kTickFreq, "sim", clockOffset());
    }

    /**
     * One frame as the Basler adapter handles it: host time taken at the
     * trigger, step check, stamp from the model, model update. Returns the
     * published stamp's error against the current host timeline [ms].
     */
    double frame(TimestampCalibration& cal, int64_t t) {
        const int64_t pc = sample(t);
        cal.followHostClock(clockOffset());
        const int64_t stamp = cal.toHostNs(ticks(t), kTickFreq);
        const double err = static_cast<double>(stamp - host(t)) / kMs;
        cal.updateWithSample(ticks(t), pc, kTickFreq, clockOffset());
        return err;
    }
};

struct Result {
    std::vector<double> err_ms;   // per frame
    double slope_ppm = 0.0;
    int steps_followed = 0;
    int frames_above(double ms, size_t from = 0) const {
        int n = 0;
        for (size_t i = from; i < err_ms.size(); ++i) n += std::abs(err_ms[i]) > ms;
        return n;
    }
    double max_abs(size_t from = 0) const {
        double m = 0;
        for (size_t i = from; i < err_ms.size(); ++i) m = std::max(m, std::abs(err_ms[i]));
        return m;
    }
};

/** 800 frames at 1 Hz after the initial calibration, a host clock step before frame step_at. */
Result simulate(Sim& sim, int step_at, int64_t step_ns, int frames = 800) {
    TimestampCalibration cal = sim.calibrate();
    Result r;
    int64_t t = 30 * 250 * kMs;
    for (int i = 0; i < frames; ++i) {
        t += kSec;
        if (i == step_at) sim.host_step += step_ns;
        r.err_ms.push_back(sim.frame(cal, t));
    }
    r.slope_ppm = cal.slopePpm();
    r.steps_followed = cal.host_clock_steps;
    return r;
}

/** Silences the calibration's std::cout trace. */
class Calibration : public ::testing::Test {
protected:
    void SetUp() override { std::cout.setstate(std::ios_base::failbit); }
    void TearDown() override { std::cout.clear(); }
};

}  // namespace

/** The same run without any step (same random sequence): the reference for the slope. */
double slopeWithoutStep() {
    Sim sim;
    return simulate(sim, -1, 0).slope_ppm;
}

// Audit H1: a 0.5 s step gave ~690 frames above 1 ms (max 500 ms) and a
// 14-16 ms bias still present after 700 s. A step reported by
// CLOCK_REALTIME - CLOCK_MONOTONIC must be followed at once, at any phase of
// the slope recalculation cycle, and leave no bias and no slope error (the
// slope converges slowly from 1.0: compared with the same run without a step).
TEST_F(Calibration, ReportedHostClockStepIsFollowedAtOnce) {
    const double reference_slope = slopeWithoutStep();
    const std::vector<int64_t> steps = {500 * kMs, -500 * kMs, 2 * kSec, -2 * kSec, 50 * kMs, 5 * kMs,
                                        76000000 * kSec /* RTC reset corrected by NTP/GNSS */};
    for (int64_t step : steps) {
        for (int step_at : {100, 110, 115, 130}) {
            Sim sim;
            const Result r = simulate(sim, step_at, step);
            SCOPED_TRACE("step " + std::to_string(step / kMs) + " ms before frame " + std::to_string(step_at));
            EXPECT_EQ(r.frames_above(1.0), 0) << "max " << r.max_abs() << " ms";
            EXPECT_LT(std::abs(r.err_ms.back()), 0.5);
            EXPECT_NEAR(r.slope_ppm, reference_slope, 1.0);
            EXPECT_EQ(r.steps_followed, 1);
        }
    }
}

// The host time of a frame is taken at the trigger, the step check runs when
// the frame arrives: a step in between leaves that sample on the old timeline.
// It must not be learnt.
TEST_F(Calibration, SampleTakenAcrossTheStepIsNotLearnt) {
    Sim sim;
    TimestampCalibration cal = sim.calibrate();
    int64_t t = 30 * 250 * kMs;
    double worst = 0;
    for (int i = 0; i < 300; ++i) {
        t += kSec;
        const int64_t pc = sim.sample(t);          // before the step
        if (i == 150) sim.host_step += 300 * kMs;  // step while the frame is in flight
        cal.followHostClock(sim.clockOffset());
        const double err = static_cast<double>(cal.toHostNs(sim.ticks(t), kTickFreq) - sim.host(t)) / kMs;
        worst = std::max(worst, std::abs(err));
        cal.updateWithSample(sim.ticks(t), pc, kTickFreq, sim.clockOffset());
    }
    EXPECT_LT(worst, 1.0);
    EXPECT_EQ(cal.host_clock_steps, 1);
}

// A step the host clock does not report (e.g. a jump of the camera clock) is
// still found by the same-sign anomalies: only the frames before the
// detection are off, then the model is exact again.
TEST_F(Calibration, UnreportedStepIsCorrectedAfterThreeAnomalies) {
    const double reference_slope = slopeWithoutStep();
    for (int64_t step : {500 * kMs, -500 * kMs, 2 * kSec}) {
        for (int step_at : {100, 115}) {
            Sim sim;
            sim.steps_reported = false;
            const Result r = simulate(sim, step_at, step);
            SCOPED_TRACE("step " + std::to_string(step / kMs) + " ms before frame " + std::to_string(step_at));
            EXPECT_LE(r.frames_above(1.0), 3) << "max " << r.max_abs() << " ms";
            EXPECT_LT(r.max_abs(step_at + 3), 1.0);
            EXPECT_NEAR(r.slope_ppm, reference_slope, 1.0);
            EXPECT_EQ(r.steps_followed, 0);
        }
    }
}

// One late sample (a delayed trigger call, 300 ms) must not move the model:
// the threshold comes from the earlier samples only.
TEST_F(Calibration, SingleLateSampleIsIgnored) {
    Sim sim;
    TimestampCalibration cal = sim.calibrate();
    int64_t t = 30 * 250 * kMs;
    for (int i = 0; i < 200; ++i) {
        t += kSec;
        sim.frame(cal, t);
    }
    const double before = cal.offset_ns;
    t += kSec;
    cal.updateWithSample(sim.ticks(t), sim.host(t) + 300 * kMs, kTickFreq, sim.clockOffset());
    EXPECT_DOUBLE_EQ(cal.offset_ns, before);
    double worst = 0;
    for (int i = 0; i < 100; ++i) {
        t += kSec;
        worst = std::max(worst, std::abs(sim.frame(cal, t)));
    }
    EXPECT_LT(worst, 1.0);
}

// The slope never leaves +-200 ppm, whatever the samples say.
TEST_F(Calibration, SlopeIsClamped) {
    Sim sim;
    sim.drift_ppm = 3000.0;    // not a crystal: e.g. host clock slewed hard
    TimestampCalibration cal = sim.calibrate();
    int64_t t = 30 * 250 * kMs;
    for (int i = 0; i < 400; ++i) {
        t += kSec;
        sim.frame(cal, t);
        ASSERT_LE(std::abs(cal.slopePpm()), 200.0 + 1e-6);
    }
}

TEST(HostClockOffset, MatchesRealtimeMinusMonotonic) {
    const int64_t a = hostClockOffsetNs();
    const int64_t rt = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    const int64_t mono = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    EXPECT_LT(std::llabs((rt - mono) - a), 1 * kMs);
    EXPECT_LT(std::llabs(hostClockOffsetNs() - a), 1 * kMs);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
