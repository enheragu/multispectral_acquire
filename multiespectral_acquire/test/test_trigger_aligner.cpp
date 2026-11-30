/**
 * @file    test_trigger_aligner.cpp
 * @brief   Offline tests of TriggerAligner with a simulated software-triggered
 *          camera (host clock, trigger latency, exposure, transfer, clock steps).
 *
 * Build/run: catkin_make run_tests_multiespectral_acquire_gtest_test_trigger_aligner
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <random>
#include <vector>

#include "core/utils/trigger_aligner.h"

namespace {

constexpr int64_t kMs = 1000000LL;
constexpr int64_t kSec = 1000000000LL;
constexpr int64_t kEpoch = 1795781375LL * kSec + 123456789LL;  // arbitrary UTC start, off grid

/** Simulated camera + host. All times are host wall clock [ns]. */
struct Sim {
    int64_t now = kEpoch;
    double latency_ms = 0.4;        // trigger call -> exposure start (published domain)
    double latency_jitter_ms = 0.1;
    double exposure_ms = 3.5;
    double transfer_ms = 70.0;      // readout + paced GigE transfer
    double processing_ms = 15.0;    // conversion + publish after reception
    double wake_jitter_ms = 0.15;   // sleep_for() accuracy of the node
    std::mt19937 rng{42};

    /** One aligned cycle: schedule, wait, trigger, learn. Returns the frame's phase error [ns]. */
    int64_t cycle(TriggerAligner& aligner) {
        const int64_t trigger = aligner.nextTrigger(now);
        std::uniform_real_distribution<double> wake(0.0, wake_jitter_ms);
        now = std::max(now, trigger) + static_cast<int64_t>(wake(rng) * kMs);
        const int64_t call = now;
        std::uniform_real_distribution<double> jit(-latency_jitter_ms, latency_jitter_ms);
        const int64_t stamp = call + static_cast<int64_t>((latency_ms + jit(rng)) * kMs);
        const int64_t exposure = static_cast<int64_t>(exposure_ms * kMs);
        aligner.onFrame(call, stamp, exposure);
        now = stamp + exposure + static_cast<int64_t>((transfer_ms + processing_ms) * kMs);
        return aligner.pendingErrorsNs().back();
    }
};

double absMs(int64_t ns) { return std::abs(static_cast<double>(ns)) / 1e6; }

double medianAbsMs(std::vector<int64_t> v) {
    for (auto& e : v) e = e < 0 ? -e : e;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2] / 1e6;
}

double maxAbsMs(const std::vector<int64_t>& v) {
    double m = 0;
    for (auto e : v) m = std::max(m, absMs(e));
    return m;
}

}  // namespace

TEST(TriggerAligner, GridHelpers) {
    TriggerAligner a(1 * kSec, -250 * kMs);  // phase -0.25 s == 0.75 s
    EXPECT_EQ(a.phaseNs(), 750 * kMs);
    EXPECT_EQ(a.gridAtOrAfter(10 * kSec), 10 * kSec + 750 * kMs);
    EXPECT_EQ(a.gridAtOrAfter(10 * kSec + 750 * kMs), 10 * kSec + 750 * kMs);
    EXPECT_EQ(a.nearestGrid(11 * kSec + 200 * kMs), 10 * kSec + 750 * kMs);
    EXPECT_EQ(a.nearestGrid(11 * kSec + 300 * kMs), 11 * kSec + 750 * kMs);
    EXPECT_EQ(a.nearestGrid(kEpoch), kEpoch - 373456789LL);  // .123 -> .750 of previous second
}

TEST(TriggerAligner, SteadyStateAndFirstFrame) {
    TriggerAligner a(1 * kSec, 0);
    Sim sim;
    const int64_t first = sim.cycle(a);
    // First frame: nothing learned yet, error = exposure/2 + latency
    EXPECT_NEAR(first / 1e6, sim.exposure_ms / 2 + sim.latency_ms, 0.3);
    std::vector<int64_t> errors;
    for (int i = 0; i < 300; ++i) errors.push_back(sim.cycle(a));
    std::printf("[steady] 300 frames: median |e| %.3f ms, max |e| %.3f ms (first frame %.3f ms)\n",
                medianAbsMs(errors), maxAbsMs(errors), first / 1e6);
    EXPECT_LT(medianAbsMs(errors), 0.15);
    EXPECT_LT(maxAbsMs(errors), 0.5);
    EXPECT_NEAR(a.latencyNs() / 1e6, sim.latency_ms, 0.1);
}

TEST(TriggerAligner, NonZeroPhaseAndPeriod) {
    TriggerAligner a(500 * kMs, 250 * kMs);
    Sim sim;
    sim.transfer_ms = 30;
    std::vector<int64_t> errors;
    for (int i = 0; i < 100; ++i) {
        const int64_t e = sim.cycle(a);
        if (i > 0) errors.push_back(e);
    }
    EXPECT_LT(maxAbsMs(errors), 0.5);
    // mid-exposure really lands on .250/.750
    const int64_t mid = a.targetNs() + errors.back();
    EXPECT_NEAR(((mid - 250 * kMs) % (500 * kMs)) / 1e6, 0.0, 0.5);
}

TEST(TriggerAligner, ExposureJumpsCostOneFrame) {
    TriggerAligner a(1 * kSec, 0);
    Sim sim;
    std::vector<int64_t> normal, jumps;
    for (int i = 0; i < 200; ++i) {
        const bool jump = i > 0 && i % 20 == 0;
        sim.exposure_ms = ((i / 20) % 2) ? 40.0 : 3.5;   // auto exposure switching 3.5 <-> 40 ms
        const int64_t e = sim.cycle(a);
        if (i == 0) continue;
        (jump ? jumps : normal).push_back(e);
    }
    std::printf("[exposure 3.5<->40 ms every 20 frames] other frames max |e| %.3f ms; jump frames max |e| %.3f ms\n",
                maxAbsMs(normal), maxAbsMs(jumps));
    // Only the frame right after a jump is off, by half the exposure change
    EXPECT_LT(maxAbsMs(normal), 0.5);
    EXPECT_NEAR(maxAbsMs(jumps), (40.0 - 3.5) / 2, 0.5);
}

TEST(TriggerAligner, LatencyChangeIsRelearned) {
    TriggerAligner a(1 * kSec, 0);
    Sim sim;
    for (int i = 0; i < 20; ++i) sim.cycle(a);
    sim.latency_ms = 15.0;  // e.g. the driver started to drain a late frame first
    std::vector<int64_t> after;
    for (int i = 0; i < 20; ++i) after.push_back(sim.cycle(a));
    std::printf("[latency 0.4 -> 15 ms] errors of the next frames: %.2f %.2f %.2f %.2f %.2f ms\n",
                after[0] / 1e6, after[1] / 1e6, after[2] / 1e6, after[3] / 1e6, after[4] / 1e6);
    EXPECT_LT(absMs(after.back()), 0.5);
    EXPECT_LT(absMs(after[5]), 0.5);  // outlier gate resets within 3 frames
}

TEST(TriggerAligner, ClockStepsResync) {
    TriggerAligner a(1 * kSec, 0);
    Sim sim;
    for (int i = 0; i < 10; ++i) sim.cycle(a);
    sim.now += 2500 * kMs;             // host clock steps forward 2.5 s
    const int64_t e1 = sim.cycle(a);
    const int64_t e2 = sim.cycle(a);
    sim.now -= 1700 * kMs;             // and backward 1.7 s
    const int64_t e3 = sim.cycle(a);
    const int64_t e4 = sim.cycle(a);
    const std::string report = a.takeReport();
    std::printf("[clock steps +2.5 s / -1.7 s] errors after the steps %.3f %.3f / %.3f %.3f ms; %s\n",
                e1 / 1e6, e2 / 1e6, e3 / 1e6, e4 / 1e6, report.c_str());
    EXPECT_LT(absMs(e1), 0.5);
    EXPECT_LT(absMs(e2), 0.5);
    EXPECT_LT(absMs(e3), 0.5);
    EXPECT_LT(absMs(e4), 0.5);
    EXPECT_NE(report.find("resyncs 2"), std::string::npos);
}

TEST(TriggerAligner, OverrunSkipsAPeriod) {
    TriggerAligner a(1 * kSec, 0);
    Sim sim;
    for (int i = 0; i < 5; ++i) sim.cycle(a);
    sim.now += 1200 * kMs;  // one processing overrun (e.g. a slow disk write in the callback)
    const int64_t e = sim.cycle(a);
    const std::string report = a.takeReport();
    EXPECT_LT(absMs(e), 0.5);
    EXPECT_NE(report.find("skipped periods 1,"), std::string::npos) << report;
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
