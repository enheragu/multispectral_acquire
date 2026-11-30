/**
 * @file    trigger_aligner.h
 * @brief   Phase-aligned software triggering: choose when to trigger so that the
 *          mid-exposure of each frame lands on a fixed phase of the host clock.
 *
 * ROS-free and camera-agnostic: it only sees host times [ns] and the frames'
 * own published stamp and exposure, so it can be unit tested offline.
 *
 * Target grid (host wall clock):   T_k = k * period + phase
 * Trigger time for target T:       t = T - expected_exposure / 2 - latency
 *   expected_exposure  exposure of the previous frame (auto exposure moves slowly)
 *   latency            EMA of (published stamp - host time of the trigger call),
 *                      i.e. everything between "the node calls the driver" and
 *                      "exposure starts" as seen in the published time domain.
 * The published mid-exposure (stamp + exposure / 2) is what the buffer handlers
 * pair the other sensors with, so aligning it closes the loop on the very value
 * that is used downstream.
 */
#ifndef TRIGGER_ALIGNER_H
#define TRIGGER_ALIGNER_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

class TriggerAligner {
public:
    /**
     * @param period_ns grid period (> 0)
     * @param phase_ns  grid phase, any value (reduced modulo the period)
     */
    TriggerAligner(int64_t period_ns, int64_t phase_ns)
        : period_ns_(period_ns), phase_ns_(floorMod(phase_ns, period_ns)) {}

    /**
     * @brief Host time at which the next trigger must be issued.
     *
     * Normally the next grid point after the previous target. If that trigger
     * time is already behind now + kMinLeadNs (processing overran, or the host
     * clock stepped forward) the target moves forward by whole periods; if it
     * is more than one period ahead of that (the host clock stepped backward)
     * the grid is re-synchronised to now. Both cases are counted.
     */
    int64_t nextTrigger(int64_t now_ns) {
        const int64_t lead = leadNs();
        const int64_t earliest = now_ns + kMinLeadNs;
        if (!has_target_) {
            target_ns_ = gridAtOrAfter(earliest + lead);
            has_target_ = true;
        } else {
            target_ns_ += period_ns_;
            const int64_t trigger = target_ns_ - lead;
            if (trigger < earliest) {
                const int64_t behind = earliest - trigger;
                const int64_t periods = (behind + period_ns_ - 1) / period_ns_;
                target_ns_ += periods * period_ns_;
                skipped_periods_ += periods;
                if (behind > period_ns_) ++resyncs_;
            } else if (trigger > earliest + period_ns_) {
                target_ns_ = gridAtOrAfter(earliest + lead);
                ++resyncs_;
            }
        }
        last_trigger_ns_ = target_ns_ - lead;
        return last_trigger_ns_;
    }

    /**
     * @brief Learn from a frame.
     * @param trigger_call_ns host time right before the driver was asked to trigger
     * @param stamp_ns        published stamp of the frame (exposure start, host domain)
     * @param exposure_ns     exposure of the frame (0 if unknown)
     */
    void onFrame(int64_t trigger_call_ns, int64_t stamp_ns, int64_t exposure_ns) {
        const double sample = static_cast<double>(stamp_ns - trigger_call_ns);
        if (latency_samples_ == 0) {
            latency_ns_ = sample;
        } else if (std::abs(sample - latency_ns_) <= kLatencyOutlierNs) {
            latency_ns_ += kLatencyAlpha * (sample - latency_ns_);
            latency_outliers_in_row_ = 0;
        } else if (++latency_outliers_in_row_ >= kLatencyOutliersToReset) {
            latency_ns_ = sample;  // the latency really changed (e.g. recalibration)
            latency_outliers_in_row_ = 0;
        }
        ++latency_samples_;

        if (exposure_ns > 0) expected_exposure_ns_ = exposure_ns;

        const int64_t mid = stamp_ns + exposure_ns / 2;
        errors_ns_.push_back(mid - nearestGrid(mid));
    }

    /**
     * @brief Statistics of the mid-exposure phase error since the last call
     *        (then reset), for the periodic log line.
     */
    std::string takeReport() {
        std::ostringstream out;
        out << std::fixed << std::setprecision(3);
        if (errors_ns_.empty()) {
            out << "no frames";
        } else {
            std::vector<int64_t> sorted = errors_ns_;
            std::sort(sorted.begin(), sorted.end());
            std::vector<int64_t> abs_sorted;
            for (int64_t e : sorted) abs_sorted.push_back(e < 0 ? -e : e);
            std::sort(abs_sorted.begin(), abs_sorted.end());
            out << errors_ns_.size() << " frames, mid-exposure phase error median " << std::showpos
                << sorted[sorted.size() / 2] / 1e6 << std::noshowpos << " ms, median |e| "
                << abs_sorted[abs_sorted.size() / 2] / 1e6 << " ms, max |e| " << abs_sorted.back() / 1e6 << " ms";
        }
        out << "; latency estimate " << latency_ns_ / 1e6 << " ms, expected exposure "
            << expected_exposure_ns_ / 1e6 << " ms, skipped periods " << skipped_periods_
            << ", resyncs " << resyncs_;
        errors_ns_.clear();
        skipped_periods_ = 0;
        resyncs_ = 0;
        return out.str();
    }

    int64_t periodNs() const { return period_ns_; }
    int64_t phaseNs() const { return phase_ns_; }
    int64_t targetNs() const { return target_ns_; }
    double latencyNs() const { return latency_ns_; }
    int64_t expectedExposureNs() const { return expected_exposure_ns_; }
    const std::vector<int64_t>& pendingErrorsNs() const { return errors_ns_; }

    /** Grid point closest to t */
    int64_t nearestGrid(int64_t t) const {
        const int64_t below = t - floorMod(t - phase_ns_, period_ns_);
        return (t - below) * 2 >= period_ns_ ? below + period_ns_ : below;
    }

    /** First grid point >= t */
    int64_t gridAtOrAfter(int64_t t) const {
        const int64_t rem = floorMod(t - phase_ns_, period_ns_);
        return rem == 0 ? t : t - rem + period_ns_;
    }

    // Trigger must be at least this far in the future when scheduled
    static constexpr int64_t kMinLeadNs = 5LL * 1000000LL;
    // Latency EMA: smoothing and outlier gate (a stalled trigger or a dropped
    // frame must not drag the estimate); a persistent change resets it.
    static constexpr double kLatencyAlpha = 0.2;
    static constexpr double kLatencyOutlierNs = 10e6;
    static constexpr int kLatencyOutliersToReset = 3;

private:
    static int64_t floorMod(int64_t a, int64_t m) {
        const int64_t r = a % m;
        return r < 0 ? r + m : r;
    }

    int64_t leadNs() const {
        return expected_exposure_ns_ / 2 + static_cast<int64_t>(std::llround(latency_ns_));
    }

    int64_t period_ns_;
    int64_t phase_ns_;
    bool has_target_ = false;
    int64_t target_ns_ = 0;
    int64_t last_trigger_ns_ = 0;
    double latency_ns_ = 0.0;
    long latency_samples_ = 0;
    int latency_outliers_in_row_ = 0;
    int64_t expected_exposure_ns_ = 0;
    std::vector<int64_t> errors_ns_;
    int64_t skipped_periods_ = 0;
    int64_t resyncs_ = 0;
};

#endif // TRIGGER_ALIGNER_H
