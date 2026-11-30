#ifndef TIMESTAMP_CALIBRATION_H
#define TIMESTAMP_CALIBRATION_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

/**
 * @brief Convert camera ticks to nanoseconds, exactly when the tick frequency
 *        divides 1 GHz (Basler 125 MHz, FLIR 1 GHz).
 */
inline int64_t cameraTicksToNs(int64_t ticks, int64_t tick_freq)
{
    if (tick_freq == 1000000000LL) return ticks;
    if (tick_freq > 0 && 1000000000LL % tick_freq == 0) return ticks * (1000000000LL / tick_freq);
    return static_cast<int64_t>(static_cast<long double>(ticks) * 1e9L / tick_freq);
}

/**
 * @brief CLOCK_REALTIME - CLOCK_MONOTONIC [ns] now.
 *
 * NTP/chrony slewing changes the rate of both clocks alike; only a step of the
 * host clock (settimeofday, chrony makestep, a leap second) changes their
 * difference. Read as monotonic, realtime, monotonic and retried when the two
 * monotonic reads are far apart (the thread was preempted), so the value is
 * good to a few microseconds.
 */
inline int64_t hostClockOffsetNs()
{
    auto ns = [](const timespec& t) { return static_cast<int64_t>(t.tv_sec) * 1000000000LL + t.tv_nsec; };
    int64_t best = 0;
    int64_t best_span = -1;
    for (int i = 0; i < 3; ++i) {
        timespec m0, rt, m1;
        clock_gettime(CLOCK_MONOTONIC, &m0);
        clock_gettime(CLOCK_REALTIME, &rt);
        clock_gettime(CLOCK_MONOTONIC, &m1);
        const int64_t span = ns(m1) - ns(m0);
        if (best_span < 0 || span < best_span) {
            best_span = span;
            best = ns(rt) - (ns(m0) + span / 2);
        }
        if (span < 20000) break;
    }
    return best;
}

/**
 * @brief Adaptive timestamp calibration for cameras without PTP support
 *
 * Calibrates camera hardware timestamps to PC time using linear regression
 * and exponential moving average for continuous adaptation.
 *
 * Model (all in ns):
 *     host = ref_host_ns + offset_ns + slope * (cam - ref_cam_ns)
 * where host is CLOCK_REALTIME. A step of the host clock (seen as a change of
 * CLOCK_REALTIME - CLOCK_MONOTONIC, see followHostClock()) moves the reference
 * point by the same amount, so the stamps follow the new host time at once
 * instead of being learnt again from the errors.
 * The reference point (ref_cam_ns, ref_host_ns) is set by the initial
 * calibration and moved to the centroid of the recent samples at every slope
 * recalculation, so offset_ns stays a small residual and (cam - ref_cam_ns) a
 * few tens of seconds, whatever the epoch of the camera clock: uptime (Basler,
 * ~1e13 ns) or PTP/UTC (FLIR, ~1.8e18 ns). The old model host = offset +
 * slope * cam was ill-conditioned for absolute camera clocks: a 1e-5 slope
 * change moved the offset by 1.8e13 ns (seen live: "Offset: 1.1332e+08 ms,
 * Slope: 0.999937" on a PTP-disciplined FLIR clock).
 */
class TimestampCalibration {
public:
    int64_t ref_cam_ns = 0;   // camera time of the reference point
    int64_t ref_host_ns = 0;  // host time of the reference point
    double offset_ns = 0.0;   // residual correction at the reference point
    double slope = 1.0;

    bool initialized = false;
    double alpha_offset = 0.05; // Smoothing factor for offset (lower = more conservative)
    double alpha_slope = 0.01;  // Smoothing factor for slope (increased for faster adaptation)
    int samples_count = 0;      // accepted samples
    int window_additions = 0;   // samples added to the slope window
    std::string camera_name = "DefaultCamera"; // For logging identification

    // Errors of the accepted samples (statistics, trend). Anomalies are kept
    // apart (recent_anomalies_ms) so that they cannot widen the threshold that
    // judges them.
    std::unique_ptr<std::deque<double>> recent_errors_ms;
    std::unique_ptr<std::deque<double>> recent_anomalies_ms;
    // Slope window: (cam - ref_cam_ns, host - ref_host_ns) pairs [ns]
    std::unique_ptr<std::deque<std::pair<double, double>>> recent_samples;
    static constexpr size_t max_buffer_size = 100;
    static constexpr size_t slope_recalc_window = 50; // Window for slope recalculation
    // Minimum camera-time spacing of the slope window samples. With every
    // sample of a 30 Hz camera the 50-sample window spanned 1.7 s and the
    // regression slope scattered by tens of ppm (0.2 ms jitter over 1.7 s).
    // At >= 1.9 s spacing the window spans ~100 s for any frame rate >= 0.5 Hz
    // (~1 ppm regression noise for 0.2 ms jitter; 1.9 rather than 2 s so a
    // 0.5 Hz camera with a little jitter still adds every sample).
    static constexpr int64_t slope_sample_spacing_ns = 1900LL * 1000000LL;

    // Drift detection
    int consecutive_anomalies = 0;
    int anomaly_log_throttle = 0;  // Throttle excessive logging
    double last_error_trend = 0.0; // Track error trend direction

    // Physical bound for the slope: camera and host crystals drift < 100 ppm
    // each, so anything outside +-200 ppm is estimation noise. The bound also
    // caps the damage of a wrong slope: the offset EMA (alpha_offset per
    // sample) then lags by at most 0.2 ms/s / alpha_offset = 4 ms at 1 Hz.
    static constexpr double max_slope_deviation = 0.0002;

    // Host clock steps (realtime - monotonic). Below the threshold a change is
    // measurement noise or too small to matter (the offset EMA absorbs it).
    static constexpr int64_t host_clock_step_threshold_ns = 1000000;  // 1 ms
    bool host_clock_known = false;
    int64_t host_clock_offset_ns = 0;   // realtime - monotonic at the last check
    int host_clock_steps = 0;           // steps followed so far
    bool skip_next_update = false;      // sample taken across a step: not used

    // Time-based log throttling (host time of the samples), so the log rate does
    // not depend on the frame rate (1 Hz Basler vs 30 Hz FLIR).
    static constexpr int64_t debug_log_period_ns = 300LL * 1000000000LL;
    static constexpr int64_t summary_log_period_ns = 60LL * 1000000000LL;
    int64_t last_debug_log_ns = 0;
    int64_t last_summary_log_ns = 0;

    TimestampCalibration() :
        recent_errors_ms(new std::deque<double>()),
        recent_anomalies_ms(new std::deque<double>()),
        recent_samples(new std::deque<std::pair<double, double>>()) {}

    // Movement constructor
    TimestampCalibration(TimestampCalibration&& other) noexcept = default;
    // Movement assignment operator
    TimestampCalibration& operator=(TimestampCalibration&& other) noexcept = default;

    /**
     * @brief Host time [ns] of a camera timestamp according to the model
     */
    int64_t toHostNs(int64_t cam_ticks, int64_t tick_freq) const {
        const int64_t dx = cameraTicksToNs(cam_ticks, tick_freq) - ref_cam_ns;
        return ref_host_ns + static_cast<int64_t>(std::llround(offset_ns + slope * static_cast<double>(dx)));
    }

    /**
     * @brief host - camera [ms] at the reference point (the interpretable offset:
     *        transfer latency for a synchronized camera clock, epoch difference
     *        for an uptime clock)
     */
    double hostMinusCameraMs() const {
        return (static_cast<double>(ref_host_ns - ref_cam_ns) + offset_ns) / 1e6;
    }

    /** Slope deviation from 1 [ppm] */
    double slopePpm() const { return (slope - 1.0) * 1e6; }

    /**
     * @brief Follow a step of the host clock.
     *
     * The model maps camera time to host CLOCK_REALTIME; when that clock is
     * stepped by D, every later host time is D off the old timeline. Moving
     * the reference point by D keeps the model exact: the slope window and the
     * error history are relative to the reference point and stay valid. The
     * next sample is not used (its host time may have been taken before the
     * step). Call it before toHostNs() for every frame; updateWithSample()
     * calls it too.
     * @param realtime_minus_monotonic_ns hostClockOffsetNs()
     * @return the step followed [ns], 0 if none
     */
    int64_t followHostClock(int64_t realtime_minus_monotonic_ns) {
        if (!host_clock_known) {
            host_clock_known = true;
            host_clock_offset_ns = realtime_minus_monotonic_ns;
            return 0;
        }
        const int64_t step = realtime_minus_monotonic_ns - host_clock_offset_ns;
        host_clock_offset_ns = realtime_minus_monotonic_ns;
        if (!initialized || std::llabs(step) < host_clock_step_threshold_ns) return 0;
        ref_host_ns += step;
        last_debug_log_ns += step;
        last_summary_log_ns += step;
        skip_next_update = true;
        consecutive_anomalies = 0;
        recent_anomalies_ms->clear();
        ++host_clock_steps;
        std::cout << "[" << camera_name << "::TimestampCalibration] Host clock stepped by "
                  << std::showpos << step / 1e6 << std::noshowpos
                  << " ms (CLOCK_REALTIME - CLOCK_MONOTONIC changed): calibration re-anchored, stamps follow "
                  << "the new host time (step #" << host_clock_steps << ")" << std::endl;
        return step;
    }

    int64_t followHostClock() { return followHostClock(hostClockOffsetNs()); }

    /**
     * @brief Update calibration with new camera/PC timestamp pair
     * @param cam_ticks Camera timestamp in ticks
     * @param pc_ns PC timestamp in nanoseconds (CLOCK_REALTIME)
     * @param tick_freq Camera tick frequency (ticks/second)
     */
    void updateWithSample(int64_t cam_ticks, int64_t pc_ns, int64_t tick_freq) {
        updateWithSample(cam_ticks, pc_ns, tick_freq, hostClockOffsetNs());
    }

    /**
     * @brief Same, with CLOCK_REALTIME - CLOCK_MONOTONIC given (tests)
     */
    void updateWithSample(int64_t cam_ticks, int64_t pc_ns, int64_t tick_freq, int64_t realtime_minus_monotonic_ns) {
        if (!initialized) return;
        followHostClock(realtime_minus_monotonic_ns);
        if (skip_next_update) {
            skip_next_update = false;
            return;
        }

        const double x = static_cast<double>(cameraTicksToNs(cam_ticks, tick_freq) - ref_cam_ns);
        const double y = static_cast<double>(pc_ns - ref_host_ns);
        double error_ns = y - (offset_ns + slope * x);
        double error_ms = error_ns / 1e6;

        // Periodic debug trace (used to be every 50 frames: a line every ~1.7 s
        // forever at 30 Hz)
        if (pc_ns - last_debug_log_ns >= debug_log_period_ns) {
            last_debug_log_ns = pc_ns;
            std::cout << "[" << camera_name << "::TimestampCalibration] cam_ticks=" << cam_ticks
                    << ", cam-ref=" << x/1e9 << "s"
                    << ", host-ref=" << y/1e9 << "s"
                    << ", host-camera=" << hostMinusCameraMs() << "ms"
                    << ", slope=1" << std::showpos << slopePpm() << std::noshowpos << "ppm"
                    << ", error=" << error_ms << "ms" << std::endl;
        }

        // Adaptive threshold from the errors of the samples accepted so far,
        // without the current one: a jump must not widen its own threshold
        // (with the short history after a slope recalculation it did, and a
        // 0.5 s step was absorbed at 5 % per frame for minutes).
        const double mean_error = getMeanError();
        const double std_dev = getStdDevError();
        const double adaptive_threshold = std::max(100.0, std::abs(mean_error) + 3.0 * std_dev);

        // Detect systematic drift: if error is consistently growing in one direction
        bool is_systematic_drift = false;
        if (recent_errors_ms->size() >= 10) {
            double error_trend = getErrorTrend();
            // If error is growing by more than 2ms per sample consistently, it's systematic drift
            if (std::abs(error_trend) > 2.0) {
                is_systematic_drift = true;
            }
        }

        // Update with exponential filter if error is not anomalous OR if systematic drift detected
        const bool within_threshold = std::abs(error_ms) < adaptive_threshold;
        if (within_threshold || is_systematic_drift) {
            consecutive_anomalies = 0;  // Reset anomaly counter
            recent_anomalies_ms->clear();
            recent_errors_ms->push_back(error_ms);
            if (recent_errors_ms->size() > max_buffer_size) {
                recent_errors_ms->pop_front();
            }

            // A sample accepted only by the drift detector means the camera-host
            // relation runs away from the model faster than the model follows.
            // The older window samples no longer fit it, and mixing them with
            // newer ones would fake a slope for the whole window span (offline
            // test: +620 ppm after a 2 s step).
            if (!within_threshold) recent_samples->clear();

            // Store sample for slope recalculation (decimated, see slope_sample_spacing_ns)
            const bool added = within_threshold && addSlopeSample(x, y, false);

            // Update offset using exponential moving average
            offset_ns += alpha_offset * error_ns;
            samples_count++;

            // Recalculate slope more frequently when drift is detected or during early convergence
            int recalc_interval = (is_systematic_drift || window_additions <= 100) ? 10 : 25;
            if (added && window_additions % recalc_interval == 0 && recent_samples->size() >= 10) {
                recalculateSlope(is_systematic_drift);
            }

            // Periodic summary (used to be every 100 samples)
            if (pc_ns - last_summary_log_ns >= summary_log_period_ns) {
                last_summary_log_ns = pc_ns;
                std::cout << "[" << camera_name << "::TimestampCalibration] Adaptive #" << samples_count
                          << " - Host-camera: " << std::fixed << std::setprecision(3) << hostMinusCameraMs() << " ms"
                          << ", Slope: 1" << std::showpos << std::setprecision(2) << slopePpm() << std::noshowpos << " ppm"
                          << std::defaultfloat << std::setprecision(6)
                          << ", Mean error: " << mean_error << " ms (±" << std_dev << " ms)"
                          << ", Threshold: " << adaptive_threshold << " ms"
                          << (is_systematic_drift ? " [DRIFT CORRECTION ACTIVE]" : "")
                          << std::endl;
            }
        } else {
            consecutive_anomalies++;
            anomaly_log_throttle++;
            recent_anomalies_ms->push_back(error_ms);
            if (recent_anomalies_ms->size() > 5) {
                recent_anomalies_ms->pop_front();
            }

            // Only log first few anomalies, then every 10th, to reduce log spam
            if (consecutive_anomalies <= 3 || anomaly_log_throttle % 10 == 0) {
                std::cout << "[" << camera_name << "::TimestampCalibration] Anomalous sample ignored (error: "
                          << error_ms << " ms, threshold: " << adaptive_threshold << " ms)";
                if (consecutive_anomalies > 3) {
                    std::cout << " [" << consecutive_anomalies << " consecutive]";
                }
                std::cout << std::endl;
            }

            // Detect a step that the host clock did not report (followHostClock):
            // 3+ consecutive anomalies with the same error sign, e.g. a jump of
            // the camera clock
            if (consecutive_anomalies >= 3) {
                bool all_same_sign = true;
                const double ref_sign = (recent_anomalies_ms->back() > 0) ? 1.0 : -1.0;
                for (double e : *recent_anomalies_ms) {
                    if ((e > 0 ? 1.0 : -1.0) != ref_sign) {
                        all_same_sign = false;
                        break;
                    }
                }

                if (all_same_sign) {
                    // Correct by the median of the run: exact for a step, robust
                    // to one noisy sample, and for a ramp never more than the
                    // latest error. (80 % of the latest error left 20 % of the
                    // step, often still above the threshold, to be absorbed by
                    // the offset EMA over minutes.)
                    std::vector<double> run(recent_anomalies_ms->begin(), recent_anomalies_ms->end());
                    std::nth_element(run.begin(), run.begin() + run.size() / 2, run.end());
                    const double step_ms = run[run.size() / 2];
                    std::cout << "[" << camera_name << "::TimestampCalibration] Clock step detected ("
                              << consecutive_anomalies << " consecutive anomalies, error: "
                              << error_ms << " ms). Adjusting offset by " << step_ms << " ms." << std::endl;
                    offset_ns += step_ms * 1e6;

                    // Samples from before the step no longer fit the new offset:
                    // mixing them with later ones would fake a slope (offline
                    // test: the slope ran into the clamp).
                    recent_samples->clear();

                    consecutive_anomalies = 0;
                    anomaly_log_throttle = 0;
                    recent_errors_ms->clear();
                    recent_anomalies_ms->clear();

                    // Skip the old 20-anomaly fallback since we handled it
                    return;
                }
            }

            // If too many consecutive anomalies, force a slope recalculation with higher alpha
            if (consecutive_anomalies >= 20) {
                std::cout << "[" << camera_name << "::TimestampCalibration] WARNING: " << consecutive_anomalies
                          << " consecutive anomalies - forcing recalibration" << std::endl;

                // Add current sample despite being anomalous to allow recalibration
                addSlopeSample(x, y, true);

                // Force aggressive recalibration
                recalculateSlope(true);
                consecutive_anomalies = 0;
                anomaly_log_throttle = 0;
            }
        }
    }

    /**
     * @brief Add a sample to the slope window, at most one per
     *        slope_sample_spacing_ns of camera time unless forced.
     * @return true if the sample was added
     */
    bool addSlopeSample(double x, double y, bool force) {
        if (!force && !recent_samples->empty() && x - recent_samples->back().first < slope_sample_spacing_ns) {
            return false;
        }
        recent_samples->push_back({x, y});
        if (recent_samples->size() > slope_recalc_window) {
            recent_samples->pop_front();
        }
        window_additions++;
        return true;
    }

    /**
     * @brief Calculate error trend (slope of error over recent samples)
     * @return Positive = error growing, negative = error shrinking
     */
    double getErrorTrend() const {
        if (recent_errors_ms->size() < 5) return 0.0;

        // Simple linear regression on recent errors to detect trend
        double sum_x = 0, sum_y = 0, sum_xy = 0, sum_xx = 0;
        int n = std::min((size_t)20, recent_errors_ms->size());  // Use last 20 samples

        auto it = recent_errors_ms->end();
        std::advance(it, -n);

        for (int i = 0; i < n; ++i, ++it) {
            sum_x += i;
            sum_y += *it;
            sum_xy += i * (*it);
            sum_xx += i * i;
        }

        return (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);
    }

    /**
     * @brief Recalculate slope using linear regression on recent samples
     * @param aggressive If true, apply slope change more aggressively (for drift correction)
     */
    void recalculateSlope(bool aggressive = false) {
        if (recent_samples->size() < 10) return;

        int n = recent_samples->size();

        // Center data (the samples are already relative to the reference point)
        double mean_x = 0, mean_y = 0;
        for (const auto& sample : *recent_samples) {
            mean_x += sample.first;
            mean_y += sample.second;
        }
        mean_x /= n;
        mean_y /= n;

        double sum_xy = 0, sum_xx = 0;
        for (const auto& sample : *recent_samples) {
            double dx = sample.first - mean_x;
            double dy = sample.second - mean_y;
            sum_xy += dx * dy;
            sum_xx += dx * dx;
        }

        if (sum_xx < 1e-6) return; // Not enough variance
        double new_slope = sum_xy / sum_xx;

        // Decaying alpha: trust regression more in early samples (slope needs bigger corrections),
        // converge to alpha_slope as calibration stabilizes.
        // At 25 window samples → ~0.08, at 100 → ~0.03, at 400 → ~0.01
        double base_alpha = aggressive ? 0.15 : std::max((double)alpha_slope, 4.0 / (window_additions + 25.0));

        // Blend the current model with the regression at the centroid of the
        // window: the model must end up passing through target_at_mean at mean_x.
        // Smoothing slope and offset separately does exactly this, but only as
        // long as the slope is not clamped.
        const double target_at_mean = (1.0 - base_alpha) * (offset_ns + slope * mean_x) + base_alpha * mean_y;

        // Apply exponential smoothing to slope changes
        double old_slope = slope;
        slope = (1.0 - base_alpha) * slope + base_alpha * new_slope;

        // Hard physical clamp (see max_slope_deviation). Without it the drift
        // detector could ratchet the slope away from 1.
        slope = std::min(1.0 + max_slope_deviation, std::max(1.0 - max_slope_deviation, slope));

        // Move the reference point to the window centroid: the model passes
        // through (mean_x, target_at_mean) with the new slope. Integer shifts
        // keep it exact; the samples are shifted by the same amounts.
        const int64_t shift_x = static_cast<int64_t>(std::llround(mean_x));
        const double host_at_shift = target_at_mean + slope * (static_cast<double>(shift_x) - mean_x);
        const int64_t shift_y = static_cast<int64_t>(std::llround(host_at_shift));
        ref_cam_ns += shift_x;
        ref_host_ns += shift_y;
        offset_ns = host_at_shift - static_cast<double>(shift_y);
        for (auto& sample : *recent_samples) {
            sample.first -= static_cast<double>(shift_x);
            sample.second -= static_cast<double>(shift_y);
        }

        // The parameter jump invalidates the recent error history; keeping it
        // would re-trigger the systematic-drift detector on stale errors and feed
        // back into another recalculation.
        recent_errors_ms->clear();

        // Log slope changes if significant
        if (std::abs(old_slope - slope) > 0.0001) {
            std::cout << "[" << camera_name << "::TimestampCalibration] Slope adjusted: "
                      << old_slope << " -> " << slope
                      << " (delta: " << (slope - old_slope) << ")"
                      << (aggressive ? " [AGGRESSIVE]" : "") << std::endl;
        }
    }

    /**
     * @brief Get mean error over recent samples
     */
    double getMeanError() const {
        if (recent_errors_ms->empty()) return 0.0;
        double sum = 0;
        for (double e : *recent_errors_ms) sum += e;
        return sum / recent_errors_ms->size();
    }

    /**
     * @brief Get standard deviation of error over recent samples
     */
    double getStdDevError() const {
        if (recent_errors_ms->size() < 2) return 0.0;
        double mean = getMeanError();
        double sum_sq = 0;
        for (double e : *recent_errors_ms) {
            sum_sq += (e - mean) * (e - mean);
        }
        return std::sqrt(sum_sq / recent_errors_ms->size());
    }

    /**
     * @brief Print final calibration statistics
     */
    void printFinalStats() const {
        if (!initialized || samples_count == 0) return;
        std::cout << "[" << camera_name << "::TimestampCalibration] Final statistics:" << std::endl;
        std::cout << "              - Samples processed: " << samples_count << std::endl;
        std::cout << "              - Host-camera offset: " << std::fixed << std::setprecision(3) << hostMinusCameraMs()
                  << " ms, slope 1" << std::showpos << std::setprecision(2) << slopePpm() << std::noshowpos << " ppm"
                  << std::defaultfloat << std::setprecision(6) << std::endl;
        std::cout << "              - Mean error: " << getMeanError() << " ms" << std::endl;
        std::cout << "              - Standard deviation: " << getStdDevError() << " ms" << std::endl;
    }
};

/**
 * @brief Perform initial timestamp calibration using linear regression
 * @param camera_times Vector of camera timestamps (ticks)
 * @param pc_times Vector of PC timestamps (nanoseconds)
 * @param tick_frequency Camera tick frequency (ticks/second)
 * @param realtime_minus_monotonic_ns hostClockOffsetNs() at the end of the samples
 * @return Initialized TimestampCalibration object
 */
inline TimestampCalibration performInitialCalibration(
    const std::vector<int64_t>& camera_times,
    const std::vector<int64_t>& pc_times,
    int64_t tick_frequency,
    const std::string& camera_name = "DefaultCamera",
    int64_t realtime_minus_monotonic_ns = hostClockOffsetNs())
{
    if (camera_times.size() != pc_times.size() || camera_times.empty()) {
        std::cerr << "[TimestampCalibration] Invalid input vectors" << std::endl;
        return TimestampCalibration();
    }

    // Linear regression: pc_time = slope * cam_time + offset, on values relative
    // to the first sample (exact int64 differences, small doubles)
    int n = camera_times.size();
    const int64_t cam0 = cameraTicksToNs(camera_times[0], tick_frequency);
    const int64_t pc0 = pc_times[0];
    std::vector<double> xs(n), ys(n);
    double mean_x = 0, mean_y = 0;
    for(int i = 0; i < n; i++) {
        xs[i] = static_cast<double>(cameraTicksToNs(camera_times[i], tick_frequency) - cam0);
        ys[i] = static_cast<double>(pc_times[i] - pc0);
        mean_x += xs[i];
        mean_y += ys[i];
    }
    mean_x /= n;
    mean_y /= n;

    double sum_xy = 0, sum_xx = 0;
    for(int i = 0; i < n; i++) {
        double dx = xs[i] - mean_x;
        double dy = ys[i] - mean_y;
        sum_xy += dx * dy;
        sum_xx += dx * dx;
    }

    TimestampCalibration cal;
    cal.camera_name = camera_name;

    double regression_slope = sum_xx > 0 ? sum_xy / sum_xx : 1.0;

    // The initial regression over a short window (~7s) has poor slope precision
    // due to jitter (~30ms over 7.5s → ~0.004 error). For a hardware crystal oscillator
    // the true slope is very close to 1.0 (typical drift <50ppm = 0.00005).
    // Use slope=1.0 as initial value and let the adaptive calibration (50s window)
    // converge to the true slope with much better precision.
    // The model passes through the centroid of the samples (reference point).
    cal.slope = 1.0;
    cal.ref_cam_ns = cam0 + static_cast<int64_t>(std::llround(mean_x));
    cal.ref_host_ns = pc0 + static_cast<int64_t>(std::llround(mean_y));
    cal.offset_ns = 0.0;
    cal.initialized = true;
    cal.followHostClock(realtime_minus_monotonic_ns);  // host clock baseline for step detection

    // Calculate R² and max error
    double ss_tot = 0, ss_res = 0;
    double max_error_ms = 0;

    for(int i = 0; i < n; i++) {
        double predicted = mean_y + cal.slope * (xs[i] - mean_x);
        double error = ys[i] - predicted;

        ss_res += error * error;
        ss_tot += (ys[i] - mean_y) * (ys[i] - mean_y);

        double error_ms = std::abs(error) / 1e6;
        max_error_ms = std::max(max_error_ms, error_ms);
    }

    double r_squared = ss_tot > 0 ? 1.0 - (ss_res / ss_tot) : 0.0;

    std::cout << "[" << camera_name << "::TimestampCalibration] Initial calibration results:" << std::endl;
    std::cout << "              - Slope: " << cal.slope << " (regression: " << regression_slope << ")" << std::endl;
    std::cout << "              - Host-camera offset: " << std::fixed << std::setprecision(3) << cal.hostMinusCameraMs()
              << std::defaultfloat << std::setprecision(6) << " ms" << std::endl;
    std::cout << "              - R²: " << r_squared << std::endl;
    std::cout << "              - Max error: " << max_error_ms << " ms" << std::endl;
    std::cout << "              - Adaptive calibration ENABLED (alpha_offset=" << cal.alpha_offset
              << ", alpha_slope=" << cal.alpha_slope << ")" << std::endl;

    if(r_squared < 0.99) {
        std::cerr << "[" << camera_name << "::TimestampCalibration] WARNING: Low R² (" << r_squared
                  << "). Calibration may not be reliable." << std::endl;
    }

    return cal;
}

#endif // TIMESTAMP_CALIBRATION_H
