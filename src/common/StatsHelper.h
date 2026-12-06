/*
 * StatsHelper.h
 *
 * M07 联合指标统计工具：
 *   - LatencyRecorder: 端到端时延统计（count/mean/p50/p95/p99/max/min/jitter_p99_p50）
 *   - RecoveryTracker: 故障恢复时间与最大偏移跟踪
 */

#ifndef TSN_HYD4_COMMON_STATSHELPER_H_
#define TSN_HYD4_COMMON_STATSHELPER_H_

#include <omnetpp.h>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <string>
#include <vector>

namespace tsn_hyd4 {

class LatencyRecorder {
  private:
    std::vector<double> samples;

  public:
    void record(double valueUs) { samples.push_back(valueUs); }
    void clear() { samples.clear(); }
    size_t size() const { return samples.size(); }

    void dump(omnetpp::cComponent *owner, const std::string& name) {
        if (samples.empty()) {
            owner->recordScalar((name + ".count").c_str(), 0.0);
            return;
        }
        std::sort(samples.begin(), samples.end());
        size_t n = samples.size();
        double sum = std::accumulate(samples.begin(), samples.end(), 0.0);
        size_t i50 = static_cast<size_t>(0.50 * (n - 1));
        size_t i95 = static_cast<size_t>(0.95 * (n - 1));
        size_t i99 = static_cast<size_t>(0.99 * (n - 1));

        owner->recordScalar((name + ".count").c_str(), static_cast<double>(n));
        owner->recordScalar((name + ".mean").c_str(), sum / n);
        owner->recordScalar((name + ".p50").c_str(), samples[i50]);
        owner->recordScalar((name + ".p95").c_str(), samples[i95]);
        owner->recordScalar((name + ".p99").c_str(), samples[i99]);
        owner->recordScalar((name + ".max").c_str(), samples.back());
        owner->recordScalar((name + ".min").c_str(), samples.front());
        owner->recordScalar((name + ".jitterMaxMin").c_str(), samples.back() - samples.front());
    }
};

class RecoveryTracker {
  private:
    double faultStart = -1.0;
    double faultEnd = -1.0;
    double bandMm = 1.0;
    bool enabled = false;
    bool recovered = false;
    double recoveryTimeS = -1.0;
    double maxSyncErrInFaultMm = 0.0;

  public:
    void setup(double startS, double endS, double recoveryBandMm = 1.0) {
        faultStart = startS;
        faultEnd = endS;
        bandMm = recoveryBandMm;
        enabled = (startS >= 0.0 && endS > startS);
    }

    void record(double tS, double syncErrorMm) {
        if (!enabled) return;
        if (tS >= faultStart && tS <= faultEnd) {
            if (syncErrorMm > maxSyncErrInFaultMm)
                maxSyncErrInFaultMm = syncErrorMm;
            return;
        }
        if (tS > faultEnd && !recovered && syncErrorMm <= bandMm) {
            recovered = true;
            recoveryTimeS = tS - faultEnd;
        }
    }

    void dump(omnetpp::cComponent *owner, const std::string& name) {
        owner->recordScalar((name + ".enabled").c_str(), enabled ? 1.0 : 0.0);
        if (!enabled) return;
        owner->recordScalar((name + ".recovered").c_str(), recovered ? 1.0 : 0.0);
        owner->recordScalar((name + ".recoveryTimeS").c_str(), recoveryTimeS);
        owner->recordScalar((name + ".maxSyncErrInFaultMm").c_str(), maxSyncErrInFaultMm);
    }
};

} // namespace tsn_hyd4

#endif // TSN_HYD4_COMMON_STATSHELPER_H_
