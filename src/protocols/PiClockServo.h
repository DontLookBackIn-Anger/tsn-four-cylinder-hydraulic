/*
 * PiClockServo.h
 * 阻尼限幅 PI 型 gPTP (IEEE 802.1AS) 时钟伺服，确保 802.1AS + 802.1Qbv 长期稳定协同。
 */

#ifndef TSN_HYD4_PROTOCOLS_PICLOCKSERVO_H_
#define TSN_HYD4_PROTOCOLS_PICLOCKSERVO_H_

#include "inet/clock/base/ClockServoBase.h"

namespace tsn_hyd4 {

class PiClockServo : public inet::ClockServoBase {
  protected:
    double kp = 0.7;
    double ki = 0.08;
    double rateWeight = 0.25;
    double maxCompensationPpm = 500.0;
    double stepThresholdUs = 50.0;
    bool resetOscillator = true;

    double integralPpm = 0.0;
    long numAdjustments = 0;
    double maxAbsOffsetUs = 0.0;
    double lastOffsetUs = 0.0;
    double lastCompPpm = 0.0;

    omnetpp::simsignal_t clockOffsetUsSignal;
    omnetpp::simsignal_t compPpmSignal;

  protected:
    virtual void initialize(int stage) override;
    virtual void finish() override;

  public:
    virtual void adjustClockForDifference(inet::clocktime_t timeDifference, inet::ppm rateDifference) override;
};

} // namespace tsn_hyd4

#endif // TSN_HYD4_PROTOCOLS_PICLOCKSERVO_H_
