/*
 * PiClockServo.cc
 * 阻尼限幅 PI 型 gPTP 时钟伺服实现。
 */

#include "PiClockServo.h"
#include <algorithm>
#include <cmath>

using namespace omnetpp;
using namespace inet;

namespace tsn_hyd4 {

Define_Module(PiClockServo);

void PiClockServo::initialize(int stage) {
    ClockServoBase::initialize(stage);
    if (stage == INITSTAGE_LOCAL) {
        kp = par("kp");
        ki = par("ki");
        rateWeight = par("rateWeight");
        maxCompensationPpm = par("maxCompensationPpm");
        stepThresholdUs = par("stepThresholdUs");
        resetOscillator = par("resetOscillator");

        clockOffsetUsSignal = registerSignal("servoOffsetUs");
        compPpmSignal = registerSignal("servoCompPpm");
    }
}

void PiClockServo::adjustClockForDifference(clocktime_t timeDifference, ppm rateDifference) {
    Enter_Method("adjustClockForDifference");

    double offsetUs = timeDifference.dbl() * 1e6;
    double rawRatePpm = rateDifference.get();
    double clampedRatePpm = std::clamp(rawRatePpm, -maxCompensationPpm, maxCompensationPpm);

    integralPpm = std::clamp(integralPpm + ki * offsetUs + rateWeight * clampedRatePpm,
                             -maxCompensationPpm, maxCompensationPpm);

    double compPpm = std::clamp(integralPpm + kp * offsetUs, -maxCompensationPpm, maxCompensationPpm);

    clocktime_t stepDiff = (std::fabs(offsetUs) > stepThresholdUs)
                               ? timeDifference
                               : clocktime_t(timeDifference.dbl() * 0.5);

    clock->setClockTime(clock->getClockTime() - stepDiff, ppm(compPpm), resetOscillator);

    numAdjustments++;
    lastOffsetUs = offsetUs;
    lastCompPpm = compPpm;
    if (std::fabs(offsetUs) > maxAbsOffsetUs)
        maxAbsOffsetUs = std::fabs(offsetUs);

    emit(clockOffsetUsSignal, offsetUs);
    emit(compPpmSignal, compPpm);
}

void PiClockServo::finish() {
    recordScalar("servoAdjustments", numAdjustments);
    recordScalar("servoMaxAbsOffsetUs", maxAbsOffsetUs);
    recordScalar("servoFinalOffsetUs", lastOffsetUs);
    recordScalar("servoFinalCompPpm", lastCompPpm);
}

} // namespace tsn_hyd4
