/*
 * HydraulicPlatformPlant.cc
 * 四液压缸共享物理对象与耦合动力学实现（RK4 细步长积分）。
 */

#include "HydraulicPlatformPlant.h"
#include <algorithm>
#include <cmath>

using namespace omnetpp;

namespace tsn_hyd4 {

Define_Module(HydraulicPlatformPlant);

void HydraulicPlatformPlant::initialize() {
    modelMode = par("modelMode").stdstringValue();
    area = par("area");
    areaRod = par("areaRod");
    mass = par("mass");
    beta = par("beta");
    volume = par("volume");
    stroke = par("stroke");
    qmax = par("qmax");
    visc = par("visc");
    leak = par("leak");
    nominalPs = par("nominalPs");
    minPs = par("minPs");
    tankPressure = par("tankPressure");
    spoolTau = par("spoolTau");
    baseLoad = par("baseLoad");
    couplingStiffness = par("couplingStiffness");
    enableRigid3Dof = par("enableRigid3Dof");
    platformHalfLength = par("platformHalfLength");
    platformHalfWidth = par("platformHalfWidth");
    pitchStiffness = par("pitchStiffness");
    rollStiffness = par("rollStiffness");
    valveDeadzone = par("valveDeadzone");
    loadImbalance = par("loadImbalance");
    faultTime = par("faultTime").doubleValue();
    faultEndTime = par("faultEndTime").doubleValue();
    targetPosMm = par("targetPosMm");
    rampStartS = par("rampStartS");
    rampRateMms = par("rampRateMms");
    maxSubStep = par("maxSubStep");
    logPeriod = par("logPeriod");
    hilHost = par("hilHost").stdstringValue();
    hilPort = par("hilPort");
    hilTimeoutMs = par("hilTimeoutMs");

    if (modelMode == "external_hil") {
        hilBridge.open(hilHost, hilPort, hilTimeoutMs);
    }

    currentPs = nominalPs;
    lastSimTime = simTime();

    for (int i = 0; i < NUM_CYLINDERS; ++i) {
        cyl[i] = CylinderState{};
        if (modelMode == "dual_chamber") {
            cyl[i].pB = 2.0e6;
            cyl[i].pA = (areaRod * cyl[i].pB + baseLoad) / area;
            cyl[i].dp = (area * cyl[i].pA - areaRod * cyl[i].pB) / area;
        }
    }

    if (faultTime >= 0.0 && faultEndTime > faultTime) {
        recoveryTracker.setup(faultTime, faultEndTime, 1.0);
    }

    syncErrorSignal = registerSignal("syncErrorMm");
    supplyPressureSignal = registerSignal("supplyPressureMpa");
    referenceSignal = registerSignal("referenceMm");
    pitchDegSignal = registerSignal("pitchDeg");
    rollDegSignal = registerSignal("rollDeg");

    logTimer = new cMessage("plantLogTimer");
    scheduleAt(simTime(), logTimer);
}

void HydraulicPlatformPlant::handleMessage(cMessage *msg) {
    if (msg == logTimer) {
        advanceTo(simTime());

        double t = simTime().dbl();
        double refMm = computeReferenceMm(t);
        double syncErr = getSyncErrorMm();

        if (syncErr > maxSyncErrorMm) maxSyncErrorMm = syncErr;
        endSyncErrorMm = syncErr;
        recoveryTracker.record(t, syncErr);

        double pitchDeg = (((cyl[1].x + cyl[3].x) - (cyl[0].x + cyl[2].x)) /
                           (4.0 * std::max(0.1, platformHalfLength))) * 180.0 / M_PI;
        double rollDeg = (((cyl[2].x + cyl[3].x) - (cyl[0].x + cyl[1].x)) /
                          (4.0 * std::max(0.1, platformHalfWidth))) * 180.0 / M_PI;
        if (std::fabs(pitchDeg) > maxPitchDeg) maxPitchDeg = std::fabs(pitchDeg);
        if (std::fabs(rollDeg) > maxRollDeg) maxRollDeg = std::fabs(rollDeg);

        double meanMm = 0.0;
        for (int i = 0; i < NUM_CYLINDERS; ++i) {
            double xiMm = cyl[i].x * 1000.0;
            meanMm += xiMm;
            double e = refMm - xiMm;
            sumSqAllErrMm += e * e;
        }
        meanMm /= NUM_CYLINDERS;
        double eMean = refMm - meanMm;
        sumSqMeanErrMm += eMean * eMean;
        logSamples++;

        emit(syncErrorSignal, syncErr);
        emit(supplyPressureSignal, currentPs / 1e6);
        emit(referenceSignal, refMm);
        emit(pitchDegSignal, pitchDeg);
        emit(rollDegSignal, rollDeg);

        scheduleAt(simTime() + logPeriod, logTimer);
    } else {
        delete msg;
    }
}

double HydraulicPlatformPlant::effectiveImbalance(double t) const {
    if (faultTime >= 0.0 && t >= faultTime) {
        if (faultEndTime > faultTime && t > faultEndTime)
            return loadImbalance;
        return loadImbalance * 2.0;
    }
    return loadImbalance;
}

double HydraulicPlatformPlant::computeReferenceMm(double t) const {
    if (t <= rampStartS) return 0.0;
    return std::min(targetPosMm, (t - rampStartS) * rampRateMms);
}

double HydraulicPlatformPlant::getSyncErrorMm() const {
    double minX = cyl[0].x, maxX = cyl[0].x;
    for (int i = 1; i < NUM_CYLINDERS; ++i) {
        minX = std::min(minX, cyl[i].x);
        maxX = std::max(maxX, cyl[i].x);
    }
    return (maxX - minX) * 1000.0;
}

void HydraulicPlatformPlant::advanceTo(simtime_t now) {
    double totalDt = (now - lastSimTime).dbl();
    if (totalDt <= 1e-12) return;

    if (modelMode == "external_hil") {
        std::array<double, NUM_CYLINDERS> uVec{};
        for (int i = 0; i < NUM_CYLINDERS; ++i) uVec[i] = cyl[i].u;
        double outPs = currentPs;
        std::array<double, NUM_CYLINDERS> outX{}, outV{}, outDp{};
        if (hilBridge.step(lastSimTime.dbl(), totalDt, uVec, effectiveImbalance(lastSimTime.dbl()),
                           outPs, outX, outV, outDp)) {
            currentPs = outPs;
            for (int i = 0; i < NUM_CYLINDERS; ++i) {
                cyl[i].x = outX[i];
                cyl[i].v = outV[i];
                cyl[i].dp = outDp[i];
            }
            lastSimTime = now;
            return;
        }
        // 若外部 HIL 服务超时或离线，安全回退至内部 RK4 模型
    }

    double t = lastSimTime.dbl();
    double remaining = totalDt;
    while (remaining > 1e-12) {
        double h = std::min(remaining, maxSubStep);
        if (modelMode == "dual_chamber")
            stepDualChamberRk4(h, t);
        else
            stepReducedRk4(h, t);
        t += h;
        remaining -= h;
    }
    lastSimTime = now;
}

void HydraulicPlatformPlant::stepReducedRk4(double h, double t) {
    struct StateVec { std::array<double, NUM_CYLINDERS> x, v, dp, spool; };

    auto evalDeriv = [&](const StateVec& s, double timeS, double& outPs) -> StateVec {
        StateVec d{};
        double demand = 0.0, meanX = 0.0;
        for (int i = 0; i < NUM_CYLINDERS; ++i) {
            demand += std::fabs(s.spool[i]);
            meanX += s.x[i];
        }
        meanX /= NUM_CYLINDERS;
        outPs = std::max(minPs, nominalPs * (1.0 - 0.035 * demand));
        double imb = effectiveImbalance(timeS);

        static constexpr double sx[4] = {-1.0, 1.0, -1.0, 1.0};
        static constexpr double sy[4] = {-1.0, -1.0, 1.0, 1.0};
        double pitchRad = ((s.x[1] + s.x[3]) - (s.x[0] + s.x[2])) / (4.0 * std::max(0.1, platformHalfLength));
        double rollRad  = ((s.x[2] + s.x[3]) - (s.x[0] + s.x[1])) / (4.0 * std::max(0.1, platformHalfWidth));

        for (int i = 0; i < NUM_CYLINDERS; ++i) {
            double sp = std::clamp(s.spool[i], -1.0, 1.0);
            if (valveDeadzone > 0.0 && std::fabs(sp) < valveDeadzone) sp = 0.0;
            double dpi = std::clamp(s.dp[i], -outPs, outPs);
            d.spool[i] = (cyl[i].u - s.spool[i]) / spoolTau;

            double head = std::max(0.0, outPs - std::fabs(dpi));
            double q = qmax * sp * std::sqrt(head / nominalPs) - leak * dpi;
            d.dp[i] = (beta / volume) * (q - area * s.v[i]);

            double asym = 1.0 + imb * (static_cast<double>(i) - 1.5) / 1.5;
            double gravLoad = baseLoad * asym;
            double coupling = 0.0;
            if (enableRigid3Dof) {
                double zPlane = meanX + sx[i] * platformHalfLength * pitchRad + sy[i] * platformHalfWidth * rollRad;
                double momentForce = (pitchStiffness * pitchRad * sx[i]) / (4.0 * platformHalfLength)
                                   + (rollStiffness * rollRad * sy[i]) / (4.0 * platformHalfWidth);
                coupling = couplingStiffness * (s.x[i] - zPlane) + momentForce;
            } else {
                coupling = couplingStiffness * (s.x[i] - meanX);
            }
            d.v[i] = (area * dpi - visc * s.v[i] - gravLoad - coupling) / mass;
            d.x[i] = s.v[i];
        }
        return d;
    };

    auto addScaled = [](const StateVec& a, const StateVec& b, double scale) -> StateVec {
        StateVec r{};
        for (int i = 0; i < NUM_CYLINDERS; ++i) {
            r.x[i] = a.x[i] + scale * b.x[i];
            r.v[i] = a.v[i] + scale * b.v[i];
            r.dp[i] = a.dp[i] + scale * b.dp[i];
            r.spool[i] = a.spool[i] + scale * b.spool[i];
        }
        return r;
    };

    StateVec y0{};
    for (int i = 0; i < NUM_CYLINDERS; ++i) {
        y0.x[i] = cyl[i].x; y0.v[i] = cyl[i].v; y0.dp[i] = cyl[i].dp; y0.spool[i] = cyl[i].spool;
    }

    double ps1 = nominalPs, ps2 = nominalPs, ps3 = nominalPs, ps4 = nominalPs;
    StateVec k1 = evalDeriv(y0, t, ps1);
    StateVec k2 = evalDeriv(addScaled(y0, k1, 0.5 * h), t + 0.5 * h, ps2);
    StateVec k3 = evalDeriv(addScaled(y0, k2, 0.5 * h), t + 0.5 * h, ps3);
    StateVec k4 = evalDeriv(addScaled(y0, k3, h), t + h, ps4);

    currentPs = ps4;
    for (int i = 0; i < NUM_CYLINDERS; ++i) {
        cyl[i].spool = std::clamp(y0.spool[i] + (h / 6.0) * (k1.spool[i] + 2.0 * k2.spool[i] + 2.0 * k3.spool[i] + k4.spool[i]), -1.0, 1.0);
        cyl[i].dp = std::clamp(y0.dp[i] + (h / 6.0) * (k1.dp[i] + 2.0 * k2.dp[i] + 2.0 * k3.dp[i] + k4.dp[i]), -currentPs, currentPs);
        cyl[i].v = std::clamp(y0.v[i] + (h / 6.0) * (k1.v[i] + 2.0 * k2.v[i] + 2.0 * k3.v[i] + k4.v[i]), -0.16, 0.16);
        cyl[i].x = std::clamp(y0.x[i] + (h / 6.0) * (k1.x[i] + 2.0 * k2.x[i] + 2.0 * k3.x[i] + k4.x[i]), 0.0, stroke);
        if (cyl[i].x <= 0.0 || cyl[i].x >= stroke) cyl[i].v = 0.0;
    }
}

void HydraulicPlatformPlant::stepDualChamberRk4(double h, double t) {
    struct StateVec { std::array<double, NUM_CYLINDERS> x, v, pA, pB, spool; };
    const double vDeadA = volume * 0.5;
    const double vDeadB = volume * 0.5;

    auto evalDeriv = [&](const StateVec& s, double timeS, double& outPs) -> StateVec {
        StateVec d{};
        double demand = 0.0, meanX = 0.0;
        for (int i = 0; i < NUM_CYLINDERS; ++i) {
            demand += std::fabs(s.spool[i]);
            meanX += s.x[i];
        }
        meanX /= NUM_CYLINDERS;
        outPs = std::max(minPs, nominalPs * (1.0 - 0.035 * demand));
        double imb = effectiveImbalance(timeS);

        static constexpr double sx[4] = {-1.0, 1.0, -1.0, 1.0};
        static constexpr double sy[4] = {-1.0, -1.0, 1.0, 1.0};
        double pitchRad = ((s.x[1] + s.x[3]) - (s.x[0] + s.x[2])) / (4.0 * std::max(0.1, platformHalfLength));
        double rollRad  = ((s.x[2] + s.x[3]) - (s.x[0] + s.x[1])) / (4.0 * std::max(0.1, platformHalfWidth));

        for (int i = 0; i < NUM_CYLINDERS; ++i) {
            double sp = std::clamp(s.spool[i], -1.0, 1.0);
            if (valveDeadzone > 0.0 && std::fabs(sp) < valveDeadzone) sp = 0.0;
            double pAi = std::clamp(s.pA[i], tankPressure, outPs);
            double pBi = std::clamp(s.pB[i], tankPressure, outPs);
            d.spool[i] = (cyl[i].u - s.spool[i]) / spoolTau;

            double qA = 0.0, qB = 0.0;
            if (sp >= 0.0) {
                qA = qmax * sp * std::sqrt(std::max(0.0, outPs - pAi) / nominalPs);
                qB = -qmax * sp * std::sqrt(std::max(0.0, pBi - tankPressure) / nominalPs);
            } else {
                qA = qmax * sp * std::sqrt(std::max(0.0, pAi - tankPressure) / nominalPs);
                qB = -qmax * sp * std::sqrt(std::max(0.0, outPs - pBi) / nominalPs);
            }

            double qLeak = leak * (pAi - pBi);
            double vA = vDeadA + area * std::clamp(s.x[i], 0.0, stroke);
            double vB = vDeadB + areaRod * std::clamp(stroke - s.x[i], 0.0, stroke);

            d.pA[i] = (beta / vA) * (qA - area * s.v[i] - qLeak);
            d.pB[i] = (beta / vB) * (qB + areaRod * s.v[i] + qLeak);

            double asym = 1.0 + imb * (static_cast<double>(i) - 1.5) / 1.5;
            double gravLoad = baseLoad * asym;
            double coupling = 0.0;
            if (enableRigid3Dof) {
                double zPlane = meanX + sx[i] * platformHalfLength * pitchRad + sy[i] * platformHalfWidth * rollRad;
                double momentForce = (pitchStiffness * pitchRad * sx[i]) / (4.0 * platformHalfLength)
                                   + (rollStiffness * rollRad * sy[i]) / (4.0 * platformHalfWidth);
                coupling = couplingStiffness * (s.x[i] - zPlane) + momentForce;
            } else {
                coupling = couplingStiffness * (s.x[i] - meanX);
            }
            double hydForce = area * pAi - areaRod * pBi;
            d.v[i] = (hydForce - visc * s.v[i] - gravLoad - coupling) / mass;
            d.x[i] = s.v[i];
        }
        return d;
    };

    auto addScaled = [](const StateVec& a, const StateVec& b, double scale) -> StateVec {
        StateVec r{};
        for (int i = 0; i < NUM_CYLINDERS; ++i) {
            r.x[i] = a.x[i] + scale * b.x[i];
            r.v[i] = a.v[i] + scale * b.v[i];
            r.pA[i] = a.pA[i] + scale * b.pA[i];
            r.pB[i] = a.pB[i] + scale * b.pB[i];
            r.spool[i] = a.spool[i] + scale * b.spool[i];
        }
        return r;
    };

    StateVec y0{};
    for (int i = 0; i < NUM_CYLINDERS; ++i) {
        y0.x[i] = cyl[i].x; y0.v[i] = cyl[i].v; y0.pA[i] = cyl[i].pA; y0.pB[i] = cyl[i].pB; y0.spool[i] = cyl[i].spool;
    }

    double ps1 = nominalPs, ps2 = nominalPs, ps3 = nominalPs, ps4 = nominalPs;
    StateVec k1 = evalDeriv(y0, t, ps1);
    StateVec k2 = evalDeriv(addScaled(y0, k1, 0.5 * h), t + 0.5 * h, ps2);
    StateVec k3 = evalDeriv(addScaled(y0, k2, 0.5 * h), t + 0.5 * h, ps3);
    StateVec k4 = evalDeriv(addScaled(y0, k3, h), t + h, ps4);

    currentPs = ps4;
    for (int i = 0; i < NUM_CYLINDERS; ++i) {
        cyl[i].spool = std::clamp(y0.spool[i] + (h / 6.0) * (k1.spool[i] + 2.0 * k2.spool[i] + 2.0 * k3.spool[i] + k4.spool[i]), -1.0, 1.0);
        cyl[i].pA = std::clamp(y0.pA[i] + (h / 6.0) * (k1.pA[i] + 2.0 * k2.pA[i] + 2.0 * k3.pA[i] + k4.pA[i]), tankPressure, currentPs);
        cyl[i].pB = std::clamp(y0.pB[i] + (h / 6.0) * (k1.pB[i] + 2.0 * k2.pB[i] + 2.0 * k3.pB[i] + k4.pB[i]), tankPressure, currentPs);
        cyl[i].dp = (area * cyl[i].pA - areaRod * cyl[i].pB) / area;
        cyl[i].v = std::clamp(y0.v[i] + (h / 6.0) * (k1.v[i] + 2.0 * k2.v[i] + 2.0 * k3.v[i] + k4.v[i]), -0.16, 0.16);
        cyl[i].x = std::clamp(y0.x[i] + (h / 6.0) * (k1.x[i] + 2.0 * k2.x[i] + 2.0 * k3.x[i] + k4.x[i]), 0.0, stroke);
        if (cyl[i].x <= 0.0 || cyl[i].x >= stroke) cyl[i].v = 0.0;
    }
}

void HydraulicPlatformPlant::setValveCommand(int idx, double u) {
    if (idx < 0 || idx >= NUM_CYLINDERS)
        throw cRuntimeError("Invalid cylinder index %d", idx);
    cyl[idx].u = std::clamp(u, -1.0, 1.0);
}

HydraulicPlatformPlant::CylinderState HydraulicPlatformPlant::getCylinderState(int idx) const {
    if (idx < 0 || idx >= NUM_CYLINDERS)
        throw cRuntimeError("Invalid cylinder index %d", idx);
    return cyl[idx];
}

void HydraulicPlatformPlant::finish() {
    advanceTo(simTime());
    recordScalar("maxSyncErrorMm", maxSyncErrorMm);
    recordScalar("endSyncErrorMm", endSyncErrorMm);
    double rmseAll = (logSamples > 0) ? std::sqrt(sumSqAllErrMm / (NUM_CYLINDERS * logSamples)) : 0.0;
    double rmseMean = (logSamples > 0) ? std::sqrt(sumSqMeanErrMm / logSamples) : 0.0;
    recordScalar("positionRmseAllMm", rmseAll);
    recordScalar("positionRmseMeanMm", rmseMean);
    recordScalar("finalSupplyPressureMpa", currentPs / 1e6);
    recordScalar("modelIsDualChamber", modelMode == "dual_chamber" ? 1 : 0);
    recordScalar("enableRigid3Dof", enableRigid3Dof ? 1 : 0);
    recordScalar("maxPitchDeg", maxPitchDeg);
    recordScalar("maxRollDeg", maxRollDeg);
    if (modelMode == "external_hil") {
        recordScalar("hilStepsOk", static_cast<double>(hilBridge.getStepsOk()));
        recordScalar("hilStepsFallback", static_cast<double>(hilBridge.getStepsFallback()));
    }
    recoveryTracker.dump(this, "recovery");
    for (int i = 0; i < NUM_CYLINDERS; ++i) {
        std::string key = "finalPosMm_cyl" + std::to_string(i + 1);
        recordScalar(key.c_str(), cyl[i].x * 1000.0);
    }
    cancelAndDelete(logTimer);
}

} // namespace tsn_hyd4
