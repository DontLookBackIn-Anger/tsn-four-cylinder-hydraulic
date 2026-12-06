/*
 * HydraulicSyncControllerApp.cc
 *
 * 四液压缸分布式同步控制器应用（M04 + M05）。
 * 支持 5 种同步控制策略：
 *   1. independent_pid   : 独立 PID + 前馈（对照基线）
 *   2. master_slave      : 主从同步（C1 为主缸，C2~C4 跟踪 C1 实测位移）
 *   3. cross_coupled     : 均值交叉耦合同步 Ks*(y_mean - y_i)（报告 4.1 节）
 *   4. adjacent_coupled  : 相邻环形交叉耦合 Ks*((y_{i-1}+y_{i+1})/2 - y_i)
 *   5. sliding_mode_sync : 滑模交叉耦合同步控制（SMC + 边界层抑振）
 */

#include <omnetpp.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>
#include "inet/applications/base/ApplicationBase.h"
#include "inet/common/packet/Packet.h"
#include "inet/transportlayer/contract/udp/UdpSocket.h"
#include "inet/networklayer/common/L3AddressResolver.h"
#include "inet/linklayer/common/UserPriorityTag_m.h"
#include "inet/linklayer/common/PcpTag_m.h"
#include "../protocols/HydMessages_m.h"

using namespace omnetpp;

namespace tsn_hyd4 {

class HydraulicSyncControllerApp : public inet::ApplicationBase, public inet::UdpSocket::ICallback {
  private:
    static constexpr int NUM_CYLINDERS = 4;

    int cylinderIndex = 0;
    std::string myHydNode;
    std::vector<std::string> peerControllerNodes;
    std::string controlAlgorithm = "cross_coupled";

    double Kp = 18.0;
    double Ki = 4.0;
    double Kd = 0.25;
    double syncGain = 3.0;
    double feedforward = 0.25;
    bool velocityFeedforward = true;
    double integralLimit = 0.15;

    double smcLambda = 8.0;
    double smcEta = 0.30;
    double smcPhi = 0.003;

    double targetPosMm = 60.0;
    double rampStartS = 0.4;
    double rampRateMms = 20.0;

    simtime_t samplePeriod;
    simtime_t deadlineOffset;
    simtime_t maxDataAge;
    simtime_t computeTime;

    std::array<double, NUM_CYLINDERS> sensedPosMm = {0.0, 0.0, 0.0, 0.0};
    std::array<simtime_t, NUM_CYLINDERS> lastRxTime = {-1, -1, -1, -1};

    double integral = 0.0;
    double prevError = 0.0;
    bool firstControl = true;
    simtime_t lastSampleTime = -1;

    cMessage *taskFinishTimer = nullptr;
    uint64_t pendingSeq = 0;
    simtime_t pendingSensorSendTime = SIMTIME_ZERO;
    double pendingCommand = 0.0;
    double pendingRefMm = 0.0;

    simsignal_t observedSyncErrorSignal;
    long numSensorRx = 0;
    long numSyncRx = 0;
    long numSyncTx = 0;
    long numCmdTx = 0;
    long numStalePeerFallback = 0;
    long numBgDropped = 0;

    inet::UdpSocket socket;
    bool initialized = false;

  protected:
    virtual void initialize(int stage) override {
        ApplicationBase::initialize(stage);
        if (stage == inet::INITSTAGE_LOCAL) {
            cylinderIndex = par("cylinderIndex");
            myHydNode = par("myHydNode").stdstringValue();
            controlAlgorithm = par("controlAlgorithm").stdstringValue();
            Kp = par("Kp");
            Ki = par("Ki");
            Kd = par("Kd");
            syncGain = par("syncGain");
            feedforward = par("feedforward");
            velocityFeedforward = par("velocityFeedforward");
            integralLimit = par("integralLimit");
            smcLambda = par("smcLambda");
            smcEta = par("smcEta");
            smcPhi = par("smcPhi");
            targetPosMm = par("targetPosMm");
            rampStartS = par("rampStartS");
            rampRateMms = par("rampRateMms");
            samplePeriod = par("samplePeriod");
            deadlineOffset = par("deadlineUs");
            maxDataAge = par("maxDataAge");
            computeTime = par("computeTime");

            std::string peersStr = par("peerControllerNodes").stdstringValue();
            std::istringstream iss(peersStr);
            std::string tok;
            while (iss >> tok) {
                if (tok != "none")
                    peerControllerNodes.push_back(tok);
            }

            observedSyncErrorSignal = registerSignal("syncError");
            taskFinishTimer = new cMessage("taskFinishTimer");
        } else if (stage == inet::INITSTAGE_APPLICATION_LAYER) {
            socket.setOutputGate(gate("socketOut"));
            socket.setCallback(this);
            socket.bind(10002);
            initialized = true;
        }
    }

    virtual int numInitStages() const override { return inet::NUM_INIT_STAGES; }

    virtual void handleStartOperation(inet::LifecycleOperation *operation) override {
        if (!initialized) return;
        socket.setOutputGate(gate("socketOut"));
        socket.setCallback(this);
        socket.bind(10002);
        integral = 0.0;
        prevError = 0.0;
        firstControl = true;
        lastSampleTime = -1;
    }

    virtual void handleStopOperation(inet::LifecycleOperation *operation) override {
        cancelEvent(taskFinishTimer);
        socket.close();
    }

    virtual void handleCrashOperation(inet::LifecycleOperation *operation) override {
        cancelEvent(taskFinishTimer);
        socket.close();
    }

    double computeReferenceMm(double t) const {
        if (t <= rampStartS) return 0.0;
        return std::min(targetPosMm, (t - rampStartS) * rampRateMms);
    }

    void sendControlCommand(uint64_t seqNo, simtime_t sensorSendTime, double u, double refMm) {
        auto cmdPacket = new inet::Packet("HydControlCommand");
        auto payload = inet::makeShared<HydCommandPacket>();
        payload->setControllerId(("C" + std::to_string(cylinderIndex + 1)).c_str());
        payload->setActuatorId(myHydNode.c_str());
        payload->setStreamId(("hyd4.command." + std::to_string(cylinderIndex + 1)).c_str());
        payload->setSequenceNumber(seqNo);
        payload->setTimestamp(simTime());
        payload->setSensorSendTime(sensorSendTime);
        payload->setDeadline(sensorSendTime + deadlineOffset);
        payload->setCylinderIndex(cylinderIndex);
        payload->setValveCommand(u);
        payload->setReferenceMm(refMm);
        payload->setAlgorithm(controlAlgorithm.c_str());
        payload->setChunkLength(inet::B(64));
        cmdPacket->insertAtBack(payload);

        cmdPacket->addTagIfAbsent<inet::UserPriorityReq>()->setUserPriority(7);
        cmdPacket->addTagIfAbsent<inet::PcpReq>()->setPcp(7);

        auto destAddr = inet::L3AddressResolver().resolve(myHydNode.c_str());
        socket.sendTo(cmdPacket, destAddr, 10001);
        numCmdTx++;
    }

    virtual void handleMessageWhenUp(cMessage *msg) override {
        if (msg == taskFinishTimer) {
            sendControlCommand(pendingSeq, pendingSensorSendTime, pendingCommand, pendingRefMm);
        } else {
            socket.processMessage(msg);
        }
    }

    virtual void socketDataArrived(inet::UdpSocket *s, inet::Packet *packet) override {
        auto chunk = packet->peekData();

        if (inet::dynamicPtrCast<const HydBgTrafficPacket>(chunk)) {
            numBgDropped++;
            delete packet;
            return;
        }

        if (auto sample = inet::dynamicPtrCast<const HydSensorPacket>(chunk)) {
            numSensorRx++;
            double myPosMm = sample->getPositionMm();
            simtime_t sendTime = sample->getSendTime();
            if (sendTime < SIMTIME_ZERO) sendTime = simTime();

            sensedPosMm[cylinderIndex] = myPosMm;
            lastRxTime[cylinderIndex] = sendTime;

            for (const auto& peer : peerControllerNodes) {
                auto syncPacket = new inet::Packet("HydControllerSync");
                auto syncPayload = inet::makeShared<HydSyncPacket>();
                syncPayload->setControllerId(("C" + std::to_string(cylinderIndex + 1)).c_str());
                syncPayload->setStreamId(("hyd4.sync." + std::to_string(cylinderIndex + 1)).c_str());
                syncPayload->setSequenceNumber(sample->getSequenceNumber());
                syncPayload->setTimestamp(sendTime);
                syncPayload->setCylinderIndex(cylinderIndex);
                syncPayload->setPositionMm(myPosMm);
                syncPayload->setVelocityMms(sample->getVelocityMms());
                syncPayload->setChunkLength(inet::B(48));
                syncPacket->insertAtBack(syncPayload);

                syncPacket->addTagIfAbsent<inet::UserPriorityReq>()->setUserPriority(7);
                syncPacket->addTagIfAbsent<inet::PcpReq>()->setPcp(7);

                auto peerAddr = inet::L3AddressResolver().resolve(peer.c_str());
                socket.sendTo(syncPacket, peerAddr, 10002);
                numSyncTx++;
            }

            double dt = (lastSampleTime < SIMTIME_ZERO) ? samplePeriod.dbl() : (sendTime - lastSampleTime).dbl();
            if (dt <= 0.0 || dt > 0.5) dt = samplePeriod.dbl();
            lastSampleTime = sendTime;

            double nowS = simTime().dbl();
            double refMm = computeReferenceMm(nowS);
            double uff = feedforward;
            if (velocityFeedforward) {
                bool inRamp = (nowS > rampStartS) && (refMm < targetPosMm - 1e-6);
                uff = inRamp ? feedforward : 0.0;
            }
            double e = (refMm - myPosMm) * 1e-3;

            integral = std::clamp(integral + e * dt, -integralLimit, integralLimit);
            double deriv = firstControl ? 0.0 : (e - prevError) / dt;
            firstControl = false;
            prevError = e;

            double syncTerm = 0.0;
            double obsMin = myPosMm, obsMax = myPosMm;

            if (controlAlgorithm == "cross_coupled") {
                double sumMm = 0.0;
                int validCount = 0;
                for (int j = 0; j < NUM_CYLINDERS; ++j) {
                    if (lastRxTime[j] >= SIMTIME_ZERO && (simTime() - lastRxTime[j]) <= maxDataAge) {
                        sumMm += sensedPosMm[j];
                        obsMin = std::min(obsMin, sensedPosMm[j]);
                        obsMax = std::max(obsMax, sensedPosMm[j]);
                        validCount++;
                    } else if (j != cylinderIndex) {
                        numStalePeerFallback++;
                    }
                }
                double meanSeenMm = (validCount > 0) ? (sumMm / validCount) : myPosMm;
                syncTerm = syncGain * (meanSeenMm - myPosMm) * 1e-3;
            } else if (controlAlgorithm == "master_slave") {
                for (int j = 0; j < NUM_CYLINDERS; ++j) {
                    if (lastRxTime[j] >= SIMTIME_ZERO && (simTime() - lastRxTime[j]) <= maxDataAge) {
                        obsMin = std::min(obsMin, sensedPosMm[j]);
                        obsMax = std::max(obsMax, sensedPosMm[j]);
                    }
                }
                if (cylinderIndex != 0) {
                    if (lastRxTime[0] >= SIMTIME_ZERO && (simTime() - lastRxTime[0]) <= maxDataAge) {
                        syncTerm = syncGain * (sensedPosMm[0] - myPosMm) * 1e-3;
                    } else {
                        numStalePeerFallback++;
                    }
                }
            } else if (controlAlgorithm == "adjacent_coupled") {
                int left = (cylinderIndex + NUM_CYLINDERS - 1) % NUM_CYLINDERS;
                int right = (cylinderIndex + 1) % NUM_CYLINDERS;
                double sumAdj = 0.0;
                int cntAdj = 0;
                for (int j : {left, right}) {
                    if (lastRxTime[j] >= SIMTIME_ZERO && (simTime() - lastRxTime[j]) <= maxDataAge) {
                        sumAdj += sensedPosMm[j];
                        obsMin = std::min(obsMin, sensedPosMm[j]);
                        obsMax = std::max(obsMax, sensedPosMm[j]);
                        cntAdj++;
                    } else {
                        numStalePeerFallback++;
                    }
                }
                double adjMeanMm = (cntAdj > 0) ? (sumAdj / cntAdj) : myPosMm;
                syncTerm = syncGain * (adjMeanMm - myPosMm) * 1e-3;
            } else if (controlAlgorithm == "sliding_mode_sync") {
                double sumMm = 0.0;
                int validCount = 0;
                for (int j = 0; j < NUM_CYLINDERS; ++j) {
                    if (lastRxTime[j] >= SIMTIME_ZERO && (simTime() - lastRxTime[j]) <= maxDataAge) {
                        sumMm += sensedPosMm[j];
                        obsMin = std::min(obsMin, sensedPosMm[j]);
                        obsMax = std::max(obsMax, sensedPosMm[j]);
                        validCount++;
                    } else if (j != cylinderIndex) {
                        numStalePeerFallback++;
                    }
                }
                double meanSeenMm = (validCount > 0) ? (sumMm / validCount) : myPosMm;
                double eSync = (meanSeenMm - myPosMm) * 1e-3;
                double sSurf = e + 1.5 * eSync + (deriv / std::max(1.0, smcLambda));
                double satS = std::clamp(sSurf / std::max(1e-5, smcPhi), -1.0, 1.0);
                syncTerm = syncGain * eSync + smcEta * satS;
            } else {
                // independent_pid
                for (int j = 0; j < NUM_CYLINDERS; ++j) {
                    if (lastRxTime[j] >= SIMTIME_ZERO && (simTime() - lastRxTime[j]) <= maxDataAge) {
                        obsMin = std::min(obsMin, sensedPosMm[j]);
                        obsMax = std::max(obsMax, sensedPosMm[j]);
                    }
                }
            }

            emit(observedSyncErrorSignal, obsMax - obsMin);
            double u = std::clamp(uff + Kp * e + Ki * integral + Kd * deriv + syncTerm, -1.0, 1.0);

            if (computeTime > SIMTIME_ZERO) {
                pendingSeq = sample->getSequenceNumber();
                pendingSensorSendTime = sendTime;
                pendingCommand = u;
                pendingRefMm = refMm;
                if (taskFinishTimer->isScheduled())
                    cancelEvent(taskFinishTimer);
                scheduleAt(simTime() + computeTime, taskFinishTimer);
            } else {
                sendControlCommand(sample->getSequenceNumber(), sendTime, u, refMm);
            }
        } else if (auto sync = inet::dynamicPtrCast<const HydSyncPacket>(chunk)) {
            int idx = sync->getCylinderIndex();
            if (idx >= 0 && idx < NUM_CYLINDERS && idx != cylinderIndex) {
                sensedPosMm[idx] = sync->getPositionMm();
                lastRxTime[idx] = sync->getTimestamp();
                numSyncRx++;
            }
        }

        delete packet;
    }

    virtual void socketErrorArrived(inet::UdpSocket *s, inet::Indication *indication) override { delete indication; }
    virtual void socketClosed(inet::UdpSocket *s) override {}

    virtual void finish() override {
        recordScalar("sensorRx", numSensorRx);
        recordScalar("syncRx", numSyncRx);
        recordScalar("syncTx", numSyncTx);
        recordScalar("cmdTx", numCmdTx);
        recordScalar("stalePeerFallbacks", numStalePeerFallback);
        recordScalar("bgDropped", numBgDropped);
        cancelAndDelete(taskFinishTimer);
        socket.close();
    }
};

Define_Module(HydraulicSyncControllerApp);

} // namespace tsn_hyd4
