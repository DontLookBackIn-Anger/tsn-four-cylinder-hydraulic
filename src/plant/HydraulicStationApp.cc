/*
 * HydraulicStationApp.cc
 * 单液压缸分布式传感与伺服阀执行应用（M03 + M05）。
 * 支持传感器测量噪声、传感器偏置故障、伺服阀卡滞故障、控制指令随机丢包与截止期保护。
 */

#include <omnetpp.h>
#include <cmath>
#include <string>
#include "inet/applications/base/ApplicationBase.h"
#include "inet/common/packet/Packet.h"
#include "inet/transportlayer/contract/udp/UdpSocket.h"
#include "inet/networklayer/common/L3AddressResolver.h"
#include "inet/linklayer/common/UserPriorityTag_m.h"
#include "inet/linklayer/common/PcpTag_m.h"
#include "../protocols/HydMessages_m.h"
#include "../common/StatsHelper.h"
#include "HydraulicPlatformPlant.h"

using namespace omnetpp;

namespace tsn_hyd4 {

class HydraulicStationApp : public inet::ApplicationBase, public inet::UdpSocket::ICallback {
  private:
    cMessage *sampleTimer = nullptr;
    simtime_t samplePeriod;
    simtime_t samplePhaseOffset = SIMTIME_ZERO;
    uint64_t seq = 0;
    inet::UdpSocket socket;

    HydraulicPlatformPlant *plant = nullptr;
    int cylinderIndex = 0;
    std::string deviceId;
    std::string myControllerNode;
    std::string plantModulePath;

    double lossRate = 0.0;
    bool zeroOnDeadlineViolation = true;
    double sensorNoiseStdMm = 0.0;
    double sensorBiasMm = 0.0;
    simtime_t sensorBiasTime = -1;
    simtime_t valveStuckTime = -1;
    simtime_t valveStuckDuration = 0;

    simsignal_t positionSignal;
    simsignal_t pressureSignal;
    simsignal_t valveSignal;
    simsignal_t e2eLatencySignal;
    simsignal_t deadlineViolationSignal;

    LatencyRecorder e2eRecorder;
    long numSensorTx = 0;
    long numControlRx = 0;
    long numDeadlineViolation = 0;
    long numLost = 0;
    long numSamples = 0;
    double sumSqTrackErrMm = 0.0;
    double iaeTrackMm = 0.0;
    double itaeTrackMm = 0.0;
    double lastPosMm = 0.0;
    double lastPressureMpa = 0.0;
    bool initialized = false;

  protected:
    virtual void initialize(int stage) override {
        ApplicationBase::initialize(stage);
        if (stage == inet::INITSTAGE_LOCAL) {
            cylinderIndex = par("cylinderIndex");
            deviceId = par("deviceId").stdstringValue();
            myControllerNode = par("myControllerNode").stdstringValue();
            plantModulePath = par("plantModulePath").stdstringValue();
            samplePeriod = par("samplePeriod");
            samplePhaseOffset = par("samplePhaseOffset");
            lossRate = par("lossRate");
            zeroOnDeadlineViolation = par("zeroOnDeadlineViolation");
            sensorNoiseStdMm = par("sensorNoiseStdMm");
            sensorBiasMm = par("sensorBiasMm");
            sensorBiasTime = par("sensorBiasTime");
            valveStuckTime = par("valveStuckTime");
            valveStuckDuration = par("valveStuckDuration");

            positionSignal = registerSignal("positionMm");
            pressureSignal = registerSignal("pressureMpa");
            valveSignal = registerSignal("valveCmd");
            e2eLatencySignal = registerSignal("e2eLatency");
            deadlineViolationSignal = registerSignal("deadlineViolation");

            sampleTimer = new cMessage("hydSampleTimer");
        } else if (stage == inet::INITSTAGE_APPLICATION_LAYER) {
            cModule *mod = getModuleByPath(plantModulePath.c_str());
            plant = dynamic_cast<HydraulicPlatformPlant *>(mod);
            if (!plant)
                throw cRuntimeError("HydraulicPlatformPlant not found at '%s'", plantModulePath.c_str());

            socket.setOutputGate(gate("socketOut"));
            socket.setCallback(this);
            socket.bind(10001);
            scheduleAt(simTime() + samplePeriod + samplePhaseOffset, sampleTimer);
            initialized = true;
        }
    }

    virtual int numInitStages() const override { return inet::NUM_INIT_STAGES; }

    virtual void handleStartOperation(inet::LifecycleOperation *operation) override {
        if (!initialized) return;
        socket.setOutputGate(gate("socketOut"));
        socket.setCallback(this);
        socket.bind(10001);
        if (!sampleTimer->isScheduled())
            scheduleAt(simTime() + samplePeriod, sampleTimer);
    }

    virtual void handleStopOperation(inet::LifecycleOperation *operation) override {
        cancelEvent(sampleTimer);
        socket.close();
    }

    virtual void handleCrashOperation(inet::LifecycleOperation *operation) override {
        cancelEvent(sampleTimer);
        socket.close();
        if (plant) plant->setValveCommand(cylinderIndex, 0.0);
    }

    virtual void handleMessageWhenUp(cMessage *msg) override {
        if (msg == sampleTimer) {
            plant->advanceTo(simTime());
            auto st = plant->getCylinderState(cylinderIndex);
            double posMm = st.x * 1000.0;
            double velMms = st.v * 1000.0;
            double dpMpa = st.dp / 1e6;
            lastPosMm = posMm;
            lastPressureMpa = dpMpa;

            emit(positionSignal, posMm);
            emit(pressureSignal, dpMpa);
            emit(valveSignal, st.u);

            double refMm = plant->computeReferenceMm(simTime().dbl());
            double errMm = posMm - refMm;
            sumSqTrackErrMm += errMm * errMm;
            iaeTrackMm += std::fabs(errMm) * samplePeriod.dbl();
            itaeTrackMm += simTime().dbl() * std::fabs(errMm) * samplePeriod.dbl();
            numSamples++;

            double reportedPosMm = posMm;
            if (sensorNoiseStdMm > 0.0)
                reportedPosMm += normal(0.0, sensorNoiseStdMm);
            if (sensorBiasTime >= SIMTIME_ZERO && simTime() >= sensorBiasTime)
                reportedPosMm += sensorBiasMm;

            auto packet = new inet::Packet("HydSensorData");
            auto payload = inet::makeShared<HydSensorPacket>();
            payload->setDeviceId(deviceId.c_str());
            payload->setStreamId(("hyd4.position." + std::to_string(cylinderIndex + 1)).c_str());
            payload->setSequenceNumber(seq++);
            payload->setTimestamp(simTime());
            payload->setSendTime(simTime());
            payload->setCylinderIndex(cylinderIndex);
            payload->setPositionMm(reportedPosMm);
            payload->setVelocityMms(velMms);
            payload->setPressureMpa(dpMpa);
            payload->setPAMpa(st.pA / 1e6);
            payload->setPBMpa(st.pB / 1e6);
            payload->setQuality(1);
            payload->setChunkLength(inet::B(64));
            packet->insertAtBack(payload);

            packet->addTagIfAbsent<inet::UserPriorityReq>()->setUserPriority(7);
            packet->addTagIfAbsent<inet::PcpReq>()->setPcp(7);

            auto destAddr = inet::L3AddressResolver().resolve(myControllerNode.c_str());
            socket.sendTo(packet, destAddr, 10002);
            numSensorTx++;

            scheduleAt(simTime() + samplePeriod, sampleTimer);
        } else {
            socket.processMessage(msg);
        }
    }

    virtual void socketDataArrived(inet::UdpSocket *s, inet::Packet *packet) override {
        if (auto cmd = packet->peekAtFront<HydCommandPacket>()) {
            numControlRx++;

            if (lossRate > 0.0 && uniform(0.0, 1.0) < lossRate) {
                numLost++;
                delete packet;
                return;
            }

            plant->advanceTo(simTime());

            bool valveStuck = (valveStuckTime >= SIMTIME_ZERO &&
                               simTime() >= valveStuckTime &&
                               simTime() < valveStuckTime + valveStuckDuration);

            if (simTime() > cmd->getDeadline()) {
                numDeadlineViolation++;
                emit(deadlineViolationSignal, 1L);
                if (zeroOnDeadlineViolation && !valveStuck)
                    plant->setValveCommand(cylinderIndex, 0.0);
            } else {
                emit(deadlineViolationSignal, 0L);
                if (!valveStuck)
                    plant->setValveCommand(cylinderIndex, cmd->getValveCommand());
            }

            if (cmd->getSensorSendTime() > SIMTIME_ZERO) {
                double e2eUs = (simTime() - cmd->getSensorSendTime()).dbl() * 1e6;
                emit(e2eLatencySignal, e2eUs);
                e2eRecorder.record(e2eUs);
            }
        }
        delete packet;
    }

    virtual void socketErrorArrived(inet::UdpSocket *s, inet::Indication *indication) override { delete indication; }
    virtual void socketClosed(inet::UdpSocket *s) override {}

    virtual void finish() override {
        e2eRecorder.dump(this, "controlE2E_us");
        recordScalar("sensorTx", numSensorTx);
        recordScalar("controlRx", numControlRx);
        recordScalar("deadlineViolations", numDeadlineViolation);
        recordScalar("injectedLosses", numLost);
        recordScalar("deadlineViolationRate",
                     numControlRx > 0 ? static_cast<double>(numDeadlineViolation) / numControlRx : 0.0);

        double rmseMm = (numSamples > 0) ? std::sqrt(sumSqTrackErrMm / numSamples) : 0.0;
        recordScalar("controlQuality.samples", numSamples);
        recordScalar("controlQuality.rmse", rmseMm);
        recordScalar("controlQuality.iae", iaeTrackMm);
        recordScalar("controlQuality.itae", itaeTrackMm);
        recordScalar("finalPositionMm", lastPosMm);
        recordScalar("finalPressureMpa", lastPressureMpa);

        cancelAndDelete(sampleTimer);
        socket.close();
    }
};

Define_Module(HydraulicStationApp);

} // namespace tsn_hyd4
