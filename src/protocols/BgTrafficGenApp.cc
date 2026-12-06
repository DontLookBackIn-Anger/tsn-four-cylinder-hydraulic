/*
 * BgTrafficGenApp.cc
 * 非实时车间背景大流量干扰源（模拟视觉检测/诊断视频流，PCP 0）。
 */

#include <omnetpp.h>
#include <string>
#include "inet/applications/base/ApplicationBase.h"
#include "inet/common/packet/Packet.h"
#include "inet/transportlayer/contract/udp/UdpSocket.h"
#include "inet/networklayer/common/L3AddressResolver.h"
#include "inet/linklayer/common/UserPriorityTag_m.h"
#include "inet/linklayer/common/PcpTag_m.h"
#include "HydMessages_m.h"

using namespace omnetpp;

namespace tsn_hyd4 {

class BgTrafficGenApp : public inet::ApplicationBase, public inet::UdpSocket::ICallback {
  private:
    cMessage *sendTimer = nullptr;
    inet::UdpSocket socket;
    std::string destNode;
    int destPort = 10002;
    int packetSize = 750;
    simtime_t sendInterval;
    uint64_t seq = 0;
    bool initialized = false;

  protected:
    virtual void initialize(int stage) override {
        ApplicationBase::initialize(stage);
        if (stage == inet::INITSTAGE_LOCAL) {
            destNode = par("destNode").stdstringValue();
            destPort = par("destPort");
            packetSize = par("packetSize");
            sendInterval = par("sendInterval");
            sendTimer = new cMessage("bgSendTimer");
        } else if (stage == inet::INITSTAGE_APPLICATION_LAYER) {
            socket.setOutputGate(gate("socketOut"));
            socket.setCallback(this);
            socket.bind(10099);
            scheduleAt(simTime() + sendInterval, sendTimer);
            initialized = true;
        }
    }

    virtual int numInitStages() const override { return inet::NUM_INIT_STAGES; }

    virtual void handleStartOperation(inet::LifecycleOperation *operation) override {
        if (!initialized) return;
        socket.setOutputGate(gate("socketOut"));
        socket.setCallback(this);
        socket.bind(10099);
        if (!sendTimer->isScheduled())
            scheduleAt(simTime() + sendInterval, sendTimer);
    }

    virtual void handleStopOperation(inet::LifecycleOperation *operation) override {
        cancelEvent(sendTimer);
        socket.close();
    }

    virtual void handleCrashOperation(inet::LifecycleOperation *operation) override {
        cancelEvent(sendTimer);
        socket.close();
    }

    virtual void handleMessageWhenUp(cMessage *msg) override {
        if (msg == sendTimer) {
            auto packet = new inet::Packet("BgTraffic");
            auto payload = inet::makeShared<HydBgTrafficPacket>();
            payload->setSourceId("bg_traffic");
            payload->setSequenceNumber(seq++);
            payload->setSendTime(simTime());
            payload->setChunkLength(inet::B(packetSize));
            packet->insertAtBack(payload);

            packet->addTagIfAbsent<inet::UserPriorityReq>()->setUserPriority(0);
            packet->addTagIfAbsent<inet::PcpReq>()->setPcp(0);

            auto destAddr = inet::L3AddressResolver().resolve(destNode.c_str());
            socket.sendTo(packet, destAddr, destPort);

            scheduleAt(simTime() + sendInterval, sendTimer);
        } else {
            socket.processMessage(msg);
        }
    }

    virtual void socketDataArrived(inet::UdpSocket *s, inet::Packet *packet) override { delete packet; }
    virtual void socketErrorArrived(inet::UdpSocket *s, inet::Indication *indication) override { delete indication; }
    virtual void socketClosed(inet::UdpSocket *s) override {}

    virtual void finish() override {
        recordScalar("bgPacketsSent", static_cast<double>(seq));
        cancelAndDelete(sendTimer);
        socket.close();
    }
};

Define_Module(BgTrafficGenApp);

} // namespace tsn_hyd4
