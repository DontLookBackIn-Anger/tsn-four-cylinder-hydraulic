/*
 * ExternalHilBridge.h
 *
 * 面向 FMU / Simulink / 真实液压试验台数据采集卡的 UDP 半实物 (HIL) 外部对象桥接器。
 * 协议（轻量级文本行，零外部 JSON 库依赖，低开销微秒级交互）：
 *   Request : "STEP <t> <dt> <u0> <u1> <u2> <u3> <imb>\n"
 *   Response: "STATE <ps> <x0> <x1> <x2> <x3> <v0> <v1> <v2> <v3> <dp0> <dp1> <dp2> <dp3>\n"
 */

#ifndef TSN_HYD4_PLANT_EXTERNALHILBRIDGE_H_
#define TSN_HYD4_PLANT_EXTERNALHILBRIDGE_H_

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#include <array>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>

namespace tsn_hyd4 {

class ExternalHilBridge {
  private:
    int sockFd = -1;
    sockaddr_in peerAddr{};
    bool connected = false;
    long stepsOk = 0;
    long stepsFallback = 0;

  public:
    ~ExternalHilBridge() { closeSocket(); }

    bool open(const std::string& host, int port, int timeoutMs = 20) {
        closeSocket();
        sockFd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (sockFd < 0) return false;

        timeval tv{};
        tv.tv_sec = timeoutMs / 1000;
        tv.tv_usec = (timeoutMs % 1000) * 1000;
        ::setsockopt(sockFd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        std::memset(&peerAddr, 0, sizeof(peerAddr));
        peerAddr.sin_family = AF_INET;
        peerAddr.sin_port = htons(static_cast<uint16_t>(port));
        if (::inet_pton(AF_INET, host.c_str(), &peerAddr.sin_addr) <= 0) {
            closeSocket();
            return false;
        }
        connected = true;
        return true;
    }

    void closeSocket() {
        if (sockFd >= 0) {
            ::close(sockFd);
            sockFd = -1;
        }
        connected = false;
    }

    bool step(double t, double dt, const std::array<double, 4>& u, double imb,
              double& outPs, std::array<double, 4>& outX,
              std::array<double, 4>& outV, std::array<double, 4>& outDp) {
        if (!connected || sockFd < 0) {
            stepsFallback++;
            return false;
        }
        char req[256];
        int len = std::snprintf(req, sizeof(req),
                                "STEP %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n",
                                t, dt, u[0], u[1], u[2], u[3], imb);
        if (len <= 0) {
            stepsFallback++;
            return false;
        }
        ssize_t sent = ::sendto(sockFd, req, static_cast<size_t>(len), 0,
                                reinterpret_cast<const sockaddr*>(&peerAddr), sizeof(peerAddr));
        if (sent != len) {
            stepsFallback++;
            return false;
        }
        char resp[512];
        ssize_t recvd = ::recvfrom(sockFd, resp, sizeof(resp) - 1, 0, nullptr, nullptr);
        if (recvd <= 0) {
            stepsFallback++;
            return false;
        }
        resp[recvd] = '\0';
        std::istringstream iss(resp);
        std::string tag;
        iss >> tag;
        if (tag != "STATE") {
            stepsFallback++;
            return false;
        }
        iss >> outPs
            >> outX[0] >> outX[1] >> outX[2] >> outX[3]
            >> outV[0] >> outV[1] >> outV[2] >> outV[3]
            >> outDp[0] >> outDp[1] >> outDp[2] >> outDp[3];
        if (!iss) {
            stepsFallback++;
            return false;
        }
        stepsOk++;
        return true;
    }

    long getStepsOk() const { return stepsOk; }
    long getStepsFallback() const { return stepsFallback; }
};

} // namespace tsn_hyd4

#endif // TSN_HYD4_PLANT_EXTERNALHILBRIDGE_H_
