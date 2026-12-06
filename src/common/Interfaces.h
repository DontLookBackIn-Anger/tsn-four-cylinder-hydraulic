/*
 * Interfaces.h
 *
 * 通用 TSN 分布式控制平台 M01~M09 应用插件公共 C++ 接口定义
 * （严格对齐《应用插件设计报告 V0.1》第 8.3 节与第 10 章集成架构）。
 */

#ifndef TSN_HYD4_COMMON_INTERFACES_H_
#define TSN_HYD4_COMMON_INTERFACES_H_

#include <cstdint>
#include <string>
#include <vector>

namespace tsn_hyd4 {

using StreamId = std::string;

struct StateVector {
    std::vector<double> values;
};

struct SensorReading {
    int channelIndex = 0;
    double positionMm = 0.0;
    double velocityMms = 0.0;
    double pressureMpa = 0.0;
    double timestampS = 0.0;
    uint64_t sequenceNumber = 0;
    uint32_t quality = 1;
};

struct ControllerInput {
    int cylinderIndex = 0;
    double referenceMm = 0.0;
    double measuredPosMm = 0.0;
    double dtS = 0.01;
    double nowS = 0.0;
    std::vector<double> peerPosMm;
    std::vector<bool> peerValid;
};

struct ControlCommand {
    int cylinderIndex = 0;
    double valveCommand = 0.0; // normalized [-1, 1]
    double referenceMm = 0.0;
    double observedSyncErrorMm = 0.0;
};

struct TransportMessage {
    StreamId streamId;
    uint64_t sequenceNumber = 0;
    double sendTimeS = 0.0;
    int pcp = 7;
};

/** M03 工业物理对象抽象接口（对齐报告 8.3 节） */
class IPlant {
  public:
    virtual void advanceTo(double sim_time_s) = 0;
    virtual void setInput(const StateVector& u) = 0;
    virtual StateVector getState() const = 0;
    virtual std::string getTypeName() const = 0;
    virtual ~IPlant() = default;
};

/** M03 传感器抽象接口 */
class ISensor {
  public:
    virtual SensorReading sample(double sim_time_s) = 0;
    virtual ~ISensor() = default;
};

/** M03 执行器抽象接口 */
class IActuator {
  public:
    virtual void applyCommand(double normalized_u, double sim_time_s) = 0;
    virtual ~IActuator() = default;
};

/** M04 控制算法抽象接口（对齐报告 8.3 节） */
class IController {
  public:
    virtual ControlCommand compute(const ControllerInput& input) = 0;
    virtual std::string getAlgorithmName() const = 0;
    virtual void reset() = 0;
    virtual ~IController() = default;
};

/** M05 网络传输适配抽象接口（对齐报告 8.3 节） */
class ITransport {
  public:
    virtual void publish(const StreamId& stream_id, const TransportMessage& msg) = 0;
    virtual ~ITransport() = default;
};

} // namespace tsn_hyd4

#endif // TSN_HYD4_COMMON_INTERFACES_H_
