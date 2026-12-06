//
// HydMessages.msg
// 四液压缸分布式同步控制 TSN 通信协议报文定义（对齐设计报告 5.2 节数据流设计）
//   - hyd4.position.i  : HydSensorPacket
//   - hyd4.command.i   : HydCommandPacket
//   - hyd4.sync.i      : HydSyncPacket
//   - bg_traffic       : HydBgTrafficPacket
//

import inet.common.INETDefs;
import inet.common.packet.chunk.Chunk;

namespace tsn_hyd4;

class HydSensorPacket extends inet::FieldsChunk {
    string deviceId = "hyd1";
    string streamId = "hyd4.position.1";
    uint64_t sequenceNumber = 0;
    simtime_t timestamp;
    simtime_t sendTime;
    int cylinderIndex = 0;
    double positionMm = 0.0;
    double velocityMms = 0.0;
    double pressureMpa = 0.0;
    double pAMpa = 0.0;
    double pBMpa = 0.0;
    uint32_t quality = 1; // 1=GOOD, 0=DEGRADED
}

class HydCommandPacket extends inet::FieldsChunk {
    string controllerId = "C1";
    string actuatorId = "hydNode1";
    string streamId = "hyd4.command.1";
    uint64_t sequenceNumber = 0;
    simtime_t timestamp;
    simtime_t sensorSendTime;
    simtime_t deadline;
    int cylinderIndex = 0;
    double valveCommand = 0.0;
    double referenceMm = 0.0;
    string algorithm = "cross_coupled";
}

class HydSyncPacket extends inet::FieldsChunk {
    string controllerId = "C1";
    string streamId = "hyd4.sync.1";
    uint64_t sequenceNumber = 0;
    simtime_t timestamp;
    int cylinderIndex = 0;
    double positionMm = 0.0;
    double velocityMms = 0.0;
}

class HydBgTrafficPacket extends inet::FieldsChunk {
    string sourceId = "bg_traffic";
    uint64_t sequenceNumber = 0;
    simtime_t sendTime;
}
