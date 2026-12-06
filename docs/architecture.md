# 系统架构与 M01~M09 通用 TSN 平台集成说明

本工程 (`tsn-four-cylinder-hydraulic`) 严格依据《基于TSN的四液压缸分布式同步控制仿真系统_应用插件设计报告_V0.1》设计，并直接完成了报告中规划的**第一阶段（原型巩固）+ 第二阶段（OMNeT++/INET 协议级联合仿真）+ 第三阶段（双腔高保真/3DOF平台/SMC滑模/gPTP+Qbv协同）**全部核心能力。

## 1. M01 ~ M09 平台模块映射

| 平台模块 | 本工程实现文件 | 核心职责 |
|---|---|---|
| **M01 拓扑与流配置** | `simulations/FourCylinderTsnNetwork.ned`, `simulations/omnetpp.ini` | 4 个液压缸节点 `hydNode1~4`、4 个控制器节点 `controllerNode1~4`、核心 `tsnSwitch`、背景流 `trafficGen`、可选 `masterClock` 及 20 条周期/协同流 |
| **M02 TSN 协议栈** | `simulations/omnetpp.ini`, `src/protocols/PiClockServo.*` | INET 4.7.0 真实 `TsnSwitch` / `TsnDevice` / `TsnClock`；支持 FIFO、802.1Q 严格优先级、802.1Qav CBS、802.1Qbv TAS 门控及 802.1AS gPTP 阻尼 PI 伺服 |
| **M03 工业物理对象** | `src/common/Interfaces.h`, `src/plant/HydraulicPlatformPlant.*`, `src/plant/HydraulicStationApp.cc` | 实现 `IPlant` / `ISensor` / `IActuator`；支持降阶单差压与双腔非对称压力 (`pA/pB`) + 三自由度刚性承载平台 (升降/俯仰/横滚) + RK4 细步长积分 |
| **M04 分布式控制运行时** | `src/control/HydraulicSyncControllerApp.cc` | 实现 5 种算法 (`independent_pid` / `master_slave` / `cross_coupled` / `adjacent_coupled` / `sliding_mode_sync`) + 任务计算耗时 (`computeTime`) + 数据最大年龄检查 (`maxDataAge`) |
| **M05 网络传输适配** | `src/protocols/HydMessages.msg` | 标准化 `HydSensorPacket` (`hyd4.position.i`)、`HydCommandPacket` (`hyd4.command.i`)、`HydSyncPacket` (`hyd4.sync.i`)，打标 PCP 7 与截止期 |
| **M06 时序与门控调度** | `simulations/omnetpp.ini` | 1ms 802.1Qbv 门控周期（300μs 控制专属窗口 + 700μs 背景窗口），并与 gPTP 本地时钟绑定 |
| **M07 联合指标统计** | `src/common/StatsHelper.h`, `scripts/parse_omnetpp.py` | 严格区分 `positionRmseAllMm` 与 `positionRmseMeanMm`，输出最大/末端同步误差、E2E P50/P95/P99 时延、截止期违约率、平台俯仰/横滚角、故障恢复时间 |
| **M08 故障与扰动注入** | `simulations/fault_node_recovery.xml`, `HydraulicStationApp.cc`, `HydraulicPlatformPlant.cc` | 偏载突增、随机丢包、控制器宕机恢复 (`ScenarioManager`)、伺服阀卡滞、传感器噪声与偏置 |
| **M09 Web 仿真工作台** | `web/backend/app.py`, `web/frontend/index.html`, `ui.html` | 七页面中文工作台 (H01~H07)，支持一键驱动真实 OMNeT++/INET 仿真与 Python/浏览器快速仿真 |

## 2. 严格因果与统一仿真时间原则

- **唯一主时钟**：在 OMNeT++ 仿真中，离散事件仿真时间 `simTime()` 为唯一主时间轴。
- **事件驱动物理推进**：每当 `HydraulicStationApp` 触发采样或收到经由 TSN 交换机转发抵达的 `HydCommandPacket` 时，先调用 `plant->advanceTo(simTime())` 将四缸 ODE 精确积分到该时刻，再读取本缸状态或写入本缸阀控指令。
- **零跨缸捷径**：任何控制器 `controllerNode i` 均不直接访问 `HydraulicPlatformPlant` 或其他缸状态，其同步补偿所需的一切伙伴位置信息全部来源于经 TSN 网络实际传输到达的 `HydSyncPacket`。
