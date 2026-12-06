# TSN-HYD4 Lab · 基于 TSN 的四液压缸分布式同步控制仿真系统

[![OMNeT++](https://img.shields.io/badge/OMNeT%2B%2B-6.5.0-0c7a85.svg)](https://omnetpp.org/)
[![INET](https://img.shields.io/badge/INET-4.7.0-1d5675.svg)](https://inet.omnetpp.org/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-3776ab.svg)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-LGPL--3.0-green.svg)](https://www.gnu.org/licenses/lgpl-3.0.html)

## 项目背景与设计目的

在大型液压压力机、径向锻造机、盾构推进及重型同步顶升平台等工业装备中，**四个液压缸需要在偏载、动态扰动与结构耦合条件下保持亚毫米级位置同步**。随着工业控制向**分布式网络化架构**演进（4 个现场传感/伺服阀执行站 + 4 个独立控制器经工业以太网互联），传统以太网在车间高清视觉检测、诊断视频等非实时大流量拥塞下会产生毫秒级排队抖动与丢包，极易导致多缸失步、平台倾覆甚至闭环失稳。

本项目旨在构建一套**“确定性工业网络协议栈（TSN）+ 多缸液压连续动力学 + 分布式同步控制 + 半实物对接”统一时钟联合仿真平台**，核心目标包括：
1. **打破“网络仿真不管物理对象、控制仿真只用固定延迟”的壁垒**：在 OMNeT++ 6.5.0 + INET 4.7.0 唯一离散事件主时钟下，严格隔离跨缸状态访问（所有同步信息 100% 经 TSN 交换机实际传输），真实复现网络排队、门控、同步与断链对液压同步精度的影响。
2. **量化验证 TSN 全协议栈在多缸同步控制中的确定性增益**：在同一物理与控制基线下，系统对比普通以太网 FIFO、802.1Q 严格优先级、802.1Qav CBS、802.1Qbv TAS、802.1AS gPTP 及 802.1CB FRER 的端到端时延、截止期违约率与同步精度。
3. **提供从算法预研到工程落地的全链路科研/开发工作台**：同时兼顾毫秒级快速调参（Python/浏览器引擎）、协议级高置信度验证（OMNeT++/INET 引擎）以及向真实液压台架/FMU 的平滑过渡（参数辨识标定 + UDP 半实物 HIL 桥接）。

---

## 本项目都实现了什么（核心交付全景）

1. **真实 OMNeT++ 6.5.0 + INET 4.7.0 TSN 全协议栈联合仿真引擎（`src/` + `simulations/`）**
   - **标准化插件接口**：落地 `IPlant` / `ISensor` / `IActuator` / `IController` / `ITransport` C++ 公共接口（`src/common/Interfaces.h`）及 `hyd4.position` / `hyd4.command` / `hyd4.sync` 协议报文（`src/protocols/HydMessages.msg`）。
   - **完整 TSN 协议栈支持**：涵盖 **IEEE 802.1Qbv**（时间感知门控整形 TAS）、**IEEE 802.1Qav**（信用整形 CBS）、**IEEE 802.1Q**（严格优先级）、**IEEE 802.1AS**（gPTP 时间同步，内置自研阻尼限幅 PI 时钟伺服 `PiClockServo` 解决长时门控下的时钟发散问题）以及 **IEEE 802.1CB**（FRER 多跳双环帧复制与消除）。
   - **双网络拓扑 & 18 组对照实验**：内置单核心星型拓扑（`FourCylinderTsnNetwork.ned`）与四交换机多跳双环冗余拓扑（`FourCylinderRedundantRingNetwork.ned`），共 18 组开箱即用的对照实验配置（`ExpA ~ ExpL`）。
2. **双保真度四液压缸耦合动力学引擎（`src/plant/HydraulicPlatformPlant.*`）**
   - 支持 **单差压降阶模型 (`reduced`)** 与 **双腔非对称压力模型 (`dual_chamber`, 无杆腔 $p_A$ / 有杆腔 $p_B$)**，采用细步长（$\le 0.1\text{ ms}$）四阶龙格库塔（RK4）积分。
   - 支持**三自由度刚性承载平台几何耦合（升降 / 俯仰 / 横滚）**、共用泵站供油压降耦合与伺服阀死区；严格区分输出**逐缸跟踪 RMSE** 与**平均位置跟踪 RMSE**。
3. **5 种分布式同步控制算法与任务时序模型（`src/control/HydraulicSyncControllerApp.cc`）**
   - 内置**独立 PID**、**主从同步（Master-Slave）**、**均值交叉耦合（Cross-Coupled）**、**相邻环形耦合（Adjacent-Coupled）**及**滑模交叉耦合（Sliding-Mode Sync, SMC）**五种控制律；支持控制器任务计算耗时（`computeTime`）、最大数据年龄检查（`maxDataAge`）与截止期锁止保护。
4. **M06 门控联合自动排程器与全类型故障注入（`scripts/m06_scheduler.py` + `simulations/fault_*.xml`）**
   - 自动综合 4 缸最优错峰采样相位（`0 / 26 / 52 / 78 μs`）与紧凑 802.1Qbv 门控表（压缩至 `230 μs` 控制窗），直接生成 `simulations/m06_auto_schedule.ini` 并给出可调度性证明（WCRT）。
   - 支持偏载突增、随机丢包、控制器节点宕机自动恢复、上主干交换机断裂、伺服阀卡滞、位移传感器噪声与偏置等复合故障注入。
5. **物理参数辨识标定与半实物（HIL / FMU）UDP 桥接（`scripts/calibrate_plant.py` + `hil/`）**
   - C++ `ExternalHilBridge.h` 支持 `modelMode = "external_hil"`，通过轻量 UDP 协议与外部台架/Simulink/FMU 服务（`hil/hil_plant_server.py`）实时闭环联调，超时自动安全回退内部 RK4 模型。
   - 参数辨识脚本可基于台架实测 CSV 自动拟合液压物理参数并生成 `simulations/calibrated_plant.ini`。
6. **独立 Python 快速引擎 & 七页面中文 Web 仿真工作台（`python_sim/` + `web/` + `ui.html`）**
   - 纯标准库 Python 引擎毫秒级完成四缸仿真与批量对照基准测试；
   - FastAPI 后端 + **H01~H07 七页面中文 Web 工作台**支持在线驱动真实 OMNeT++ 仿真、自动解析 `.sca/.vec` 渲染四缸位移/同步误差/压力/阀指令曲线与平台姿态动画，亦可直接打开 `ui.html` 零后端离线演示。

### 核心实测亮点（8.0s 仿真基线）
- **TSN 802.1Qbv 抗拥塞**：120Mbps 拥塞下，E2E P99 时延从普通以太网 `30,003.84 μs` 降至 **`128.40 μs`**（降低 **233.7 倍**），最大同步误差从 `61.09 mm`（失步）降至 **`0.547 mm`**（精度提升 **111.6 倍**，0 截止期违约）。
- **多跳双环 IEEE 802.1CB FRER 断链零丢包**：`t = 3.0~5.5s` 上主干交换机宕机时，无 FRER 丢失 5,000 帧且 RMSE 恶化至 `15.11 mm`；开启 FRER 后 **0 丢包**，RMSE 稳定在 **`0.498 mm`**。
- **先进同步算法增益**：重度偏载（0.50）下，滑模同步控制（SMC）将最大同步误差较独立 PID 降低 **39.4%**（`1.399 mm → 0.848 mm`）。
- **半实物 HIL 与参数标定**：`ExpL_ExternalHilCoSim` 完成 **1,599 / 1,599 步** UDP 实时联调零回退；台架含噪数据参数辨识将拟合 RMSE 由 `0.2948 mm` 降至 **`0.0460 mm`**（误差降低 **84.4%**）。

---

## Web 仿真工作台界面预览（H01 ~ H07）

> 以下均为真实联调 **OMNeT++ 6.5.0 + INET 4.7.0** 后端实测截取的工作台画面：

### H01 仿真总览与闭环监控（`ExpD_Tsn8021Qbv` 真实波形与平台姿态）
![H01 仿真总览与闭环监控](docs/images/web_h01_overview.png)

### H02 设备与网络拓扑（TSN 交换机 / gPTP 主时钟 / 周期流定义）
![H02 设备与网络拓扑](docs/images/web_h02_topology.png)

### H07 实验结果与对照分析（13 组 OMNeT++ 协议级结果汇总与阀控曲线）
![H07 实验结果与对照分析](docs/images/web_h07_results.png)

---

## 一、复现环境与依赖清单（已验证基线）

下表为本工程实测通过的完整软硬件与工具链环境：

| 组件 | 实测版本 | 说明与获取方式 |
|---|---|---|
| **操作系统** | Ubuntu 22.04.5 LTS（Linux 6.8.0） | 推荐 Ubuntu 22.04 / 24.04（x86_64） |
| **C++ 编译器** | GCC / G++ 11.4.0（支持 C++17） | `sudo apt install build-essential` |
| **构建工具** | GNU Make 4.3 | 随 `build-essential` 安装 |
| **仿真内核** | **OMNeT++ 6.5.0** | [omnetpp.org](https://omnetpp.org/)，默认路径 `~/omnetpp-6.5.0` |
| **网络协议库** | **INET Framework 4.7.0** | [inet.omnetpp.org](https://inet.omnetpp.org/)，需预先完成编译（生成 `libINET.so` / `libINET_dbg.so`），默认路径 `~/inet-4.7.0` |
| **Python 运行时** | Python 3.10.12（推荐 3.10+） | 独立仿真 / M06 排程 / 参数标定 / HIL 服务端**仅用标准库，零额外依赖** |
| **Web 后端依赖** | FastAPI `>=0.110`（实测 0.162.4）<br>Uvicorn `>=0.29`（实测 0.54.0）<br>Pydantic `>=2.6`（实测 2.14.3） | 仅启动 `web/start.sh` 时需要，见 [`requirements.txt`](requirements.txt) |

---

## 二、从零克隆与完整复现步骤

### 1. 克隆仓库到 OMNeT++ 工作区
推荐直接克隆到 `$HOME/omnetpp-6.5.0/samples/` 目录下（便于直接被 OMNeT++ 图形化 IDE 识别）：
```bash
cd ~/omnetpp-6.5.0/samples
git clone <你的GitHub仓库URL> tsn-four-cylinder-hydraulic
cd tsn-four-cylinder-hydraulic
```

### 2. 安装 Python Web 后端依赖（可选，仅使用 Web 工作台时需要）
```bash
# 若使用 OMNeT++ 自带虚拟环境：
~/omnetpp-6.5.0/.venv/bin/pip install -r requirements.txt
# 或使用系统 Python / Conda 环境：
pip3 install -r requirements.txt
```

### 3. 加载 OMNeT++ 环境并编译 C++ 仿真动态库
> **跨机器提示**：如果你的 INET 4.7.0 不在 `~/inet-4.7.0`，只需在 `make makefiles` 时通过 `INET_PROJ=...` 指定你的实际 INET 路径即可。

```bash
source ~/omnetpp-6.5.0/setenv
cd ~/omnetpp-6.5.0/samples/tsn-four-cylinder-hydraulic

# 生成适配本机路径的 src/Makefile
make makefiles INET_PROJ="$HOME/inet-4.7.0"

# 编译 Release 版本（推荐，运行速度快 5~8 倍）
make MODE=release -j$(nproc)

# 如需在 IDE 中打断点调试，可同时编译 Debug 版本：
make MODE=debug -j$(nproc)
```
编译成功后会在 `src/` 下生成 `libtsn-four-cylinder-hydraulic.so`（及 `libtsn-four-cylinder-hydraulic_dbg.so`）。

### 4. 一键复现 OMNeT++ / INET 协议级仿真实验
```bash
# 设置 INET 路径（若就在 ~/inet-4.7.0 可省略）
export OMNETPP_ROOT="$HOME/omnetpp-6.5.0"
export INET_PROJ="$HOME/inet-4.7.0"

# 1) 一键运行核心 TSN 对照实验套件并输出汇总指标
./scripts/run_omnetpp_suite.sh

# 2) 运行多跳双环 802.1CB FRER 断链对照 & M06 自动排程验证
python3 scripts/m06_scheduler.py
./scripts/run_omnetpp_suite.sh \
  ExpJ_MultiHopNoFrer_LinkBreak \
  ExpJ_MultiHopFrer8021CB_LinkBreak \
  ExpK_M06AutoScheduledTsn

# 3) 运行半实物 (HIL) UDP 联合仿真（先启台架服务，再跑 ExpL）
python3 hil/hil_plant_server.py --port 19500 &
./scripts/run_omnetpp_suite.sh ExpL_ExternalHilCoSim

# 4) 随时解析全部 .sca 结果汇总
python3 scripts/parse_omnetpp.py simulations/results
```

### 5. 复现独立 Python 快速仿真与参数标定（无需 OMNeT++ 即可运行）
```bash
# 默认 V0.1 场景复现 -> 输出 sample_results/trace.csv & metrics.json
python3 python_sim/four_cylinder.py --config configs/demo.json --output sample_results

# 5 组典型快速对照基准
python3 scripts/run_benchmark.py

# 台架实测物理参数辨识标定 -> 生成 configs/calibrated_plant.json & simulations/calibrated_plant.ini
python3 scripts/calibrate_plant.py
```

### 6. 启动七页面中文 Web 仿真工作台 (H01~H07)
```bash
./web/start.sh
# 默认访问 http://127.0.0.1:8088 （REST API 文档：http://127.0.0.1:8088/docs）
# 如需指定端口：PORT=9000 ./web/start.sh
# 零后端离线演示：直接用浏览器打开根目录下的 ui.html
```

---

## 三、使用 OMNeT++ 图形化界面（IDE & Qtenv）打开与开发

本工程已提供完整的 Eclipse CDT / OMNeT++ IDE 配置文件（`.project`、`.cproject`、`.oppbuildspec`、`.nedfolders`、`.settings/`）。

### 方式 1：通过 OMNeT++ 图形化 IDE 打开
```bash
cd ~/omnetpp-6.5.0
source setenv
omnetpp
```
1. Workspace 选择 `~/omnetpp-6.5.0/samples` 点击 **Launch**；
2. 若左侧 **Project Explorer** 尚未显示本工程，点击菜单 `File -> Import -> General -> Existing Projects into Workspace`，选中本工程目录导入；
3. 若本机 INET 路径不同，右键项目 → `Properties -> OMNeT++ -> Makemake` 选中 `src` → `Options... -> Compile` 确认 INET 头文件路径与工程引用 `inet`；
4. 按 `Ctrl+B` 编译项目，展开 `simulations/` 右键 `omnetpp.ini` → **`Run As -> OMNeT++ Simulation`** 即可在 Qtenv 中观看报文流动与波形。

### 方式 2：终端直接唤起 Qtenv 图形化窗口
```bash
source ~/omnetpp-6.5.0/setenv
cd ~/omnetpp-6.5.0/samples/tsn-four-cylinder-hydraulic/simulations
./run -c ExpD_Tsn8021Qbv
./run -c ExpJ_MultiHopFrer8021CB_LinkBreak
```

---

## 四、内置 18 组 OMNeT++ / INET 实验配置一览

| 试验组 | 配置名 (`omnetpp.ini`) | 验证内容 |
|---|---|---|
| A / B | `ExpA_IdealBaseline`、`ExpB_LoadImbalance` | 理想基线与重度偏载（0.50→1.0）同步恢复 |
| C / D | `ExpC_NormalEthCongested`、`ExpD_Tsn8021Qbv` | 120Mbps 拥塞下普通以太网 FIFO vs IEEE 802.1Qbv 门控保护 |
| E | `ExpE_Priority8021Q`、`ExpE_TsnQbvJumbo`、`ExpE_TsnCbs8021Qav` | 1400B 大帧下 802.1Q 严格优先级 / 802.1Qbv / 802.1Qav CBS 对比 |
| F | `ExpF_TsnGptpQbv` | 全协议栈 IEEE 802.1AS gPTP（阻尼 PI 伺服 `PiClockServo`）+ 802.1Qbv |
| G | `ExpG_DualChamber3Dof` | 双腔非对称压力 ($p_A/p_B$) + 三自由度刚性平台 + 阀死区 + TSN Qbv |
| H | `ExpH_AlgoIndependentPid` / `MasterSlave` / `CrossCoupled` / `SlidingMode` | 弱耦合重偏载下 4 种主流同步控制算法横向评测 |
| I | `ExpI_FaultComposite` | 3% 丢包 + C1 控制器宕机恢复 + 阀卡滞 + 传感器偏置复合故障 |
| J | `ExpJ_MultiHopNoFrer_LinkBreak`、`ExpJ_MultiHopFrer8021CB_LinkBreak` | 四交换机多跳双环断链（t=3.0~5.5s）无 FRER vs IEEE 802.1CB FRER 零丢包 |
| K | `ExpK_M06AutoScheduledTsn` | M06 求解器自动生成的错峰相位（0/26/52/78μs）与 230μs 紧凑门控表 |
| L | `ExpL_ExternalHilCoSim` | TSN 802.1Qbv ↔ UDP 19500 ↔ 外部 HIL / FMU 液压台架实时联合仿真 |

---

## 五、配套文档导航

- **新人零基础入门、开发流程与二次扩展实战指南**：[docs/tsn_hyd4_新人入门与二次开发扩展指南.html](docs/tsn_hyd4_新人入门与二次开发扩展指南.html)
- **工程交付与实测验收报告 (V1.1)**：[docs/tsn_hyd4_工程交付与实现报告_V1.0.html](docs/tsn_hyd4_工程交付与实现报告_V1.0.html)
- **M01~M09 架构映射说明**：[docs/architecture.md](docs/architecture.md)
