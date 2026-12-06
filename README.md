# TSN-HYD4 Lab · 基于 TSN 的四液压缸分布式同步控制仿真系统

[![OMNeT++](https://img.shields.io/badge/OMNeT%2B%2B-6.5.0-0c7a85.svg)](https://omnetpp.org/)
[![INET](https://img.shields.io/badge/INET-4.7.0-1d5675.svg)](https://inet.omnetpp.org/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-3776ab.svg)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-LGPL--3.0-green.svg)](https://www.gnu.org/licenses/lgpl-3.0.html)

本项目是面向大型液压同步装备的**双引擎 + 全协议栈 TSN 分布式网络控制仿真系统**，支持：

1. **引擎 A（OMNeT++ 6.5.0 + INET 4.7.0 真实 TSN 协议级联合仿真）**：完整实现 IEEE 802.1Qbv (TAS)、802.1Qav (CBS)、802.1Q 严格优先级、802.1AS (gPTP + 自研阻尼 PI 时钟伺服 `PiClockServo`)、**802.1CB (FRER 多跳双环链路断裂零丢包)**、**M06 门控联合自动排程**以及 **UDP 半实物 (HIL) / FMU 外部对象对接**，内置 **18 组对照实验**。
2. **引擎 B（独立 Python 快速仿真引擎）**：纯标准库运行，支持单差压降阶与双腔非对称压力 ($p_A/p_B$) + 三自由度刚性承载平台、5 种同步控制算法与台架实测参数辨识标定。
3. **七页面中文 Web 工作台 (H01~H07)**：通过 `./web/start.sh` 启动 FastAPI 后端联动真实 OMNeT++ 与 Python 引擎，或直接用浏览器打开根目录 `ui.html` 离线运行。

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
> **跨机器提示**：如果你的 INET 4.7.0 不在 `/home/atlsa/inet-4.7.0`，只需在 `make makefiles` 时通过 `INET_PROJ=...` 指定你的实际 INET 路径即可。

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
