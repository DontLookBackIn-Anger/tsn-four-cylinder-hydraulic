# TSN-HYD4 Lab · 基于 TSN 的四液压缸分布式同步控制仿真系统

基于《基于TSN的四液压缸分布式同步控制仿真系统_应用插件设计报告_V0.1》全面超额构建的**双引擎 + 全协议栈**工业仿真工程：

1. **引擎 A（OMNeT++ 6.5.0 + INET 4.7.0 真实 TSN 协议级联合仿真）**：支持 IEEE 802.1Qbv (TAS)、802.1Qav (CBS)、802.1Q 严格优先级、802.1AS (gPTP + 阻尼 PI 伺服 `PiClockServo`)、**802.1CB (FRER 多跳双环链路断裂零丢包)**、**M06 门控联合自动排程**以及 **UDP 半实物 (HIL) / FMU 外部对象对接**，共 **18 组对照实验**。
2. **引擎 B（独立 Python 快速仿真引擎）**：纯标准库运行，100% 兼容 V0.1 命令行与 JSON 配置，并扩展双腔模型、三自由度刚性平台、5 种同步控制算法与参数辨识标定工具。
3. **七页面中文 Web 工作台 (H01~H07)**：通过 `./web/start.sh` 启动 FastAPI 后端联动真实 OMNeT++ 与 Python 引擎，或直接用浏览器打开根目录 `ui.html` 离线独立运行。

---

## 一、使用 OMNeT++ 图形化界面（IDE & Qtenv）打开与开发（推荐）

本工程已完成 OMNeT++ IDE（Eclipse CDT）全套配置（`.project`、`.cproject`、`.oppbuildspec`、`.nedfolders`、`.settings/`），并已**自动导入至 `~/omnetpp-6.5.0/samples` 默认工作区**，同时预编译好了 `debug` 与 `release` 双版本动态库。

### 方式 1：通过 OMNeT++ 图形化 IDE 打开开发
```bash
cd ~/omnetpp-6.5.0
source setenv
omnetpp
```
1. 弹出工作区选择框时，保持默认目录 `/home/atlsa/omnetpp-6.5.0/samples` 点击 **Launch**；
2. 在左侧 **Project Explorer** 中即可直接看到 **`tsn-four-cylinder-hydraulic`** 工程（若首次未自动展开，可右键空白处选择 `Import -> General -> Existing Projects into Workspace` 选中本工程目录）；
3. **修改 C++ 或 NED 后编译**：右键 `tsn-four-cylinder-hydraulic` → **Build Project**（或快捷键 `Ctrl+B`），支持切换 `debug` / `release` 构建配置；
4. **图形化运行仿真（Qtenv）**：展开 `simulations/`，右键 `omnetpp.ini` → **Run As** → **OMNeT++ Simulation**，在弹出窗口中任选 18 组配置之一（如 `ExpD_Tsn8021Qbv` 或 `ExpJ_MultiHopFrer8021CB_LinkBreak`）即可在 Qtenv 中实时观看报文流动与波形！

### 方式 2：终端直接唤起 Qtenv 图形化仿真窗口
```bash
cd ~/omnetpp-6.5.0
source setenv
cd samples/tsn-four-cylinder-hydraulic/simulations
./run -c ExpD_Tsn8021Qbv                 # 单核心 TSN 802.1Qbv 图形化仿真
./run -c ExpJ_MultiHopFrer8021CB_LinkBreak  # 多跳双环 802.1CB FRER 图形化仿真
```

---

## 二、命令行快速开始

### 1. 命令行编译 C++ 仿真库（Release / Debug）
```bash
source ~/omnetpp-6.5.0/setenv
cd ~/omnetpp-6.5.0/samples/tsn-four-cylinder-hydraulic
make makefiles
make MODE=release -j$(nproc)   # 或 make MODE=debug -j$(nproc)
```

### 2. 一键批量运行 OMNeT++ / INET 对照实验
```bash
./scripts/run_omnetpp_suite.sh                          # 运行核心 TSN 实验套件
./scripts/run_omnetpp_suite.sh ExpJ_MultiHopFrer8021CB_LinkBreak ExpK_M06AutoScheduledTsn
python3 scripts/parse_omnetpp.py simulations/results    # 汇总所有 .sca 指标
```

### 3. M06 自动排程、物理参数标定与半实物 (HIL) 联调
```bash
# M06 自动生成最优错峰相位与 802.1Qbv 门控表 -> simulations/m06_auto_schedule.ini
python3 scripts/m06_scheduler.py

# 物理参数辨识标定 -> configs/calibrated_plant.json & simulations/calibrated_plant.ini
python3 scripts/calibrate_plant.py

# 半实物 (HIL) UDP 联合仿真（终端1启动台架服务，终端2运行 ExpL_ExternalHilCoSim）
python3 hil/hil_plant_server.py --port 19500
./scripts/run_omnetpp_suite.sh ExpL_ExternalHilCoSim
```

### 4. 运行独立 Python 快速仿真（对齐 V0.1 报告命令）
```bash
python3 python_sim/four_cylinder.py --config configs/demo.json --output sample_results
python3 scripts/run_benchmark.py
```

### 5. 启动七页面中文 Web 工作台 (H01~H07)
```bash
./web/start.sh
# 浏览器访问 http://127.0.0.1:8088 （REST API 文档：http://127.0.0.1:8088/docs）
# 或直接用浏览器打开根目录下的 ui.html 离线体验
```

---

## 三、配套文档导航

- **新人必读开发与扩展全攻略**：[docs/tsn_hyd4_新人入门与二次开发扩展指南.html](docs/tsn_hyd4_新人入门与二次开发扩展指南.html)
- **工程交付与实测验收报告 (V1.1)**：[docs/tsn_hyd4_工程交付与实现报告_V1.0.html](docs/tsn_hyd4_工程交付与实现报告_V1.0.html)
- **M01~M09 架构映射说明**：[docs/architecture.md](docs/architecture.md)
