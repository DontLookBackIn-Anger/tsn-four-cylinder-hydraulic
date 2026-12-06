//
// FourCylinderTsnNetwork.ned
//
// 基于 TSN 的四液压缸分布式同步控制仿真网络拓扑：
//   - 4 个液压缸传感/伺服阀执行站 : hydNode1 ~ hydNode4 (TsnDevice)
//   - 4 个独立分布式同步控制器    : controllerNode1 ~ controllerNode4 (TsnDevice)
//   - 1 个共享物理耦合平台        : hydraulicPlant (HydraulicPlatformPlant)
//   - 1 个车间大流量背景干扰源    : trafficGen (TsnDevice)
//   - 1 台核心汇聚 TSN 交换机     : tsnSwitch (TsnSwitch)
//   - 1 台可选 gPTP 主时钟节点    : masterClock (TsnClock, 当 enableGptp=true 时启用)
//

package tsn_hyd4.simulations;

import inet.node.tsn.TsnDevice;
import inet.node.tsn.TsnSwitch;
import inet.node.tsn.TsnClock;
import inet.networklayer.configurator.ipv4.Ipv4NetworkConfigurator;
import inet.common.scenario.ScenarioManager;
import ned.DatarateChannel;
import tsn_hyd4.HydraulicPlatformPlant;

network FourCylinderTsnNetwork
{
    parameters:
        bool enableGptp = default(false);
    types:
        channel Eth100M extends DatarateChannel {
            datarate = 100Mbps;
            delay = 10us;
        }
    submodules:
        configurator: Ipv4NetworkConfigurator {
            @display("p=55,50");
        }
        scenarioManager: ScenarioManager {
            @display("p=55,130");
        }
        hydraulicPlant: HydraulicPlatformPlant {
            @display("p=360,55;i=block/cogwheel");
        }
        masterClock: TsnClock if enableGptp {
            @display("p=520,55;i=device/clock");
        }

        // 4 个液压缸传感与伺服阀执行节点 (S1~S4 / V1~V4 / H1~H4)
        hydNode1: TsnDevice { @display("p=130,130;i=device/server"); }
        hydNode2: TsnDevice { @display("p=130,210;i=device/server"); }
        hydNode3: TsnDevice { @display("p=130,290;i=device/server"); }
        hydNode4: TsnDevice { @display("p=130,370;i=device/server"); }

        // 4 个分布式同步控制器节点 (C1 ~ C4)
        controllerNode1: TsnDevice { @display("p=590,130;i=device/cpu"); }
        controllerNode2: TsnDevice { @display("p=590,210;i=device/cpu"); }
        controllerNode3: TsnDevice { @display("p=590,290;i=device/cpu"); }
        controllerNode4: TsnDevice { @display("p=590,370;i=device/cpu"); }

        // 非实时车间背景大流量干扰源
        trafficGen: TsnDevice { @display("p=360,435;i=device/pc"); }

        // 核心汇聚 TSN 交换机 (支持 802.1Q / 802.1Qav CBS / 802.1Qbv TAS / 802.1AS gPTP)
        tsnSwitch: TsnSwitch { @display("p=360,250;i=device/switch"); }

    connections:
        // eth0..eth3 -> hydNode1..4
        hydNode1.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;
        hydNode2.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;
        hydNode3.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;
        hydNode4.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;

        // eth4..eth7 -> controllerNode1..4
        controllerNode1.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;
        controllerNode2.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;
        controllerNode3.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;
        controllerNode4.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;

        // eth8 -> trafficGen
        trafficGen.ethg++ <--> Eth100M <--> tsnSwitch.ethg++;

        // eth9 -> masterClock (optional gPTP Grandmaster)
        masterClock.ethg++ <--> Eth100M <--> tsnSwitch.ethg++ if enableGptp;
}
