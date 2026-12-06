//
// FourCylinderRedundantRingNetwork.ned
//
// 多跳双环冗余 TSN 工业网络拓扑（支持 IEEE 802.1CB FRER 帧复制与消除）：
//   - 现场汇聚交换机 switchField  <-> hydNode1 ~ hydNode4 (S1~S4 / V1~V4)
//   - 控制室汇聚交换机 switchControl <-> controllerNode1 ~ controllerNode4 (C1~C4)
//   - 上/下双冗余主干交换机 switchUpper & switchLower 构成双路径工业环网
//   - 故障验证：t=3.0s 切断 switchUpper（上主干断裂），对比无 FRER vs IEEE 802.1CB FRER 零丢包效果
//

package tsn_hyd4.simulations;

import inet.common.scenario.ScenarioManager;
import inet.networks.base.TsnNetworkBase;
import inet.node.ethernet.EthernetLink;
import inet.node.tsn.TsnDevice;
import inet.node.tsn.TsnSwitch;
import tsn_hyd4.HydraulicPlatformPlant;

network FourCylinderRedundantRingNetwork extends TsnNetworkBase
{
    submodules:
        scenarioManager: ScenarioManager {
            @display("p=65,240;is=s");
        }
        hydraulicPlant: HydraulicPlatformPlant {
            @display("p=480,45;i=block/cogwheel");
        }

        // 4 个现场液压缸传感与伺服阀执行节点
        hydNode1: TsnDevice { @display("p=140,120;i=device/server"); }
        hydNode2: TsnDevice { @display("p=140,200;i=device/server"); }
        hydNode3: TsnDevice { @display("p=140,280;i=device/server"); }
        hydNode4: TsnDevice { @display("p=140,360;i=device/server"); }

        // 现场汇聚交换机 -> 上/下双主干交换机 -> 控制室汇聚交换机
        switchField: TsnSwitch { @display("p=320,240;i=device/switch"); }
        switchUpper: TsnSwitch { @display("p=480,145;i=device/switch"); }
        switchLower: TsnSwitch { @display("p=480,335;i=device/switch"); }
        switchControl: TsnSwitch { @display("p=640,240;i=device/switch"); }

        // 4 个控制室分布式同步控制器节点
        controllerNode1: TsnDevice { @display("p=820,120;i=device/cpu"); }
        controllerNode2: TsnDevice { @display("p=820,200;i=device/cpu"); }
        controllerNode3: TsnDevice { @display("p=820,280;i=device/cpu"); }
        controllerNode4: TsnDevice { @display("p=820,360;i=device/cpu"); }

    connections:
        hydNode1.ethg++ <--> EthernetLink <--> switchField.ethg++;
        hydNode2.ethg++ <--> EthernetLink <--> switchField.ethg++;
        hydNode3.ethg++ <--> EthernetLink <--> switchField.ethg++;
        hydNode4.ethg++ <--> EthernetLink <--> switchField.ethg++;

        // 双主干冗余环路
        switchField.ethg++ <--> EthernetLink <--> switchUpper.ethg++;
        switchUpper.ethg++ <--> EthernetLink <--> switchControl.ethg++;
        switchField.ethg++ <--> EthernetLink <--> switchLower.ethg++;
        switchLower.ethg++ <--> EthernetLink <--> switchControl.ethg++;

        switchControl.ethg++ <--> EthernetLink <--> controllerNode1.ethg++;
        switchControl.ethg++ <--> EthernetLink <--> controllerNode2.ethg++;
        switchControl.ethg++ <--> EthernetLink <--> controllerNode3.ethg++;
        switchControl.ethg++ <--> EthernetLink <--> controllerNode4.ethg++;
}
