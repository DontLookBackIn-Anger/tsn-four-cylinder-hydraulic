//
// Modules.ned
// 四液压缸 TSN 分布式同步控制仿真系统自定义 OMNeT++/INET 模块定义
//

package tsn_hyd4;

import inet.applications.contract.IApp;
import inet.clock.base.ClockServoBase;
import inet.clock.contract.IClockServo;

module PiClockServo extends ClockServoBase like IClockServo
{
    parameters:
        @class(PiClockServo);
        @signal[servoOffsetUs](type=double);
        @statistic[servoOffset](title="gPTP Servo Offset (us)"; source="servoOffsetUs"; record=vector,stats);
        @signal[servoCompPpm](type=double);
        @statistic[servoComp](title="gPTP Oscillator Compensation (ppm)"; source="servoCompPpm"; record=vector,stats);
        double kp = default(0.7);
        double ki = default(0.08);
        double rateWeight = default(0.25);
        double maxCompensationPpm = default(500.0);
        double stepThresholdUs = default(50.0);
        bool resetOscillator = default(true);
}

simple BgTrafficGenApp like IApp
{
    parameters:
        @class(BgTrafficGenApp);
        @display("i=block/source");
        string destNode = default("controllerNode1");
        int destPort = default(10002);
        int packetSize = default(750);
        volatile double sendInterval @unit(s) = default(0.05ms);
    gates:
        input socketIn;
        output socketOut;
}

simple HydraulicPlatformPlant
{
    parameters:
        @class(HydraulicPlatformPlant);
        @display("i=block/cogwheel");
        @signal[syncErrorMm](type=double);
        @statistic[syncErrorMm](title="Four-Cylinder Sync Error (mm)"; source="syncErrorMm"; record=vector,stats);
        @signal[supplyPressureMpa](type=double);
        @statistic[supplyPressureMpa](title="Supply Pressure (MPa)"; source="supplyPressureMpa"; record=vector,stats);
        @signal[referenceMm](type=double);
        @statistic[referenceMm](title="Reference Trajectory (mm)"; source="referenceMm"; record=vector);
        @signal[pitchDeg](type=double);
        @statistic[pitchDeg](title="Platform Pitch Angle (deg)"; source="pitchDeg"; record=vector,stats);
        @signal[rollDeg](type=double);
        @statistic[rollDeg](title="Platform Roll Angle (deg)"; source="rollDeg"; record=vector,stats);

        string modelMode = default("reduced");       // "reduced" | "dual_chamber" | "external_hil"
        string hilHost = default("127.0.0.1");
        int hilPort = default(19500);
        int hilTimeoutMs = default(20);
        double area = default(0.003);
        double areaRod = default(0.0021);
        double mass = default(170.0);
        double beta = default(7e8);
        double volume = default(0.003);
        double stroke = default(0.10);
        double qmax = default(0.00024);
        double visc = default(4200.0);
        double leak = default(2e-12);
        double nominalPs = default(1.3e7);
        double minPs = default(7.0e6);
        double tankPressure = default(0.2e6);
        double spoolTau = default(0.025);
        double baseLoad = default(1600.0);
        double couplingStiffness = default(16000.0);
        bool enableRigid3Dof = default(false);
        double platformHalfLength = default(1.0);
        double platformHalfWidth = default(0.8);
        double pitchStiffness = default(28000.0);
        double rollStiffness = default(24000.0);
        double valveDeadzone = default(0.0);
        double loadImbalance = default(0.20);
        double faultTime @unit(s) = default(4.0s);
        double faultEndTime @unit(s) = default(-1s);
        double targetPosMm = default(60.0);
        double rampStartS = default(0.4);
        double rampRateMms = default(20.0);
        double maxSubStep = default(1e-4);
        double logPeriod @unit(s) = default(10ms);
}

simple HydraulicStationApp like IApp
{
    parameters:
        @class(HydraulicStationApp);
        @display("i=block/app");
        @signal[positionMm](type=double);
        @statistic[position](title="Cylinder Position (mm)"; source="positionMm"; record=vector,stats);
        @signal[pressureMpa](type=double);
        @statistic[pressure](title="Cylinder Pressure (MPa)"; source="pressureMpa"; record=vector,stats);
        @signal[valveCmd](type=double);
        @statistic[valve](title="Servo Valve Command"; source="valveCmd"; record=vector,stats);
        @signal[e2eLatency](type=double);
        @statistic[e2eLatency](title="Control E2E Latency (us)"; source="e2eLatency"; record=vector,stats);
        @signal[deadlineViolation](type=long);
        @statistic[deadlineViolation](title="Deadline Violation"; source="deadlineViolation"; record=stats);

        int cylinderIndex = default(0);
        string deviceId = default("hyd1");
        string myControllerNode = default("controllerNode1");
        string plantModulePath = default("^.^.hydraulicPlant");
        volatile double samplePeriod @unit(s) = default(10ms);
        double samplePhaseOffset @unit(s) = default(0s);
        double lossRate = default(0.0);
        bool zeroOnDeadlineViolation = default(true);
        double sensorNoiseStdMm = default(0.0);
        double sensorBiasMm = default(0.0);
        double sensorBiasTime @unit(s) = default(-1s);
        double valveStuckTime @unit(s) = default(-1s);
        double valveStuckDuration @unit(s) = default(0s);
    gates:
        input socketIn;
        output socketOut;
}

simple HydraulicSyncControllerApp like IApp
{
    parameters:
        @class(HydraulicSyncControllerApp);
        @display("i=block/control");
        @signal[syncError](type=double);
        @statistic[syncError](title="Controller Observed Sync Error (mm)"; source="syncError"; record=vector,stats);

        int cylinderIndex = default(0);
        string myHydNode = default("hydNode1");
        string peerControllerNodes = default("none");
        string controlAlgorithm = default("cross_coupled"); // independent_pid | master_slave | cross_coupled | adjacent_coupled | sliding_mode_sync
        double smcLambda = default(8.0);
        double smcEta = default(0.30);
        double smcPhi = default(0.003);
        double Kp = default(18.0);
        double Ki = default(4.0);
        double Kd = default(0.25);
        double syncGain = default(3.0);
        double feedforward = default(0.25);
        bool velocityFeedforward = default(true);
        double integralLimit = default(0.15);
        double targetPosMm = default(60.0);
        double rampStartS = default(0.4);
        double rampRateMms = default(20.0);
        volatile double samplePeriod @unit(s) = default(10ms);
        volatile double deadlineUs @unit(s) = default(500us);
        volatile double maxDataAge @unit(s) = default(30ms);
        volatile double computeTime @unit(s) = default(50us);
    gates:
        input socketIn;
        output socketOut;
}
