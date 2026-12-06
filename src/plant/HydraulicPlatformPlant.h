/*
 * HydraulicPlatformPlant.h
 *
 * 四液压缸共享物理对象与耦合动力学引擎（M03 工业对象层）。
 *   - 严格实现 IPlant 接口（对齐设计报告 V0.1 第 8.3 节）；
 *   - 支持两种物理保真度模式：
 *       1) "reduced"      : V0.1 第 3.1 节单差压降阶模型
 *       2) "dual_chamber" : V0.1 第 3.2 节双腔压力 (pA, pB) + 非对称活塞面积模型
 *   - 支持三自由度刚性承载平台几何约束耦合（升降/俯仰/横滚）与伺服阀死区；
 *   - 采用四阶龙格库塔 (RK4) 细步长积分（maxSubStep <= 0.1ms）；
 *   - 区分输出逐缸跟踪 RMSE (positionRmseAllMm) 与平均位置跟踪 RMSE (positionRmseMeanMm)。
 */

#ifndef TSN_HYD4_PLANT_HYDRAULICPLATFORMPLANT_H_
#define TSN_HYD4_PLANT_HYDRAULICPLATFORMPLANT_H_

#include <omnetpp.h>
#include <array>
#include <string>
#include "../common/Interfaces.h"
#include "../common/StatsHelper.h"
#include "ExternalHilBridge.h"

namespace tsn_hyd4 {

class HydraulicPlatformPlant : public omnetpp::cSimpleModule, public IPlant {
  public:
    static constexpr int NUM_CYLINDERS = 4;

    struct CylinderState {
        double x = 0.0;      // 位移 (m)
        double v = 0.0;      // 速度 (m/s)
        double dp = 0.0;     // 等效差压 (Pa)
        double pA = 0.0;     // 无杆腔压力 (Pa)
        double pB = 0.0;     // 有杆腔压力 (Pa)
        double spool = 0.0;  // 阀芯实际归一化开度 [-1, 1]
        double u = 0.0;      // 下发归一化阀控指令 [-1, 1]
    };

  private:
    std::string modelMode = "reduced";
    double area = 0.003;
    double areaRod = 0.0021;
    double mass = 170.0;
    double beta = 7e8;
    double volume = 0.003;
    double stroke = 0.10;
    double qmax = 0.00024;
    double visc = 4200.0;
    double leak = 2e-12;
    double nominalPs = 1.3e7;
    double minPs = 7.0e6;
    double tankPressure = 0.2e6;
    double spoolTau = 0.025;
    double baseLoad = 1600.0;
    double couplingStiffness = 16000.0;

    bool enableRigid3Dof = false;
    double platformHalfLength = 1.0;
    double platformHalfWidth = 0.8;
    double pitchStiffness = 28000.0;
    double rollStiffness = 24000.0;
    double valveDeadzone = 0.0;

    double loadImbalance = 0.20;
    double faultTime = 4.0;
    double faultEndTime = -1.0;

    double targetPosMm = 60.0;
    double rampStartS = 0.4;
    double rampRateMms = 20.0;

    double maxSubStep = 1e-4;
    omnetpp::simtime_t logPeriod;
    omnetpp::cMessage *logTimer = nullptr;

    // 外部 HIL / FMU 桥接配置（modelMode == "external_hil" 时启用）
    std::string hilHost = "127.0.0.1";
    int hilPort = 19500;
    int hilTimeoutMs = 20;
    ExternalHilBridge hilBridge;

    std::array<CylinderState, NUM_CYLINDERS> cyl;
    double currentPs = 1.3e7;
    omnetpp::simtime_t lastSimTime = 0;

    omnetpp::simsignal_t syncErrorSignal;
    omnetpp::simsignal_t supplyPressureSignal;
    omnetpp::simsignal_t referenceSignal;
    omnetpp::simsignal_t pitchDegSignal;
    omnetpp::simsignal_t rollDegSignal;

    double maxSyncErrorMm = 0.0;
    double endSyncErrorMm = 0.0;
    double maxPitchDeg = 0.0;
    double maxRollDeg = 0.0;
    double sumSqAllErrMm = 0.0;
    double sumSqMeanErrMm = 0.0;
    long logSamples = 0;
    RecoveryTracker recoveryTracker;

  protected:
    virtual void initialize() override;
    virtual void handleMessage(omnetpp::cMessage *msg) override;
    virtual void finish() override;

    void stepReducedRk4(double h, double t);
    void stepDualChamberRk4(double h, double t);
    double effectiveImbalance(double t) const;

  public:
    void advanceTo(omnetpp::simtime_t now);
    void setValveCommand(int idx, double u);
    CylinderState getCylinderState(int idx) const;
    double getSupplyPressurePa() const { return currentPs; }
    double computeReferenceMm(double t) const;
    double getSyncErrorMm() const;

    // ---- IPlant 接口实现 ----
    void advanceTo(double sim_time_s) override { advanceTo(omnetpp::SimTime(sim_time_s)); }
    void setInput(const StateVector& u) override {
        for (int i = 0; i < NUM_CYLINDERS && i < static_cast<int>(u.values.size()); ++i)
            setValveCommand(i, u.values[i]);
    }
    StateVector getState() const override {
        StateVector sv;
        sv.values.reserve(NUM_CYLINDERS * 3 + 2);
        for (int i = 0; i < NUM_CYLINDERS; ++i) {
            sv.values.push_back(cyl[i].x * 1000.0);
            sv.values.push_back(cyl[i].v * 1000.0);
            sv.values.push_back(cyl[i].dp / 1e6);
        }
        sv.values.push_back(currentPs / 1e6);
        sv.values.push_back(getSyncErrorMm());
        return sv;
    }
    std::string getTypeName() const override { return "four_cylinder_hydraulic_" + modelMode; }
};

} // namespace tsn_hyd4

#endif // TSN_HYD4_PLANT_HYDRAULICPLATFORMPLANT_H_
