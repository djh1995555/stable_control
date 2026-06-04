# Query Pack

## Project Direction

车辆 ESP 预介入失稳预测与智驾温和救车控制：在 ESP 硬介入前提前发现接近失稳边界的状态，并用温和但有效的智驾控制把车辆拉回安全包络，减少 ESP 介入次数和强度。

## Top Gaps

G1: 缺少统一、可解释的 pre-ESP 风险距离指标。候选：`Risk-to-ESP` / `Time-to-Envelope-Violation`，融合 `beta`、`r`、`mu`、tire utilization。

G2: 智驾场景下“温和救车”与轨迹/平顺性之间的权衡没有被充分量化。核心指标应包括 ESP hard intervention frequency、intervention severity、path deviation、lateral/longitudinal jerk、控制输入变化率、轮胎力利用率回落速度。

G3: 摩擦估计不确定性没有充分进入 pre-control 策略。需要 robust / chance-constrained envelope。

G4: 学习型预测器缺少与物理稳定边界的连接。建议把学习用于 residual / calibration，而不是黑盒安全控制。

G5: 缺少公开、可复现实验基准来评估“减少 ESP 介入”。

## Paper Clusters

ESC/ESP 基础与法规：NHTSA FMVSS No. 126 / ECE R13H 等定义了 ESC 的验证工况和 yaw-rate/lateral-displacement 类指标，可作为 baseline 和安全边界。

State estimation：sideslip angle、road friction、tire utilization 估计是 pre-ESP 风险预测瓶颈。

Envelope control：phase-plane stability envelope、MPC、CBF 可支撑可解释的短时风险预测和智驾温和救车控制。

Learning-based prediction：适合做 time-to-ESP risk calibration，但需要物理约束避免黑盒安全风险。

## Failed Ideas

None yet.

## Top Papers / Sources

- NHTSA FMVSS No. 126 ESC final rule：定义 ESC 法规测试、yaw-rate 衰减和横向位移验证逻辑。
- Beal & Gerdes, Model Predictive Control for Vehicle Stabilization at the Limits of Handling, IEEE TCST 2013：MPC 稳定包络控制代表工作。
- Beal, Applications of Model Predictive Control to Vehicle Dynamics for Active Safety and Stability, Stanford thesis 2011：active safety / envelope control 系统化资料。
- Vehicle sideslip angle estimation reviews：量产传感器下估计 `beta` 的方法谱系。
- Tire-road friction estimation reviews：低附着和 `mu` 不确定性对稳定边界的影响。

## Active Chains

缺少可靠 sideslip / friction margin -> 风险距离难以提前估计 -> ESP 仍以 hard reactive intervention 为主 -> 机会是物理 envelope + uncertainty-aware predictor + 智驾温和救车控制，必要时允许参考轨迹退让。

## Open Unknowns

执行器优先级未定：驱动扭矩削减、扭矩矢量、单轮制动、主动转向，或多执行器协同。

实验平台未定：bicycle model、CarSim/CarMaker、Simulink、CARLA/BeamNG、真实 CAN 数据。
