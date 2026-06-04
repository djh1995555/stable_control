# Gap Map

## G1: pre-ESP 风险距离缺少统一、可解释指标

现有 ESC/ESP 多以 yaw-rate error、lateral acceleration、sideslip 估计和稳定阈值组合触发。机会是定义 `Risk-to-ESP` 或 `Time-to-Envelope-Violation`，用短时预测把 `beta`、`r`、`mu`、tire utilization 组合成连续风险分数。

## G2: 智驾场景下“温和救车”与轨迹/平顺性之间的权衡没有被充分量化

很多稳定控制工作关注极限工况下是否避免 spin-out，却较少针对智驾控制定义“温和救车”的评价体系。机会是将目标从“更强纠偏”改成“稳定恢复 + 轨迹退让 + 温和执行”，用 ESP hard intervention frequency、intervention severity、path deviation、lateral/longitudinal jerk、控制输入变化率和轮胎力利用率回落速度衡量。

## G3: 摩擦估计不确定性没有充分进入 pre-control 策略

低附着路面下提前介入最有价值，但 `mu` 估计不确定。机会是 robust / chance-constrained envelope，在 `mu` 置信区间下计算风险，而不是只用点估计。

## G4: 学习型预测器缺少与物理稳定边界的连接

纯黑盒预测 ESP 是否触发会遇到可解释性、泛化和安全验证问题。机会是让学习模型预测 envelope 参数、residual dynamics 或 risk calibration，稳定判据仍由物理模型给出。

## G5: 缺少公开、可复现实验基准来评估“减少 ESP 介入”

实车 ESP 标定数据通常不可公开。机会是构建仿真工况套件并统一指标：sine-with-dwell、fishhook、double lane change、split-mu braking、低附着弯道、紧急避障。
