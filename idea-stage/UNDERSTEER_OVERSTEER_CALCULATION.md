# 转向不足与转向过度的计算方法

**Generated**: 2026-06-04  
**Context**: 车辆 ESP / 智驾 pre-ESP 失稳预测与温和救车控制  
**Formula style**: 所有公式均使用单行 LaTeX

## 1. 基本定义

**转向不足 understeer**：车辆实际转弯能力小于期望转弯能力，表现为车头向弯道外侧推，实际横摆角速度低于期望横摆角速度，通常由前轴轮胎更接近饱和引起。

**转向过度 oversteer**：车辆实际转弯能力大于期望转弯能力，表现为车尾向外甩，实际横摆角速度高于期望横摆角速度，通常由后轴轮胎更接近饱和引起。

在 ESP 中，转向不足/过度通常不是单一变量决定，而是由 yaw-rate error、侧向加速度、轮速、制动压力、sideslip 估计和标定阈值共同判断。

## 2. 符号约定

| 符号                 | 含义                  |
| ------------------ | ------------------- |
| $v_x$              | 车辆纵向速度              |
| $L$                | 轴距，$L = l_f + l_r$  |
| $l_f$              | 质心到前轴距离             |
| $l_r$              | 质心到后轴距离             |
| $m$                | 整车质量                |
| $\delta$           | 前轮转角                |
| $r$                | 实际横摆角速度             |
| $r_{\mathrm{des}}$ | 期望横摆角速度             |
| $e_r$              | 横摆角速度误差             |
| $\kappa$           | 轨迹曲率，$\kappa = 1/R$ |
| $R$                | 稳态转弯半径              |
| $\beta$            | 质心侧偏角               |
| $\dot{\beta}$      | 质心侧偏角变化率            |
| $\alpha_f$         | 前轮侧偏角               |
| $\alpha_r$         | 后轮侧偏角               |
| $C_f$              | 前轴等效侧偏刚度            |
| $C_r$              | 后轴等效侧偏刚度            |
| $K_u$              | 不足转向梯度              |
| $\mu$              | 路面附着系数              |
| $g$                | 重力加速度               |
| $F_x$              | 纵向轮胎力               |
| $F_y$              | 横向轮胎力               |
| $F_z$              | 垂向载荷                |

## 3. 方法一：横摆角速度误差法

这是 ESP/ESC 中最常见、工程上最直接的判断方式。核心思想是先根据车辆速度和前轮转角估计车辆“应该有”的横摆响应，再与实际横摆响应比较。

### 3.1 简化期望横摆角速度

低侧偏、小转角条件下，可以使用运动学近似：$r_{\mathrm{des}} \approx \frac{v_x}{L}\delta$

该公式简单，但高速时会高估车辆可实现的横摆角速度，因为它没有考虑轮胎侧偏刚度、载荷转移和附着极限。

### 3.2 带不足转向梯度的期望横摆角速度

更常见的稳态 bicycle model 形式为：$r_{\mathrm{des}} = \frac{v_x/L}{1 + K_u v_x^2}\delta$

其中 $K_u$ 是不足转向梯度。若 $K_u > 0$，车辆呈不足转向特性；若 $K_u < 0$，车辆呈过度转向特性；若 $K_u = 0$，车辆近似中性转向。

不足转向梯度也可以由线性 bicycle model 的车辆参数计算：$K_u = \frac{m}{L}\left(\frac{l_r}{C_f} - \frac{l_f}{C_r}\right)$

若使用前后轴静态垂向载荷表示，也可写为：$K_g = \frac{F_{zf}}{C_f} - \frac{F_{zr}}{C_r}$

其中 $K_g$ 常以 $\mathrm{rad}/g$ 表示，和 $K_u$ 的关系为：$K_u = \frac{K_g}{g}$

稳态转弯时，前轮转角、曲率和侧向加速度满足：$\delta = L\kappa + K_u a_y$

由于 $a_y = v_x^2\kappa$，也可写为：$\delta = (L + K_u v_x^2)\kappa$

因此若有稳态圆周或准稳态弯道测试数据，可以用单点估计：$K_u = \frac{\delta - L\kappa}{a_y}$

等价地，如果已知转弯半径 $R$，可以写为：$K_u = \frac{\delta - L/R}{v_x^2/R}$

若用多组稳态数据辨识，更稳健的做法是对 $\delta - L\kappa$ 和 $a_y$ 做线性拟合：$\delta_i - L\kappa_i = K_u a_{y,i} + b$

理想情况下截距 $b$ 接近零；若 $b$ 明显不为零，通常说明转角零偏、轮胎参数变化、侧倾/载荷转移或数据没有达到稳态。

### 3.3 附着限制

期望横摆角速度还要受路面附着约束，常用限制为：$|r_{\mathrm{des}}| \leq \frac{\mu g}{v_x}$

因此工程实现中可以使用限幅后的期望值：$r_{\mathrm{ref}} = \mathrm{clip}(r_{\mathrm{des}}, -\frac{\mu g}{v_x}, \frac{\mu g}{v_x})$

### 3.4 横摆角速度误差

横摆角速度误差定义为：$e_r = r - r_{\mathrm{ref}}$

判断逻辑为：$e_r > T_{\mathrm{os}} \Rightarrow \text{oversteer risk}$

判断逻辑为：$e_r < -T_{\mathrm{us}} \Rightarrow \text{understeer risk}$

其中 $T_{\mathrm{os}}$ 和 $T_{\mathrm{us}}$ 是随车速、附着系数、横向加速度和转角变化的标定阈值。

### 3.5 直观解释

如果 $r > r_{\mathrm{ref}}$，说明车辆转得比期望更快，车尾可能有外甩趋势，因此对应转向过度风险。

如果 $r < r_{\mathrm{ref}}$，说明车辆转得比期望更慢，车头可能向弯外推，因此对应转向不足风险。

## 4. 方法二：前后轮侧偏角法

横摆角速度误差法偏 reactive，适合 ESP 触发判断；若要提前发现失稳，应进一步估计前后轴侧偏角。

### 4.1 前轮侧偏角

小角度近似下，前轮侧偏角为：$\alpha_f \approx \delta - \beta - \frac{l_f r}{v_x}$

### 4.2 后轮侧偏角

小角度近似下，后轮侧偏角为：$\alpha_r \approx -\beta + \frac{l_r r}{v_x}$

### 4.3 基于侧偏角的判断

如果前轮侧偏角绝对值明显大于后轮，且前轮接近线性区外或饱和区，可以判断为转向不足风险：$|\alpha_f| - |\alpha_r| > T_{\alpha} \Rightarrow \text{understeer risk}$

如果后轮侧偏角绝对值明显大于前轮，且后轮接近线性区外或饱和区，可以判断为转向过度风险：$|\alpha_r| - |\alpha_f| > T_{\alpha} \Rightarrow \text{oversteer risk}$

### 4.4 注意事项

单独比较 $|\alpha_f|$ 和 $|\alpha_r|$ 还不够严谨，因为前后轮的垂向载荷、轮胎参数和附着条件不同。更可靠的做法是比较前后轴轮胎利用率。

## 5. 方法三：轮胎力利用率法

轮胎力利用率更接近物理失稳原因。它衡量轮胎当前使用的合力是否接近附着极限。

### 5.1 单轮轮胎利用率

单轮轮胎利用率可定义为：$\rho_i = \frac{\sqrt{F_{x,i}^2 + F_{y,i}^2}}{\mu F_{z,i}}$

其中 $i$ 表示某个车轮。若 $\rho_i \rightarrow 1$，说明该轮胎接近附着极限。

### 5.2 前后轴轮胎利用率

前轴平均利用率可定义为：$\rho_f = \frac{1}{2}(\rho_{fl} + \rho_{fr})$

后轴平均利用率可定义为：$\rho_r = \frac{1}{2}(\rho_{rl} + \rho_{rr})$

### 5.3 基于轮胎利用率的判断

前轴更接近饱和时，车辆更可能转向不足：$\rho_f - \rho_r > T_{\rho} \land \rho_f > \rho_{\mathrm{crit}} \Rightarrow \text{understeer risk}$

后轴更接近饱和时，车辆更可能转向过度：$\rho_r - \rho_f > T_{\rho} \land \rho_r > \rho_{\mathrm{crit}} \Rightarrow \text{oversteer risk}$

其中 $\rho_{\mathrm{crit}}$ 可以取 $0.75$ 到 $0.9$ 之间，具体取值应随安全冗余、路面附着估计置信度和车辆平台调整。

## 6. 方法四：结合 sideslip 的风险判断

对 pre-ESP 失稳预测来说，单独使用 yaw-rate error 容易太晚，建议引入 $\beta$ 和 $\dot{\beta}$

### 6.1 转向过度风险特征

转向过度通常伴随后轴侧向力能力不足、车尾外甩和 sideslip 增长。可使用风险特征：$\text{OSRisk} = w_1 \max(0, e_r) + w_2 |\beta| + w_3 \max(0, \dot{\beta}\operatorname{sgn}(\beta)) + w_4 \rho_r$

这里 $\dot{\beta}\operatorname{sgn}(\beta) > 0$ 表示侧偏角绝对值正在增大。

### 6.2 转向不足风险特征

转向不足通常伴随实际横摆响应不足、前轴接近饱和和轨迹外推。可使用风险特征：$\text{USRisk} = w_1 \max(0, -e_r) + w_2 \rho_f + w_3 |e_y| + w_4 |\alpha_f|$

其中 $e_y$ 是相对智驾参考轨迹的横向误差。若没有轨迹信息，可以去掉该项。

## 7. 智驾 pre-ESP 场景下的推荐计算流程

对于智驾控制，不需要围绕驾驶员操控感设计，而应围绕稳定恢复、轨迹退让、乘坐平顺性和执行器温和性设计。

推荐流程如下：

1. 根据智驾规划轨迹或控制指令得到期望曲率 $\kappa_{\mathrm{ref}}$
2. 计算期望横摆角速度：$r_{\mathrm{ref}} = v_x \kappa_{\mathrm{ref}}$
3. 使用车辆模型和传感器估计 $\beta$、$\dot{\beta}$、$\alpha_f$、$\alpha_r$、$\mu$、$\rho_f$、$\rho_r$
4. 计算横摆角速度误差：$e_r = r - r_{\mathrm{ref}}$
5. 计算转向过度风险 $\text{OSRisk}$ 和转向不足风险 $\text{USRisk}$
6. 若风险升高但 ESP 尚未 hard intervention，则进入温和救车控制。
7. 救车控制目标优先级为稳定恢复、轨迹退让、平顺性、执行器温和性。

## 8. 建议的控制触发逻辑

可以定义总风险为：$\text{Risk} = \max(\text{OSRisk}, \text{USRisk})$

温和控制触发条件可定义为：$\text{Risk} > T_{\mathrm{pre}} \land \text{ESPActive} = 0$

ESP 强介入风险条件可定义为：$\text{Risk} > T_{\mathrm{hard}} \lor |\beta| > \beta_{\max} \lor \rho_{\max} > \rho_{\mathrm{hard}}$

通常应满足：$T_{\mathrm{pre}} < T_{\mathrm{hard}}$

## 9. 最小可实现版本

如果当前没有轮胎力和摩擦估计，最小版本可以先使用如下特征：

期望横摆角速度：$r_{\mathrm{ref}} = v_x \kappa_{\mathrm{ref}}$

横摆角速度误差：$e_r = r - r_{\mathrm{ref}}$

前轮侧偏角近似：$\alpha_f \approx \delta - \beta - \frac{l_f r}{v_x}$

后轮侧偏角近似：$\alpha_r \approx -\beta + \frac{l_r r}{v_x}$

转向过度风险：$\text{OSRisk} = w_1 \max(0, e_r) + w_2 |\beta| + w_3 \max(0, |\alpha_r| - |\alpha_f|)$

转向不足风险：$\text{USRisk} = w_1 \max(0, -e_r) + w_2 \max(0, |\alpha_f| - |\alpha_r|) + w_3 |e_y|$

这个版本适合先在 bicycle model、Simulink 或 CarSim 中验证，再逐步加入 $\mu$ 和轮胎力利用率估计。

## 10. 实际车辆信号质量下的可靠性建议

实际车辆信号存在精度限制、噪声、偏置、延迟、时间同步误差和估计误差。用于智驾 pre-ESP 控制时，不建议把所有特征同等对待，而应按信号可靠性分层。

### 10.1 方案可靠性排序

| 方案 | 可靠性 | 说明 |
|---|---|---|
| 横摆角速度误差 $e_r$ | 高 | yaw rate、车速、规划曲率/转角信号通常质量较高，适合作为主判断 |
| 横向加速度残差 $e_{a_y}$ | 高 | IMU 可用性高，但需要处理坡度、侧倾、滤波延迟和安装误差 |
| 轨迹误差 / 曲率跟踪残差 | 高 | 智驾系统有明确参考轨迹，比驾驶员意图估计更直接 |
| sideslip angle $\beta$ | 中 | 通常不能直接测量，需要 observer/EKF，低附着和极限工况误差会变大 |
| 前后轮侧偏角 $\alpha_f,\alpha_r$ | 中 | 依赖 $\beta$，因此会继承 sideslip 估计误差 |
| 轮胎利用率 $\rho_f,\rho_r$ | 中低 | 需要估计 $F_x,F_y,F_z,\mu$，不适合作为唯一硬触发条件 |
| sideslip 变化率 $\dot{\beta}$ | 低 | 微分对噪声敏感，必须滤波或由状态观测器直接输出 |
| 纯学习模型预测 ESP 触发 | 不稳定 | 容易受路面、轮胎、载荷、温度、控制器版本和数据域偏移影响 |

### 10.2 推荐三层判断结构

第一层使用高可靠主判据，判断车辆响应是否偏离智驾期望轨迹。

期望横摆角速度：$r_{\mathrm{ref}} = v_x \kappa_{\mathrm{ref}}$

横摆角速度误差：$e_r = r - r_{\mathrm{ref}}$

期望横向加速度：$a_{y,\mathrm{ref}} = v_x^2 \kappa_{\mathrm{ref}}$

横向加速度残差：$e_{a_y} = a_y - a_{y,\mathrm{ref}}$

第二层使用中可靠风险增强，判断更像转向不足还是转向过度。

前轮侧偏角近似：$\alpha_f \approx \delta - \beta - \frac{l_f r}{v_x}$

后轮侧偏角近似：$\alpha_r \approx -\beta + \frac{l_r r}{v_x}$

第三层使用低可靠但有价值的裕度估计，用来调节控制强度，而不是单独触发控制。

单轮轮胎利用率：$\rho_i = \frac{\sqrt{F_{x,i}^2 + F_{y,i}^2}}{\mu F_{z,i}}$

### 10.3 推荐风险计算

在实际车上，建议让高可靠特征主导风险，低可靠估计量只做加权增强。

可靠主风险：$\text{CoreRisk} = w_1 |e_r| + w_2 |e_{a_y}| + w_3 |e_y|$

转向过度增强项：$\text{OSBoost} = w_4 \max(0, e_r) + w_5 |\beta| + w_6 \max(0, |\alpha_r| - |\alpha_f|)$

转向不足增强项：$\text{USBoost} = w_4 \max(0, -e_r) + w_5 |e_y| + w_6 \max(0, |\alpha_f| - |\alpha_r|)$

总风险可以定义为：$\text{Risk} = \text{CoreRisk} + \max(\text{OSBoost}, \text{USBoost})$

如果需要使用轮胎利用率，建议只作为控制强度调节项：$\lambda_{\rho} = \mathrm{clip}\left(\frac{\rho_{\max} - \rho_0}{1 - \rho_0}, 0, 1\right)$

最终温和控制强度可写为：$u_{\mathrm{mild}} = \lambda_{\rho}\,\mathrm{sat}(K_{\mathrm{risk}}\text{Risk})$

### 10.4 触发防抖与置信度保护

实际部署中不应使用单点阈值直接触发，建议加入时间持续条件：$\text{Trigger} = (\text{Risk} > T_{\mathrm{pre}}) \land (t_{\mathrm{hold}} > T_{\mathrm{hold}}) \land (\text{ESPActive} = 0)$

退出条件应使用滞回阈值：$\text{Release} = \text{Risk} < T_{\mathrm{release}}$

其中通常应满足：$T_{\mathrm{release}} < T_{\mathrm{pre}}$

对低可靠估计量应加入置信度权重：$\text{Risk} = \text{CoreRisk} + c_{\beta}\text{BetaRisk} + c_{\rho}\text{TireRisk}$

其中 $c_{\beta}$ 和 $c_{\rho}$ 应随观测器残差、路面附着估计置信度、车速范围和传感器健康状态动态调整。

### 10.5 工程结论

最可靠的方案不是单独依赖 stability envelope、sideslip 或轮胎利用率，而是以横摆响应残差和轨迹/曲率残差为主干，再叠加 sideslip、侧偏角和轮胎裕度作为风险增强。

推荐主线是：$e_r,e_{a_y},e_y \Rightarrow \text{主触发}$，$\beta,\alpha_f,\alpha_r \Rightarrow \text{失稳类型判断}$，$\mu,\rho_f,\rho_r \Rightarrow \text{控制强度调节}$

## 11. 结论

传统 ESP 常用横摆角速度误差和标定阈值判断转向不足/过度。对智驾 pre-ESP 控制，更推荐把 yaw-rate error、sideslip、前后轮侧偏角和轮胎利用率结合起来，形成连续风险指标。

核心判断可以概括为：

- 转向过度：$r > r_{\mathrm{ref}}$、$|\alpha_r| > |\alpha_f|$、$\rho_r > \rho_f$、$|\beta|$ 继续增大。
- 转向不足：$r < r_{\mathrm{ref}}$、$|\alpha_f| > |\alpha_r|$、$\rho_f > \rho_r$、车辆偏离参考轨迹外侧。
