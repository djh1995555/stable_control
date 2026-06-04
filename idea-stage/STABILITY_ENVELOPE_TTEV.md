# Stability Envelope 与 Time-to-Envelope-Violation 计算方法

**Generated**: 2026-06-04  
**Context**: 车辆 ESP / 智驾 pre-ESP 失稳预测与温和救车控制  
**Formula style**: 所有公式均使用单行 LaTeX，公式后不加中文句号

## 1. 核心概念

stability envelope 可以理解为车辆仍处于可控稳定状态的安全集合。车辆状态在集合内部时，说明还有稳定裕度；到达集合边界时，说明即将进入高风险状态；越过边界时，说明已经发生 envelope violation。

安全集合可写为：$\mathcal{E}(v_x,\mu,u)=\{x \mid h(x,v_x,\mu,u)>0\}$

其中 $h$ 是 envelope margin。若 $h>0$，表示仍在稳定包络内；若 $h=0$，表示到达边界；若 $h<0$，表示已经越界。

Time-to-Envelope-Violation，简称 TTEV，定义为从当前时刻开始，预测车辆状态第一次到达 envelope boundary 的时间。

TTEV 定义为：$TTEV=\min\{t \geq 0 \mid h(x(t),v_x(t),\mu(t),u(t)) \leq 0\}$

如果预测时域内没有越界，则可记为：$TTEV=+\infty$

工程实现中也可以写成：$TTEV>H$

其中 $H$ 是预测时域。

## 2. 符号约定

| 符号 | 含义 |
|---|---|
| $x$ | 车辆状态 |
| $v_x$ | 纵向车速 |
| $\mu$ | 路面附着系数 |
| $u$ | 控制输入 |
| $h$ | stability envelope margin |
| $H$ | 预测时域 |
| $\Delta t$ | 离散预测步长 |
| $\beta$ | 质心侧偏角 |
| $\dot{\beta}$ | 质心侧偏角变化率 |
| $r$ | 横摆角速度 |
| $a_y$ | 侧向加速度 |
| $\delta$ | 前轮转角 |
| $\alpha_f$ | 前轮侧偏角 |
| $\alpha_r$ | 后轮侧偏角 |
| $l_f$ | 质心到前轴距离 |
| $l_r$ | 质心到后轴距离 |
| $m$ | 整车质量 |
| $I_z$ | 横摆转动惯量 |
| $F_{yf}$ | 前轴横向力 |
| $F_{yr}$ | 后轴横向力 |
| $F_{zf}$ | 前轴垂向载荷 |
| $F_{zr}$ | 后轴垂向载荷 |
| $C_f$ | 前轴等效侧偏刚度 |
| $C_r$ | 后轴等效侧偏刚度 |
| $\eta$ | 安全系数 |

## 3. 推荐方案：基于侧偏角、横摆和横向加速度的 envelope

对实际车辆信号质量而言，第一版不建议直接使用噪声较敏感的 $\beta-\dot{\beta}$ phase plane 作为唯一 envelope。更可靠的方式是用前后轮侧偏角、横摆角速度和横向加速度共同定义 envelope。

### 3.1 前后轮侧偏角

前轮侧偏角近似为：$\alpha_f \approx \delta - \beta - \frac{l_f r}{v_x}$

后轮侧偏角近似为：$\alpha_r \approx -\beta + \frac{l_r r}{v_x}$

### 3.2 前后轴侧偏角边界

线性轮胎近似下，前轴侧偏角安全边界可以定义为：$\alpha_{f,\lim}=\eta\frac{\mu F_{zf}}{C_f}$

线性轮胎近似下，后轴侧偏角安全边界可以定义为：$\alpha_{r,\lim}=\eta\frac{\mu F_{zr}}{C_r}$

其中 $\eta$ 是安全系数，第一版可取范围为 $0.7\sim0.85$

如果有轮胎模型或实车轮胎数据，应优先使用轮胎横向力曲线对应的峰值侧偏角或保守侧偏角，而不是只用线性近似。

### 3.3 前后轴侧偏角 margin

前轴侧偏角 margin 定义为：$h_f=1-\frac{|\alpha_f|}{\alpha_{f,\lim}}$

后轴侧偏角 margin 定义为：$h_r=1-\frac{|\alpha_r|}{\alpha_{r,\lim}}$

若 $h_f$ 越接近 $0$，说明前轴越接近侧向力极限，转向不足风险越高。

若 $h_r$ 越接近 $0$，说明后轴越接近侧向力极限，转向过度风险越高。

### 3.4 横摆角速度边界

横摆角速度安全边界可定义为：$r_{\lim}=\eta\frac{\mu g}{\max(v_x,v_{\min})}$

横摆角速度 margin 定义为：$h_{\mathrm{yaw}}=1-\frac{|r|}{r_{\lim}}$

### 3.5 横向加速度边界

横向加速度安全边界可定义为：$a_{y,\lim}=\eta\mu g$

横向加速度 margin 定义为：$h_{ay}=1-\frac{|a_y|}{a_{y,\lim}}$

### 3.6 综合 envelope margin

综合 envelope margin 可定义为：$h=\min(h_f,h_r,h_{\mathrm{yaw}},h_{ay})$

判断逻辑为：$h>0 \Rightarrow \text{inside envelope}$

判断逻辑为：$h=0 \Rightarrow \text{on envelope boundary}$

判断逻辑为：$h<0 \Rightarrow \text{envelope violation}$

该方案的优点是对实车更稳：主要依赖 yaw rate、steering、speed、lateral acceleration 和估计的 $\beta$，不直接依赖高噪声的 $\dot{\beta}$ 估计。

## 4. Phase-plane stability envelope

经典车辆稳定性研究中常使用 $\beta-\dot{\beta}$ phase plane 或 $\beta-r$ phase plane。它的优点是可解释性强，缺点是 $\dot{\beta}$ 在实车上容易受噪声影响。

### 4.1 sideslip rate 计算

可由侧向加速度和横摆角速度近似得到：$\dot{\beta}\approx\frac{a_y}{v_x}-r$

该公式在低速和强噪声下需要谨慎使用，通常需要滤波、低速保护和时间同步。

### 4.2 基于上下边界函数的 phase-plane envelope

定义 phase-plane 状态：$z=[\beta,\dot{\beta}]^T$

稳定区域可由上下边界描述：$\dot{\beta}_{low}(\beta;v_x,\mu)\leq\dot{\beta}\leq\dot{\beta}_{up}(\beta;v_x,\mu)$

上边界 margin 定义为：$h_{up}=\dot{\beta}_{up}(\beta)-\dot{\beta}$

下边界 margin 定义为：$h_{low}=\dot{\beta}-\dot{\beta}_{low}(\beta)$

sideslip 边界 margin 定义为：$h_{\beta}=\beta_{\lim}-|\beta|$

phase-plane 综合 margin 定义为：$h_{\mathrm{phase}}=\min(h_{up},h_{low},h_{\beta})$

### 4.3 基于多面体边界的 phase-plane envelope

若将稳定区域拟合成多条线性边界，可以写为：$A_jz\leq b_j$

第 $j$ 条边界的有符号距离为：$h_j=\frac{b_j-A_jz}{\|A_j\|}$

多面体 envelope margin 定义为：$h_{\mathrm{poly}}=\min_j h_j$

若 $h_{\mathrm{poly}}>0$，表示状态在多面体稳定区域内；若 $h_{\mathrm{poly}}\leq0$，表示到达或越过稳定边界。

## 5. 基于短时预测的 TTEV 计算

最稳妥的 TTEV 计算方式是短时 rollout：从当前状态出发，用车辆模型预测未来状态，并在每个预测步计算 envelope margin。

### 5.1 预测状态

第一版推荐使用状态：$x_k=[\beta_k,r_k]^T$

也可以扩展为：$x_k=[\beta_k,r_k,v_{x,k},a_{y,k}]^T$

### 5.2 状态方程

sideslip 动力学可写为：$\dot{\beta}=\frac{F_{yf}+F_{yr}}{m v_x}-r$

横摆动力学可写为：$\dot{r}=\frac{l_fF_{yf}-l_rF_{yr}+M_z}{I_z}$

其中 $M_z$ 是智驾温和救车控制产生的附加横摆力矩。

### 5.3 轮胎力近似

前轴横向力可近似为：$F_{yf}=\mathrm{sat}(C_f\alpha_f,-\mu F_{zf},\mu F_{zf})$

后轴横向力可近似为：$F_{yr}=\mathrm{sat}(C_r\alpha_r,-\mu F_{zr},\mu F_{zr})$

### 5.4 离散预测

离散预测可写为：$x_{k+1}=x_k+\Delta t f(x_k,u_k,\mu_k)$

每一步计算 envelope margin：$h_k=h(x_k,v_{x,k},\mu_k,u_k)$

### 5.5 TTEV 定义

离散 TTEV 定义为：$TTEV=\min\{k\Delta t\mid h_k\leq0\}$

如果预测时域内没有出现 $h_k\leq0$，则定义为：$TTEV=+\infty$

工程实现中可写为：$TTEV>H$

### 5.6 越界时刻插值

如果第 $k-1$ 步尚未越界，第 $k$ 步已经越界，可用线性插值提升时间精度。

插值形式为：$TTEV\approx(k-1)\Delta t+\Delta t\frac{h_{k-1}}{h_{k-1}-h_k}$

## 6. 快速近似 TTEV

如果不做模型 rollout，也可以用 envelope margin 的下降速度做快速近似。该方法计算量低，但对噪声更敏感。

margin 下降速度可近似为：$\dot{h}\approx\frac{h(t)-h(t-\Delta t)}{\Delta t}$

若 $\dot{h}<0$，快速 TTEV 可写为：$TTEV\approx\frac{h}{-\dot{h}}$

若 $\dot{h}\geq0$，可认为暂时不会越界：$TTEV=+\infty$

多约束情况下，每个约束可单独计算：$TTEV_j\approx\frac{h_j}{-\dot{h}_j}$

总 TTEV 取最小值：$TTEV=\min_jTTEV_j$

实际使用时应对 $h$ 和 $\dot{h}$ 做滤波，并加入持续时间条件，避免噪声导致 TTEV 抖动。

## 7. 考虑信号噪声和估计不确定性的保守 margin

实车上 $\beta$、$\mu$、轮胎力和垂向载荷都有估计误差。直接使用点估计 margin 容易过度乐观，因此建议使用保守 margin。

若 envelope margin 估计为 $\hat{h}$，标准差为 $\sigma_h$，保守 margin 可定义为：$h_{\mathrm{safe}}=\hat{h}-z_{\sigma}\sigma_h$

若取 $z_{\sigma}=2$，可以理解为约 95% 置信保护。

TTEV 也应基于保守 margin 计算：$TTEV_{\mathrm{safe}}=\min\{k\Delta t\mid h_{\mathrm{safe},k}\leq0\}$

当 $\mu$ 估计置信度低时，应降低 envelope 边界或增大安全系数。一个简单写法是：$\mu_{\mathrm{safe}}=\hat{\mu}-z_{\sigma}\sigma_{\mu}$

然后用 $\mu_{\mathrm{safe}}$ 计算 $\alpha_{f,\lim}$、$\alpha_{r,\lim}$、$r_{\lim}$ 和 $a_{y,\lim}$ 等边界。

## 8. 推荐触发逻辑

pre-ESP 温和救车不建议只看单一条件，推荐同时要求 TTEV 短、margin 小、ESP 尚未激活，并加入时间持续条件。

触发逻辑可写为：$\text{Trigger}=(TTEV_{\mathrm{safe}}<T_{\mathrm{pre}})\land(h_{\mathrm{safe}}<h_{\mathrm{pre}})\land(t_{\mathrm{hold}}>T_{\mathrm{hold}})\land(\text{ESPActive}=0)$

退出逻辑可写为：$\text{Release}=(h_{\mathrm{safe}}>h_{\mathrm{release}})\land(TTEV_{\mathrm{safe}}>T_{\mathrm{release}})$

为避免抖动，通常应满足：$h_{\mathrm{release}}>h_{\mathrm{pre}}$

也应满足：$T_{\mathrm{release}}>T_{\mathrm{pre}}$

## 9. 推荐落地流程

第一版建议使用如下流程：

1. 输入 $v_x$、$r$、$a_y$、$\delta$、$\beta$、$\mu$、智驾参考曲率 $\kappa_{\mathrm{ref}}$
2. 计算 $\alpha_f$ 和 $\alpha_r$
3. 计算 $\alpha_{f,\lim}$、$\alpha_{r,\lim}$、$r_{\lim}$、$a_{y,\lim}$
4. 计算 $h_f$、$h_r$、$h_{\mathrm{yaw}}$、$h_{ay}$
5. 计算综合 margin：$h=\min(h_f,h_r,h_{\mathrm{yaw}},h_{ay})$
6. 用短时 bicycle model rollout 预测未来 $h_k$
7. 计算 $TTEV=\min\{k\Delta t\mid h_k\leq0\}$
8. 若有不确定性估计，则使用 $h_{\mathrm{safe}}$ 和 $TTEV_{\mathrm{safe}}$
9. 当触发条件满足时进入温和救车控制

## 10. 结论

对智驾 pre-ESP 控制，推荐优先使用基于前后轴侧偏角、横摆角速度和横向加速度的 envelope：$h=\min(h_f,h_r,h_{\mathrm{yaw}},h_{ay})$

TTEV 推荐通过短时预测计算：$TTEV=\min\{k\Delta t\mid h_k\leq0\}$

如果信号噪声较大，应使用保守 margin：$h_{\mathrm{safe}}=\hat{h}-z_{\sigma}\sigma_h$

第一版工程实现应避免过度依赖 $\dot{\beta}$ 或纯学习模型，而应以可解释的物理 envelope 和短时预测为主。

## 11. 参考论文与阅读顺序

### 11.1 必读主线

1. Beal, C. E., and Gerdes, J. C. **Model Predictive Control for Vehicle Stabilization at the Limits of Handling**. IEEE Transactions on Control Systems Technology, 2013. https://digitalcommons.bucknell.edu/fac_journ/690/

   这是 vehicle stability envelope + MPC 控制的核心参考。重点看如何用状态边界排除 unstable dynamics，以及如何把 envelope constraint 放入预测控制器。

2. Brown, M., Funke, J., Erlien, S., and Gerdes, J. C. **Safe Driving Envelopes for Path Tracking in Autonomous Vehicles**. Control Engineering Practice, 2017. https://ddl.stanford.edu/sites/g/files/sbiybj25996/files/media/file/brown_safe_driving_envelopes_2016_0.pdf

   这篇最贴近智驾控制场景。重点看 autonomous path tracking 如何在必要时偏离 nominal path，从而避免 spin-out 或碰撞。

3. Bobier, C. G. **A Phase Portrait Approach to Vehicle Stabilization and Envelope Control**. Stanford thesis, 2012. https://ddl.stanford.edu/sites/g/files/sbiybj25996/files/media/file/2012_thesis_bobier_a_phase_portrait_approach_to_vehicle_stabilization_and_envelope_control_0.pdf

   适合作为 phase portrait / envelope control 的系统背景。重点看 slip angle envelope、$\beta-\dot{\beta}$ phase plane、$\beta-r$ phase plane 和 saddle point。

4. Bobier-Tiu, C. G., Beal, C. E., Kegelman, J. C., Hanks, J., and Gerdes, J. C. **Vehicle control synthesis using phase portraits of planar dynamics**. Vehicle System Dynamics, 2019. https://ddl.stanford.edu/publications/journal/vehicle-control-synthesis-using-phase-portraits-planar-dynamics

   重点看如何从 $\beta-r$ phase portrait、stable operation boundary 和 state derivative isoclines 推导控制策略。

### 11.2 Phase-plane / dynamic boundary 方向

5. Inagaki, S., Kushiro, I., and Yamamoto, M. **Analysis on Vehicle Stability in Critical Cornering Using Phase-Plane Method**. AVEC, 1994. https://trid.trb.org/View/494461

   经典 phase-plane stability boundary 源头之一，适合理解 $\beta-\dot{\beta}$ 方法如何判断 critical cornering 稳定性。

6. Lin, F., et al. **Path tracking of autonomous vehicle with consideration of vehicle stability in sideslip angle phase plane**. Proceedings of the Institution of Mechanical Engineers, Part D, 2023. https://journals.sagepub.com/doi/10.1177/09544070221083728

   现代智驾路径跟踪论文，把 sideslip phase-plane stability judgement、MPC path tracking 和 torque distribution 结合。

7. Li, Y., et al. **Vehicle Lateral Control Based on Dynamic Boundary of Phase Plane Based on Tire Characteristics**. Electronics, 2023. https://www.mdpi.com/2079-9292/12/24/5012

   重点看 dynamic boundary：前轮转角、车速、附着系数和轮胎特性如何影响稳定区域边界。

8. Tang, X., et al. **Mechanism Analysis and Control of Lateral Instability of 4WID Vehicle Based on Phase Plane Analysis Considering Front Wheel Angle**. Actuators, 2023. https://www.mdpi.com/2076-0825/12/3/121

   适合参考四轮独立驱动和 direct yaw moment control 场景下的 phase-plane boundary 设计。

### 11.3 实现补充

9. Beal, C. E. **Applications of Model Predictive Control to Vehicle Dynamics for Active Safety and Stability**. Stanford thesis, 2011. https://ddl.stanford.edu/publications/thesis/applications-model-predictive-control-vehicle-dynamics-active-safety-and

   适合作为 active safety / MPC / envelope control 的系统化资料。

10. Hsu, Y. H. J., Laws, S. M., and Gerdes, J. C. **Estimation of Tire Slip Angle and Friction Limits Using Steering Torque**. IEEE Transactions on Control Systems Technology, 2010. https://dblp.org/rec/journals/tcst/HsuLG10

   对计算 $\alpha_{\lim}$、friction margin 和 tire utilization 很有帮助。

11. Erlien, S. M., Fujita, S., and Gerdes, J. C. **Shared Steering Control Using Safe Envelopes for Obstacle Avoidance and Vehicle Stability**. IEEE Transactions on Intelligent Transportation Systems, 2016. https://cir.nii.ac.jp/crid/1360013267045267072

   可参考 safe envelope 如何同时服务 obstacle avoidance 和 vehicle stability。

### 11.4 建议阅读顺序

建议先读 Brown 2017，再读 Beal & Gerdes 2013，然后读 Bobier 2012 和 Bobier-Tiu 2019，最后根据实现需要读 Lin 2023、Li 2023、Tang 2023 和 Hsu 2010。
