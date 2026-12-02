# DM6248 永磁同步关节电机的位置伺服

如果第一次打开 Simulink，先从总图认出参考、控制器和电机三部分。读 §2–4 时跟一次“力矩请求 → 电流指令 → 电压 → 实际电流 → 开发力矩”。读 §5–7 时跟一次“净力矩 → 加速度 → 速度 → 位置反馈”。§8–11 再看 PID、超螺旋和实测曲线。各模块可双击看参数，在模型资源管理器的 Model Workspace 查变量。公式下方的表和截图按实际信号方向排列。需要快速搭建时，可先复制该子系统中的模块类型，再逐条用表中的输入、输出和单位核对。

## 按演示 PPT 阅读和复现

本教程采用当前《电机学项目演示》的讲解顺序。每组先交代要解决的物理问题，再推公式、看模块和截图，最后核对波形。第 28–32 页介绍滑模，之后接演示与验收。

| PPT 页码 | 展示的信号和问题 | README 对应部分 |
| --- | --- | --- |
| 1–5 | 研究对象、为什么在电脑里复现关节、仿真与实机各做什么 | §1 |
| 6–9 | 模型参数、开发力矩与电流的换算 | §2 |
| 10–13 | 电流 PI 增益、平均逆变器和 dq 电压预算 | §3 |
| 14–15 | 电压如何变成电流，再变成力矩 | §4 |
| 16–17 | 基础机械轴系的推导和 Simulink 接线 | §5.1 |
| 18–21 | 实机为什么需要优化、怎样辨识、当前机械框图 | §5.2–5.5 |
| 22 | 固定转速、堵转与空载工况 | §6 |
| 23–24 | 参考轨迹、两个 Encoder、共同力矩输出链 | §7、§10 |
| 25–27 | PID 控制律及其线性近似 | §8 |
| 28–32 | 超螺旋、积分门控、速度滤波 | §9–10 |
| 33 及后续演示 | 实机与仿真对照 | §11–12 |

## 1. 对象、接口与总框图

对象为 24 V DM-J6248P-2EC 减速关节，主控为 DM-MC-Board01 V2.0 上的 STM32C593RET6。项目先搭建电机、逆变器和输出轴等效模型，再用实机 CAN 回传辨识机械参数，最后在同一电机与参考轨迹下比较 PID 和超螺旋滑模。

| 模型或入口 | 内容 |
| --- | --- |
| [工况模型](model/DM6248_Operating_Points.slx) | 力矩阶跃、测试负载及电压、电流、速度、扭矩和位置 Scope |
| [完成版位置闭环](model/DM6248_PID_SMC.slx) | 参考轨迹、PID、超螺旋滑模、执行限制及同一电机本体 |
| [演示脚本](run_dm6248.m) | 分别运行两套控制器，自动生成仿真或仿真—实机对照 |

![当前闭环总框图](readme-images/control-overview.png)

外环输入是输出轴角度参考 $\theta^\ast$ 和速度参考 $\omega^\ast$，输出是关节轴侧力矩请求 $T^\ast$。电气支路把力矩请求变成目标电流，轴系把电机产生的力矩变成速度和位置，再反馈给外环。实机由 CAN1 传输 MIT 指令和状态，UART1 供电脑编排与采集。

## 2. PMSM 参数与力矩转电流模块

电机机械角为 $\theta_m=G\theta$，电角为 $\theta_e=p\theta_m$。速比 $G$ 表示电机轴转速比输出轴快多少，极对数 $p$ 表示机械转一圈有多少个电角周期。因此 $\omega_e=pG\omega$。以转子磁链方向为 d 轴，垂直方向为 q 轴。Park 变换使平衡正弦电流在同步旋转坐标系下成为容易控制的分量。

| 模型参数 | 数值 | 来源与用途 |
| --- | ---: | --- |
| $R$、$L$ | 0.141067 Ω、73.7311 µH | 电机回读，按等效相电阻及 $L_d=L_q=L$ 使用 |
| $\psi_f$ | 0.00366524 Wb | 永磁磁链回读 |
| $p$、$G$ | 14、48 | 极对数、减速比 |
| $\eta$ | 0.8 | 恒定传动效率假设 |
| $V_\mathrm{dc}$、$f_\mathrm{bw}$ | 24 V、300 Hz | 母线假设与仿真电流环设计带宽 |
| $I_\mathrm{max}$ | 11.3 A | V2 演示中采用的 q 轴电流限值 |

对幅值不变的 dq 变换，电气瞬时功率为 $\frac32(u_di_d+u_qi_q)$。磁链 $\psi_d=L_di_d+\psi_f$、$\psi_q=L_qi_q$，旋转耦合的功率项是 $\frac32\omega_e(\psi_di_q-\psi_qi_d)$。令它等于 $T_m\omega_m$，得到

$$
T_m=\frac32p[\psi_f i_q+(L_d-L_q)i_di_q].
$$

取 $i_d\approx0$，按减速器输出功率 $T_\mathrm{dev}\omega=\eta T_m\omega_m$ 近似，得

$$
T_\mathrm{dev}=K_\mathrm{out}i_q,\quad
K_\mathrm{out}=\frac32p\psi_fG\eta\approx2.956\ \mathrm{N\,m/A},\quad
i_q^\ast=\operatorname{clip}(T^\ast/K_\mathrm{out},-I_\mathrm{max},I_\mathrm{max}).
$$

| 框图模块 | 输入 → 输出 | 实现 |
| --- | --- | --- |
| Torque request | 时间 → $T^\ast$ | 工况模型默认用 Step，终值由 plateauTorque 设置 |
| TorqueToIq | N·m → A | Gain 取 1/Ktout |
| CurrentLimit | 未限幅电流 → $i_q^\ast$ | Saturation 上下限取 ±currentCeiling |
| OutputTorque | $i_q$ → $T_\mathrm{dev}$ | Gain 取 Ktout |

![工况模型及力矩输入](readme-images/operating-points.png)

30 N·m 的请求对应约 10.15 A。$T_\mathrm{dev}$ 是模型用于驱动轴系的力矩。轴端可用力矩还受机械阻力、加速和电压预算影响。[MathWorks PMSM dq0 模型](https://www.mathworks.com/help/simscape-electrical/ref/pmsmdq0.html)

### 先认清三个轴和两种角度

输出轴是你肉眼看到的关节。电机转子经减速器带动它，输出轴转一圈时，转子约转 48 圈。电角还要乘 14，因为转子机械转一圈，定子看到 14 个完整的磁场周期。以输出轴 40 rpm 为例，转子是 1920 rpm，电角频率为 448 Hz。这个 448 Hz 描述磁链旋转，下面的 300 Hz 描述调节电流误差的速度。

三相电流可看成平面上一起旋转的电流矢量。Clarke 变换把三相投影成固定的 $\alpha,\beta$ 两轴。Park 变换再将这两轴转到转子上。在幅值不变约定下，平衡三相可写成

$$
\begin{bmatrix}i_\alpha\\i_\beta\end{bmatrix}
=\frac23
\begin{bmatrix}1&-1/2&-1/2\\0&\sqrt3/2&-\sqrt3/2\end{bmatrix}
\begin{bmatrix}i_a\\i_b\\i_c\end{bmatrix},\qquad
i_d+j i_q=e^{-j\theta_e}(i_\alpha+j i_\beta).
$$

想象固定相机看一支绕圆心转动的箭头，固定坐标的两个投影一直变化。若相机跟着转子一起转，在稳态同步时两个投影可以保持常数，这就是 dq 里可以对近似常值的电流使用 PI 的原因。加速、换向或调节力矩时，投影仍会变化。$i_d$ 改变 d 轴磁链，在弱磁区有用，且在 $L_d\ne L_q$ 时也参与磁阻转矩。本项目选择 $i_d\approx0$，用一个 $L$ 描述两轴。

力矩公式的直觉是磁场转得越快，同样的电流搬运的机械功率越大。把 dq 电压方程分别乘对应电流，再乘 $3/2$，可分成铜耗 $\frac32R(i_d^2+i_q^2)$、磁场储能变化和旋转耦合功率。旋转耦合功率除以转子机械速度，电角速度中的 $p$ 就留下来形成力矩系数。用参数逐步算，$1.5\times14\times0.00366524=0.07697$ N·m/A，这是**转子侧**。再乘 $48\times0.8$ 得到**关节侧**的 2.956 N·m/A。Simulink 先除以它形成电流请求，再用实际电流乘它求轴侧开发力矩，两次换算中间隔着能限幅、也有动态的电流环。

### 2.2 在 Simulink 里观察 Clarke、Park 和三相电流

工况模型顶层的 **Clarke Park observation** 和位置闭环模型顶层的 **Clarke Park Transfrom** 都是观测子系统。下图来自位置闭环模型。从 **PMSM q axis and gearbox** 的实际电流 $i_q$ 分一条线，再从 **Output shaft mechanics** 的实际角度 $\theta$ 分一条线。原来的电流 PI 仍然从原信号取反馈。打开新子系统，可以从右侧两个 Scope 分别看三相电流和 dq 还原。

![Clarke 和 Park 观测子系统的实际接线](readme-images/clarke-park-observation.png)

| 进入子系统后按线走 | 为什么这样接 |
| --- | --- |
| **Id A zero / Iq A** | 本模型假设 $i_d=0$，所以用 Constant 给 0。$i_q$ 来自电机积分器，包含电流响应与限幅对它的影响。 |
| **Output angle rad → Pole pairs times ratio** | 用 Gain 的 pp·gr 将输出轴角乘 14×48，得到电角度 $\theta_e$。这里采用仿真初始零位的相位约定。 |
| **Cos theta e / Sin theta e** | 用 Trigonometric Function 取正余弦，将同一组角度信号提供给正反两个 Park。 |
| **Inverse Park → Inverse Clarke** | 把模型已有的 dq 电流旋回定子坐标，再生成三相电流。**Phase currents A** 依次显示 a、b、c 三相。 |
| **Clarke → Park → DQ current check A** | 把刚生成的三相再还原。Scope 三路顺序是还原 $i_d$、还原 $i_q$、原始 $i_q$。后两条在理想算术下应该重合。 |
| **Check dq closure** | 用 Sum 算「还原 $i_q$ 减原始 $i_q$」。位置闭环模型用 **Iq closure error A** Scope 直接显示差值，工况模型可以在该线上添加观察点。 |

#### 怎样用基础模块搭出来

设 $c=\cos\theta_e$、$s_\theta=\sin\theta_e$。**Inverse Park** 用四个 Product 和两个 Sum 来算 $i_\alpha=ci_d-s_\theta i_q$ 与 $i_\beta=s_\theta i_d+ci_q$。**Park** 做反向旋转，用 $i_d=ci_\alpha+s_\theta i_\beta$ 与 $i_q=ci_\beta-s_\theta i_\alpha$。两组系数的正负号成对出现。把两组式子连起来，交叉项抵消，只剩 $c^2+s_\theta^2=1$，这就是还原的原因。

![Inverse Park 内部的基础模块](readme-images/inverse-park.png)

**Inverse Clarke** 用 Mux 把 $i_\alpha,i_\beta$ 组为向量，让矩阵 Gain 一次生成三相，再用 Demux 拆线。正向 **Clarke** 用同样的 Mux、Gain、Demux 结构。这里是幅值不变约定，且假设三相平衡。

$$
\begin{bmatrix} i_a\\i_b\\i_c \end{bmatrix}
=\begin{bmatrix}1&0\\-\tfrac12&\tfrac{\sqrt3}{2}\\-\tfrac12&-\tfrac{\sqrt3}{2}\end{bmatrix}
\begin{bmatrix}i_\alpha\\i_\beta\end{bmatrix},
\qquad
\begin{bmatrix}i_\alpha\\i_\beta\end{bmatrix}
=\begin{bmatrix}
\tfrac23&-\tfrac13&-\tfrac13\\0&\tfrac1{\sqrt3}&-\tfrac1{\sqrt3}
\end{bmatrix}
\begin{bmatrix}i_a\\i_b\\i_c\end{bmatrix}.
$$

#### 怎样在两个模型里观察

1. 打开工况模型，选择固定转速并让电流达到稳态。打开 **Phase currents A**，运行后放大到毫秒级。若使用 40 rpm，电频率是 448 Hz，约每 2.23 ms 重复一圈。全程缩在几秒钟的横轴里会看成一束密线。
2. 打开 **DQ current check A**。原信号和还原信号应叠在一起，$i_d$ 应接近零。可以在堵转工况再观察一次。若角度不转，三相比例保持不变，随阶跃一起改变，这是合理的。
3. 在 PID／滑模模型执行同样的观察。换向和加速使电角度变化速度改变，三相波形的周期也会变。此支路只解释现有等效 dq 模型的电流，不会产生 PWM 纹波，也不参与力矩或位置计算。
4. 如需在另一个模型复用，复制整个子系统，两个输入依次接现有 $i_q$ [A] 和**连续的输出轴角度** [rad]，并在 Model Workspace 中定义 pp 和 gr，或将对应 Gain 改成该模型的极对数乘减速比。电角速度 [rad/s] 与 Park 需要的电角度 [rad] 单位不同。

## 3. 电流 PI 与平均逆变器模块

dq 电压由电阻、磁链变化与坐标旋转耦合组成。根据 $\mathbf u=R\mathbf i+\dot{\boldsymbol\psi}+\omega_e[-\psi_q,\psi_d]^\mathsf T$ 得

$$
u_d=Ri_d+L_d\dot i_d-\omega_eL_qi_q,\qquad
u_q=Ri_q+L_q\dot i_q+\omega_e(L_di_d+\psi_f).
$$

取 $i_d=\dot i_d=0$，有 $u_d=-L\omega_e i_q$、$L\dot i_q=u_q-Ri_q-e_b$，其中 $e_b=\omega_e\psi_f$。反电势前馈足够准确且电压未碰限时，$v=u_q-e_b$ 到 $i_q$ 的对象为 $1/(Ls+R)$。这里传递函数的 $s$ 是拉普拉斯变量。PI 取

$$
C(s)=K_{pi}+K_{ii}/s,\quad K_{ii}/K_{pi}=R/L,
\quad K_{pi}=L\omega_c,\quad K_{ii}=R\omega_c,\quad
\omega_c=2\pi f_\mathrm{bw}.
$$

零点抵消电气极点后，开环为 $\omega_c/s$，单位负反馈闭环为 $\omega_c/(s+\omega_c)$。300 Hz 给出 $K_{pi}\approx0.139$ V/A、$K_{ii}\approx265.9$ V/(A·s)，理想时间常数约 0.53 ms。

逆变器在模型中用平均电压预算 $u_d^2+u_q^2\le V_\mathrm{dc}^2/3$，24 V 对应约 13.86 V 的矢量幅值。已分给 d 轴的交叉耦合电压会压缩 q 轴余量。

$$
u_q^\ast=K_{pi}(i_q^\ast-i_q)+x_i+e_b,\qquad
\dot x_i=K_{ii}(i_q^\ast-i_q),\quad
u_{q,\max}=\sqrt{\max(0,V_\mathrm{dc}^2/3-u_d^2)}.
$$

| 框图模块 | 信号与设置 |
| --- | --- |
| CurrentError | 实际电流接负端、目标电流接正端 |
| CurrentP / CurrentIinput / CurrentIntegrator | 分别乘 L·2π·ibw、R·2π·ibw 并积分，形成比例与积分电压 |
| VoltageCommand | 比例电压、积分电压、反电势前馈相加 |
| ElectricalSpeed / CrossVoltage / UdDemand | 乘 pp·gr，乘 $i_q$，乘 $-L$，得 $u_d$ |
| UdSquared / QBudget / NonnegativeBudget / QVoltageBound | 平方、扣减、电压平方下限为零、Sqrt 得正电压上限 |
| NegativeBound / VoltageLimit | 生成负下限并对 $u_q^\ast$ 做动态饱和 |

![电流 PI 与电压限制框图](readme-images/current-pi-and-inverter.png)

电流积分器的状态限于 ±Vdc，即 ±24 V。逆变器的动态输出限幅作用于最终电压。电压达到预算后，理想 300 Hz 电流闭环推导不再适用。

### 从电感的时域方程推到传递函数

先把反电势从 q 轴电压里扣出，令 $v=u_q-e_b$。电阻消耗 $Ri$ 伏，剩下的压在电感上，于是 $L\dot i+Ri=v$。给一阶跃 $V_0$ 时，从零电流起步，初始斜率为 $V_0/L$。电流升高后，$Ri$ 增大，留给电感的伏数减少。最终斜率为零，电流停在 $V_0/R$。令 $i_\infty=V_0/R$，将微分方程改写为 $\frac{d}{dt}(i-i_\infty)=-\frac RL(i-i_\infty)$，分离变量并带入初值，得到

$$
i(t)=i_\infty+[i(0)-i_\infty]e^{-tR/L}.
$$

因此 $L/R=0.523$ ms 是这个 RL 支路自身的时间常数。$L$ 越大，电流越难迅速改变。$R$ 越大，电流终值越小，也更快接近这个较小的终值。

拉氏变换给每个信号乘一个指数权重，然后对时间积分。用 $s_L$ 表示变换变量，以免和第 9 节滑模面信号 $s$ 混淆。$s_L=\sigma_L+j\Omega$ 时，指数实部控制衰减权重，虚部对应振荡频率。对工程里常见的有界信号，在收敛范围内，

$$
F(s_L)=\int_0^\infty f(t)e^{-s_Lt}\,dt,\qquad
\mathcal L\{\dot f\}=[f(t)e^{-s_Lt}]_0^\infty+s_LF=s_LF-f(0^-).
$$

分部积分留下了起始值。于是 $(Ls_L+R)I=V+Li(0^-)$. 零初值时，输入到输出的传递函数才写成 $G(s_L)=I/V=1/(Ls_L+R)$。初始电流非零时，另加 $Li(0^-)/(Ls_L+R)$ 就能算它的衰减。也可以用阶跃检查 $V(s_L)=V_0/s_L$，部分分式给出

$$
I(s_L)=\frac{V_0}{R}\left(\frac{1}{s_L}-\frac{1}{s_L+R/L}\right).
$$

两项分别对应常值和衰减指数，回到上面的时域解。这里的极点 $-R/L$ 是决定衰减快慢的根。Simulink 的 **ElectricalDynamics → Iq** 直接做原微分方程，使用 Gain $1/L$ 和积分模块，因此还能接入动态反电势与逆变器限幅。

### PI 为什么有 $1/s_L$，增益又为什么是 $L\omega_c$ 和 $R\omega_c$

令电流误差 $e_i=i_q^\ast-i_q$。比例项看这一刻的电流差，积分项记住之前欠了多少电流。状态 $x_i$ 本身已经是伏，输入 $K_{ii}e_i$ 是 V/s。由 $\dot x_i=K_{ii}e_i$ 得 $X_i=(K_{ii}E_i+x_i(0^-))/s_L$。在零初值、输出未限幅时，一个 PI 控制器就是

$$
\frac{U_{\mathrm{PI}}}{E_i}
=K_{pi}+\frac{K_{ii}}{s_L}
=K_{pi}\frac{s_L+K_{ii}/K_{pi}}{s_L}.
$$

先确定闭环长什么样，再反过来选增益。电机电气支路有一个极点 $-R/L$，PI 有一个零点 $-K_{ii}/K_{pi}$。让两个数相等，串联后的代数式剩下一个积分环节。再令其系数为设计角频率 $\omega_c$。

$$
GC=\frac{K_{pi}}{Ls_L},\quad
K_{pi}=L\omega_c,\quad K_{ii}=R\omega_c,\quad
I=GC(I^\ast-I)\ \Longrightarrow\ I/I^\ast=\frac{GC}{1+GC}=\frac{\omega_c}{s_L+\omega_c}.
$$

$f_\mathrm{bw}=300$ Hz 给出 $\omega_c=1884.96$ rad/s。理想闭环在 0.531 ms 到达目标的约 63.2%，在 1.59 ms 到约 95%。对于 1 A 的瞬时欠跟踪，**CurrentP** 立即加约 0.139 V，**CurrentIinput** 给积分器约 265.9 V/s。若误差假设维持 1 ms，积分电压会再增加约 0.266 V。实际电流一旦跟上，误差就变小，积分增长也随之减慢。

还可以用未约消时的式子判断依赖条件。

$$
\frac{I}{I^\ast}=\frac{K_{pi}s_L+K_{ii}}
{Ls_L^2+(R+K_{pi})s_L+K_{ii}}.
$$

电阻随温度升高、反电势补偿偏差或数字时延都会改变实际响应。电压打满后，输出电压进入非线性区，积分状态夹紧与逆变器输出限幅各自生效。$\omega_c$ 是这套等效电流 PI 的设计参数，台架只验证了关节外环。

### 反电势与 d 轴电压预算为什么同时存在

固定坐标中的磁链可写成 $e^{j\theta_e}(\psi_d+j\psi_q)$。对它求导并旋回 dq 坐标，得到 $\dot\psi_d+j\dot\psi_q+j\omega_e(\psi_d+j\psi_q)$。最后一项的实部是 $-\omega_e\psi_q$，虚部是 $+\omega_e\psi_d$，对应 d、q 两轴的旋转耦合。即便 $i_d=0$，有速度且有 $i_q$ 时也需要 d 轴电压来维持这一电流条件。

平均逆变器用空间矢量六边形的内切圆近似全角度可用电压。有效矢量幅值是 $2V_\mathrm{dc}/3$，乘 $\cos30^\circ$ 得 $V_\mathrm{dc}/\sqrt3$。把 dq 看成直角三角形，先从总电压的平方里扣 $u_d^2$，剩余项开方就是 q 轴电压预算。按 24 V、40 rpm、10.15 A 算，$u_d\approx-2.11$ V、$e_b\approx10.32$ V、稳态 $u_q\approx11.75$ V，q 轴预算约 13.70 V。用 Simulink 沿 **UdDemand → UdSquared → QBudget → NonnegativeBudget → QVoltageBound** 逐个看值，再确认 **VoltageLimit** 的 up 和 lo 分别接正、负预算。开方输出的单位从 V² 变回 V。

## 4. PMSM 电气对象与输出驱动力矩模块

q 轴在当前模型下相当于有反电势源的 RL 支路。先由实际逆变器电压扣掉电阻压降、反电势，余量加到电感上。

$$
e_b=pG\psi_f\omega,\qquad
v_L=u_q-Ri_q-e_b,\qquad
\dot i_q=v_L/L,\qquad
i_q(t)=i_q(0)+\int_0^t\dot i_q\,d\tau .
$$

| 框图模块 | 输入 → 输出 | 实现 |
| --- | --- | --- |
| BackEMF | $\omega$ → $e_b$ | Gain 取 pp·gr·flux，约 2.463 V/(rad/s) |
| ResistiveDrop | $i_q$ → $Ri_q$ | Gain 取 R |
| InductorVoltage | 三路电压 → $v_L$ | $u_q$ 为正，另两路为负 |
| ElectricalDynamics / Iq | V → A/s → A | Gain 取 1/L，接连续积分器 |
| OutputTorque | $\ i_q$ → $T_\mathrm{dev}$ | Gain 取 Ktout，送入机械支路 |

![V2 PMSM 电气对象框图](readme-images/pmsm-electrical-model.png)

加速时反电势升高，同一母线下维持目标电流更难。这里用 q 轴动态和 d 轴电压预算表达这一效应，模型范围是平均电气响应。

### 4.2 逐块核对电气反馈

| 模块 | 为什么这样接 |
| --- | --- |
| **BackEMF** | 输入是输出轴速度，乘 $pG\psi_f$ 转成电压。正向旋转产生的反电势从 $u_q$ 中扣掉，若速度为负，反电势也换符号。 |
| **ResistiveDrop** | 电流每增加 1 A，铜阻压降增加约 0.141 V。把 **Iq** 的输出接回此处，否则模型会少掉最基本的电气负反馈。 |
| **InductorVoltage → ElectricalDynamics** | 三路先求差，得到电感真实承受的电压，然后乘 $1/L$。以 1 V 的电感电压为例，当前参数给约 $1.356\times10^4$ A/s 的变化率。 |
| **Iq** | Integrator 把 A/s 累计为 A。电流不能因为一个电压台阶立即跳变，积分器正是这条物理约束。 |
| **OutputTorque** | 使用实际电流，而电流请求只用于 PI 前面的目标。若打满电压导致电流跟不上，轴侧力矩会如实降低。 |

与它配套的电流调节支路可分两条看。第一条 **TorqueToIq → CurrentLimit → CurrentError**，先定目标，再减真实电流。然后并走比例与积分，在 **VoltageCommand** 加上反电势以抵消 **InductorVoltage** 中这项扣除。第二条 **ElectricalSpeed → CrossVoltage → UdDemand** 计算承担 d 轴交叉耦合的电压。**VoltageBudget** 提供总平方预算，**UdSquared** 生成已经占用的平方量，**QBudget** 计算余量，**NonnegativeBudget** 保证开方有定义，**QVoltageBound** 才开方，**NegativeBound** 生成对称负边界。最后 **VoltageLimit** 以这两个动态边界限制命令。若平方预算减成负数，q 轴允许输出收至零，此时模型已经到它的电压边界。可以在开方两端同时看 Scope，输入以 V² 表示，输出才是 V。

## 5. 输出轴机械模型与实测修正模块

### 5.1 基础轴系｜从开发力矩到速度和位置

上一节的 $T_\mathrm{dev}$ 是电机经减速器折算到输出轴的开发力矩。只有扣除阻力和外载之后，剩余的力矩才用来改变转速。先把电机和减速器等效成输出侧的一根刚性轴，用转动版的牛顿第二定律建模。约定正向驱动力矩为正，$T_\mathrm{load}$ 表示按求和器负端约定输入的外载力矩。

减速器速比 $G$ 给出电机轴速度 $\omega_m=G\omega$。用同一份转子动能折算惯量，再用同一份黏性耗散功率折算阻力系数。

$$
\tfrac12J_m(G\omega)^2=\tfrac12J_\mathrm{out}\omega^2
\ \Rightarrow\ J_\mathrm{out}=G^2J_m,\qquad
B_m(G\omega)^2=B_\mathrm{out}\omega^2
\ \Rightarrow\ B_\mathrm{out}=G^2 B_m.
$$

若另有已知输出侧惯量，应直接加到 $J_\mathrm{out}$。这里的 $G^2$ 来自惯量和阻力的轴侧折算，传动效率已在上一节的开发力矩中处理。基础模型选初始等效惯量 0.170761 kg·m²，线性黏性系数约 1.14807 N·m·s/rad。自由轴的方程是

$$
T_\mathrm{net}=T_\mathrm{dev}-B_\mathrm{out}\omega-T_\mathrm{load},\quad
\dot\omega=\frac{T_\mathrm{net}}{J_\mathrm{out}},\quad
\omega(t)=\omega(0)+\int_0^t\dot\omega\,d\tau,\quad
\theta(t)=\theta(0)+\int_0^t\omega\,d\tau .
$$

| 基础模块 | 输入 → 输出 | 在 Simulink 中怎么搭 |
| --- | --- | --- |
| Friction | $\omega$ [rad/s] → $B_\mathrm{out}\omega$ [N·m] | 用 Gain，初始值 1.14807，输入接 Speed 的输出 |
| NetTorque | 三路力矩 → $T_\mathrm{net}$ [N·m] | 用 Sum，驱动力矩接正端，阻力和外载接负端 |
| MechanicalDynamics | $T_\mathrm{net}$ → $\dot\omega$ [rad/s²] | 用 Gain，初始自由轴取 $1/0.170761\approx5.856$ |
| Speed / Position | $\dot\omega$ → $\omega$ → $\theta$ [rad] | 串联两个 Integrator，第一块的输出还要分支反馈给 Friction |

~~~mermaid
flowchart LR
  T["开发力矩"] -->|正端| A["NetTorque"]
  L["外载力矩"] -->|负端| A
  A --> B["MechanicalDynamics　1/J"]
  B --> C["Speed　积分"]
  C --> D["Position　积分"]
  C --> E["Friction　B"]
  E -->|负端| A
~~~

这个基础框图显示了阻尼如何从速度反馈回来。从静止起步时 $B_\mathrm{out}\omega=0$。如果施加 1 N·m 的净力矩，初始加速度约为 5.856 rad/s²。速度上升后黏性阻力增加，加速度逐渐变小。当三项力矩刚好平衡，速度保持常数、位置曲线继续呈直线增长。工况模型用 freeShaft 区分自由轴与固定转速。固定转速时取 0，使加速度归零，Speed 初值取 $\mathrm{fixtureRpm}\cdot\pi/30$。

### 5.2 实机回放｜为什么基础轴系需要优化

基础模型预测自由轴只要净力矩非零就会开始加速。实机缓慢拉升力矩时，轴可以在小力矩下保持不动，越过门槛才脱离。早期 +1 rad 定位试验在保持段记录到实机停驻，后来加了固定门槛的中间模型仍出现约 0.134 rad/s 的蠕滑。滑动阻力 $0.80+1.25|\omega|$ 在驻留力矩约 0.967 N·m 时有一个非零速度平衡点，模型滑到这个速度就进不了近零速判定窗。另有同一角区从不同方向落位的记录，显示脱离门槛会随运动历史变化。这些现象决定了后续应分别处理惯量、停驻和运动阻力。

回放给模型和实机同一 CAN 力矩序列，以实测首帧速度为初值并对齐时间。恒速时 $\alpha\approx0$，很难从力矩平衡约束惯量。台架改用相近速度处的加速与撤力滑行作配对，短时间内近似认为两段阻力相同，联立可得


$$
J\alpha_\mathrm{acc}=T_\mathrm{acc}-T_f,\quad
J\alpha_\mathrm{coast}=T_\mathrm{coast}-T_f,\quad
J\simeq\frac{T_\mathrm{acc}-T_\mathrm{coast}}
               {\alpha_\mathrm{acc}-\alpha_\mathrm{coast}} .
$$

辨识得到自由轴等效惯量 0.28 kg·m²。若 CAN 力矩比例未经独立标定，这个值应按该力矩口径理解。

### 5.3 实测优化后的结构与实现

现行自由轴使用 $J_\mathrm{actual}=0.28$ kg·m²。**Friction** 的自由轴分支可等价写成连续分段函数：

$$
T_v(\omega)=0.65\omega+0.60\,\operatorname{clip}(\omega,-0.6,0.6).
$$

低速斜率是 1.25，高速增量斜率是 0.65，单位均为 N·m·s/rad。斜率切换点是 0.6 rad/s。固定转速工况的黏性支路走 $B_\mathrm{actual}\omega$。轴系先形成候选净力矩

$$
T_0=T_\mathrm{dev}-T_v-T_\mathrm{load}.
$$

近零速且 $-\tau_-<T_0<\tau_+$ 时，起动约束令其输出为零，其他时候传递 $T_0$。正向阈值由 Relay 根据先前速度方向在两级间切换，速度越过 +0.05 rad/s 时，正向阈值置为 1.08 N·m，低于 −0.05 rad/s 时回到 1.00 N·m，中间保持上一状态。反向阈值为 −0.88 N·m，近零速限值为 0.005 rad/s。之后再扣除连续化动摩擦：

$$
T_c=\tau_\mathrm{run}\operatorname{clip}(\omega/\omega_\mathrm{smooth},-1,1),\qquad
\dot\omega=\frac{\mathrm{freeShaft}}{J_\mathrm{actual}}(T_\mathrm{gate}-T_c),\qquad
\dot\theta=\omega .
$$

| 框图模块                                                                     | 输入 → 输出                          | 实现                                                  |
| ------------------------------------------------------------------------ | -------------------------------- | --------------------------------------------------- |
| Friction                                                                 | $\omega$ → $T_v$                 | 自由轴分段黏性，固定工况用 Bactual                               |
| NetTorque                                                                | 驱动、黏性和负载 → $T_0$                 | 按实际位置接入，符号是驱动正、其余负                                  |
| Asymmetric startup constraint                                            | $T_0,\omega$ → $T_\mathrm{gate}$ | 比较近零速、正负门槛，按方向状态选正阈值，Switch 选择零或 $T_0$              |
| Normalize Friction Speed / Limit Friction Ratio / Moving Friction Torque | $\omega$ → $T_c$                 | Gain 取 1/0.002，±1 饱和后乘 $\tau_\mathrm{run}=0.80$ N·m |
| Subtract Moving Friction                                                 | $T_\mathrm{gate},T_c$ → 加速用力矩    | 正端接约束输出，负端接动摩擦                                      |
| MechanicalDynamics / Speed / Position                                    | N·m → rad/s² → rad/s → rad       | 自由轴 1/0.28 ≈ 3.571，连续积分两次                           |

![V2 机械轴系框图](readme-images/output-shaft-mechanics.png)

![V2 近零速约束框图](readme-images/startup-constraint.png)

零速且模型判定卡住时，$T_c=0$，角加速度为零。低速判定区仍保留连续动摩擦支路，模型的逻辑约束针对加速用力矩。现有结构可复现停驻与一部分再起动行为。它对真实预滑和齿隙采用等效简化。固定转速时 freeShaft 为 0，初始速度由 fixtureRpm·π/30 给定。

### 5.4 改动前后怎么对照

| 观察到的现象 | 对旧结构的诊断 | V2 中读哪个模块 |
| --- | --- | --- |
| 同一速度处，加力和撤力的斜率相差明显 | 先用配对斜率辨识 $J$，再把 $J\alpha$ 从力矩里扣掉估算阻力 | MechanicalDynamics 取自由轴 $1/J_\mathrm{actual}$，从约 5.856 改为 3.571 |
| 从静止慢慢升力矩，轴先停住，超过一定值才移动。相近角度从不同方向靠近，触发也会变 | 纯黏性阻力在 $\omega=0$ 时为零，任何小力矩都会产生加速度。固定常数阈值也只能覆盖部分起动情况 | Asymmetric startup constraint 用速度窗、方向记忆与正负门槛选择通行或置零 |
| 轴已转动后，阻力表现随速度变，零速附近也需要避免符号来回跳 | 运动支路需要区分分段速度阻力和方向相反的动摩擦 | Friction 的自由轴分段与 Normalize → Limit → Moving Friction Torque 分别产生两项 |

举个只为解释计算的例子。若同一速度点上加力与撤力相差 1.40 N·m，对应加速度之差为 5.0 rad/s²，则 $J=1.40/5=0.28$ kg·m²。相同净力矩 1 N·m 下，初始惯量估计得到 5.86 rad/s²，现值给出 3.57 rad/s²。第一次只改惯量与阻力的辨识回放，四条 b 组速度 RMSE 的平均值由 0.0407 降到 0.0147 rad/s。这组数用于说明第一轮参数修正，后续 V2 的停驻结构与闭环表现用各自的记录评价。

读 V2 框图时可以手算三个状态。静止时 $T_0=+0.9$ N·m，在两个正向阈值下都会被拦住，动摩擦也为零。静止时给 $+1.04$ N·m，上一次明显速度为正时门槛是 1.08，仍可停驻。上一次明显速度为负时，门槛为 1.00，允许脱离。轴已以 $+0.2$ rad/s 运动时，速度超出 0.005 窗口，约束直接传递力矩，同时扣掉 $T_v=0.25$ 和 $T_c=0.80$ N·m。这里的速度窗用于起动判别，进入窗口本身不会清零两个积分器。CAN 记录曾显示相近条件下有的试次回锁、有的持续蠕滑，所以 V2 用有效门槛近似这段现象，并以终版轨迹验证其预测精度。

### 5.5 按逻辑块核对起动约束

**Abs speed → Near zero speed** 只检查速度大小，用于限定静止附近的判别范围。**Positive threshold by last motion** 用 Relay 保存上一次明显运动方向。**Above negative threshold** 和 **Below positive threshold** 检查净力矩是否落入可停驻范围。三者由 **Hold shaft** 取逻辑 AND，只有全部满足时，**Torque when released** 才选择 **Zero acceleration torque**。运动摩擦在约束模块之后扣除。**Normalize Friction Speed** 先把 $\omega$ 除以 0.002 rad/s 得到无量纲比值，**Limit Friction Ratio** 夹在 ±1，**Moving Friction Torque** 再乘 0.80 N·m。这样零速附近能平滑换符号，超过平滑窗时摩擦幅值接近常数。排查时依次观察速度窗、方向记忆、三个比较结果与净力矩，即可分清轴是被门控拦住，还是已经释放但剩余加速力矩很小。

## 6. 工作点、曲线和设计余量模块

恒速点的平均加速度为零，外轴对负载可用力矩等于开发力矩扣掉损耗。电气功率预算可分别用 $I_\mathrm{max}-|i_q|$ 和 $V_\mathrm{dc}/\sqrt3-\sqrt{u_d^2+u_q^2}$ 评价。

| 工况        | 用模型观察             | 解释                                                                   |
| --------- | ----------------- | -------------------------------------------------------------------- |
| 固定 40 rpm | 外轴力矩、dq 电压和 $i_q$ | $40$ rpm 对应 $4.189$ rad/s。30 N·m 外轴目标对应约 125.66 W，电机还需提供阻力损耗         |
| 堵转        | 角速度接近零，观察电流和力矩    | 反电势趋零，稳态 $u_q\approx Ri_q$。若指定开发力矩 97 N·m，则理论目标约 32.82 A，属于单独的峰值电流工况 |
| 空载        | 速度、角度、电压          | 外负载为零。稳定时仍需开发力矩克服阻力，速度可能受反电势和母线预算约束                                  |

![工况 Scope 的信号入口](readme-images/operating-points.png)

当前 PPT 第 22 页给出工况分类。早期演示曾给出 28.59 N·m、52.51 rpm 等定量结果。这些数值和当时的阻力设定绑定。以现行固定 40 rpm 模型的黏性支路估值，仅此项损耗即为 $1.25\times4.189\approx5.24$ N·m。做最终额定和极限结论时按当前模型条件重新测算，并单列热与持续时间限制。

### 在 Simulink 里把额定、堵转和空载分开看

打开工况模型后，在 Model Explorer 选 Model Workspace。先看 freeShaft 确定你在模拟测功机锁定速度还是自由轴，确认 fixtureRpm（固定速度）、plateauTorque（阶跃后的开发力矩请求）和 currentCeiling（此工况的电流上限），再同时观察速度、力矩和 dq 电压。Scope 中的角度要配合转速理解，恒速时 $\theta(t)=\theta_0+\omega t$，因此角度曲线一直爬升属于正常现象。堵转时位置和转速恒定，力矩、电流仍可上升。空载自由轴的电压与反电势会随着加速改变。

以固定 40 rpm、开发力矩 30 N·m 为例，平衡时若只扣除当前黏性支路，轴端等效余量约 $30-5.24=24.76$ N·m。若要用同样假设在该速度向外提供 30 N·m，则要求开发约 35.24 N·m，也就是约 11.92 A。比 11.3 A 多约 0.62 A。这个算例只验证设置和口径是否一致，额定结论还需要核对额定电流的定义、热工况和真实测功条件。97 N·m 则属于独立峰值工况，不能把电流限制改高后就据此宣称硬件可连续输出该力矩。

## 7. 位置参考与反馈模块

V2 参考依次为正转 90°、反转回零、正向整圈，各 5 秒。每段使用半余弦平滑起停。设该段起点 $t_i$、位移 $\Delta\theta_i$、时长 $T_i$，并令 $u_i=\operatorname{clip}((t-t_i)/T_i,0,1)$，则

$$
\theta^\ast=\sum_i\frac{\Delta\theta_i}{2}\bigl(1-\cos(\pi u_i)\bigr),\qquad
\omega^\ast=\sum_i\frac{\pi\Delta\theta_i}{2T_i}\sin(\pi u_i).
$$

| 框图模块 | 实现 |
| --- | --- |
| Time / Move 1–3 | 数字时钟经偏置和限幅，Gain 生成相位，Cos 与 Sin 分别构造位置和速度 |
| Position sum / Speed sum | 三段分别叠加，出线为位置与速度参考 |
| Position encoder / Speed encoder | 1 ms 采样、编码量化，形成反馈 |
| Position error / Speed error | $e=\theta^\ast-\theta$，$e_\omega=\omega^\ast-\omega$ |
| Multiport Switch | 模式 1 为 PID，模式 2 为滑模 |

![三段参考发生器](readme-images/reference-trajectory.png)

5 秒整圈的参考速度峰值为 $\pi^2/5 \approx 1.974$ rad/s，其余两段约 0.493 rad/s。实机把回读角展开后以每段运行的启动角为基准对齐。

### 为什么参考速度来自 Sin 支路

对该段位置求导时，常数 1 消失，$-\cos$ 求导变成正弦，时间归一化又带来 $1/T_i$。再求一次导数，段内加速度为 $\Delta\theta_i\pi^2\cos(\pi u_i)/(2T_i^2)$。以同样 5 s 把位移从 90° 提到 360°，所需峰值速度和加速度都变成四倍，峰值加速度从约 0.310 变成 1.240 rad/s²。段边界速度为零，加速度可跳变，因此整圈开头的停驻释放和力矩建立比小角度段更值得看。Scope 里同时看 $\theta^\ast$、$\omega^\ast$ 与实际输出，区分参考本身的变化和电机追踪迟滞。

### 点开 Position control，先读共同的参考和反馈

| 模块 | 这一块为什么存在 |
| --- | --- |
| **Time → Segment time → Segment interval** | 取当前时间减该段开始时间，再用 Saturation 卡在 $[0,T]$。未开始时固定在 0，完成后固定在 $T$，三段就能各算各的。 |
| **Phase → Cosine → Invert cosine → One minus cosine → Half displacement** | 角度从 0 走到 $\pi$。把余弦取反再加 1，得到从 0 到 2 的曲线。乘位移的一半，正好走到该段目标。反向段直接使用负位移。 |
| **Phase → Sine → Velocity scale** | 按上一节的导数公式算速度。两端的正弦为零，所以进入、离开一段时都能平滑停下。 |
| **Position sum / Speed sum** | 已完成的位移要保留，所以角度求和；已完成段的速度回到零，速度也可直接求和。 |
| **Sample 1ms / Scale to codes / Round code / Angle per code** | 把连续角度变成控制器每 1 ms 看到的离散值。先以码为单位计数，再取整，然后乘每码角度还原成 rad。真实编码器的分辨率有限。 |
| **Speed encoder** | 类似地模拟速度反馈的分辨率。它还用 **Offset to unsigned / Remove offset** 模拟线协议以无符号码表示有正有负的量。 |
| **Position error / Speed error / SMC speed error** | 都求参考减反馈。顶层 **Position error** 的图标是 '-+'，因为实际角走负端，参考角走正端。PID 用编码后的测速，滑模用低通后的测速。 |
| **Controller mode / Select controller** | 模式 1 取 PID，模式 2 取滑模，两个控制器共用后面的力矩执行链。 |

图里同叫“速度”的线有三种。电机的物理速度进入编码器，编码后速度进入 PID 与滑模滤波器，滤波后速度只进入 **SMC speed error**。读 Scope 或设置观测点前，先确认你看的到底是哪一条。

### 第 24 页补充｜两个 Encoder 具体在模拟什么

在 **Position control** 子系统里，机械模型输出连续的角度和速度。板端控制器每拍看到的是有限分辨率的反馈，所以这两个子系统先用 **Sample 1ms**（Zero-Order Hold）每 1 ms 取样，再执行缩放、舍入和还原。采样决定**多久看一次**，量化决定**一次能分辨多小的变化**。1 ms 是仿真的反馈更新周期，电脑实机日志约每 10 ms 记录一次。

| 模块 | 按实际框图往右看 | 输出步距 |
| --- | --- | --- |
| **Position encoder** | **Sample 1ms → Scale to codes → Round code → Angle per code**。把连续展开的输出轴角按比例换成码格数，取整后再换回 rad。 | $\Delta_\theta=25.132/65535\approx0.0003835$ rad，约 $0.022^\circ$ |
| **Speed encoder** | **Sample 1ms → Protocol range → Offset to unsigned → Scale to codes → Round code → Units per code → Remove offset**。把 ±20 rad/s 映射进 12 位无符号码，再换回带符号的速度。 | $\Delta_\omega=40/4095\approx0.00977$ rad/s |

因此位置块等效为 $\theta_q[k]=\Delta_\theta\operatorname{round}(\theta[k]/\Delta_\theta)$。它保留展开后的角度，模型没有在这里把角度折回某个区间。实机驱动收到的是协议角度字段，STM32 解码后再做角度展开。速度块先将输入夹在 ±20 rad/s，然后计算 $n_\omega=\operatorname{round}((\omega_\mathrm{clip}+20)/\Delta_\omega)$，最后得到 $\omega_q=n_\omega\Delta_\omega-20$。速度块的 ±20 是**协议表示范围**，与板端 3 rad/s 的演示保护是两个量。

读图时，**Position encoder** 的输出要进入两种控制器的位置误差。**Speed encoder** 的输出分别送往 PID 的速度误差计算和滑模的 **SMC speed low pass**。这样第 32 页谈速度低通时，就能指回第 24 页说清楚台阶从哪里来。两个 encoder 子系统模拟的是反馈采样与量化，单凭这两块无需在 PPT 上推断实机内部磁编码器如何分工。

![Position encoder 的位置采样与量化](readme-images/position-encoder.png)

![Speed encoder 的速度采样、编码和解码](readme-images/speed-encoder.png)

**第 24 页怎么加。** 在现有反馈箭头下放两行小字，写「输出轴角度／速度 → 1 ms 采样 → 角度约 0.022°／速度约 0.00977 rad/s 量化」。若截 **Position control**，只圈左侧两个 Encoder 和通往误差求和器的线。

## 8. PID 位置控制模块

### 8.1 从常见的串级 PID 讲起

平时说电机“双环”，可能指位置—速度，也可能指速度—电流。这里按最容易和第 24 页混淆的**位置—速度串级**来比较。如果再数仿真电气对象内部的电流 PI，传统方案可以数成位置、速度、电流三层。

| 跟着信号走 | 常见位置—速度串级 | 本项目的直接力矩型位置 PID |
| --- | --- | --- |
| 第一步 | 外位置环将位置误差换算为速度给定 | 参考发生器同时提供位置 $\theta^\ast$ 和速度 $\omega^\ast$ |
| 第二步 | 速度内环求外环给定与测速之差 | 位置误差与速度误差分别送入 P/I 和 D 支路 |
| 第三步 | 速度 PI 根据速度误差生成力矩或电流请求 | 三项求和直接生成关节侧力矩请求 |
| 记忆的是谁 | 典型速度 PI 积分的是速度误差 | **Bounded position integral** 积分的是位置误差 |
| 到电机的接口 | 视架构输出力矩或电流 | STM32 通过 MIT 帧的 $t_\mathrm{ff}$ 发力矩，增益字段置零。仿真中的电流 PI 对应执行层 |

把两种结构都写出来，就能看懂它们为什么图形不同。设位置外环用 P，允许叠加参考轨迹速度前馈，速度内环用 PI。在没有限幅的情况下，

$$
\omega_\mathrm{cmd}=\omega^\ast+k_\theta e,\qquad
e_v=\omega_\mathrm{cmd}-\omega=e_\omega+k_\theta e,\qquad
T_\mathrm{cascade}=K_{pv}e_v+K_{iv}\int e_v\,dt .
$$

第一式里的 $k_\theta e$ 可以理解为“为了把落下的距离追上，还需要额外跑多快”。本模型没有这一条内部速度给定。它的 **Reference speed** 来自半余弦位置轨迹的导数，因此即使轴落后了 3°，参考速度本身也不会因这 3° 改变。

如果速度内环只用 P，把式子展开：

$$
T_\mathrm{cascade,P}=K_{pv}k_\theta e+K_{pv}e_\omega.
$$

这与直接 PD 有相同的代数形式。举例，用 $K_{pv}=8$ N·m·s/rad 和 $k_\theta=15/8=1.875$ s⁻¹，展开后正好是 $15e+8e_\omega$。参考和实际都停下而位置落后 3° 时，串级外环要求再跑 $1.875\times0.05236\approx0.0982$ rad/s，速度 P 换算为约 0.785 N·m。直接 PD 的位置 P 也给约 0.785 N·m。若加入速度 PI，积分的是 $e_\omega+k_\theta e$，不是本工程的 $\int e\,dt$。在理想连续、无限幅且 $e_\omega=\dot e$ 时，展开积分还会出现 $K_{iv}[e(t)-e(0)]$。实际速度限幅、不同采样周期或各自的积分门控，都会使两种实现的内部状态和响应表现不同。

打开 **Position control → PID** 可以亲自验证。若图中真有位置—速度串级，应能指出“由位置误差生成的速度给定”以及“速度 PI 积分器”各在哪。当前 **Position P** 和 **Velocity D** 的输出单位都已经是 N·m，直接接 **PID torque** 的两个加法端。**Bounded position integral** 输入是 rad，积分状态是 rad·s，乘 **Position I** 后接第三端。这里仍有速度反馈和执行层电流环，结构名称用“直接力矩型位置 PID”更准确。

采用位置误差的比例、积分和速度误差反馈。因 $\dot e=\dot\theta^\ast-\dot\theta=e_\omega$，可以用参考速度与测速直接构成微分项。若把力矩到位置的低频对象简化为 $1/(Js^2+Bs)$，忽略积分时闭环特征式近似为 $Js^2+(B+K_d)s+K_p$，所以速度反馈增加阻尼。

$$
T_\mathrm{PID}=K_pe+K_de_\omega+K_iI_k,\qquad
I_{k+1}=
\begin{cases}
\operatorname{clip}(I_k+T_s e_k,-0.5,0.5),
& \lvert T_{\mathrm{PID},k}\rvert<T_\max\ \text{或}\ T_{\mathrm{PID},k}e_k<0,\\
I_k,&\text{其余情况}.
\end{cases}
$$

| 框图模块                      | 实现                                                                |
| ------------------------- | ----------------------------------------------------------------- |
| Position P                | Gain 15 N·m/rad                                                   |
| Velocity D                | Gain 8 N·m·s/rad                                                  |
| Bounded position integral | Unit Delay 读取上一拍状态。若 $\lvert T_\mathrm{PID}\rvert<T_\max$ 或 $T_\mathrm{PID}e<0$，则更新并限幅，否则保持原状态。 |
| Position I                | Gain 0.5 N·m/(rad·s)                                              |
| PID torque                | Sum 把三项相加，送公共执行限制                                                 |

![V2 PID 控制器](readme-images/position-pid.png)

积分限幅使本支路最多补 0.25 N·m，静摩擦较大时仍可能留下位置误差。PID 是最终对照组。它使用采样后的速度反馈。

### 从误差和轴动力学理解三个增益

设参考刚到顶点，目标速度约零，轴比目标少走 3°，并且也已接近静止。比例项提供 $15(3\pi/180)\approx0.785$ N·m，D 项接近零，积分顶多再补 0.25 N·m。若轴还继续朝目标高速转，$e_\omega<0$，D 项先减小正力矩。两者解释了位置越差越用力、接近停点前先收力。积分的任务是累积长期误差，所以即使误差只有很小的一点，时间足够长也可补偿。不过这个项目特意限住积分量，保持时仍可能有几度误差。

在线性近似里，零初值下 $T=(Js_L^2+Bs_L)\theta$。令 $T=(K_p+K_ds_L+K_i/s_L)(\theta^\ast-\theta)$ 后把所有含 $\theta$ 的项收在左边，再乘 $s_L$，得到闭环分母 $Js_L^3+(B+K_d)s_L^2+K_ps_L+K_i$。它解释 D 为什么像额外阻尼，也解释 I 为何引入额外状态。实际的 **Bounded position integral** 用上一拍状态输出当前力矩，并在本拍更新下一拍积分。摩擦、幅值与变化率限制会改变这一线性近似。

### 为什么位置环刚好要用误差、误差速度和误差积累

先取最容易理解的目标，令参考角固定，电机朝目标少走一点时，应该给同方向力矩，所以有 $T_P=K_pe$。如果只用 P，电机已经朝目标跑得很快时，只要还差一点，它便会继续推。加上 $T_D=K_d\dot e$，当误差正在减小，$\dot e<0$，D 就会提前收力。参考也在运动时，$\dot e=\omega^\ast-\omega$，可直接用两条速度相减，免去从一连串量化位置差分出速度。

从物理上也可反推这个公式。暂时冻结参考点，在线性轴系里令 $\theta^\ast$ 为常数，$e=\theta^\ast-\theta$，于是 $\dot\omega=-\ddot e$、$\omega=-\dot e$。代入 $J\dot\omega=T-B\omega-T_d$ 后整理，得到

$$
J\ddot e+(B+K_d)\dot e+K_pe=T_d-K_iI,\qquad \dot I=e.
$$

把它看成一根扭簧和一个阻尼器。$K_p$ 像扭簧，偏得越远拉得越用力。$K_d$ 像额外阻尼，阻止轴冲过目标。若只用 PD，在恒定扰动力矩 $T_d$ 下，静止时速度项为零，必须留着 $e=T_d/K_p$ 才能顶住它。加入积分后，只要还有误差，$I$ 就会变化。理想的无饱和稳态可以靠 $K_iI=T_d$ 平衡扰动，让位置误差回零。实际项目给积分限幅，能补偿多少由限幅决定。

若从理想指标出发选 PD，可把分母 $Js_L^2+(B+K_d)s_L+K_p$ 除以 $J$，对照标准二阶式 $s_L^2+2\zeta\omega_ns_L+\omega_n^2$，得到 $K_p=J\omega_n^2$、$K_d=2\zeta\omega_nJ-B$。这说明两项各在调什么。当前的 15、8、0.5 是演示对照组的工作区数值，模型包含非线性摩擦、限速和量化，单凭这个公式无法定出它们在所有工况下的表现。

### 进入 Bounded position integral，跟一拍线

| 模块                                                | 计算与意义                                                          |
| ------------------------------------------------- | -------------------------------------------------------------- |
| **Previous state**                                | Unit Delay 在第 $k$ 拍输出 $I_k$，所以和 P、D 相加时用的是已有的积分。               |
| **Magnitude torque → Inside limit**               | 取 $\lvert T_\mathrm{PID}\rvert$，检查请求幅值是否小于 $T_\max$。                             |
| **Torque times drive → Unwinding**                | 用 $T_\mathrm{PID}e$ 检查误差会推动积分加大目前的请求，还是帮它降下来。乘积小于 0 时允许卸掉已有积分。 |
| **Enable update → Gate drive → Integration step** | 满足任一放行条件就把本拍误差乘 $T_s$，否则增量为零。乘时间后单位才是 rad·s。                   |
| **Add previous state → State bounds**             | 把增量加到旧状态，夹在 $\pm0.5$ rad·s，写入下一拍。                              |
| **Position I / PID torque**                       | 当前状态乘 $K_i$ 才得到 N·m，与 P、D 一起加给公共执行链。                           |

算一拍。$e=3^\circ=0.05236$ rad，$e_\omega=-0.05$ rad/s，$I_k=0.2$ rad·s。P 给 0.785，D 给 −0.400，I 给 0.100，合计约 0.485 N·m。假设门控放行，第 $k+1$ 拍积分状态变为 $0.2+0.001\times0.05236$。PID 的门控看幅值，滑模 V2 的门控还看公共执行链给出的力矩，具体见第 10 节。

## 9. 滑模面与超螺旋控制模块

### 9.1 先分清滑模面、到达律和控制输入

学习资料的顺序是先规定误差在面上如何走，再设计输入把误差拉到面上。本项目采用 $e=\theta^\ast-\theta$。在未滤波的理论推导里，$\dot e=\omega^\ast-\omega$，所以取 $s=\dot e+\lambda e$。把 $e$ 画在横轴、$\dot e$ 放在纵轴，$s=0$ 就是斜率为 $-\lambda$ 的一条直线。还差 3° 时，如果追赶速度刚好让误差以 $\lambda e$ 的速度缩小，就已经在直线上。到达这条线只是完成了第一件事，接下来由 $\dot e=-\lambda e$ 决定沿线接近目标。$\lambda=6$ 时，理想沿线误差约每 0.167 秒缩到原来的 37%。

用自由轴近似 $J\dot\omega=T-T_d$，把 $s$ 求导。$T_d$ 取与正驱动力矩相抵的等效负载，含机械阻力。

$$
\dot s=\underbrace{\ddot\theta^\ast+\lambda\dot e}_{a_\mathrm{known}}
       -\frac{T}{J}+\frac{T_d}{J}.
$$

这一步决定正负号。$s>0$ 时应该让它减小，正向力矩增大可使 $-T/J$ 更负。由此可把力矩拆为两部分。已知项用 $J a_\mathrm{known}$ 抵消，让目标轨迹与误差项的已知影响少干扰趋近过程。纠偏项则根据 $s$ 决定方向，为未建模阻力留出持续修正能力。

### 9.2 从一阶切换到超螺旋

最直观的控制是 $T=J[a_\mathrm{known}+k\operatorname{sgn}(s)]$。代入，$\dot s=d-k\operatorname{sgn}(s)$，其中 $d=T_d/J$。若 $|d|\le D<k$，用 $V=s^2/2$ 可得 $\dot V\le-(k-D)|s|$。因此 $s$ 在直线哪边，控制就按相应方向拉回来，并可推出到达上界 $|s(0)|/(k-D)$。代价是跨过零点时直接将纠偏力矩从 $+Jk$ 切到 $-Jk$，数字控制还受采样、测速量化和力矩变化率限制。

超螺旋保留纠偏方向，却让即时纠偏幅值随 $\sqrt{|s|}$ 缩到零。再添一个状态处理持续扰动。设归一化后的纠偏量为 $k_1\sqrt{|s|}\operatorname{sgn}(s)+z_\mathrm{ST}$，其中 $\dot z_\mathrm{ST}=k_2\operatorname{sgn}(s)$。代入以后，

$$
\dot s=-k_1\sqrt{|s|}\operatorname{sgn}(s)+d-z_\mathrm{ST},\qquad
\frac{d}{dt}(d-z_\mathrm{ST})=\dot d-k_2\operatorname{sgn}(s).
$$

这两条式子解释了“超螺旋”为什么同时需要两项。平方根项负责眼前的偏差。$d$ 持续为正时，积分状态朝正方向增长，逐步抵消持续扰动。理想算法在匹配扰动导数有界、增益满足条件且执行无饱和等条件下，可使 $s$、$\dot s$ 有限时间到达零。学习资料用 $v$ 时，$v=-z_\mathrm{ST}$，两套符号代入是同一形式。这里用 $z_\mathrm{ST}$ 表示积分状态，滤波器的 $H(z)$ 则使用离散变换变量，两者无关。

终端滑模修改的是**直线本身**。例如用 $\dot e+\beta |e|^\gamma\operatorname{sgn}(e)=0$，$0<\gamma<1$，可积分得到到零时间 $|e(0)|^{1-\gamma}/[\beta(1-\gamma)]$。对普通终端面求导会出现 $|e|^{\gamma-1}$，这正是学习资料进一步介绍非奇异终端面的原因。本 V2 用的是**线性面加超螺旋趋近律**。面上位置误差仍按指数衰减，工程中的采样、边界层与限幅也改变了理想有限时间结论的适用条件。

### 9.3 从学习资料的理想式落到 DM6248 V2

| 理论推导 | 当前 Simulink 对应与差异 |
| --- | --- |
| $a_\mathrm{known}=\ddot\theta^\ast+\lambda\dot e$ | **Lambda speed error** 只加入 $\lambda e_{\omega,f}$。参考模块给位置、速度，控制律未显式加入参考加速度前馈。 |
| $k_1\sqrt{|s|}\operatorname{sgn}(s)$ | **Magnitude s → Root magnitude → Signed root → Root gain K1**。同时用 **Normalize s → Boundary sigma** 将 sign 换成 sat。 |
| $\dot z_\mathrm{ST}=k_2\operatorname{sgn}(s)$ | **Bounded sliding integral** 积分 sat 后的 $\sigma$，并根据限速后的指令放行。当前拍用保存的旧状态，更新供下一拍使用。 |
| 输入 $T/J$ | **Nominal inertia** 乘 $J_\mathrm{nom}$ 才把加速度请求变成关节轴侧 N·m。学习笔记里的 pitch 示例输出可折算成电流，本工程在外环末端先输出力矩。 |

顺着截图找两个 $\lambda$ Gain。接位置误差的 **Lambda e** 用来定义你想让误差沿着哪条直线走，接速度误差的 **Lambda speed error** 来自对该直线求导后的补偿项。两个 Gain 填同一个 Lambda，承担的计算不同。目前工程没有把 pitch 示例的重力前馈搬到此处。学习资料主要参考《滑模控电机学习笔记》的等效控制、趋近律、边界层和 STA 小节，以及《超螺旋滑模控制器设计》和《非奇异终端滑模控制器设计》中对线性面、理想 STA 与终端面的讨论。

理想超螺旋的理论参考见 [Levant 的高阶滑模论文](https://doi.org/10.1080/0020717031000099029) 和 [Moreno 与 Osorio 的严格 Lyapunov 分析](https://doi.org/10.1109/TAC.2012.2186179)。

对于未滤波误差，$\dot s=\ddot\theta^\ast-\dot\omega+\lambda e_\omega$，而 $\dot\omega$ 约等于净力矩除以惯量。$\lambda e_\omega$ 项对应 $\dot s$ 中已知的线性误差项。V2 没显式加参考加速度前馈，跟踪任务中的剩余项由误差反馈和积分补偿承担。实现为

$$
\begin{aligned}
e_{\omega,f}&=\omega^\ast-\omega_f,\qquad s=e_{\omega,f}+\lambda e,\qquad
\sigma=\operatorname{clip}(s/\phi,-1,1),\\
T_\mathrm{raw}&=J_\mathrm{nom}\left(\lambda e_{\omega,f}
                         +k_1\sqrt{|s|}\,\sigma+z_k\right).
\end{aligned}
$$

| 框图模块 | 参数与意义 |
| --- | --- |
| SMC speed low pass | $T_s=1$ ms，滤波时间常数 5 ms，位于速度反馈支路 |
| Lambda e / Sliding surface s | $\lambda=6$ s⁻¹，理想滑模面上的误差时间常数约 0.167 s |
| Normalize s / Boundary sigma | $\phi=0.45$ rad/s，将 $s/\phi$ 限于 ±1 |
| Magnitude s / Root magnitude / Signed root / Root gain K1 | Abs、Sqrt、Product 后乘 $k_1=10$ |
| Bounded sliding integral | $k_2=15$ rad/s³，$z$ 限于 ±2 rad/s² |
| Acceleration request / Nominal inertia | 合计加速度请求后乘 $J_\mathrm{nom}=0.28$ kg·m² |

![V2 滑模控制器](readme-images/super-twisting-controller.png)

Jnom 是控制器用于把加速度请求换成轴侧力矩的量。它在此处取 0.28，和被控对象中的辨识惯量数值相同。两者分别属于控制器与被控对象。

### 为什么用误差的组合，再为什么用超螺旋

位置差很大时，即使轴已向目标运动，也可能需要继续推。位置马上到顶时，如果速度已经很高，就应该提前收力。$s=e_\omega+\lambda e$ 把这两件事放到同一个量里。比如还差 3°，$\lambda e\approx0.314$ rad/s。若实际已比参考快 0.314 rad/s，$s$ 恰好为零，表示此刻速度正按选定的指数规律消化位置差，位置本身仍差 3°。

继续对 $s$ 求导。用自由轴约化式 $J\dot\omega=T-T_f-T_\mathrm{load}$ 代入，得到 $\dot s=\ddot\theta^\ast+\lambda e_\omega+(T_f+T_\mathrm{load})/J-T/J$。正力矩让 $\dot s$ 变小，所以当前号约定下，$s>0$ 时应追加正力矩。若 $J_\mathrm{nom}=J$ 且忽略滤波，$J_\mathrm{nom}\lambda e_\omega$ 抵消已知误差项。剩下的参考加速度、阻力、负载和模型不准可进入剩余扰动。工程里实时使用的是采样和低通后的速度，推导帮助读清符号和信号去向。

平方根项负责眼前的修正。离滑模面远时比近处分量大，靠近零时绝对值趋零。$z$ 按 $\sigma$ 积累，承担慢变偏差。如果 $s$ 已到零而扰动仍在，$z$ 可以维持一个有限的补偿。理想超螺旋在满足扰动变化率等条件时，使 $s$ 与 $\dot s$ 有限时间到达零。到达后，位置误差按 $\dot e=-\lambda e$ 衰减。V2 有边界层、滤波、采样、积分门控及力矩限制，因此终版性能用试验曲线和误差指标确认。

从 **Sliding surface** 的一条线分出两路。第一路 **Abs → Sqrt → Product** 计算 $\sqrt{|s|}\sigma$，然后乘 $k_1$。第二路 **Normalize s → Boundary sigma** 同时提供这一路的符号和 $z$ 的积分趋势。以 $s=+0.18$ rad/s 为例，$\sigma=0.4$，平方根项给 $10\sqrt{0.18}\times0.4\approx1.70$ rad/s²，对轴侧力矩的贡献约 0.48 N·m。积分若允许更新，则每拍加 $15\times0.4\times0.001=0.006$ rad/s²。力矩输出的另一支是 $\lambda e_{\omega,f}$，最后才合计乘惯量。$k_1$ 把 $\sqrt{\mathrm{rad/s}}$ 变成 rad/s²，$k_2$ 决定积分补偿每秒能增长多少。$\phi$ 增大时相同小误差产生的 $\sigma$ 更柔和，响应和执行链承受的变化都会改变。

### 超螺旋究竟是哪两条支路

顺着 **Sliding surface s** 一路追到 **Acceleration request**。$\lambda e$ 用来构造滑模面，$\lambda e_{\omega,f}$ 是加速度补偿。超螺旋本体是平方根修正和积分补偿的组合。

| 模块与连接顺序 | 为什么要这一步 |
| --- | --- |
| **Lambda e → Sliding surface s** | 位置差先乘 $\lambda$，变成和速度差同单位的量，再相加。$s$ 可以理解成运动当前偏离目标规律的程度。 |
| **Normalize s → Boundary sigma** | $s/\phi$ 是无量纲数。Saturation 把它限制在 ±1。边界内随误差渐变，边界外趋于符号控制。 |
| **Magnitude s → Root magnitude** | Abs 后再开根，保证负误差也能取平方根。此时只有大小。 |
| **Signed root → Root gain K1** | Product 用 $\sigma$ 恢复修正方向并在近零处减弱切换，Gain 定修正强度。这是超螺旋第一项。 |
| **Bounded sliding integral** | 积分的是 $\sigma$，它的含义是滑模面的有符号偏差，与 PID 积分位置误差不同。这是超螺旋第二项。 |
| **Lambda speed error → Acceleration request → Nominal inertia** | 把已知线性误差项与上述两项相加。此时还是 rad/s²，乘惯量后才是轴侧力矩。 |

若 $s>0$ 持续多拍，根号项一直给正修正，$z$ 也逐步加大。随着位置和速度追上，根号项会缩小，$z$ 仍可保留一部分克服阻力所需的力矩。若扰动消失而轴超前，$s$ 可转负，$z$ 才逐步卸掉。这样可以理解为什么看一张 $z$ 曲线会看到平台。遇到 $\pm2$ 的平台，表示积分碰到了状态上限，平台的力矩贡献是 $\pm0.56$ N·m。把它叫积分补偿更准确。

用同一个 $s=0.18$ rad/s 做离线算例。V1 的 $\phi=0.05$ 已把 $\sigma$ 推到 1，V2 的 $\phi=0.45$ 给 0.4。只比较开根这条支路，V1 的预测贡献是 $0.170761\times12\sqrt{0.18}\approx0.87$ N·m，V2 是 $0.28\times10\sqrt{0.18}\times0.4\approx0.48$ N·m。惯量增大后力矩换算也变了，所以单看 K1 从 12 改成 10，解释不了请求为何变柔和。

## 10. 速度滤波、执行约束与积分门控模块

对速度只做轻量一阶低通，再计算滑模速度误差：

$$
\omega_f[k]=\omega_f[k-1]+\frac{T_s}{0.005+T_s}(\omega[k]-\omega_f[k-1]).
$$

公共执行模块先限幅，再限制相邻两帧的变化。以 $M=30$ N·m、$S=5$ N·m/s 为例：

$$
T_\mathrm{lim}=\operatorname{clip}(T_\mathrm{raw},-M,M),\qquad
T_\mathrm{appl}[k]=T_\mathrm{appl}[k-1]+
\operatorname{clip}(T_\mathrm{lim}-T_\mathrm{appl}[k-1],-ST_s,ST_s).
$$

V2 使用本拍实际可执行力矩判断是否让 $z$ 更新：

$$
z_{k+1}=
\begin{cases}
z_k,&(T_\mathrm{raw}-T_\mathrm{appl})\sigma>0,\\
\operatorname{clip}(z_k+T_sk_2\sigma,-2,2),&\text{其余情况}.
\end{cases}
$$

| 框图模块 | 实现 |
| --- | --- |
| Common torque limits | 幅值 Saturation，和 Unit Delay 中的上一拍比较，再限每拍 ±0.005 N·m |
| Applied torque feedback | 取 MIT 量化前的实际执行指令，反馈给滑模积分门控 |
| Raw minus applied / Unapplied torque times sigma | 判断积分会否继续扩大要求与可执行命令之差 |
| Allow integral update / Gate drive | 乘积不大于零时把 $\sigma$ 送入积分增量 |
| MIT torque quantization | 对称 ±120 N·m 的 12 位编码，步距约 0.0586 N·m |

![V2 执行约束](readme-images/common-torque-limits.png)

![V2 积分门控](readme-images/sliding-integral-gate.png)

实机用 MIT 帧传输 $t_\mathrm{ff}$，电调内的位置、速度增益均置零，由 STM32 外环决定扭矩。3 rad/s 速度保护与位置、反馈、温度、心跳保护属于板端执行条件。历史诊断发现，原高增益滑模在限变化率时出现停滑和反复追赶。V2 同时软化增益与边界层，并让积分门控感知实际指令。整圈诊断的 $z=+2$ 对应 +0.56 N·m 积分贡献。它可抵消部分阻力，仍属于反馈积分产生的补偿。

### 跟一拍数据看懂门控

在 1 ms 周期下，低通每拍只吸收新旧速度差的 $1/6$。代入变化率限制，若上一拍是 $-0.40$ N·m，本拍请求跳到 $+1.00$ N·m，即使幅值远低于 30，也只能先发 $-0.395$ N·m 的预量化指令。此时 $\sigma>0$ 会推动 $z$ 继续加正力矩，乘积为正使更新冻结。若 $\sigma<0$，它在减少正向请求和执行命令之间的差，积分可以更新。读信号按 raw → 幅值限幅 → 变化率限制后的 applied → MIT 量化 → 电机 CAN 回读的顺序。CAN 回读是驱动器反馈的力矩估计。

历史基线诊断中，6.5–8.5 s 窗口有 1798/1999 个相邻帧间隔达到变化率上限的约 95% 或以上。反转时请求已切成刹车方向，实际力矩一度仍向原方向推，幅值上限全窗未触发。这个证据支持先降低过大的瞬态请求并修复积分门控。整圈候选验证中，高频窗口仍多次触发变化率限值，raw 与 applied 最大差约 0.096 N·m，异号帧为零。分清这些记录与最后 PID／SMC 同批结果的用途，一组解释故障和修复机制，另一组评价最终效果。

### Discrete Filter 的参数从哪里来

速度反馈有量化台阶。若给滑模直接用这一串值，某次台阶可能令 $s$ 穿过零附近。之后 **Boundary sigma**、平方根支路和积分方向都会跟着变化。5 ms 的低通只作用在滑模的速度反馈，目的是压小这类快速扰动，同时保留反转和刹车所需的低频信息。

设输入是 $x=\omega_\mathrm{enc}$，输出是 $y=\omega_f$。一阶低通让输出以有限速度追输入，写成 $\tau_f\dot y=x-y$。在第 $k$ 拍用**后向欧拉**近似当前导数，$\dot y[k]\approx(y[k]-y[k-1])/T_s$。把当前拍的 $y[k]$ 项移到等号左边。

$$
(\tau_f+T_s)y[k]=\tau_f y[k-1]+T_s x[k],\quad
H(z)=\frac{Y(z)}{X(z)}=
\frac{T_s/(\tau_f+T_s)}{1-\dfrac{\tau_f}{\tau_f+T_s}z^{-1}}.
$$

$z^{-1}$ 表示延迟一拍。对差分式做零初态 Z 变换，$y[k-1]$ 成为 $z^{-1}Y(z)$，整理才得到上面的分母。Tustin 会把当前输入和上一拍输入都带进这个一阶低通的分子，项目这个分子只有当前输入项。[MathWorks 离散滤波器说明](https://www.mathworks.com/help/simulink/slref/discretefilter.html) · [MathWorks 连续与离散转换方法](https://www.mathworks.com/help/control/ug/continuous-discrete-conversion-methods.html)

| 双击 **SMC speed low pass** | 项目填写 | 如何读 |
| --- | --- | --- |
| Numerator | 'Ts/(SpeedFilterTau+Ts)' | $1/6$，当前输入的权重。 |
| Denominator | '[1 -SpeedFilterTau/(SpeedFilterTau+Ts)]' | $[1,-5/6]$。把延迟项搬到等号右边后，上一拍输出乘正的 $5/6$。 |
| Filter structure | Direct form II | 一个延迟状态完成这条一阶递推。等效式可直接用 Gain、Sum、Unit Delay 搭。 |
| Initial states / External reset | 0 / None | 滤波从零状态起步，框图中没有外部复位端口。若起始速度非零，头几拍会有追赶过程。 |
| Input processing / Sample time | Elements as channels / Ts | 本项目输入是标量，更新周期 1 ms。Ts 还是整个位置控制的节拍，单独试滤波强弱应先调 SpeedFilterTau，避免同时改变积分和限速的单步量。 |

若速度从 0 跳到 1 rad/s，输出前几拍约为 0.167、0.306、0.421 rad/s，最终也到 1。当前极点是 $5/6$，因此旧速度的影响每拍衰减一次。5 个更新周期后约走到目标的 60%。压噪音的代价是滞后，尤其是加减速段。用 Simulink 给 **Speed encoder 输出**与 **SMC speed low pass 输出**同时标记日志，再在 Data Inspector 放大骤变段，可看到原始量化台阶和滤波后的追赶过程。

### 力矩回代接在哪里，为什么要回代

| 模块 | 这一拍实际做什么 |
| --- | --- |
| **Torque cap** | 命令先受幅值上限约束。 |
| **Last torque → Target minus last → Step cap → Add step** | 上一拍力矩作为起点，本拍只走允许的一步。5 N·m/s 对 1 ms 就是 ±0.005 N·m。 |
| **Raw minus applied → Unapplied torque times sigma** | 比较滑模原始请求与公共执行链本拍实际允许的指令，乘 $\sigma$ 判断继续积分会缩小还是放大这个差。 |
| **Allow integral update → Gate drive → Integration step** | 乘积不大于零才放行。允许时用 $T_sk_2\sigma$ 更新，冻结时用零。 |
| **Previous state → Add previous state → State bounds** | 当前 $z_k$ 先决定本拍 raw，门控结果只写入 $z_{k+1}$。Unit Delay 把当前拍的回代与下一拍状态隔开。 |
| **MIT torque quantization** | 软件允许执行的力矩再映射到 12 位协议码。Offset、Scale、Round 和 Remove offset 模拟发送后实际可表示的值。 |

旧门控会出现一种具体情况。请求是 −6 N·m，远没到 30 N·m，因此它允许积分。若上一拍命令还在正方向，限速器每拍只能减少 0.005 N·m，电机短时间可能还被往前推。继续积负向补偿会让 raw 更负，只会拉大两者的差。V2 看得到这段差，就暂时暂停更新。若积分方向在帮助缩小差，V2 仍允许它更新。

这个反馈来自 **Common torque limits 的 Slewed torque Nm 输出**，接在 MIT 量化之前。它是软件本拍允许发出的力矩。CAN 回读力矩来自电机驱动器，在实机用于画图和诊断。把回读值接成积分门控会引入另一套采样与时延机制，已经不是本工程的 V2。

### 第 32 页后、实机对照前｜公共限幅与 MIT 量化

第 24 页先用总图标出执行链。讲完 PID 和滑模后，再在实机对照页前把它展开成一张共用输出链图。若不插页，可在第 24 页右侧加这个两块流程，讲第 31 页的 \(T_\mathrm{appl}\) 时回指。

| 信号顺序 | 框图怎样实现 | 这一块负责什么 |
| --- | --- | --- |
| $T_\mathrm{raw}\rightarrow T_\mathrm{lim}$ | **Torque cap** 按 ±Tmax 饱和 | 公共幅值限制，演示配置为 ±30 N·m。 |
| $T_\mathrm{lim}\rightarrow T_\mathrm{appl}$ | **Last torque** 读旧指令，**Target minus last** 求差，**Step cap** 夹住差值，**Add step** 加回旧指令 | 变化率限制是 5 N·m/s。在 $T_s=1$ ms 时，本拍比上一拍最多改 ±0.005 N·m。滑模积分门控从此处取信号。 |
| $T_\mathrm{appl}\rightarrow n_T\rightarrow T_\mathrm{wire}$ | **Protocol range → Offset to unsigned → Scale to codes → Round code → Units per code → Remove offset** | 用 MIT 力矩字段的 12 位分辨率模拟可发出的数值。Scope 或电机等效对象读的是解码后的 N·m。 |

设 $\Delta_T=240/4095\approx0.05861$ N·m，量化采用

$$
n_T=\operatorname{round}\!\left(\frac{\operatorname{clip}(T_\mathrm{appl},-120,120)+120}{\Delta_T}\right),
\qquad T_\mathrm{wire}=-120+n_T\Delta_T .
$$

例如上一拍软件指令为 0，本拍请求突然变成 1 N·m。幅值检查放行，但限速只允许本拍先到 0.005 N·m，这个数进 12 位编码后选择最近的码格，解码约为 0.0293 N·m。多个相邻软件指令可能落到同一个码格，所以图里会出现平台。这也解释了**为什么软件增量是 0.005 N·m，线上码格却约 0.05861 N·m**。滑模门控比较的是 \(T_\mathrm{raw}\) 与量化之前的 \(T_\mathrm{appl}\)。实机的 CAN 回读力矩由驱动器返回，是另一条记录。

![公共幅值与变化率限制的实际框图](readme-images/common-torque-limits.png)

![MIT 力矩量化的实际框图](readme-images/mit-torque-quantization.png)

**PPT 图注可直接用。** 「PID 与滑模共用力矩幅值和变化率限制。限制后先回代至滑模积分门控，再按 MIT 的 12 位 \(t_\mathrm{ff}\) 量化。±30 N·m 是演示限值，±120 N·m 是协议编码范围。」

### V1 到 V2 到底改了什么，哪些有效证据已有

| 检查项       | V1 模型文件                               | V2 模型文件                                                    | 对应的作用                            |
| --------- | ------------------------------------- | ---------------------------------------------------------- | -------------------------------- |
| 速度反馈      | 编码后直接求误差                              | 增加 **SMC speed low pass**，$\tau_f=5$ ms                    | 减弱量化台阶传进滑模面。                     |
| 边界层与根号增益  | $\phi=0.05$，$K_1=12$                  | $\phi=0.45$，$K_1=10$                                       | 在小误差段降低瞬态请求的尖锐程度。                |
| 滑模面和力矩换算  | $\lambda=4$，$J_\mathrm{nom}=0.170761$ | $\lambda=6$，$J_\mathrm{nom}=0.28$                          | 改变误差收敛规律及加速度到力矩的换算，配合前两项一起读。     |
| 积分        | $K_2=15$，状态 ±2，按幅值和卸载条件放行             | $K_2=15$，状态 ±2，改看 $(T_\mathrm{raw}-T_\mathrm{appl})\sigma$ | 请求受限仍可卸载，继续推动同向积累时冻结。            |
| 公共限速与 PID | 5 N·m/s，PID 增益 15 / 0.5 / 8           | 同值                                                         | 对照中可排除“把限速调得更快”与“同时换 PID 增益”的解释。 |

表里是两个 SLX 文件保存的配置。实机诊断使用了当时记录的固件参数，作为执行链故障证据。高频记录里，原始请求在部分时段已要求反向，软件实际指令仍朝原方向。候选组合调整后，反转记录的 raw/applied 异号帧从 40.3% 降到 0%，反转 RMSE 从 3.99° 降到 2.10°，共同限速仍是 5 N·m/s。这支持组合调整确实改善了执行链，现有对照没有单独隔离滤波、参数、回代三者各占多少。

读模型时可以用同一时间光标逐段检查信号。先看参考速度、编码速度、滤波速度，确定有没有噪声和滤波滞后。再看 raw 与 slewed 的差、$\sigma$ 和 $z$，判断是控制器请求有问题，还是请求受到执行限制，以及积分有没有在限速期间加深偏差。最后再用 CAN 力矩回读核对执行方向。第 11 节的最终同批曲线用于比较 PID 和 V2 滑模整体结果。

## 11. 实机落地与 PID／滑模结果对比模块

V2 一键验收于 24 V 冷态空载下完成。两控制器各运行 15 秒、各 1500 帧，10 ms 采样间隔，均正常失能。板端固定轨迹和 Simulink 使用同一参考；对齐时通过参考量找首帧时间和角度零点。

$$
\mathrm{RMSE}_\mathrm{track}=
\sqrt{N^{-1}\sum_k(\theta^\ast_k-\theta_\mathrm{real,k})^2},\qquad
\mathrm{RMSE}_\mathrm{model}=
\sqrt{N^{-1}\sum_k(\theta_\mathrm{sim,k}-\theta_\mathrm{real,k})^2}.
$$

| 实测指标 | PID | V2 超螺旋滑模 |
| --- | ---: | ---: |
| 正转 90° 跟踪 RMSE | 3.53° | 1.78° |
| 回零跟踪 RMSE | 4.13° | 2.02° |
| 整圈跟踪 RMSE | 6.23° | 3.87° |
| 全程跟踪 RMSE | 4.78° | 2.72° |
| 全程峰值跟踪误差 | 7.77° | 7.90° |
| 仿真对实机位置 RMSE | 0.70° | 0.61° |
| 实测峰值速度 | 1.998 rad/s | 1.998 rad/s |
| 实测峰值 CAN 指令力矩 | 2.315 N·m | 2.315 N·m |

![V2 同批实机与仿真叠图](readme-images/hardware-simulation-comparison.png)

本轮滑模三个阶段的实测跟踪 RMSE 均更低，全程下降约 43%，但滑模在整圈段的瞬时峰值略高。仿真全程跟踪 RMSE 是 5.41° 和 3.23°，但仿真峰值是 PID 8.85°、滑模 9.95°。峰值与均方误差评价不同，结论应分别陈述。当前验收覆盖 24 V 冷态空载的位置和速度表现。实机 CAN 力矩是电调回读值，电压、电流 Scope 是等效模型量。原始数据见 [V2 运行目录](results/20261202-212254-496)。

### 从一张对照图读出两种误差

先看每列的参考和实机位置相差多少，这是控制器的跟踪误差。再看同一列仿真和实机相差多少，这是模型误差。比如 PID 实机跟踪 RMSE 为 4.78°、仿真对实机为 0.70°，说明 PID 可以有约几度跟踪偏差，同时模型仍较好地复现这段偏差。速度图看起动、换向和峰值，力矩图结合指令与回读看执行方向、锯齿和限幅。约 43% 来自 $(4.78-2.72)/4.78$，它仅比较这一组全程位置 RMSE。

运行时先按参考曲线确定时间偏移和起始角，不用实机输出去找一个使 RMSE 最小的位置平移。这样静摩擦造成的迟滞、保持偏差和回零误差仍留在指标里。若要推广到带载、热态或母线波动，需要在对应条件下另外对比波形。

## 12. 复现入口

在 V2 模型的 Model Workspace 中设置 DemoController，1 为 PID、2 为滑模。点 Run 后可逐块检查信号。脚本自动跑两个模式，缓存写入 model，对照图和 CSV 写入 results 下的时间戳目录。

~~~matlab
run_dm6248("sim")   % 只仿真
run_dm6248("COM7")  % 板端已烧录 V2 并上电时，运行仿真和实机
~~~

COM7 以电脑实际串口号为准。

编译、烧录、驱动板接线及停机码参见[板端固件 README](firmware/README.md)。从完成版根目录运行脚本。若 MATLAB 当前目录是 model，可先执行 addpath(fileparts(pwd))。脚本将仿真缓存放在 model，结果放在 results。

### 12.1 三维展示、并行运行与结果图

- **只仿真**用 run_dm6248("sim")。脚本打开原有厂家 CAD 网格的 3D 观测窗，计算 PID 和滑模后以加速回放展示两段仿真的轴角。网格放在 model/dm6248_cad_mesh.mat，无需另外安装三维仿真工具箱。
- **实机演示**用 run_dm6248("COM7")，串口号可换。脚本先启动独立 MATLAB 进程，检查最终模型的两个模式可以仿真。STM32 仍按 PID、滑模依次各运行 15 s。每段开始时启动对应后台仿真，串口采集和 Simulink 分别在后台进程运行，桌面只读取角度快照并绘图。这样三维窗口刷新不会阻塞串口心跳。橙色指针来自实机轴角。该段仿真结果写出后，蓝色指针按同一时间轴叠加。正式比较使用参考轨迹确定时间和角度偏移。
- 完成后自动弹出白底 **PID_vs_SMC.png** 对应的结果窗口，含位置、位置误差、速度和力矩。最下面是分段跟踪 RMSE、全程 RMSE、峰值误差及模型–实机位置 RMSE。源数据和指标保存到 results 的时间戳目录，分段指标在 **segment_metrics.csv**。仅仿真时，模型–实机栏留空。
- 两条 3D 指针显示相对于各次运行起始位置的角度。它们是同一关节的数值观测，用于教学展示，不参与电机控制。
