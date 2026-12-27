# 08-扫频法测量角速度环相位裕度（角度扫频 + K1 启动 + 编码器差速转向）

用扫频法测量 **项目 05 的角速度环** 开环频率特性与相位裕度。激励已改为 **角度扫频**：NCO 给出目标俯仰角 θref（**当前默认幅值 10.0°、硬限幅 ≤10.0°**），先经 05 原样的角度环 P 生成 ωref，再送入 05 原样的角速度环 `RateLoop_Update`，让车体被角度环稳在参考角附近。

固件上电后处于停机短路制动状态，**先按 K1（PB10）才启动直立控制**；空闲（未扫频/扫频结束）时 θref 固定 0°，车体在 0° 处平衡。转向环用两轮编码器转速差做 50 ms PI，目标固定 0 rpm，输出差模电流叠加到左右轮；**不用陀螺 GZ**，避免陀螺零偏导致慢自转。任一轮实测转速超过 ±300 rpm 立即停机。多个不同频点连续扫频时，NCO 相位和幅度保持、控制环不清积分，下一条指令只换频率，避免角度指令跳变；`[sweep,stop]` 后平滑回 0°。

- 上位机（PC）按 `range(start=1.0, step=0.3, stop=5)` 逐点下发 **1.0, 1.3, …, 4.9 Hz（14 点）**、默认角度幅值 **10.0°** 的扫频（协议 `AMP_x10` 单位 0.1°，允许 1…100 即 0.1…10.0°）；起始频率硬下限 **1 Hz**（PC `--freq-start` 和固件 `Sweep_ParamOk` 都拒绝低于 1 Hz），避免低频周期过长导致车体横移/摆幅过大；
- 固件用 32 位 NCO（数控振荡器）产生 θref，经 `AngleLoop_Update(θref, θ, &PidAng)` → ωref → `RateLoop_Update(ωref, ω, &PidRate)` → 电流；回传的 **REF 是角度环输出 ωref、ACT 是陀螺 ω**，按 **50 Hz、6 字节二进制帧** 经 **USART1（9600 8N1）→ HC-04BLE 蓝牙透传** 给 PC；
- 转向环（50 ms）以 `SpdActL − SpdActR`（两轮编码器输出轴 rpm 差）为反馈、目标 0 rpm，输出差模电流 ΔI 加到左轮、减右轮；直立环共模电流与它并联合成后单轮钳到 ±1200 mA。编码器 50 ms 测速，1 计数≈2.94 rpm；任一轮 `|rpm|>300` 自动停机。K1 再按一次或 `[sweep,off]` 立即停机；
- 上位机**按蓝牙 ID 连接** HC-04BLE（默认 `C4:26:04:07:04:D0`，BLE GATT FFE0/FFE1；也支持 USB-TTL 串口），用 **数控鉴相器（DDS/NCO + 正交解调）** 测出参考相量 `X_ref` 与实际相量 `X_act`，得到闭环 `T = X_act/X_ref`，再反推开环 `L = T/(1-T)`，画 Bode 图并给出相位裕度。

> 结论速览（`--sim` 全 14 点，与固件逐位一致的 05 角度环+角速度环离散模型）：  
> 带内 `|L| = +6.39 … +8.60 dB`，**1.0–4.9 Hz 内不穿越 0 dB**，带内读不出相位裕度。  
> 用已知 Kp/Ki 的物理模型拟合 `G、ω0、τ` 后外推：**fc ≈ 12.51 Hz，∠L = −111.5°，PM ≈ 68.5°（外推值，非带内直接测量）**，拟合 `G=151.39，ω0=17.62 rad/s，τ=3.36 ms`。

> 蓝牙带宽说明：车上 HC-04BLE 的 UART 波特率**固定 9600（改不了）**，960B/s 上限；回传 **50 Hz×6 B = 300 B/s（31%）**，每 10 帧（200 ms）拼 60 B 突发一次发送，BLE 透传约 15 个通知/s（每包 ≤20 B）。详见 §3.3。

> **固件结构**：在 §7 的精简基线上，为实车稳定与操作重新加入 **K1 启停**、**编码器测速** 和 **50 ms 两轮差速转向环**。
> 当前测量链路为
> LSM6DS3 → Attitude（俯仰角/俯仰陀螺）→ Sweep NCO（θref）→ Balance（05 角度环 + 角速度环 + 转向环）→ CurrentLoop → Motor；
> 编码器 TIM2/TIM4 → 50 ms 转速 → 转向环差模/300 rpm 超速保护；
> Serial 负责扫频协议 + 6B 回传。速度环、位置环、LED、BlueSerial、OLED 多页菜单、
> 在线调参/摇杆/示波帧、电流环前馈与阶跃测试仍保持删除；俯仰轴零偏校准仍不做。

---

## 1. 被测控制器与扫频链路

05 串级里的两级环（`RateLoop_Update` 与 `AngleLoop_Update` 均逐位照搬 05 原实现）：

```c
// 1ms 一拍，θref 来自 Sweep NCO（角度 LSB，±10°内）
BalThetaRef = Sweep_NextRef();                                // θref，角度LSB（1°=182.044LSB）
BalRateRef  = AngleLoop_Update(BalThetaRef, BalTheta, &PidAng); // 05 角度环 P，输出 ωref（陀螺LSB，±90°/s）
BalCurCmd   = RateLoop_Update(BalRateRef, gyro, &PidRate);      // 05 角速度环 PI，输出电流 mA（±1200）

// 转向环每50ms用两轮编码器转速差，目标固定0rpm，只改两轮电流的“差”，不改总推力
BalTurnCmd = TurnLoop_Update(0, SpdActL - SpdActR, &PidTurn);  // 差模电流 ΔI，±600mA
CurRefL    = clamp(BalCurCmd + BalTurnCmd, ±CL_REF_MAX);       // 左轮加差模
CurRefR    = clamp(BalCurCmd - BalTurnCmd, ±CL_REF_MAX);       // 右轮减差模
```

- 参数（05 原参数，`main.c` 中 `MyPID_Init`）：
  - 角度环：`MyPID_Init(&PidAng, 20000, 0, 0, BAL_RATE_MAX=10286, 12)`，即 P = 4.883（Q12），Kd=0，输出限幅 ±90°/s；
  - 角速度环：`MyPID_Init(&PidRate, 339, 3, 0, BAL_CUR_MAX=1200, 12)`，即 KpQ=339、KiQ=3、KdQ=0、Q12，限幅 ±1200 mA。
  - 转向环：`MyPID_Init(&PidTurn, 2500, 2000, 0, BAL_TURN_CUR_MAX=600, 12)`，即 KpQ=2500、KiQ=2000、KdQ=0、Q12（05/07C 的编码器差速值，Kp=0.610 mA/rpm、Ki=0.488 mA/rpm 每 50 ms，Ti≈62.5 ms）；反馈是 `SpdActL − SpdActR`（rpm），不是陀螺 GZ。
- `AngleLoop_Update`：`ωref = Kp·(θref−θ) − Kd·(θ−θ_last)`，只用 `KpQ/KdQ/QBits/LastAct/FirstRun`。
- `RateLoop_Update`：`MyPID_Compute(Pid, RateAct, RateRef)` 的误差取 **实测 − 目标**（对象负增益，`BalCurCmd` 为正时车轮前转、车体向后仰）；临时屏蔽 Kd 后再用实测差分补 Kd（`KdQ=0` 时该项为 0）。
- 角度/陀螺刻度：`Att_Pitch16`/`BalTheta` 角度 LSB：`360°/65536 = 0.005493°`，即 **1° = 182.044 LSB**；`BAL_MECH_CENTER=619`（3.4°）为机械中值；`BAL_TH_SIGN=+1`。陀螺 LSM6DS3 ±245 dps，**1 LSB = 8.75 mdps**。
- 倒地保护：`|θ| > BAL_FALL_LSB(7282) = 40°` 自动停机。角度扫频下 θref 被硬限幅在 ±10° 内；幅值增大后电流/轮速余量变小，仍需靠 40° 与 300 rpm 保护兜底。
- 编码器测速：左轮 TIM2（PA0/PA1）、右轮 TIM4（PB6/PB7）；每 50 ms 读一次增量，1 计数 = 60/(44×0.05×9.27666) = 2.93993 rpm（输出轴），用 Q12=12042 换算并四舍五入。任一轮 `|rpm| > 300` 置 `SpeedStop`，立即清电流指令、关控制、短路制动；扫频中还会回 `[sweep,abort]`。
- K1 启停：上电停机；第一次按 K1 使能控制并清零三个控制环/电流环积分，第二次按 K1 立即停机。完全空闲（未扫频或 stop 后回零完成）时 `Sweep_NextRef()` 固定返回 0°。
- 转向环只改两轮电流的“差”，不进入俯仰 REF/ACT 回传通道；它用编码器差速把两轮转速拉回相同，不用陀螺 GZ，所以没有陀螺零偏问题，测量目标仍是俯仰角速度环。
- `05-直立环与速度环/` 目录本身未改动。

**为什么改成角度扫频**：直接扫 ωref（早期版本）时角速度环单独闭环、没有角度刚度，ωref 的积分会让车体倾角持续偏转，即使把 ωref 幅值降到 5°/s，0.3 Hz 预估峰值倾角仍约 9.1°、实车可能倒车/跑走。现在扫的是目标角度 θref，并闭合 05 角度环：NCO 幅值硬限幅 10°，车体被稳在参考角附近；回传的 REF 仍是角度环输出 ωref，**T/L 仍是角速度环的闭环/开环**，测量目标不变。

**为什么加转向环和连续扫频**：角度环只能稳住俯仰，左右轮电流不对称/地面阻力会引入偏航，实车需要转向环把两轮转速拉回一致后再测；这里刻意用编码器差速而不用陀螺 GZ，避免 GZ 零偏变成慢自转。直接在每个频点停控制/归零会让 θref 从正弦值跳到 0 再重新起步，既容易倒又给测量引入瞬态。因此先把 K1 作为唯一控制使能，空闲 θref=0°；一个频点结束后 NCO 继续以最后频率推进相位，下一频点直接换频，只有 stop/off/倒地或超速才退出。

---

## 2. 测量原理

### 2.1 从闭环反推开环

把 05 角速度环画成标准形式（对象负增益使环路总增益带一个负号）：

```
T(s) = X_act / X_ref = L(s) / (1 + L(s))
⇒ L(s) = T / (1 − T) = X_act / (X_ref − X_act)
```

其中 `X_ref` 是角度环输出 ωref 的基波复相量，`X_act` 是陀螺 ω 的基波复相量（同一频点、同一采集窗；连续扫频只要求窗内 REF/ACT 同一相位基准，不要求各频点共用 NCO 起点）。`T/(1−T)` 对 `T=1` 奇异，本测量带内 `|T|≈1.1~1.4`，数值稳定。

理论开环（连续、含等效延迟 τ）：

```
L(jω) ≈ −G · (Ki + jω·Kp) / (ω² + ω0²) · e^(−jωτ)
```

`Kp ≈ 0.5419 A/(rad/s)`、`Ki ≈ 4.796 A/rad` 由 Q12 换算得；标称 `G=151.03、ω0=17.62`。负号来自对象负增益，`e^(−jωτ)` 吸收陀螺 2 ms 低通、1 ms 采样保持、电流环等滞后。

理论标称穿越约 `12.5 Hz`，扫频只到 4.9 Hz，带内 `|L|` 一直大于 0 dB，因此：

- **带内不穿越 0 dB，无法直接读取相位裕度**；
- 用已知 Kp/Ki 的物理模型对实测 `L` 最小二乘拟合 `G、ω0、τ`，外推到带外穿越点，并明确标记 `extrapolated`；
- 若将来把扫频上限扩到 >13 Hz（或提高角速度环增益使穿越落在带内），程序会优先用 **带内实测穿越**（`find_direct_pm`）。

### 2.2 数控鉴相器（DDS/NCO 正交解调）

`上位机/dds_phase_detector.py`：32 位相位累加器（本工程 fs=50 Hz）、1024 点 1/4 波 Q15 正弦表（与固件 `SweepSinQ15` 同表同折返）、去均值后同时乘 NCO sin/cos 得复相量 `X = xs + j·xc`；整周期窗用矩形窗（相干），否则 Hann 窗。参考/实际同一起点、同一窗分别鉴相，取比值 `T = X_act/X_ref`。

波表在 90° 折返处有固定小误差（max≈50.7 LSB、rms≈25.5 LSB），但固件激励与上位机 NCO 用同一张表，比值中基本抵消。

### 2.3 相干采样与 50 Hz 回传

- 固件 1 ms 一拍；采集窗内每 **20 个 1 ms 样本取均值** 得 50 Hz 样本（20 ms 盒式平均），REF/ACT 用同一均值器，比值 `T` 不受影响。
- 上位机为每个频点选 20 ms 整数倍、整数周期的最短采集块（默认至少 3 个周期）；14 点合计采集 **81.9 s**（settle 每点约 0.5~3.3 s，整轮约 90 s）。
- 50 Hz × 6 B = 300 B/s，每 10 帧 60 B 突发，9600 下线上约 62.5 ms；BLE 通知约 15 次/s。

---

## 3. 固件结构

| 文件 | 在 08 里的职责 |
|---|---|
| `Hardware/Sweep.c/.h` | NCO 目标角 θref（±10°硬限幅）、`Sweep_ParamOk`、1 ms 采集降采样（20 拍均值→50 Hz）、6 字节帧、60 B 突发、状态机（IDLE/RUN/DONE/ABORT）；点间连续载波、2 s 无新点自动平滑回 0° |
| `Hardware/Balance.c/.h` | 05 原样 `AngleLoop_Update`（角度环 P）、`RateLoop_Update`（角速度环 PI），以及 `TurnLoop_Update`（50 ms 两轮差速转向环 PI，输入单位 rpm） |
| `Hardware/Key.c/.h` | K1-PB10（K2-K4 同板引脚一并初始化）；1 ms 中断里每 20 ms 采样，松手产生一次键码；主循环只使用 K1 启停 |
| `Hardware/Encoder.c/.h` | 左轮 TIM2（PA0/PA1）、右轮 TIM4（PB6/PB7）编码器接口；`Encoder_Get` 返回 50 ms 增量并清零计数器 |
| `Hardware/Attitude.c/.h` | 六轴一阶低通（2 kHz，α=51/256）+ 互补滤波（1 kHz）求 `Att_Pitch16/Att_GyroRaw`；俯仰轴零偏校准仍不做；转向不再使用 GZ |
| `Hardware/CurrentLoop.c/.h` | 20 kHz 电流环 PI（DMA1_Channel1 传输完成中断，TIM3_TRGO 触发 ADC），只留 `CurrentLoop_Update/SetEnable/Reset/Init` |
| `Hardware/Motor.c/.h` | `Motor_Init`（PB12-15 推挽 + `PWM_Init` + 上电短路制动）、`Motor_SetDuty` |
| `Hardware/Serial.c/.h` | USART1 9600 8N1：1024 B 二进制 TX 环 + TXE 中断、`Serial_SendBinary`、`Serial_GetSweepCmd`（含 stop/off）、`Serial_Printf`、开机横幅 |
| `User/main.c` | 上电初始化（OLED/Key/IMU/Attitude/Motor/ADC/CurrentLoop/Encoder/PID/Serial/TIM1）；K1 启停；TIM1 2 kHz 读 IMU，每 50 ms 编码器测速+差速转向环+300 rpm 保护，1 ms 姿态→NCO θref→角度环→角速度环→差模合成→50 Hz 回传；40° 倒地或超速中止；主循环指令处理 + OLED 状态页 |

### 3.1 固件工作流程

1. 上电：`OLED_Init` → `Key_Init` → `LSM6DS3_Init` → `Att_Init` → `Motor_Init` → `ADC_CurrentInit` → `CurrentLoop_Init` → `Encoder_Init`（TIM2/TIM4）→ PID 初始化（`PidCurL/R, PidAng, PidRate, PidTurn`）→ `Serial_Init`（9600）→ `Timer_Init`（TIM1 2 kHz）。待机时电流环关闭、两轮占空比 0（短路制动）。
2. 按下 K1（PB10）：若 IMU 正常，`Control_Start()` 清三个控制环/电流环 PID、`Sweep_Release()`、丢弃编码器旧计数并把 50 ms 测速窗从 0 开始、`CurrentLoop_SetEnable(1)`、`CtrlEn=1`。空闲角度指令 θref=0°，角度环/角速度环以 1 ms 运行，转向环每 50 ms 运行；再按 K1 立即 `Control_Stop()`（停机、短路制动）。
3. 上位机发 `[sweep,F_mHz,AMP_x10,SETTLE_ms,CAP_ms]`：仅当 `CtrlEn=1` 时接受；回 `[sweep,start]` 后 `Sweep_Start(...)` 置 RUN。**不再每个频点复位 PID、不清积分、不关电流环、不重置 NCO 相位**；若上一点刚结束，NCO 相位/幅度直接续上，只换频率。
4. TIM1 2 kHz 中断：`LSM6DS3_ReadAxes` + `Att_FilterAxes`；每 2 拍（1 ms）：`Key_Tick`、`Att_Update`。每 50 ms：`Encoder_Get(1/2)` → `SpdActL/R`（rpm）→ 若任一轮 `|rpm|>300` 则 `CtrlEn=0`、`SpeedStop=1`、扫频中 `Sweep_Abort(2)`；否则 `BalTurnCmd = TurnLoop_Update(0, SpdActL−SpdActR)`。1 ms 控制段取 `th = BAL_TH_SIGN*Att_Pitch16 − BAL_MECH_CENTER`、`gyro = BAL_TH_SIGN*Att_GyroRaw`：
   - 若 `|th| > BAL_FALL_LSB`（40°）：`CtrlEn=0`、`FallStop=1`、若在扫频则 `Sweep_Abort(1)`，本拍清零电流指令；
   - 否则当 `CtrlEn=1`：`BalThetaRef = Sweep_NextRef()`（空闲=0；RUN=正弦；点间=DONE/IDLE 的连续载波）→ `AngleLoop_Update` → `RateLoop_Update` → 与 50 ms 的 `BalTurnCmd` 共模/差模合成并单轮限幅 → `Sweep_Tick1ms(BalRateRef, gyro)`（仅 RUN 时录数）。
5. 采集窗内每 20 个 1 ms 样本取均值（`int32` 累加，C 除法向零截断），组 6 字节帧；每 10 帧一次 60 B 突发；发送环空位不足则整批丢弃并计 `SweepDrops`；到 `SETTLE+CAP` 补发不足 10 帧的尾帧。
6. 到 `SETTLE+CAP` 置 DONE：主循环回 `[sweep,done]` 后 `Sweep_AckDone()`，控制保持使能、NCO 载波保持，等下一频点；`Sweep_NextRef()` 2 s 无新指令则目标幅度归零、平滑回空闲 0°。倾倒/超速置 ABORT、收到 `[sweep,off]` 或再按 K1：`Control_Stop()` 关电流环并短路制动，回 `[sweep,abort]`/`[sweep,off]`。

### 3.2 NCO 量化约定

- `SweepPhaseInc = (uint32_t)(((uint64_t)F_mHz << 32) / 1000000)`，每 1 ms 加一次；相位高 2 位选象限，次 10 位查 1024 点 1/4 表。
- 角度幅值：`AmpLSB = (Amp_x10 × 18204 + 500) / 1000`（`Amp_x10` 单位 0.1°；1°=182.044 角度LSB）；**上限 `AMP_x10 ≤ 100` 即 10.0° → 1820 LSB**，`Sweep_ParamOk` 拒绝 >100。
- 输出 `θref = (SweepSinQ15[·] × AmpLSB) >> 15`，`|θref| ≤ 1820 LSB`。
- 连续扫频：点结束后不把相位清零，`SweepPhaseInc` 仍按最后频点累加；下一频点的 `[sweep,...]` 只改 `SweepPhaseInc` 和幅度目标。相位连续，且首点从 `phase=0`、`sin(0)=0` 起步，所以从空闲 0° 切入也不跳。
- 幅度斜坡：点间改幅值/回 0° 时 `SweepAmpNow` 以 4 LSB/ms 线性跟踪 `SweepAmpLSB`（满幅 10° 约 455 ms）；点间等待 2 s 无下一点才把目标幅度清零，最终回到固定 0°。

### 3.3 链路与协议（USART1 ↔ HC-04BLE，9600 8N1）

| 项 | 值 |
|---|---|
| STM32 侧 | USART1（PA9/PA10），9600 8N1 |
| 蓝牙模块 | HC-04BLE（BLE 透传，GATT 服务 `FFE0` / 特征 `FFE1`） |
| 蓝牙 ID | `C4:26:04:07:04:D0` |
| PC 侧 | `上位机/ble_link.py` 用 bleak 按蓝牙 ID 连接（Windows 无 COM 口），`--ble` 选择 |
| 文本输出 | 只有开机横幅 `BOOT 9600 bps` / `CMD: ...` 与 `[sweep,...]` 回执，无周期文本帧 |

指令与回执：

| 方向 | 内容 | 说明 |
|---|---|---|
| PC → 固件 | `[sweep,F_mHz,AMP_x10,SETTLE_ms,CAP_ms]` | 启动一个频点（需 K1 已使能）；`AMP_x10` 为角度幅值 0.1° 单位 |
| PC → 固件 | `[sweep,stop]` | 结束扫频，幅度平滑回 0°，**保持控制使能** |
| PC → 固件 | `[sweep,off]` | 紧急停机：关电流环并短路制动（同再按 K1） |
| 固件 → PC | `[sweep,start]` | 接受本频点，随后开始二进制流；点间连续时不重置控制/NCO |
| 固件 → PC | `[sweep,done]` / `[sweep,abort]` | 本频点采完（控制保持、点间载波保持）/ 倾角超 40°、轮速超 ±300 rpm 或异常中止 |
| 固件 → PC | `[sweep,stop]` / `[sweep,off]` | 响应 stop / off |
| 固件 → PC | `[sweep,nok1]` | 未按 K1 使能控制，启动被拒绝 |
| 固件 → PC | `[sweep,err]` | 参数超范围或格式非法 |

参数范围（`Sweep_ParamOk`）：

| 参数 | 范围 | 说明 |
|---|---|---|
| `F_mHz` | 1000…20000 | 1…20 Hz（最低 1 Hz，拒绝低频大摆幅） |
| `AMP_x10` | 1…100 | 角度幅值 0.1…10.0°（**硬限幅 10.0°**） |
| `SETTLE_ms` | 10…30000 | 建立时间 |
| `CAP_ms` | 200…60000 且为 **20 ms 整数倍** | 采集窗 |

例：`[sweep,1000,100,1000,3000]` = 1.0 Hz、θref 幅值 10.0°（Amp_x10=100）、建立 1000 ms、采集 3000 ms（150 帧）。

### 3.4 50 Hz 二进制帧（6 字节，小端）

```
80|seq7  refL refH  actL actH  chk
```

| 字节 | 含义 |
|---|---|
| 0 | `0x80 \| (seq & 0x7F)`：帧头最高位恒 1 + 7 位帧序号（0…127，50 Hz 下 2.56 s 回绕） |
| 1–2 | `REF`：角度环输出 ωref 的 20 拍均值，int16 小端，陀螺 LSB |
| 3–4 | `ACT`：陀螺 ω 的 20 拍均值，int16 小端，陀螺 LSB |
| 5 | `chk = 帧头 ^ refL ^ refH ^ actL ^ actH` |

上位机 `FrameDecoder` 逐字节滑动，帧头位不对或 `chk` 不符则丢该字节并计 `bad_chk`；序号按 mod 128 计 `seq_gaps`。每点期望帧数 `expected = CAP_ms / 20`。

---

## 4. 上位机软件

目录 `上位机/`（Python 3.12，依赖 numpy/scipy/matplotlib/bleak/pyserial；本机 `C:/Program Files/Python312/python.exe`）：

| 文件 | 作用 |
|---|---|
| `dds_phase_detector.py` | 32 位 NCO、Q15 1/4 波表折返、`DDSPhaseDetector.measure/loop_phasors`、`closed_to_open` |
| `ble_link.py` | bleak 按蓝牙 ID 连接 HC-04BLE（FFE1 通知/写），pyserial 风格接口，自动重连 |
| `ble_check.py` | 蓝牙链路自检：等广播→连接→写非法 `[sweep,0,0,0,0]` →期望 `[sweep,err]` |
| `rate_loop_sim.py` | 单频点、与固件测量链逐位一致的 1 ms 离散仿真：05 角度环（KpQ=20000）+ 角速度环（339/3/0）+ 对象 0.5 ms 子步 + 电流环一阶滞后 + 2 kHz 陀螺低通/量化 + NCO 角度表 + 20 拍均值/6 B 帧；点间连续载波和转向环只在实际固件里，不在此离线模型中 |
| `sweep_analysis.py` | 频点表、20 ms 网格相干时序、单点反推、`find_direct_pm`、模型 `loop_model/fit_loop_model` 外推、Bode 图 |
| `sweep_phase_margin.py` | 命令行主程序：`--ble`/`--port`/`--sim`、`--amp`（默认 10°）、逐点连续下发、`FrameDecoder`、鉴相、汇总、CSV/JSON/PNG/报告；识别 `[sweep,nok1]`，`--stop` 发 `[sweep,off]` |
| `self_test.py` | 7 项离线自检（波表、50 Hz 鉴相、T⇄L、6 字节帧解析、离散仿真 vs 连续模型、角度扫频 10°限幅、频点表/时序） |
| `results/` | 本次 `--sim` 14 点结果：`sweep_results.csv`、`.json`、`bode_phase_margin.png`、`sweep_report.txt` |
| `results_real*`、`results_test` | 历次实车测试目录 |

### 4.1 用法

```bash
cd 程序源码/08-扫频法测量角速度环相位裕度/上位机

# 1) 离线自检（无需硬件）
"C:/Program Files/Python312/python.exe" self_test.py

# 2) 离线仿真全流程（默认 14 点，1.0~4.9 Hz、θref ±10°）
"C:/Program Files/Python312/python.exe" sweep_phase_margin.py --sim

# 3) 接实车：按蓝牙 ID 连接 HC-04BLE（默认 C4:26:04:07:04:D0）
"C:/Program Files/Python312/python.exe" sweep_phase_margin.py --ble

#    改角度幅值（0.1~10.0°，默认 10.0）
"C:/Program Files/Python312/python.exe" sweep_phase_margin.py --ble --amp 3

#    只测单个频点先验证链路（如 4.8Hz）
"C:/Program Files/Python312/python.exe" sweep_phase_margin.py --ble --freq-start 4.8 --freq-stop 4.9

#    紧急停机（发 [sweep,off]，任何时候都可以发）
"C:/Program Files/Python312/python.exe" sweep_phase_margin.py --ble --stop

# 4) 或用 USB-TTL 接 PA9/PA10（9600 8N1；需先拔掉蓝牙模块）
"C:/Program Files/Python312/python.exe" sweep_phase_margin.py --port COM3
```

常用选项：`--amp 10`（角度°，≤10）、`--freq-start 1.0 --freq-step 0.3 --freq-stop 5`、`--settle-cycles 1`、`--min-cycles 3`、`--out results`、`--noise-lsb 2`（仿真加噪声）、`--title "..."`。角度幅值参数超出 0.1…10.0°、或 `--freq-start` 低于 1.0 Hz 时程序直接报错退出（与固件 `Sweep_ParamOk` 双重限制）。

输出默认 `results/`：`sweep_results.csv`（每点一行，含 `amp_deg_cmd/used`、`|L|`、`∠L`、`|T|`、`∠T` 等）、`sweep_results.json`、`bode_phase_margin.png`、`sweep_report.txt`。

### 4.2 实车操作与安全

1. 用 Keil 打开 `08-扫频法测量角速度环相位裕度/Project.uvprojx` 编译烧录（ARMCC V5，当前源码构建 0 Error / 0 Warning，固件 `Code=19100 RO=4796 RW=204 ZI=3556`）。  
   若下载报 `No Algorithm found for: 08000000H - ...`：`Options for Target → Debug → ST-Link Debugger → Settings → Flash Download → Programming Algorithm → Add → STM32F10x Med-density Flash`。
2. 确认车上 **H1 插 HC-04BLE**，PA9/PA10 **未接 ESP32 A 板串口**，编码器 PA0/PA1、PB6/PB7 已接好；电脑蓝牙打开；上电后模块灯闪（待连接）。固件仍无菜单/在线调参，俯仰轴不做零偏校准。**把车直立静止放好，按 K1**（PB10）启动控制；OLED 显示 `ARMED K1:STOP`、`ThRef = 0.0 deg`、`SpdL/R` 接近 0 时车应在 0° 附近平衡。再按一次 K1 立即停机。
3. 先跑 `ble_check.py` 确认蓝牙链路；再运行 `sweep_phase_margin.py --ble`。若没先按 K1，固件回 `[sweep,nok1]`，上位机打印“请先按车上 K1 使能控制”并停止后续频点。每点约（settle+cap+2 s），整轮约 1.5~2 分钟。
4. **安全注意**：角度环把 θref 限在 ±10°，车体仍会来回摆动（当前默认幅值 10°，幅度较大）并可能缓慢平移；转向环用编码器差速抑制自转，但不是航向角闭环。固件已加任一轮 |rpm|>300 自动停机；请在空旷处、有人看护、手边可断电的条件下进行，先尝试小振幅（如 `--amp 3`）或单点高频（`--freq-start 4.8 --freq-stop 4.9`）。任何异常立即按车上 K1，或运行 `--ble --stop`（发 `[sweep,off]`）；固件收到后关电流环并使两轮短路制动。
5. 正常每个频点 `[sweep,done]` 后控制保持使能、NCO 点间载波保持；上位机紧接着发下一频点即连续换频。整轮结束后上位机 finally 发 `[sweep,stop]`，车平滑回空闲 0° 并继续平衡；只有 `[sweep,off]`、K1、俯仰超 40° 或轮速超 ±300 rpm 才会撤驱动、短路制动。

---

## 5. 仿真结果（`results/` 历史 5° 结果；当前默认幅值已改为 10°）

工况：扫频 1.0~4.9 Hz（步进 0.3 Hz，共 14 点）、θref 幅值 5.0°（这是历史结果；当前代码默认 10.0°、上限 10.0°），NCO 硬限幅 5°，每点 20 ms 网格相干窗 ≥3 整周期，settle 1 周期（至少 500 ms）；仿真含 1 ms 量化、2 kHz 陀螺低通、Q12 角度环/角速度环 PID 与 ±1200 mA 限幅、20 拍均值与 6 字节帧，无额外噪声。

| f / Hz | θref / ° | 采集 / ms | `|L|` / dB | `∠L` / ° | `|T|` / dB | `∠T` / ° |
|---:|---:|---:|---:|---:|---:|---:|
| 1.0 | 5.0 | 3000 | +8.10 | −145.7 | +2.97 | −18.2 |
| 1.3 | 5.0 | 10000 | +8.36 | −138.8 | +2.43 | −19.5 |
| 1.6 | 5.0 | 2500 | +8.53 | −133.2 | +2.03 | −20.2 |
| 1.9 | 5.0 | 10000 | +8.60 | −128.8 | +1.72 | −20.7 |
| 2.2 | 5.0 | 5000 | +8.58 | −125.2 | +1.49 | −21.2 |
| 2.5 | 5.0 | 1200 | +8.49 | −122.4 | +1.32 | −21.7 |
| 2.8 | 5.0 | 2500 | +8.32 | −120.1 | +1.18 | −22.3 |
| 3.1 | 5.0 | 10000 | +8.11 | −118.2 | +1.06 | −23.0 |
| 3.4 | 5.0 | 5000 | +7.87 | −116.6 | +0.96 | −23.8 |
| 3.7 | 5.0 | 10000 | +7.60 | −115.3 | +0.88 | −24.6 |
| 4.0 | 5.0 | 1000 | +7.31 | −114.2 | +0.80 | −25.5 |
| 4.3 | 5.0 | 10000 | +7.01 | −113.4 | +0.73 | −26.5 |
| 4.6 | 5.0 | 5000 | +6.70 | −112.6 | +0.67 | −27.4 |
| 4.9 | 5.0 | 10000 | +6.39 | −112.0 | +0.60 | −28.4 |

**带内判定**：`|L|` 最小 +6.39 dB，始终高于 0 dB → 无带内 0 dB 穿越，`direct_pm = None`。

**模型外推（`extrapolated`）**：

| 量 | 拟合/外推值 | 标称/说明 |
|---|---|---|
| `G` | 151.391 | 标称 K=151.03（模型误差 +0.24%） |
| `ω0` | 17.621 rad/s | 标称 17.62 rad/s |
| `τ` | 3.355 ms | 等效滞后：陀螺 2 ms 低通 + 采样/电流环等 |
| 幅值拟合残差 RMS | 0.0006（log 比值） | 14 点 |
| 相位拟合残差 RMS | 0.051° | 14 点 |
| 穿越频率 `fc` | 12.512 Hz | 带外 |
| `∠L(fc)` | −111.53° | 带外 |
| **相位裕度 PM = 180° + ∠L(fc)** | **68.47°** | **模型外推，不是带内实测** |
| 增益裕度 | 60 Hz 网格内相位未再穿越 −180° | 视为足够大 |

与旧版 ωref 直接扫（5°/s）结果几乎一致（|L| 差 <0.02 dB、PM 68.45° vs 68.47°），验证了“角度环只做参考生成，T=ω/ωref 仍是角速度环闭环”的结论。

`self_test.py`：**7/7 通过**：
- 波表 vs 理想 sin：max 50.7 LSB、rms 25.5 LSB；
- 鉴相器（fs=50 Hz）：2.4 Hz 相干 6 周期（125 点）幅值误差 1.80 LSB、相位误差 0.0011°；+2 LSB 噪声下 1.77 LSB/0.0045°；Hann 1.80 LSB/0.0009°；
- `T ⇄ L` 往返误差 <1e-12；
- 6 字节帧解析（分片/坏帧/跳号/半帧）：7 帧、`bad_chk=12`、`gaps=1`；
- 离散仿真 vs 连续模型（0.6/1.5/3.0/4.8 Hz）：`Δ|L| ≤ 0.020 dB`，等效延迟 3.03~3.35 ms；
- 角度扫频 10°限幅：`10.0°→1820 LSB`、`1.0°→182 LSB`、越界钳到 100；1.0/4.9 Hz 仿真均 `abort=0`，θref 峰值 1820 LSB，1.0 Hz 仿真角峰值约 10.07°；
- 频点表 1.0~4.9 Hz 14 点与 20 ms 网格相干块校验通过（合计 81.9 s）。

固件编译结果（Keil ARMCC V5.06 update 5）：`".\Objects\Project.axf" - 0 Error(s), 0 Warning(s)`，  
`Code=19100 RO-data=4796 RW-data=204 ZI-data=3556`。

---

## 6. 已知限制与说明

- **带内看不到 0 dB 穿越**：05 角速度环穿越约 12.5 Hz，本任务扫频上限 4.9 Hz，因此 PM 只能模型外推；若实车存在未建模的高频动态，外推值需扩频到穿越附近复核。
- **角度限幅 10° 是参考幅值**：固件把 θref 硬限在 ±10.0°（`AMP_x10≤100`），当前默认幅值也是 10.0°；实际俯仰角在闭环跟踪下略有过冲（仿真 1 Hz 峰值约 10.07°），低于 40° 倒地保护，但摆幅比原来的 5° 明显更大，需同时留意 300 rpm 超速保护。
- **没有速度/位置环**：车体角度被角度环稳住、转向环用编码器差速把两轮转速拉齐，但轮子没有速度/位置刚度，连续摆频时车仍可能慢速平移；转向环反馈是 50 ms、约 2.94 rpm 分辨率的轮速差，不是航向角闭环，长时间仍可能有小角度漂移，需留出空间并看护。
- **蓝牙链路是 9600**：HC-04BLE 的 UART 不可改，所以回传限制在 50 Hz×6 B；如改用 USB-TTL，可在 `Serial.h` 提高 `SER_BAUD` 并同步调高采样率。
- **BLE 实时性**：300 B/s 设计下实际收帧有 0.2 s 级延迟，但参考/实际同帧同窗，不影响相位比值；若 `seq_gaps` 持续增长，检查模块阻塞或干扰。
- **俯仰轴无零偏校准、无按键菜单**：固件上电直接按固定符号与机械中值 619 解算，俯仰初始偏置无法在线校准；转向环不用陀螺 GZ，因此不需要偏航零偏校准。车体上电时应尽量保持直立、静止。
- **超速阈值**：任一轮实测输出轴转速 |rpm| > 300 即停机，按 50 ms 编码器窗口判断（约 103 个计数）；这是硬停机，不是速度闭环限幅。
- **K1 是唯一的控制使能源**：上电不自动闭环；未按 K1 时 `[sweep,...]` 返回 `[sweep,nok1]`，`[sweep,stop]` 只结束扫频不会使能控制。正常扫完停在 0° 平衡，要完全停机需按 K1 或发 `[sweep,off]`。
- **连续扫频依赖上位机及时下发下一点**：点间载波只在 2 s 内保持；超过后自动平滑回 0°，下一频点仍可启动，但不再是同一段连续相位。

---

## 7. 精简与回调记录：实车复盘、删除清单与本次加回项

旧版 08 在 05 基础上加 `MENU_SWEEP` 页，保留完整的直立/速度/转向环、按键、LED、BlueSerial、OLED 多页菜单、零偏校准、在线调参等。前两轮实车扫频（ωref 直接扫）全部失败：

- 第一次：所有频点 `abort` 或跳过；第二次（重测）：0.3 Hz/30°/s 收到 119/500 帧即 `abort`；
- `ble_check.py` 已证实 9600 蓝牙双向链路 PASS，问题不在链路而在**物理**：直接扫 ωref 时角速度环单独闭环、没有角度刚度，ωref 的积分就是车体倾角偏置；30°/s 时 0.3 Hz 峰值倾角约 54.7°、电流约 1.98 A，超过 40° 保护与 ±1200 mA 限幅；即使降到 5°/s，0.3 Hz 峰值倾角仍约 9.1°，实车仍可能倒车/跑走。
- 因此先按用户要求把 08 除扫频之外的 05 代码全部删除（旧版备份在 `.workbuddy/backup/08_before_slim_20261226/`），随后又把激励从 ωref 直接扫改成“θref 角度扫频 + 05 角度环闭环”，θref 硬限幅 5°。

| 类别 | 已删除/调整内容 |
|---|---|
| 整文件（10 个） | `Hardware/BlueSerial.c/.h`、`Encoder.c/.h`、`Key.c/.h`、`LED.c/.h`、`SpeedLoop.c/.h`，并从 `Project.uvprojx` 移除对应 `<File>` 条目（其中 `Key.c/.h` 随后按 §7.1 加回） |
| 角度/速度/转向/位置环 | `Attitude.c/.h` 的零偏校准与 `Omega01`；`Balance.c/.h` 中速度/转向/位置环及 `Balance_SetEnable`；**保留** 05 角度环 `AngleLoop_Update` 与角速度环 `RateLoop_Update`（转向环后按 §7.1 以编码器差速加回） |
| 电流环里的非扫频部分 | 反电动势前馈（`CurFfL/R`、`SpdFiltL/R`、`CurrentLoop_SetEMF`、`CurrentLoop_Limit`）与阶跃测 τ（`TC_*`） |
| 外设/交互 | 按键、LED、编码器测速、BlueSerial、OLED 多页菜单、在线调参、摇杆、示波文本帧（`[plot,...]`）（K1、编码器测速后按 §7.1 加回） |
| 电机/串口里的非扫频部分 | `Motor_SetPWM`、反电动势测速；`Serial` 的非扫频解析等，只留扫频协议与 6B 二进制流 |

### 7.1 本次回调：K1 启动、编码器差速转向、连续扫频

在精简版基础上按实车需求加回 **最少** 的稳定/操作环节，没有恢复速度环、位置环、LED、菜单、在线调参等：

- **K1 启动**：从 07D 复制 `Hardware/Key.c/.h` 并登记到工程；`Key_Tick` 放进 TIM1 1 ms 分支，主循环只处理 K1。上电停机，第一次 K1 清 PID、开电流环、使能控制并固定 θref=0°；第二次 K1 立即 `Control_Stop()` 短路制动。未使能时 `[sweep,...]` 回 `[sweep,nok1]`。
- **编码器差速转向**：加回 `Hardware/Encoder.c/.h`（TIM2/TIM4，50 ms 取增量）；`main` 用 `ENC_TO_RPM_Q12=12042` 换算 `SpdActL/R`，转向环 `TurnLoop_Update(0, SpdActL−SpdActR, &PidTurn)` 目标 0 rpm、输出差模 ±600 mA，与直立共模并联合成后单轮钳 ±1200 mA。反馈不再用陀螺 GZ/零偏，`Att_YawRaw` 和 GZ 自动零偏代码已删除。任一轮 |rpm|>300 置 `SpeedStop` 停机。
- **连续扫频**：`Sweep` 增加点间载波 `SweepCarrierOn/SweepAmpNow/SweepHoldMs`。首点从 phase=0、sin(0)=0 全幅起步；点结束后 NCO 相位保持并继续按最后频率输出（不再回 0），下一点 `Sweep_Start` 只换频、不重置相位/PID/电流环；2 s 内无新点则幅度按 4 LSB/ms 平滑归零回空闲 0°。`[sweep,stop]` 仅结束扫频并保持控制，`[sweep,off]`/K1 才停机。
- **上位机**：`sweep_phase_margin.py` 识别 `[sweep,nok1]`（提示按 K1 并停止剩余频点），`--stop` 改发 `[sweep,off]`，正常 finally 发 `[sweep,stop]` 让车回 0° 平衡；原逐点流程和鉴相算法未改。

---

## 8. 文件清单

```
程序源码/08-扫频法测量角速度环相位裕度/
├─ README.md                      本文件
├─ Project.uvprojx                Keil 工程（含 K1/扫频/转向链路文件）
├─ Hardware/
│  ├─ Sweep.c / Sweep.h           NCO 角度激励（当前上限 ±10°）+ 50Hz/6B 回传 + 状态机 + 点间连续载波
│  ├─ Balance.c / Balance.h       05 原样 AngleLoop_Update + RateLoop_Update + 编码器差速 TurnLoop_Update
│  ├─ Attitude.c / Attitude.h     2kHz 低通 + 1kHz 互补滤波（只用俯仰轴，转向不用 GZ）
│  ├─ Key.c / Key.h               K1/K2/K3/K4 按键采样，主循环只用 K1 启停
│  ├─ Encoder.c / Encoder.h       左 TIM2 / 右 TIM4 编码器接口，50ms 增量
│  ├─ CurrentLoop.c / CurrentLoop.h  20kHz 电流环（已删前馈/阶跃测试）
│  ├─ Motor.c / Motor.h           Motor_Init / Motor_SetDuty
│  ├─ Serial.c / Serial.h         USART1 9600：TX 环、[sweep,...]、6B 流
│  ├─ ADC.c/.h、PWM.c/.h、MyPID.c/.h、MySPI.c/.h、LSM6DS3.c/.h、OLED.c/.h、OLED_Data.c/.h
│  └─ （已删：BlueSerial/LED/SpeedLoop）
├─ System/                        Delay.c/.h、Timer.c/.h
├─ User/                          main.c、MyMath.c/.h、stm32f10x_conf.h、stm32f10x_it.c/.h
├─ 上位机/
│  ├─ dds_phase_detector.py       数控鉴相器（NCO + 正交解调）
│  ├─ ble_link.py                 HC-04BLE 蓝牙透传适配（bleak，按蓝牙 ID 连接）
│  ├─ ble_check.py                蓝牙链路自检
│  ├─ rate_loop_sim.py            05 角度环+角速度环 1ms 离散仿真（角度扫频，当前上限 ±10°）
│  ├─ sweep_analysis.py           相干时序、反推开环、模型外推、Bode 图
│  ├─ sweep_phase_margin.py       主程序（--ble / --port / --sim）
│  ├─ self_test.py                7 项离线自检
│  ├─ self_test_report.txt        自检输出（7/7 PASS）
│  ├─ results/                    历史仿真 14 点（1.0~4.9 Hz，角度±5°）结果（csv/json/png/txt）
│  └─ results_real*/              历次实车测试记录
└─ _build_cli.log                 Keil 命令行编译日志（0 Error 0 Warning）
```
