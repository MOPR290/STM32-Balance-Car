# 08B-角速度环 PI 相位滞后测量（±10° 角度扫频）

项目 08B 目录名沿用“对角速度扫频”，但当前功能已改为：**继续输出 ±10° 角度指令，用 05 角度环稳住车体，测量角速度环 PI 控制器从输入到输出的相位滞后**。

与项目 08 的关键区别是串口数据通道：

| 通道 | 变量 | 单位 | 含义 |
|---|---|---|---|
| 第 1 通道 | `ωref`（`BalRateRef`） | 陀螺 LSB（1 LSB = 8.75 mdps） | 角度环输出，送给角速度 PI 的输入 |
| 第 2 通道 | 电流指令（`BalCurCmd`） | mA | 角速度 PI 输出（限幅 ±1200 mA，未叠加转向差模） |

## 测量与相位定义

角度环保持闭合：NCO 产生目标俯仰角 `θref`（当前默认 ±10°，硬上限 ±10°），经 05 角度环 `AngleLoop_Update` 生成 `ωref`，再送 05 角速度环 `RateLoop_Update`，后者输出电流指令 `BalCurCmd`。

上位机对 `-ωref` 与电流指令做同一 NCO 起点、同一 20 ms 均值、同一采集窗下的正交鉴相：

```text
H(jω) = X_i / (-X_ωref)
phase_lag_deg = -∠H(jω)
```

- **相位滞后为正**：电流指令滞后于 `-ωref`；
- **相位滞后为负**：电流指令超前于 `-ωref`；
- 重点观察 **1.5–3 Hz**，滞后越小越好。

当前离线仿真（14 点、±10°、1.0–4.9 Hz）中，该相位在 **1.5–3 Hz 为约 -71.8° ～ -71.2°**（负值表示电流指令超前 `-ωref`），1.0–4.9 Hz 全段约 -73.1° ～ -67.6°，随频率升高缓慢收敛。仿真残差约 0.1%～0.3%。

> 注意：这是按当前要求记录的 **`-ωref` → 电流指令** 相位，包含角度环和车体对象的作用，不等同于“PI 误差 `E=ω_act-ω_ref` → 电流”的控制器自身相位。若要单独观察 PI 控制器自身相位，需要再把 `E` 作为第三个通道发送；当前固件按要求只发送 ωref 与电流指令。

## 固件改动

- **激励**：恢复为 ±10° 角度扫频；`Sweep.c` 使用角度单位，`AMP_x10=100` 对应 10.0°（1820 LSB），最低频率 1 Hz。
- **回到角度环**：扫频/空闲都经 `AngleLoop_Update` 生成 ωref，不再直接注入 ωref。
- **遥测第二通道**：`Sweep_Tick1ms(BalRateRef, BalCurCmd)`，第二通道由原陀螺实际角速度改为角速度 PI 输出电流指令。
- **陀螺仪校准保留**：控制关闭时按 K2，只校准陀螺三轴零偏 1 s；**加速度计不校准**；K1 仍负责启停；校准期间禁止 K1 启动。
- **保留**：K1 启停/空闲 θref=0°、50 ms 编码器两轮差速转向（目标 0 rpm、差模 ±600 mA，不用陀螺 GZ）、连续多频点（NCO 相位保持）、轮速停机保护（当前 `SPD_LIMIT_RPM=500`，用户实际值）、40° 倾倒保护、串口 TXE 修复。
- 机械中值 `BAL_MECH_CENTER=0` 为当前实际车体值，不做自动校准。

## 串口协议

USART1 9600 8N1 → HC-04BLE（FFE0/FFE1，默认蓝牙 ID `C4:26:04:07:04:D0`）。

| 方向 | 内容 |
|---|---|
| PC → 固件 | `[sweep,F_mHz,AMP_x10,SETTLE_ms,CAP_ms]`：启动频点；`AMP_x10` 单位 0.1°，允许 1..100；需 K1 已使能 |
| PC → 固件 | `[sweep,stop]`：结束扫频、幅度平滑回 0、保持角度平衡 |
| PC → 固件 | `[sweep,off]`：紧急停机（关电流环、两轮短路制动） |
| 固件 → PC | `[sweep,start]` / `[sweep,done]` / `[sweep,abort]` / `[sweep,nok1]` / `[sweep,err]` |

二进制帧仍为 6 字节、50 Hz、每 20 ms 取均值、每 10 帧 60 B 突发：

```text
80|seq7  refL refH  actL actH  chk
chk = (80|seq7) ^ refL ^ refH ^ actL ^ actH
ref = ωref（陀螺 LSB，角速度 PI 输入）
act = BalCurCmd（mA，角速度 PI 输出）
```

**与项目 08 的协议区别**：帧格式不变，但 `act` 字段含义从“陀螺实际角速度”变成“电流指令”；旧的上位机分析不能直接用于本工程。

## 上位机

目录 `上位机/`：

- `sweep_phase_margin.py`：主程序，默认 14 点 **1.0, 1.3, …, 4.9 Hz**、角度幅值 **10°**；记录 `-ωref → 电流指令` 相位滞后，并统计 1.5–3 Hz 重点区间。
- `sweep_analysis.py`：`analyze_pi_lag` 计算相位滞后，`save_pi_lag_plot` 画相位滞后曲线并高亮 1.5–3 Hz；旧的 T/L 开环函数仅作历史保留，不参与当前流程。
- `rate_loop_sim.py`：05 角度环 + 角速度环 1 ms 离散仿真；回传帧的第二个通道为电流指令，用于离线验证。
- `self_test.py`：7 项离线自检（NCO、DDS、相位定义、帧解析、电流通道一致性、角度幅值/稳车、频点表）。
- `ble_link.py` / `ble_check.py` / `dds_phase_detector.py`。

实车操作：

```bash
cd 程序源码/08B-对角速度扫频/上位机
python sweep_phase_margin.py --ble --out results_real_10deg
# 只看 1.5~3 Hz 时可改频点参数，例如：
python sweep_phase_margin.py --ble --freq-start 1.5 --freq-step 0.1 --freq-stop 3.1 --amp 10 --out results_real_focus
# 紧急停机
python sweep_phase_margin.py --ble --stop
# 离线仿真
python sweep_phase_margin.py --sim
```

1. 保持车体静止，必要时先按 **K2** 做 1 s 陀螺仪校准；加速度计不校准。
2. 按 **K1** 使能控制，车体在 0° 附近平衡。
3. 运行上位机；`--ble` 默认蓝牙 ID。
4. 扫频结束由脚本发送 `[sweep,stop]`，控制保持；异常按 K1 或 `--stop` 发 `[sweep,off]`。

## 离线仿真结果

`python sweep_phase_margin.py --sim`（±10°，1.0–4.9 Hz，14 点）全部 `done`：

| f / Hz | ωref / (°/s) | Icmd / mA | 相位滞后 / ° |
|---:|---:|---:|---:|
| 1.0 | 44.86 | 405.98 | -73.060 |
| 1.3 | 58.03 | 409.21 | -72.151 |
| 1.6 | 67.57 | 402.92 | -71.787 |
| 1.9 | 73.70 | 393.49 | -71.658 |
| 2.2 | 77.50 | 385.31 | -71.537 |
| 2.5 | 79.77 | 379.68 | -71.445 |
| 2.8 | 81.19 | 378.34 | -71.151 |
| 3.1 | 82.12 | 379.56 | -70.790 |
| 3.4 | 82.68 | 383.08 | -70.386 |
| 3.7 | 83.01 | 388.41 | -69.918 |
| 4.0 | 83.23 | 395.16 | -69.367 |
| 4.3 | 83.25 | 403.12 | -68.845 |
| 4.6 | 83.23 | 411.99 | -68.250 |
| 4.9 | 83.16 | 421.53 | -67.611 |

- 重点 1.5–3 Hz（1.6、1.9、2.2、2.5、2.8 Hz）：`-71.79° ~ -71.15°`，中位 `-71.54°`；
- 1.5–3 Hz 内电流指令幅值约 378～403 mA，ωref 约 67～81 °/s；
- 信号残差：ωref 约 0.13%～0.32%，电流指令约 0.16%～0.32%；
- `self_test.py`：**7/7 PASS**。

## 编译

Keil MDK / ARMCC V5.06 update 5：

```
".\Objects\Project.axf" - 0 Error(s), 0 Warning(s)
Program Size: Code=19536 RO-data=4796 RW-data=216 ZI-data=3568
```

## 关键文件

- `User/main.c`：角度扫频控制、K1/K2、遥测改为 `ωref` 与 `BalCurCmd`
- `Hardware/Sweep.c/.h`：角度 NCO、50 Hz 6 字节回传、连续载波
- `Hardware/Attitude.c/.h`：俯仰融合 + 只校陀螺的零偏校准
- `Hardware/Balance.c/.h`：角度环、角速度环、编码器转向环
- `上位机/sweep_phase_margin.py`、`sweep_analysis.py`、`rate_loop_sim.py`、`self_test.py`
