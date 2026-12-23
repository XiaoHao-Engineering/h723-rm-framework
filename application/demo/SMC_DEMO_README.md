# GM6020 + SMC 正弦跟踪 Demo（MC02 / 达妙 H7）

## 1. 这是什么

在 `application/demo` 里新增的单电机测试 app：

```text
user_waveform 产生 sin(2πft)
  -> target = 上电角度 + 幅值*sin
  -> SMC 计算电流指令 counts
  -> 电流限幅 + 斜率限幅
  -> DJIMotor 输出钩子写 current_cmd
  -> 电机模块统一发 GM6020 0x1FF
```

- 控制器：**SMC**（滑模面 `s = de + C*e`，到达律 `u = J*(target_ddot + C*de + K*s + epsilon*sat(s/phi))`）
- 电机：GM6020，**开环电流模式**（`OPEN_LOOP`），SMC 直接算电流，不经过模块里的 PID
- 频率：SMC 在 1 kHz 的 `MotorTask` 里跑；不新增定时器/中断
- 输出：VOFA+（USART10，921600，justfloat，6 通道，50 Hz）

## 2. 接线（第一次上电前核对）

| GM6020 | MC02 |
| --- | --- |
| 24V+ / 24V- | 外部 24V 电源（注意共地） |
| CANH | CAN2 的 CANH（PB6 是 TX，PB5 是 RX；以板子丝印为准） |
| CANL | CAN2 的 CANL |
| GND | MC02 GND（必须共地） |

- GM6020 的 ID 拨码/Assistant 设为 **1**（与 `SMC_DEMO_ID` 一致）。
- MC02 的 5V 输出由 `BSPInit()` 打开（CAN 收发器供电）。
- 如果 6020 实际接在 CAN1（PD0/PD1）或 CAN3（PD12/PD13），只改 `smc_demo.h` 的 `SMC_DEMO_CAN`。
- 总线两端建议有 120Ω 终端电阻；只有一台电机时，MC02 板端和电机端各一个（按实际板子跳线）。

## 3. 编译

```powershell
cmake -S . -B build/Demo
cmake --build build/Demo --parallel
```

产物：

```text
build/Demo/RM.elf
build/Demo/RM.hex
build/Demo/RM.bin
```

## 4. VOFA+ 设置（当前为 USART1 / COM33 方案）

- 串口：USART1（DAPLink 的 UART → **COM33**），**115200**，8N1
- 协议：JustFloat
- 通道数：**6**
- 文本日志已挪到 USART10（PE3=TX / PE2=RX，921600）；不接也不影响 VOFA。
  如果以后接 USB-TTL 到 USART10 看日志，注意那是**文本**，不要和 VOFA 混在同一个口。

| 通道 | 含义 | 单位 |
| --- | --- | --- |
| 1 | target 目标角度 | deg |
| 2 | actual 实际角度（total_angle） | deg |
| 3 | error = target - actual | deg |
| 4 | SMC 电流指令 | counts（±16384 对应模块满量程） |
| 5 | 滤波后的角速度 | deg/s |
| 6 | 电机反馈电流 | counts |

## 5. 初始参数（都在 `smc_demo.h`）

| 宏 | 默认 | 说明 |
| --- | ---: | --- |
| `SMC_SINE_AMP_DEG` | 15 | 正弦幅值；20° 时峰值受机械/负载限制，先降到 15° |
| `SMC_SINE_FREQ_HZ` | 0.5 | 正弦频率（0.5 Hz = 2 s 一个周期） |
| `SMC_SOFT_START_S` | 2.0 | 幅值/电流限幅软启动 |
| `SMC_CURRENT_LIMIT` | 2000 | 电流限幅 counts；不转就加到 4000~6000 |
| `SMC_CURRENT_SLEW` | 60000 | 方波边沿电流斜率 counts/s（正弦版 20000） |
| `SMC_CMD_LPF` | 0.0 | 电流指令一阶低通，0=关闭，0.8=平滑 |
| `SMC_C` | 8 | 滑模面系数 |
| `SMC_K` | 4 | 趋近律线性项 |
| `SMC_EPSILON` | 120 | 切换项 |
| `SMC_J` | 1 | 等效增益 |
| `SMC_KA` | 1.0 | 目标加速度前馈缩放 |
| `SMC_KFF` | 12 | 目标位置前馈 counts/deg（只跟 target，不放大测速噪声） |
| `SMC_KVF` | 3 | 目标速度前馈 counts/(deg/s)，补相位滞后 |
| `SMC_BIAS` | 220 | 方波低平台负载补偿：上平台 0，下平台 -220 counts（正弦版 90） |
| `SMC_SAT_PHI` | 5 | 饱和函数边界层（deg/s） |
| `SMC_VEL_LPF` | 0.95 | 速度低通，越接近 1 越平滑 |

等效 PD：`Kp = J*K*C = 32`，`Kd = J*(C+K) = 12`。

## 6. 第一次上电步骤

1. 电机**空载、固定好**，24V 电源串一个可调限流（建议先 1A）。
2. 烧录 `RM.hex`，打开 RTT 和 VOFA+。
3. 上电后先看 RTT：
   - `[smc] GM6020 id=1 registered`：初始化成功；
   - `[smc] motor online, angle0=...`：收到第一帧反馈，开始软启动；
   - `[smc] motor lost`：ID/接线/终端电阻有问题，先别上电。
4. 正常情况下，2 s 内幅值从 0 长到 20°，之后 target/actual 应该是两条正弦，error 很小，电流 < 2000 counts。
5. **手放在电源开关上**：如果 1 s 内往一个方向猛冲、error 越来越大，立刻断电——这是方向反了，把 `smc_demo.c` 里的 `motor_reverse_flag` 改成 `MOTOR_DIRECTION_REVERSE`（或 `feedback_reverse_flag`）再试。

## 7. 调参方向

| 现象 | 先调 |
| --- | --- |
| 不动/跟不上 | `SMC_CURRENT_LIMIT` 加到 4000~6000；`SMC_K`/`SMC_C` 加一点 |
| 高频抖 | `SMC_EPSILON` 降、`SMC_SAT_PHI` 加、`SMC_VEL_LPF` 加到 0.97 |
| 超调/来回摆 | `SMC_K` 降、`SMC_C` 降、`SMC_CURRENT_SLEW` 降 |
| 稳态有差 | `SMC_EPSILON` 加一点（会变抖），或加积分 |
| 声音大/发热 | 降 `SMC_CURRENT_LIMIT`、降 `SMC_EPSILON` |

## 8. 安全保护

- 反馈离线：输出强制 0；
- `|error| > 60°` 或 `|speed| > 400°/s`：输出 0，并在下次在线时重新记录角度基准；
- 电流限幅 + 斜率限幅 + 2 s 软启动；
- 没有新增中断/定时器，SMC 跑在现有 1 kHz `MotorTask` 里。

## 9. 注意

- 这是**开环电流** demo：SMC 的输出直接是 GM6020 的电压/电流指令 counts，不是角度环。
- `angle0` 是上电后第一帧的角度；正弦是**相对上电位置**的，不是绝对 0°。
- `dji_motor` 的 `total_angle` 第一帧可能因为跨半圈判据出现 ±360° 偏移，但 target/actual 用同一个基准，**相对跟踪不受影响**；VOFA 上看到 -140 而不是 220 是正常的。
- 当前 demo 关闭了 IMU / 遥控 / 蜂鸣器，只保留 LED + VOFA，以减少启动时间和中断负载。
