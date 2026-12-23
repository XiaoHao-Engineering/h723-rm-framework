# 4 轴机械臂舵机 DEMO（3×MG996R + 1×MG90S）

> 上层代码在 `application/demo/arm_demo.c`，开关在 `application/robot_def.h` 的
> `DEMO_ARM_ENABLE`。**没有改 `application/rm_example/` 里的任何一行**，也没动
> `Core/`（CubeMX 生成区）。

---

## 1. 先回答："CubeMX 要怎么配？"

**不用配。** 板载 4 路 PWM 的定时器是工程里**故意**放在 bsp 层手工初始化的，
目的就是"以后用 CubeMX 重新生成代码也不会被覆盖"：

- [`bsp/bsp_board.c:10`](../bsp/bsp_board.c) 的注释写得很清楚：
  > CubeMX 的 tim.c 只初始化了 TIM3(IMU 加热电阻)，板载 4 路 PWM 与蜂鸣器用的
  > TIM1/TIM5/TIM12 由 bsp 自行初始化。
- [`bsp/bsp_board.c`](../bsp/bsp_board.c) 里 `BoardPWMHardwareInit()` 把
  **TIM1/TIM5 都配成 1 MHz 计数、ARR=19999，也就是 50 Hz 标准舵机帧**；
- 上电时 `BSPInit()` 已经调用它，并顺手打开了 5V 输出（PC15）。

如果把 TIM1/TIM5 也配进 CubeMX，会出现两套初始化（CubeMX 的 `MX_TIMx_Init`
一次 + bsp 再一次），PSC/ARR 互相覆盖，反而更容易出问题。**保持现在的样子最稳。**

### ⚠️ 一个必须知道的坑：PA0/PA2 不能用 TIM2

板子丝印上写的是 `PA0 = TIM2_CH1`、`PA2 = TIM2_CH3`，但本工程的 **TIM2 是 HAL
的时基（`HAL_GetTick` 用的那个定时器）**，见 `RM.ioc`：

```
NVIC.TimeBase=TIM2_IRQn
NVIC.TimeBaseIP=TIM2
```

所以同一个引脚必须换复用功能：**PA0 → TIM5_CH1、PA2 → TIM5_CH3**（CubeMX 数据库里
这两个引脚的 AF2 就是 TIM5）。工程里已经是这么做的，直接用就行。

### 4 路 PWM 与引脚（按板子丝印从左到右排列）

| 板载输出 | 丝印引脚 | 定时器通道 | 本 demo 里的关节 |
|---|---|---|---|
| PWM3 | PA0  | TIM5_CH1 | yaw 底座旋转（MG996R） |
| PWM4 | PA2  | TIM5_CH3 | 前后运动（MG996R） |
| PWM1 | PE9  | TIM1_CH1 | 连杆上下（MG996R） |
| PWM2 | PE13 | TIM1_CH3 | 夹爪（MG90S） |
| SBUS | PD2  | UART5_RX | DR16 接收机（DBUS 100k 8E1） |

> 想换关节顺序：改 `arm_demo.c` 顶部 `arm_cfg[]` 表里的 `pwm` 字段即可，
> 丝印和代码是解耦的。

---

## 2. 接线

```
DR16  S.BUS ──────► 板载 SBUS 的 S
      5V     ──────► SBUS 的 5V
      GND    ──────► SBUS 的 GND

MG996R ×3 + MG90S:
      信号(橙/白) ──► PWM1..PWM4 的 S
      电源(红)   ──► 外部 6V BEC 的 +      ← 见第 5 节，不要接板载 5V
      地(棕/黑)  ──► 外部 6V BEC 的 -  并且  ──► 板载 GND（必须共地！）
```

---

## 3. 编译与烧录

```powershell
cd C:\Users\xhao0\Desktop\我的达妙

# DEMO 固件（不是 RM 示例）
cmake -S . -B build\Demo            # 新增了文件，需要重新 configure 一次
cmake --build build\Demo            # 产出 build\Demo\RM.elf

# 烧录（DAPLink）
openocd -f openocd_dap_faed.cfg -c "init" -c "program build/Demo/RM.elf verify reset exit"
```

> ⚠️ `CMakePresets.json` 里的 `Debug` 预设是 `USE_RM_EXAMPLE=ON`（RM 示例），
> 别用它编机械臂固件；用 `build\Demo` 这个目录。

---

## 4. 上电与标定步骤（**第一次一定要做**）

### 4.1 上电前

1. **把机械臂摆到中位附近**。舵机上电后只会朝代码里的 `boot_us`（默认 1500µs）
   走，它不知道当前在哪；摆在中位可以把这次"抢位"的幅度降到最小。
2. 先不装重负载，空载标定。

### 4.2 看日志确认在线

RTT 或 USART10（921600）应该看到：

```
[arm] servo pwm started: pwm1/2=PE9/PE13(tim1) pwm3/4=PA0/PA2(tim5), 50Hz
[arm] boot pose = center(1500us), waiting for sticks centered (300ms)
[arm] sticks centered -> ARMED, servos enabled
[arm] rc=1 armed=1 l=0/0 r=0/0 | out 1500 1500 1500 1500 | lock=00
```

- `rc=0`：DR16 没通（检查接线/供电/波特率，或看 `[rc] remote control lost`）。
- `armed=0`：摇杆没回中，或还没保持 300ms —— **这是上电互锁，防止摇杆没回中时机械臂自己动。**

### 4.3 标定方向

推左摇杆上下，看日志里 `out` 第 2 个数（fwd）是不是朝你期望的方向变。
反了就把 `arm_cfg[]` 里对应关节的 `dir` 从 `+1` 改成 `-1`。

### 4.4 标定软限位（最重要）

1. 摇杆慢慢推到接近机械限位，**在顶死之前停住**；
2. 记下日志里该关节的 `out` 值（比如 1830）；
3. 把 `arm_cfg[]` 里这个关节的 `hi_us` 设成 `1830 - 50 = 1780`，`lo_us` 同理；
4. 重新编译烧录，再推到底 —— 应该在 1780 就停住，绝不顶机械限位。

> 默认值 `1000~2000`（夹爪 `1100~1900`）是**保守值**，只覆盖中间 90°。
> 你的机构如果行程更大，按上面的方法实测后放宽；**永远留 30~50µs 余量**。

### 4.5 验证限位锁定

把某个关节推到软限位后**继续推住 0.5 秒**，应该看到：

```
W: [arm] fwd hit UPPER limit (400ms) -> locked, back off 40us
```

之后：继续往这个方向推 → 不动（指令被吃掉）；往反方向推 → 立刻动。
这就是你要的"超过安全值若干秒后，该方向不再响应，反方向迅速响应"。

---

## 5. 供电：这一节比代码重要

板载 5V 是 **5V@2A**（说明书第 6 页），而：

| 舵机 | 堵转电流（6V） | 数量 | 峰值合计 |
|---|---|---|---|
| MG996R | ≈2.5 A | 3 | 7.5 A |
| MG90S | ≈0.7~1.5 A | 1 | 1.5 A |

**四个舵机同时受力 → 接近 9 A，板载 5V 会被拉崩**，表现为：板子复位、舵机抖、
DR16 掉线、日志乱码。

正确做法：

- 用 **6V / 8~10A 的 UBEC** 单独给舵机供电；
- BEC 的 GND 必须和主板 GND 接在一起；
- 舵机电源入口并 **1000µF 电解 + 0.1µF 瓷片**；
- 不要把板载 5V 和外部 BEC 直接并联（会倒灌），二者选一个。

> 只做"空载转一下"的验证时，板载 5V 勉强能带 1~2 个舵机；一旦装机构就必须外供。

---

## 6. 安全机制（代码里已经实现）

| 机制 | 参数（`arm_demo.c` 顶部） | 作用 |
|---|---|---|
| 软限位 | `lo_us` / `hi_us` | 指令永远不出安全行程 |
| 限位判定+锁定 | `lock_ms = 400` | 顶住 400ms 判定"到限位了"，该方向锁死 |
| 限位回退 | `backoff_us = 40` | 判定后往回退 ~7°，**卸掉顶死的力，不让舵机堵转** |
| 反向解锁 | `ARM_UNLOCK_STICK = 150` | 反向推过 23% 立刻解锁，反向不受惩罚 |
| 减速带 | `ARM_LIMIT_ZONE_US = 150` | 接近限位自动减速，减少撞击 |
| 速率限制 | `rate_us_s ≈ 900` | 约 160°/s，限制换向电流 |
| 上电互锁 | `ARM_ARM_HOLD_MS = 300` | 摇杆回中才允许动 |
| 掉线冻结 | `RemoteControlIsOnline()` | 接收机掉线 → 目标冻结，舵机保持原位不掉臂 |

### 关于"扭矩限制"必须说清楚

MG996R / MG90S **没有电流或扭矩反馈引脚**，软件读不到"现在用了多大力"。
所以严格意义上的"扭矩超过 X 就限流"在这两款舵机上**做不到**。

这里实现的是**指令层面**的等价保护：舵机之所以会堵转，绝大多数情况是"人一直
往限位方向推"或"撞到机械限位"，于是用"指令顶到边界 + 持续时间"作为判据，
超时后锁方向并回退卸力。它保护的是**自己把自己顶死**这一类工况。

**它保护不了的是外部碰撞**（机械臂打到桌子、被同学按住、夹爪夹到硬物）。
要覆盖这一类，只能加硬件：

1. 舵机电源串 **0.01Ω 采样电阻 + INA181/ACS712**，接一路 ADC，
   在 `ArmDemoTask()` 里读到过流就调用同样的锁定逻辑（预留了扩展位置）；
2. 或者机械上加 **舵机保护器/扭簧/离合器**，超力打滑；
3. 夹爪建议不要"一直夹紧"，给一个略小于完全闭合的角度即可。

---

## 7. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| 舵机不动，`out` 在变 | 信号没接对 / 舵机没供电 | 量 PWM 脚有没有 50Hz 方波；查 5V/BEC |
| 舵机一直抖、嗡嗡响 | 供电不足或顶在限位上 | 外供 6V；把 `hi/lo` 收窄 |
| 一推就锁 | `hi_us/lo_us` 设得比机械行程小 | 重新标定 |
| `rc=0` 一直离线 | DR16 接错口/没配对/波特率 | 接 SBUS 口；`UART5` 必须是 100000-8E1 |
| `rc=0`，接线确认无误 | 板子这批没装反相器 / 接收机是标准 SBUS | 把 `modules/remote/remote_control.c` 顶部的 `RC_UART_RX_INVERT` 改成 1 再试 |
| 方向全反 | `dir` 符号 | 改 `arm_cfg[]` 的 `dir` |
| 上电瞬间猛甩一下 | 舵机上电会朝 `boot_us` 走 | 上电前把臂摆到中位；或改 `boot_us` 匹配停放姿态 |
| 烧录后没反应 | 用了 `Debug` 预设（RM 固件） | 用 `build\Demo` |

---

## 8. 想改回原来的 SMC 电机 demo

`application/robot_def.h`：

```c
#define DEMO_SMC_GM6020_ENABLE 1
#define DEMO_ARM_ENABLE        0
```

重新 configure + 编译即可。两个 demo 互斥，同时为 1 时 SMC 优先（`#if` 顺序）。
