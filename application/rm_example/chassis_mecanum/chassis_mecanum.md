# 四轮麦克纳姆轮底盘（O 型布局）

参考 `C-Board` 工程移植到 STM32H723 + DM-MC-Board02 的四轮麦轮底盘底层驱动。

## 1. 坐标系与象限 ID 约定

坐标系：**x 向前、y 向左、ω 逆时针为正**（单位 m/s、rad/s）。

俯视图（车头朝上，对应平面直角坐标系四个象限）：

```text
                  前 (+x)
                    ▲
   II 象限 [ID=2]   │   I 象限 [ID=1]
      左前 (FL)     │     右前 (FR)
   左 (+y) ◄────────┼────────► 右 (-y)
      左后 (RL)     │     右后 (RR)
  III 象限 [ID=3]   │  IV 象限 [ID=4]
                    │
                  后 (-x)
```

| 数组下标 | 宏 | 电调 ID | 默认 `MECANUM_REV_*` |
|---|---|---|---|
| 0 | `MECANUM_FR`（右前） | 1 | `-1`（右侧镜像） |
| 1 | `MECANUM_FL`（左前） | 2 | `+1` |
| 2 | `MECANUM_RL`（左后） | 3 | `+1` |
| 3 | `MECANUM_RR`（右后） | 4 | `-1`（右侧镜像） |

## 2. 运动学（O 型麦轮，与 C-Board 一致）

令 $k = (\text{WHEELBASE} + \text{TRACK}) / 2$：

- 逆解：
  - $v_{\text{FR}} = v_x + v_y + k\omega$
  - $v_{\text{FL}} = v_x - v_y - k\omega$
  - $v_{\text{RL}} = v_x + v_y - k\omega$
  - $v_{\text{RR}} = v_x - v_y + k\omega$
- 正解：
  - $v_x = \frac{1}{4}(v_{\text{FL}} + v_{\text{FR}} + v_{\text{RL}} + v_{\text{RR}})$
  - $v_y = \frac{1}{4}(-v_{\text{FL}} + v_{\text{FR}} + v_{\text{RL}} - v_{\text{RR}})$
  - $\omega = \frac{-v_{\text{FL}} + v_{\text{FR}} - v_{\text{RL}} + v_{\text{RR}}}{4k}$

## 3. 关键参数

所有机械参数、ID、转向、速度限幅、轮速环 PID 均集中在 `chassis_mecanum.h`：

- 减速比：`MECANUM_RATIO = 3591.0f / 187.0f`（M3508 P19）
- CAN 总线：`BOARD_CAN1`，ID 1~4 共用 `0x200` 控制帧
- 轮速环：仅开启 `SPEED_LOOP`，参数已按 C-Board（`rpm` / 1ms）等效换算为本框架单位（`deg/s` / `dt` 秒）
- 功率控制：提供 `ChassisMecanumGetMotors()` 供后续接入 `modules/power_control`（裁判系统 + 超级电容二次模型）
