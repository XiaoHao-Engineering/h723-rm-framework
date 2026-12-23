# SMC 正弦版参数快照（BIAS=90，2026-11-28）

备份文件：
- `smc_demo_sine_bias90_20261128.h`
- `smc_demo_sine_bias90_20261128.c`
- `SMC_DEMO_README_sine_bias90_20261128.md`

## 波形

| 项 | 值 |
| --- | --- |
| 波形 | 正弦 |
| 幅值 | 15° |
| 频率 | 0.5 Hz（2 s 周期） |
| 软启动 | 2 s |


## 控制参数

| 参数 | 值 |
| --- | ---: |
| `SMC_C` | 8 |
| `SMC_K` | 4 |
| `SMC_EPSILON` | 120 |
| `SMC_J` | 1.0 |
| `SMC_KA` | 1.0 |
| `SMC_KFF` | 12 |
| `SMC_KVF` | 3 |
| `SMC_BIAS` | 90 |
| `SMC_SAT_PHI` | 5 |
| `SMC_VEL_LPF` | 0.95 |
| `SMC_CURRENT_LIMIT` | 2000 counts |
| `SMC_CURRENT_SLEW` | 20000 counts/s |
| `SMC_CMD_LPF` | 0（关闭） |
| `SMC_USE_PID_FF` | 0（线性 SMC） |

电机：GM6020，ID 1，CAN2，电流帧 `0x1FE`，开环电流。
VOFA：USART1 / COM33，115200，JustFloat，6 通道。
蜂鸣器：`DEMO_BUZZER_ENABLE=1`。

## 实测（43.4 s，最后 20 s）

| 指标 | 值 |
| --- | ---: |
| target 幅值 | 15.00° |
| actual 幅值 | 14.83° |
| error RMS | 1.39° |
| error 峰值 | 4.67° |
| 上峰误差 | +0.67° |
| 下谷误差 | -1.25° |
| speed max | 168°/s |
| fault | 无 |

## 恢复方法

把备份的 `.h` / `.c` 覆盖回 `application/demo/`，重新编译烧录即可。
