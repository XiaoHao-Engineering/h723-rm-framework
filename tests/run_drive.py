"""Run the actual DR16 -> cmd -> chassis chain with host GCC and fake hardware."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

root = Path(__file__).resolve().parents[1]
dirs = ["modules", "modules/remote", "modules/daemon", "modules/message_center",
        "modules/motor", "modules/motor/DJImotor", "modules/algorithm",
        "bsp/usart", "application", "application/rm_example",
        "application/rm_example/cmd", "application/rm_example/chassis",
        "application/rm_example/chassis_mecanum"]
sources = ["tests/drive.c", "modules/remote/remote_control.c", "modules/daemon/daemon.c",
           "modules/message_center/message_center.c", "application/rm_example/cmd/robot_cmd.c",
           "application/rm_example/chassis/chassis.c", "application/rm_example/chassis_mecanum/chassis_mecanum.c"]
headers = {
    "main.h": """
#include <stdint.h>
typedef struct { struct { int Mode; } Init; } DMA_HandleTypeDef;
typedef struct { DMA_HandleTypeDef *hdmarx; } UART_HandleTypeDef;
#define DMA_NORMAL 0
#define __HAL_DMA_DISABLE(dma) ((void)0)
#define HAL_DMA_Init(dma) 0
#define HAL_OK 0
#define __get_PRIMASK() 0
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
uint32_t HAL_GetTick(void);
""",
    "bsp_can.h": """
typedef struct { void *can_handle; int rx_id, tx_id; } CAN_Init_Config_s;
typedef struct CANInstance CANInstance;
""",
    "bsp_board.h": '#include "bsp_log.h"\n#define BOARD_UART5 (&uart)\n#define BOARD_CAN1 0',
    "usart.h": "extern UART_HandleTypeDef uart;",
    "bsp_log.h": "\n".join(f"#define LOG{lvl}(...) ((void)0)" for lvl in ["INFO", "WARNING", "ERROR"]),
    "bsp_dwt.h": "float DWT_GetTimeline_ms(void);",
    "ins_task.h": "typedef struct { float YawTotalAngle; } attitude_t;",
    "master_process.h": "typedef int Enemy_Color_e; typedef enum { SMALL_AMU_18 } Bullet_Speed_e;",
    "buzzer.h": "",
}
with TemporaryDirectory() as tmp:
    for name, content in headers.items():
        (Path(tmp) / name).write_text("#pragma once\n" + content + "\n")
    exe = Path(tmp) / "drive.exe"
    subprocess.run(["gcc", "-std=gnu11", "-Wall", "-Werror", "-DUSE_RM_EXAMPLE=1",
                    "-I" + tmp, *["-I" + d for d in dirs], *sources, "-lm", "-o", exe],
                   cwd=root, check=True)
    subprocess.run([exe], check=True, timeout=10)
