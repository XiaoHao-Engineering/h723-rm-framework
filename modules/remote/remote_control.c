#include "remote_control.h"
#include "string.h"
#include "bsp_usart.h"
#include "bsp_dwt.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#ifndef RC_UART_RX_INVERT
#define RC_UART_RX_INVERT 0 /* 1: UART5 反相接收(SBUS 是反相信号); 若接的是 DBUS 则设 0 */
#endif
#ifndef RC_DEBUG_RAW
#define RC_DEBUG_RAW 0      /* 1: 每秒打印一帧原始字节, 用于确认协议/极性 */
#endif
#define RC_SBUS_FRAME 25u
#define RC_SBUS_CH_OFFSET 992
#define REMOTE_CONTROL_FRAME_SIZE 25u // 遥控器接收的buffer大小

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static volatile uint8_t rc_valid; // 收到第一帧合法数据前保持离线

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

/* 调试信息: 中断里只记录, 由任务上下文打印(中断里不能 LOG, 会爆栈) */
volatile uint32_t rc_dbg_cb = 0;      /* 回调次数 */
volatile uint16_t rc_dbg_len = 0;     /* 最近一次长度 */
volatile uint8_t  rc_dbg_head[8];     /* 最近一次前 8 字节 */

/**
 * @brief 矫正遥控器摇杆的值,超过660或者小于-660的值都认为是无效值,置0
 *
 */
static int16_t RectifyChannel(int16_t value)
{
    return abs(value) > 660 ? 0 : value;
}

static void RectifyRCjoystick(void)
{
    RC_ctrl_t *r = &rc_ctrl[TEMP];
    r->rc.rocker_l_ = RectifyChannel(r->rc.rocker_l_);
    r->rc.rocker_l1 = RectifyChannel(r->rc.rocker_l1);
    r->rc.rocker_r_ = RectifyChannel(r->rc.rocker_r_);
    r->rc.rocker_r1 = RectifyChannel(r->rc.rocker_r1);
    r->rc.dial = RectifyChannel(r->rc.dial);
}

/* DBUS 无帧头或校验和，检查开关、通道范围和鼠标按键。 */
static uint8_t dbus_frame_valid(const uint8_t *b)
{
    int16_t ch[4];
    uint8_t s1, s2;

    ch[0] = (int16_t)((b[0] | (b[1] << 8)) & 0x07FF);
    ch[1] = (int16_t)(((b[1] >> 3) | (b[2] << 5)) & 0x07FF);
    ch[2] = (int16_t)(((b[2] >> 6) | (b[3] << 2) | (b[4] << 10)) & 0x07FF);
    ch[3] = (int16_t)(((b[4] >> 1) | (b[5] << 7)) & 0x07FF);

    s1 = (uint8_t)(((b[5] >> 4) & 0x0C) >> 2);
    s2 = (uint8_t)((b[5] >> 4) & 0x03);

    if (s1 < 1u || s1 > 3u || s2 < 1u || s2 > 3u)
        return 0;

    for (uint8_t i = 0; i < 4; i++)
        if (ch[i] < RC_CH_VALUE_MIN || ch[i] > RC_CH_VALUE_MAX)
            return 0;

    return b[12] <= 1u && b[13] <= 1u;
}

static void sbus_to_rc(const uint8_t *sbus_buf)
{
    // 摇杆,直接解算时减去偏置
    rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
    rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
    rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
    rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
    rc_ctrl[TEMP].rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET;                                 // 左侧拨轮
    RectifyRCjoystick();
    // 开关,0左1右
    rc_ctrl[TEMP].rc.switch_right = ((sbus_buf[5] >> 4) & 0x0003);     //!< Switch right
    rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    rc_ctrl[TEMP].key[KEY_PRESS].keys = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
}

/**
 * @brief 对sbus_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
/* ---------------- SBUS(25 字节, 0x0F 帧头) ---------------- */
#if RC_DEBUG_RAW
static uint8_t cnt = 0; /* 日志节流, 仅调试用 */
#endif
static void sbus_to_rc_sbus(const uint8_t *b)
{
    int16_t ch[16];

    ch[0]  = ((b[1]       | b[2]  << 8) & 0x07FF);
    ch[1]  = ((b[2] >> 3  | b[3]  << 5) & 0x07FF);
    ch[2]  = ((b[3] >> 6  | b[4]  << 2 | b[5] << 10) & 0x07FF);
    ch[3]  = ((b[5] >> 1  | b[6]  << 7) & 0x07FF);
    ch[4]  = ((b[6] >> 4  | b[7]  << 4) & 0x07FF);
    ch[5]  = ((b[7] >> 7  | b[8]  << 1 | b[9] << 9) & 0x07FF);
    ch[6]  = ((b[9] >> 2  | b[10] << 6) & 0x07FF);
    ch[7]  = ((b[10] >> 5 | b[11] << 3) & 0x07FF);

    rc_ctrl[TEMP].rc.rocker_r_  = ch[0] - RC_SBUS_CH_OFFSET;
    rc_ctrl[TEMP].rc.rocker_r1  = ch[1] - RC_SBUS_CH_OFFSET;
    rc_ctrl[TEMP].rc.rocker_l_  = ch[2] - RC_SBUS_CH_OFFSET;
    rc_ctrl[TEMP].rc.rocker_l1  = ch[3] - RC_SBUS_CH_OFFSET;
    rc_ctrl[TEMP].rc.dial       = ch[6] - RC_SBUS_CH_OFFSET; /* 先按 ch7 当拨轮, 看日志再定 */
    RectifyRCjoystick();

    /* 开关: SBUS 三档约 172 / 992 / 1811, 先按"高=上, 中=中, 低=下"映射 */
    rc_ctrl[TEMP].rc.switch_left  = (ch[4] > 1400) ? RC_SW_UP : (ch[4] < 600 ? RC_SW_DOWN : RC_SW_MID);
    rc_ctrl[TEMP].rc.switch_right = (ch[5] > 1400) ? RC_SW_UP : (ch[5] < 600 ? RC_SW_DOWN : RC_SW_MID);

    memset(&rc_ctrl[TEMP].mouse, 0, sizeof(rc_ctrl[TEMP].mouse));
    memset(rc_ctrl[TEMP].key, 0, sizeof(rc_ctrl[TEMP].key));

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t));

#if RC_DEBUG_RAW
    if (++cnt >= 5) /* 约 5 帧打印一次 */
    {
        cnt = 0;
        LOGINFO("[rc] SBUS ch=%d,%d,%d,%d,%d,%d,%d,%d hdr=%02X tail=%02X",
                ch[0], ch[1], ch[2], ch[3], ch[4], ch[5], ch[6], ch[7], b[0], b[24]);
    }
#endif
}

static void RemoteControlRxCallback()
{
    const uint8_t *buf = rc_usart_instance->recv_buff;
    const uint16_t len = rc_usart_instance->recv_len;

    /* 只记录, 不打印(中断上下文里 LOG 会爆栈) */
    rc_dbg_cb++;
    rc_dbg_len = len;
    for (uint8_t k = 0; k < 8; k++)
        rc_dbg_head[k] = buf[k];

    /* UART5 使用 NORMAL DMA，IDLE 划分帧边界。不要从错位数据猜测鼠标按键。 */
    if (len == 18u && dbus_frame_valid(buf))
        sbus_to_rc(buf);
    else if (len == RC_SBUS_FRAME && buf[0] == 0x0Fu && !(buf[23] & 0x0Cu))
        sbus_to_rc_sbus(buf); // SBUS 丢帧或 failsafe 时禁止继续驱动
    else
    {
        rc_valid = 0;
        return;
    }

    DaemonReload(rc_daemon_instance);
    rc_valid = 1;
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    /* 接收机没接的时候这个回调每次超时都会进来(约 10Hz),
     * 不限速的话会把 RTT 日志缓冲冲爆, 把启动日志和真正的故障信息挤掉 */
    static float last_log = 0.0f;
    float now = DWT_GetTimeline_ms();

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!DaemonIsOnline(rc_daemon_instance))
    {
        rc_valid = 0;
        memset(rc_ctrl, 0, sizeof(rc_ctrl));
    }
    __set_PRIMASK(mask);
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收

    if ((now - last_log) > 2000.0f)
    {
        last_log = now;
        LOGWARNING("[rc] remote control lost");
    }
}

/**
 * @brief 把遥控串口的 RX DMA 从 circular 改成 normal 模式
 *
 * @note 这是"遥控器在线但摇杆永远是 0"的根因:
 *       CubeMX 默认把 UART5_RX 的 DMA 配成 circular。配合 HAL_UARTEx_ReceiveToIdle_DMA
 *       时, HAL 在 circular 模式下**不会**在 IDLE 后结束本次传输, 回调里的 Size 只是
 *       "环形缓冲当前写到的位置", 不是一帧的长度, 于是帧边界一直漂移 ——
 *       实测同一路数据回调长度在 4/12/13/21 字节之间乱跳, `dbus_frame_valid()` 只能
 *       偶尔从错误位置凑出一帧"看起来合法"的数据(通道恰好都在 100~1900), 所以
 *       rc=1 但四个摇杆几乎恒为 0, 偶尔又会跳到极端值。
 *       改成 normal 模式后, 每次 IDLE 都会正常结束传输, 回调里的 Size 就是本帧长度,
 *       bsp_usart 里"回调中重新 StartReceive"的写法才成立。
 */
static void RemoteForceNormalDma(UART_HandleTypeDef *huart)
{
    DMA_HandleTypeDef *hdma;

    if (huart == NULL || huart->hdmarx == NULL)
        return;

    hdma = huart->hdmarx;
    if (hdma->Init.Mode == DMA_NORMAL)
        return;

    __HAL_DMA_DISABLE(hdma); /* 改模式前必须先停流 */
    hdma->Init.Mode = DMA_NORMAL;
    if (HAL_DMA_Init(hdma) != HAL_OK)
        LOGERROR("[rc] switch rx dma to normal mode failed");
    else
        LOGINFO("[rc] rx dma switched to NORMAL mode (frame aligned)");
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;
#if RC_UART_RX_INVERT
    /* SBUS 是反相信号: 打开 UART 的 RX 反相(在启动 DMA 接收之前改) */
    rc_usart_handle->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXINVERT_INIT;
    rc_usart_handle->AdvancedInit.RxPinLevelInvert = UART_ADVFEATURE_RXINV_ENABLE;
    (void)HAL_UART_Init(rc_usart_handle);
#endif

    /* ★ 必须在启动接收之前把 DMA 改成 normal, 否则帧永远对不齐(见函数注释) */
    RemoteForceNormalDma(rc_usart_handle);

    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_valid = 0;
    return rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    if (rc_valid)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}