#include <stdio.h>
#include <math.h>
#include "robot_cmd.h"
#include "robot_def.h"
#include "rm_config.h"
#include "chassis.h"
#include "chassis_omni.h"
#include "bsp_usart.h"
#include "message_center.h"

static unsigned failures, checks;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; printf("line %d: %s\n", __LINE__, #x); } } while (0)
static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
float DWT_GetTimeline_ms(void) { return (float)tick; }
UART_HandleTypeDef uart;
static USARTInstance rx;
USARTInstance *USARTRegister(USART_Init_Config_s *config)
{
    rx.module_callback = config->module_callback;
    return &rx;
}
void USARTServiceInit(USARTInstance *instance) {}

static DJIMotorInstance motor[4];
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    DJIMotorInstance *m = &motor[config->can_init_config.tx_id - 1];
    DJIMotorEnable(m);
    return m;
}
void DJIMotorSetRef(DJIMotorInstance *m, float value) { m->motor_controller.pid_ref = value; }
void DJIMotorStop(DJIMotorInstance *m) { m->stop_flag = MOTOR_STOP; m->runaway_latch = 0; }
void DJIMotorEnable(DJIMotorInstance *m) { if (!m->runaway_latch) m->stop_flag = MOTOR_ENALBED; }

static void step(void)
{
    tick += 10;
    DaemonTask();
    RobotCMDTask();
    ChassisTask();
}

static void frame(int x, int y, unsigned sw, unsigned left, unsigned right)
{
    uint64_t bits = (1024u + x) | ((uint64_t)(1024 + y) << 11) |
                    (1024ULL << 22) | (1024ULL << 33) |
                    ((uint64_t)sw << 44) | (3ULL << 46);
    memset(rx.recv_buff, 0, sizeof(rx.recv_buff));
    memcpy(rx.recv_buff, &bits, 6);
    rx.recv_buff[12] = left;
    rx.recv_buff[13] = right;
    rx.recv_buff[17] = 4;
    rx.recv_len = 18;
    rx.module_callback();
    step();
}

static void expect_forward(float speed)
{
    const float ref = speed * OMNI_RATIO * 360.0f / (2.0f * 3.14159265f * OMNI_WHEEL_R);
    const float expected[] = {0, 0, -ref, ref};
    for (int i = 0; i < 4; ++i)
    {
        CHECK(fabsf(motor[i].motor_controller.pid_ref - expected[i]) < 0.01f);
        if (speed != 0) CHECK(motor[i].stop_flag != MOTOR_STOP);
    }
}

static void expect_off(void)
{
    expect_forward(0);
    for (int i = 0; i < 4; ++i) CHECK(motor[i].stop_flag == MOTOR_STOP);
}

int main(void)
{
    RobotCMDInit();
    ChassisInit();
    step();
    CHECK(!RemoteControlIsOnline());
    expect_off();
    frame(0, 0, RC_SW_MID, 2, 0);
    CHECK(!RemoteControlIsOnline());
    frame(0, 0, RC_SW_MID, 0, 0);
    CHECK(RemoteControlIsOnline());
    frame(0, 330, RC_SW_MID, 0, 0);
    expect_forward(RC_VX_MAX / 2);
    Publisher_t *feed = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    Gimbal_Upload_Data_s gimbal = {.yaw_relative_deg = 90};
    PubPushMessage(feed, &gimbal);
    frame(660, -660, RC_SW_MID, 1, 0);
    expect_forward(0.2f);
    frame(660, -660, RC_SW_MID, 0, 1);
    expect_forward(-0.2f);
    frame(660, -660, RC_SW_MID, 1, 1);
    expect_forward(0);
    frame(660, -660, RC_SW_MID, 0, 0);
    expect_forward(0);
    gimbal.yaw_relative_deg = 0;
    PubPushMessage(feed, &gimbal);
    frame(0, 0, RC_SW_MID, 0, 0);
    frame(0, -660, RC_SW_MID, 0, 0);
    expect_forward(-RC_VX_MAX);
    frame(0, 0, RC_SW_DOWN, 1, 0);
    expect_off();
    frame(0, 0, RC_SW_MID, 1, 0);
    expect_off();
    frame(0, 0, RC_SW_MID, 0, 0);
    frame(0, 0, RC_SW_MID, 1, 0);
    expect_forward(0.2f);
    for (int i = 0; i < 11; ++i) step();
    CHECK(!RemoteControlIsOnline());
    expect_off();
    frame(0, 0, RC_SW_MID, 0, 1);
    expect_off();
    frame(0, 0, RC_SW_MID, 0, 0);
    for (int i = 0; i < 310; ++i) frame(0, 0, RC_SW_MID, 1, 0);
    expect_forward(0);
    frame(0, 0, RC_SW_MID, 0, 0);
    frame(0, 0, RC_SW_MID, 0, 1);
    expect_forward(-0.2f);
    ChassisTask(); // no fresh command, do not repeat the last speed
    expect_off();
    frame(0, 0, RC_SW_MID, 0, 0);
    frame(660, 660, RC_SW_UP, 0, 0);
    const float limit = (2.0f / 6.0f) * OMNI_RATIO * 360.0f / (2.0f * 3.14159265f * OMNI_WHEEL_R);
    for (int i = 0; i < 4; ++i)
        CHECK(fabsf(motor[i].motor_controller.pid_ref) <= limit + 0.01f);
    frame(660, 660, RC_SW_UP, 1, 0);
    expect_forward(0.2f);
    frame(0, 0, RC_SW_UP, 0, 0);
    expect_forward(0);
    frame(0, 0, RC_SW_MID, 0, 0);
    frame(0, 0, RC_SW_MID, 1, 0);
    rx.recv_len = 17;
    rx.module_callback();
    step();
    expect_off();
    frame(0, 660, RC_SW_MID, 0, 0);
    expect_off();
    frame(0, 0, RC_SW_MID, 0, 0);
    frame(0, 661, RC_SW_MID, 0, 1);
    expect_off();
    frame(0, 0, RC_SW_MID, 0, 0);
    frame(0, 0, RC_SW_MID, 1, 0);
    memset(rx.recv_buff, 0, sizeof(rx.recv_buff));
    rx.recv_len = 25;
    rx.recv_buff[0] = 0x0f;
    rx.recv_buff[23] = 0x08;
    rx.module_callback();
    step();
    CHECK(!RemoteControlIsOnline());
    expect_off();

    // SBUS has no mouse. Pack six 11-bit channels at neutral.
    rx.recv_buff[23] = 0;
    for (int ch = 0; ch < 6; ++ch)
        for (int bit = 0; bit < 11; ++bit)
            if (992 & (1 << bit))
                rx.recv_buff[1 + (ch * 11 + bit) / 8] |= 1 << ((ch * 11 + bit) % 8);
    rx.module_callback();
    step();
    CHECK(RemoteControlIsOnline());
    CHECK(!RobotCMDGetRC()->mouse.press_l && !RobotCMDGetRC()->mouse.press_r);
    expect_forward(0);

    tick = UINT32_MAX - 50;
    frame(0, 0, RC_SW_MID, 1, 0);
    for (int i = 0; i < 299; ++i) frame(0, 0, RC_SW_MID, 1, 0);
    expect_forward(0.2f);
    frame(0, 0, RC_SW_MID, 1, 0);
    expect_forward(0);

    motor[0].stop_flag = MOTOR_STOP;
    motor[0].runaway_latch = 1;
    frame(0, 0, RC_SW_DOWN, 0, 0);
    frame(0, 0, RC_SW_MID, 0, 0);
    CHECK(motor[0].runaway_latch == 1 && motor[0].stop_flag == MOTOR_STOP);
    printf("%u checks, %u failures\n", checks, failures);
    return failures != 0;
}
