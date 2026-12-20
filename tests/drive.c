#include <stdio.h>
#include <math.h>
#include "robot_cmd.h"
#include "robot_def.h"
#include "rm_config.h"
#include "chassis.h"
#include "chassis_mecanum.h"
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
    CHECK(config->controller_setting_init_config.close_loop_type == SPEED_LOOP);
    CHECK(config->controller_setting_init_config.motor_reverse_flag == MOTOR_DIRECTION_NORMAL);
    CHECK(config->controller_setting_init_config.feedback_reverse_flag == FEEDBACK_DIRECTION_NORMAL);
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

static float linear_to_aps(float v)
{
    return v * MECANUM_RATIO * 360.0f / (2.0f * 3.1415926535f * MECANUM_WHEEL_R);
}

static void expect_forward(float speed)
{
    const float ref = linear_to_aps(speed);
    /* 俯视象限 ID: [0]=ID1右前(rev=-1), [1]=ID2左前(+1), [2]=ID3左后(+1), [3]=ID4右后(-1) */
    const float expected[] = {-ref, ref, ref, -ref};
    for (int i = 0; i < 4; ++i)
    {
        CHECK(fabsf(motor[i].motor_controller.pid_ref - expected[i]) < 0.05f);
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
    const float limit = linear_to_aps(MECANUM_MAX_WHEEL_SPEED);
    for (int i = 0; i < 4; ++i)
        CHECK(fabsf(motor[i].motor_controller.pid_ref) <= limit + 0.05f);

    /* 校验麦轮横移(vy)、自转(wz)与正解回环(含右前1/左前2/左后3/右后4象限映射与镜像转向) */
    {
        float vx_out = 0.0f, vy_out = 0.0f, wz_out = 0.0f;
        const float k = 0.5f * (MECANUM_WHEELBASE + MECANUM_TRACK);

        ChassisMecanumSetVelocity(0.0f, 0.5f, 0.0f);
        ChassisMecanumTask();
        const float r_vy = linear_to_aps(0.5f);
        const float exp_vy[] = {-r_vy, -r_vy, r_vy, r_vy};
        for (int i = 0; i < 4; ++i)
        {
            CHECK(fabsf(motor[i].motor_controller.pid_ref - exp_vy[i]) < 0.05f);
            motor[i].measure.speed_aps = motor[i].motor_controller.pid_ref;
        }
        ChassisMecanumGetVelocity(&vx_out, &vy_out, &wz_out);
        CHECK(fabsf(vx_out) < 1e-3f && fabsf(vy_out - 0.5f) < 1e-3f && fabsf(wz_out) < 1e-3f);

        ChassisMecanumSetVelocity(0.0f, 0.0f, 2.0f);
        ChassisMecanumTask();
        const float r_w = linear_to_aps(2.0f * k);
        for (int i = 0; i < 4; ++i)
        {
            CHECK(fabsf(motor[i].motor_controller.pid_ref - (-r_w)) < 0.05f);
            motor[i].measure.speed_aps = motor[i].motor_controller.pid_ref;
        }
        ChassisMecanumGetVelocity(&vx_out, &vy_out, &wz_out);
        CHECK(fabsf(vx_out) < 1e-3f && fabsf(vy_out) < 1e-3f && fabsf(wz_out - 2.0f) < 1e-3f);

        ChassisMecanumSetVelocity(0.4f, -0.3f, 1.5f);
        ChassisMecanumTask();
        for (int i = 0; i < 4; ++i)
            motor[i].measure.speed_aps = motor[i].motor_controller.pid_ref;
        ChassisMecanumGetVelocity(&vx_out, &vy_out, &wz_out);
        CHECK(fabsf(vx_out - 0.4f) < 1e-3f && fabsf(vy_out - (-0.3f)) < 1e-3f && fabsf(wz_out - 1.5f) < 1e-3f);
    }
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
