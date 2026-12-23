#ifndef TB_PROTOCOL_H
#define TB_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TB_CMD_NONE = 0,
    TB_CMD_HELLO,
    TB_CMD_PLAN,
    TB_CMD_VEL,
    TB_CMD_POS,
    TB_CMD_COMMIT,
    TB_CMD_START,
    TB_CMD_STOP,
    TB_CMD_BAD_CRC,
    TB_CMD_BAD_FMT
} TbCmdType;

typedef struct {
    uint32_t tok;
    uint8_t  mode;       /* 1=PROBE, 2=IDENT, 3=CLOSED, 4=POS_IDENT, 5=POS_CLOSED */
    uint8_t  cfg_mask;   /* 分段事务位掩码：bit0=PLAN, bit1=VEL, bit2=POS */
    uint16_t cfg_crc;    /* 规范化配置小端字节流的 CRC16 */
    uint32_t frames;
    uint32_t period_us;
    float    amp;
    uint32_t dwell;
    uint32_t seed;
    float    slew;
    float    cap_u;
    float    cap_r;
    float    cap_a;
    float    cap_d;
    /* mode == 3 (CLOSED) 以及 mode == 4/5 内环参数 */
    float    kp;
    float    ki;
    float    kd;
    float    alpha;
    float    target;
    float    v_limit;
    float    v_slew;
    /* mode == 5 (POS_CLOSED) 外环与轨迹参数 */
    float    pkp;
    float    pki;
    float    pkd;
    float    palpha;
    float    vlim;
    float    kvf;
    float    k_theta;
    float    pos_target;
    float    amax_rpm_s;
} TbPlan;

typedef struct {
    TbCmdType type;
    uint32_t  tok;
    TbPlan    plan;
} TbCommand;

/* CRC16-CCITT-FALSE (init=0xFFFF, poly=0x1021)，与上位机 serial296.js 逐位一致 */
uint16_t tb_crc16(const char *data, size_t len);

/* 计算规范化配置的确定性 CRC16（小端 uint32/float32 字节流，与 JS DataView 一致） */
uint16_t tb_plan_cfg_crc(const TbPlan *pl);

/* 解析一行以 @TB 开头的控制命令（已去除结尾 \r\n） */
int tb_proto_parse(const char *line, TbCommand *out);

/* 打包带 *XXXX CRC16 和 \n 结尾的 @TB 响应行，返回写入字节数（失败返回 0） */
size_t tb_proto_pack(char *dst, size_t dst_size, const char *body);

#ifdef __cplusplus
}
#endif

#endif /* TB_PROTOCOL_H */
