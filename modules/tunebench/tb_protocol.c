#include "tb_protocol.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

uint16_t tb_crc16(const char *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint8_t)data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static size_t put_u32_le(uint8_t *dst, size_t off, uint32_t v)
{
    dst[off + 0u] = (uint8_t)(v & 0xFFu);
    dst[off + 1u] = (uint8_t)((v >> 8) & 0xFFu);
    dst[off + 2u] = (uint8_t)((v >> 16) & 0xFFu);
    dst[off + 3u] = (uint8_t)((v >> 24) & 0xFFu);
    return off + 4u;
}

static size_t put_f32_le(uint8_t *dst, size_t off, float v)
{
    if (v == 0.0f) v = 0.0f; /* 规范化 -0.0f -> +0.0f */
    uint32_t bits = 0u;
    memcpy(&bits, &v, sizeof(bits));
    return put_u32_le(dst, off, bits);
}

uint16_t tb_plan_cfg_crc(const TbPlan *pl)
{
    if (!pl) return 0u;
    uint8_t buf[128];
    size_t off = 0u;
    off = put_u32_le(buf, off, pl->tok);
    off = put_u32_le(buf, off, (uint32_t)pl->mode);
    off = put_u32_le(buf, off, pl->frames);
    off = put_u32_le(buf, off, pl->period_us);
    off = put_f32_le(buf, off, pl->amp);
    off = put_u32_le(buf, off, pl->dwell);
    off = put_u32_le(buf, off, pl->seed ? pl->seed : 1u);
    off = put_f32_le(buf, off, pl->slew);
    off = put_f32_le(buf, off, pl->cap_u);
    off = put_f32_le(buf, off, pl->cap_r);
    off = put_f32_le(buf, off, pl->cap_a);
    off = put_f32_le(buf, off, pl->cap_d);

    if (pl->mode == 3u) {
        off = put_f32_le(buf, off, pl->kp);
        off = put_f32_le(buf, off, pl->ki);
        off = put_f32_le(buf, off, pl->kd);
        off = put_f32_le(buf, off, pl->alpha);
        off = put_f32_le(buf, off, pl->target);
    } else if (pl->mode == 4u) {
        off = put_f32_le(buf, off, pl->kp);
        off = put_f32_le(buf, off, pl->ki);
        off = put_f32_le(buf, off, pl->kd);
        off = put_f32_le(buf, off, pl->alpha);
        off = put_f32_le(buf, off, pl->v_limit);
        off = put_f32_le(buf, off, pl->v_slew);
    } else if (pl->mode == 5u) {
        off = put_f32_le(buf, off, pl->kp);
        off = put_f32_le(buf, off, pl->ki);
        off = put_f32_le(buf, off, pl->kd);
        off = put_f32_le(buf, off, pl->alpha);
        off = put_f32_le(buf, off, pl->v_limit);
        off = put_f32_le(buf, off, pl->v_slew);
        off = put_f32_le(buf, off, pl->pkp);
        off = put_f32_le(buf, off, pl->pki);
        off = put_f32_le(buf, off, pl->pkd);
        off = put_f32_le(buf, off, pl->palpha);
        off = put_f32_le(buf, off, pl->vlim);
        off = put_f32_le(buf, off, pl->kvf);
        off = put_f32_le(buf, off, pl->k_theta);
        off = put_f32_le(buf, off, pl->pos_target);
        off = put_f32_le(buf, off, pl->amax_rpm_s);
    }
    return tb_crc16((const char *)buf, off);
}

static int parse_hex_u16(const char *s, uint16_t *out)
{
    uint16_t val = 0;
    for (int i = 0; i < 4; ++i) {
        char ch = s[i];
        uint16_t d;
        if (ch >= '0' && ch <= '9') d = (uint16_t)(ch - '0');
        else if (ch >= 'A' && ch <= 'F') d = (uint16_t)(ch - 'A' + 10);
        else if (ch >= 'a' && ch <= 'f') d = (uint16_t)(ch - 'a' + 10);
        else return 0;
        val = (uint16_t)((val << 4) | d);
    }
    if (s[4] != '\0') return 0;
    *out = val;
    return 1;
}

static int parse_hex_u32(const char *s, uint32_t *out)
{
    if (!s || !*s) return 0;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 16);
    if (!end || *end != '\0' || end == s) return 0;
    *out = (uint32_t)v;
    return 1;
}

static int parse_dec_u32(const char *s, uint32_t *out)
{
    if (!s || !*s) return 0;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (!end || *end != '\0' || end == s) return 0;
    *out = (uint32_t)v;
    return 1;
}

static int parse_f32(const char *s, float *out)
{
    if (!s || !*s) return 0;
    char *end = NULL;
    float v = strtof(s, &end);
    if (!end || *end != '\0' || end == s || !isfinite(v)) return 0;
    *out = v;
    return 1;
}

static int next_kv(char **pp, const char **k_out, const char **v_out)
{
    char *p = *pp;
    while (*p == ' ') ++p;
    if (!*p) { *pp = p; return 0; }
    char *kv = p;
    while (*p && *p != ' ') ++p;
    if (*p == ' ') { *p = '\0'; ++p; }
    *pp = p;
    char *eq = strchr(kv, '=');
    if (!eq || eq == kv) return -1;
    *eq = '\0';
    *k_out = kv;
    *v_out = eq + 1;
    return 1;
}

int tb_proto_parse(const char *line, TbCommand *out)
{
    if (!line || !out) return 0;
    memset(out, 0, sizeof(*out));
    out->type = TB_CMD_NONE;

    while (*line == ' ' || *line == '\t') ++line;
    if (strncmp(line, "@TB ", 4) != 0) return 0;

    /* 急停指令允许无 CRC 或带 CRC，确保最高优先级响应 */
    if (strcmp(line, "@TB STOP") == 0) {
        out->type = TB_CMD_STOP;
        return 1;
    }

    const char *star = strrchr(line, '*');
    if (!star || star < line + 5) {
        out->type = TB_CMD_BAD_CRC;
        return 1;
    }

    uint16_t got_crc = 0;
    if (!parse_hex_u16(star + 1, &got_crc)) {
        out->type = TB_CMD_BAD_CRC;
        return 1;
    }
    uint16_t calc_crc = tb_crc16(line, (size_t)(star - line));
    if (calc_crc != got_crc) {
        out->type = TB_CMD_BAD_CRC;
        return 1;
    }

    char buf[256];
    size_t body_len = (size_t)(star - (line + 4));
    if (body_len == 0 || body_len >= sizeof(buf)) {
        out->type = TB_CMD_BAD_FMT;
        return 1;
    }
    memcpy(buf, line + 4, body_len);
    buf[body_len] = '\0';

    char *p = buf;
    char *cmd = p;
    while (*p && *p != ' ') ++p;
    if (*p == ' ') { *p = '\0'; ++p; }

    if (strcmp(cmd, "HELLO") == 0) {
        out->type = TB_CMD_HELLO;
        return 1;
    }
    if (strcmp(cmd, "STOP") == 0) {
        out->type = TB_CMD_STOP;
        return 1;
    }
    if (strcmp(cmd, "START") == 0 || strcmp(cmd, "COMMIT") == 0) {
        while (*p == ' ') ++p;
        if (strncmp(p, "tok=", 4) != 0 || !parse_hex_u32(p + 4, &out->tok) || out->tok == 0u) {
            out->type = TB_CMD_BAD_FMT;
            return 1;
        }
        out->type = (strcmp(cmd, "START") == 0) ? TB_CMD_START : TB_CMD_COMMIT;
        return 1;
    }
    if (strcmp(cmd, "VEL") == 0) {
        uint32_t seen = 0u;
        TbPlan pl;
        memset(&pl, 0, sizeof(pl));
        const char *k = NULL, *v = NULL;
        int rc;
        while ((rc = next_kv(&p, &k, &v)) > 0) {
            uint32_t u32 = 0u; float f32 = 0.0f;
            if (strcmp(k, "tok") == 0) {
                if (!parse_hex_u32(v, &u32) || u32 == 0u) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.tok = u32; seen |= (1u << 0);
            } else if (strcmp(k, "kp") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.kp = f32; seen |= (1u << 1);
            } else if (strcmp(k, "ki") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.ki = f32; seen |= (1u << 2);
            } else if (strcmp(k, "kd") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.kd = f32; seen |= (1u << 3);
            } else if (strcmp(k, "alpha") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.alpha = f32; seen |= (1u << 4);
            } else if (strcmp(k, "limit") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.v_limit = f32; seen |= (1u << 5);
            } else if (strcmp(k, "slew") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.v_slew = f32; seen |= (1u << 6);
            } else {
                out->type = TB_CMD_BAD_FMT; return 1;
            }
        }
        if (rc < 0 || seen != 0x7Fu) { out->type = TB_CMD_BAD_FMT; return 1; }
        out->plan = pl;
        out->tok = pl.tok;
        out->type = TB_CMD_VEL;
        return 1;
    }
    if (strcmp(cmd, "POS") == 0) {
        uint32_t seen = 0u;
        TbPlan pl;
        memset(&pl, 0, sizeof(pl));
        const char *k = NULL, *v = NULL;
        int rc;
        while ((rc = next_kv(&p, &k, &v)) > 0) {
            uint32_t u32 = 0u; float f32 = 0.0f;
            if (strcmp(k, "tok") == 0) {
                if (!parse_hex_u32(v, &u32) || u32 == 0u) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.tok = u32; seen |= (1u << 0);
            } else if (strcmp(k, "pkp") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.pkp = f32; seen |= (1u << 1);
            } else if (strcmp(k, "pki") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.pki = f32; seen |= (1u << 2);
            } else if (strcmp(k, "pkd") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.pkd = f32; seen |= (1u << 3);
            } else if (strcmp(k, "palpha") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.palpha = f32; seen |= (1u << 4);
            } else if (strcmp(k, "vlim") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.vlim = f32; seen |= (1u << 5);
            } else if (strcmp(k, "kvf") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.kvf = f32; seen |= (1u << 6);
            } else if (strcmp(k, "ktheta") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.k_theta = f32; seen |= (1u << 7);
            } else if (strcmp(k, "target") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.pos_target = f32; seen |= (1u << 8);
            } else if (strcmp(k, "amax") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.amax_rpm_s = f32; seen |= (1u << 9);
            } else {
                out->type = TB_CMD_BAD_FMT; return 1;
            }
        }
        if (rc < 0 || seen != 0x3FFu) { out->type = TB_CMD_BAD_FMT; return 1; }
        out->plan = pl;
        out->tok = pl.tok;
        out->type = TB_CMD_POS;
        return 1;
    }
    if (strcmp(cmd, "PLAN") == 0) {
        uint32_t seen = 0u;
        TbPlan pl;
        memset(&pl, 0, sizeof(pl));
        const char *k = NULL, *v = NULL;
        int rc;
        while ((rc = next_kv(&p, &k, &v)) > 0) {
            uint32_t u32 = 0u; float f32 = 0.0f;
            if (strcmp(k, "tok") == 0) {
                if (!parse_hex_u32(v, &u32) || u32 == 0u) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.tok = u32; seen |= (1u << 0);
            } else if (strcmp(k, "mode") == 0) {
                if (!parse_dec_u32(v, &u32) || u32 < 1u || u32 > 5u) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.mode = (uint8_t)u32; seen |= (1u << 1);
            } else if (strcmp(k, "frames") == 0) {
                if (!parse_dec_u32(v, &u32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.frames = u32; seen |= (1u << 2);
            } else if (strcmp(k, "period_us") == 0) {
                if (!parse_dec_u32(v, &u32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.period_us = u32; seen |= (1u << 3);
            } else if (strcmp(k, "amp") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.amp = f32; seen |= (1u << 4);
            } else if (strcmp(k, "dwell") == 0) {
                if (!parse_dec_u32(v, &u32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.dwell = u32; seen |= (1u << 5);
            } else if (strcmp(k, "seed") == 0) {
                if (!parse_dec_u32(v, &u32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.seed = u32 ? u32 : 1u; seen |= (1u << 6);
            } else if (strcmp(k, "slew") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.slew = f32; seen |= (1u << 7);
            } else if (strcmp(k, "cap_u") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.cap_u = f32; seen |= (1u << 8);
            } else if (strcmp(k, "cap_r") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.cap_r = f32; seen |= (1u << 9);
            } else if (strcmp(k, "cap_a") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.cap_a = f32; seen |= (1u << 10);
            } else if (strcmp(k, "cap_d") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.cap_d = f32; seen |= (1u << 11);
            } else if (strcmp(k, "kp") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.kp = f32; seen |= (1u << 12);
            } else if (strcmp(k, "ki") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.ki = f32; seen |= (1u << 13);
            } else if (strcmp(k, "kd") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.kd = f32; seen |= (1u << 14);
            } else if (strcmp(k, "alpha") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.alpha = f32; seen |= (1u << 15);
            } else if (strcmp(k, "target") == 0) {
                if (!parse_f32(v, &f32)) { out->type = TB_CMD_BAD_FMT; return 1; }
                pl.target = f32; seen |= (1u << 16);
            } else {
                out->type = TB_CMD_BAD_FMT; return 1;
            }
        }
        if (rc < 0) { out->type = TB_CMD_BAD_FMT; return 1; }
        const uint32_t req_open = 0x0FFFu;
        const uint32_t req_closed = 0x1FFFFu;
        if ((seen & req_open) != req_open || (pl.mode == 3u && (seen & req_closed) != req_closed)) {
            out->type = TB_CMD_BAD_FMT;
            return 1;
        }
        out->plan = pl;
        out->tok = pl.tok;
        out->type = TB_CMD_PLAN;
        return 1;
    }

    out->type = TB_CMD_BAD_FMT;
    return 1;
}

size_t tb_proto_pack(char *dst, size_t dst_size, const char *body)
{
    if (!dst || !body || dst_size < 16u) return 0u;
    int n = snprintf(dst, dst_size, "@TB %s", body);
    if (n < 0 || (size_t)n + 7u > dst_size) return 0u;
    uint16_t crc = tb_crc16(dst, (size_t)n);
    int m = snprintf(dst + n, dst_size - (size_t)n, "*%04X\n", (unsigned)crc);
    if (m < 0 || (size_t)(n + m) >= dst_size) return 0u;
    return (size_t)(n + m);
}
