/**
 ******************************************************************************
 * @file    vision.c
 * @brief   视觉串口协议实现
 ******************************************************************************
 */
#include "vision.h"
#include "app_config.h"
#include "time_util.h"

/* ==================== CRC16-CCITT ==================== */

uint16_t vision_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc;
    uint16_t i;
    uint8_t  bit;

    if (data == 0) return 0U;

    crc = VISION_CRC_INIT;

    /*
     * 逐位算法（多项式 0x1021）。
     *
     * 为什么不用查表法：
     *   16 字节帧、115200 波特率下每帧约 1.4ms 到达，
     *   逐位算 16×8=128 次循环，在 168MHz 上约 2~3us，完全够用。
     *   查表要占 512 字节 Flash，在这个规模不值得。
     *   以后如果视觉帧率提到几百 Hz，再换查表法。
     */
    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);

        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

/* ==================== 小端读取辅助 ==================== */

/*
 * 为什么要自己拆字节而不是直接强转指针：
 *   1. 强转 *(int32_t*)&buf[4] 依赖对齐。buf 是 uint8_t 数组，
 *      取 &buf[4] 不保证 4 字节对齐，在 Cortex-M 上虽然通常能跑，
 *      但属于未定义行为，编译器开优化后可能出错
 *   2. 显式拆分还能保证"不管主机字节序如何，都按协议的小端解析"
 */
static int32_t vision_read_i32_le(const uint8_t *p)
{
    uint32_t u;

    u  = (uint32_t)p[0];
    u |= (uint32_t)p[1] << 8;
    u |= (uint32_t)p[2] << 16;
    u |= (uint32_t)p[3] << 24;

    return (int32_t)u;
}

static int16_t vision_read_i16_le(const uint8_t *p)
{
    uint16_t u;

    u  = (uint16_t)p[0];
    u |= (uint16_t)((uint16_t)p[1] << 8);

    return (int16_t)u;
}

static void vision_write_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

/* ==================== 生命周期 ==================== */

void vision_init(vision_t *v, uint32_t now_ms)
{
    uint8_t i;

    if (v == 0) return;

    for (i = 0U; i < VISION_FRAME_LEN; i++)
    {
        v->buf[i] = 0U;
    }

    v->idx = 0U;

    v->last_ok_ms = now_ms;
    v->ever_seen  = 0U;

    v->last.seq      = 0U;
    v->last.mode     = VISION_MODE_LOST;
    v->last.flags    = 0U;
    v->last.dx_mm    = 0;
    v->last.dy_mm    = 0;
    v->last.yaw_mrad = 0;

    v->stats.frames_ok     = 0U;
    v->stats.crc_errors    = 0U;
    v->stats.seq_gaps      = 0U;
    v->stats.bytes_dropped = 0U;
}

/* ==================== 逐字节解析 ==================== */

/**
 * @brief 尝试把 buf[0..idx) 当作一帧解析
 * @return 1 = CRC 通过并已更新 last；0 = 失败
 */
static uint8_t vision_try_parse(vision_t *v, uint32_t now_ms)
{
    uint16_t crc_calc;
    uint16_t crc_recv;
    uint8_t  seq_prev;

    /* 先查帧头。走到这里理论上 buf[0] 一定是 0x5A，
     * 但为了防御性编程还是查一次 —— 万一以后改状态机漏了同步。 */
    if (v->buf[0] != VISION_HEAD)
    {
        return 0U;
    }

    /* CRC 覆盖 byte0-13，所以算 14 字节 */
    crc_calc = vision_crc16(v->buf, 14U);
    crc_recv = (uint16_t)v->buf[14] | (uint16_t)((uint16_t)v->buf[15] << 8);

    if (crc_calc != crc_recv)
    {
        v->stats.crc_errors++;
        return 0U;
    }

    /* ---- CRC 通过，填字段 ---- */
    seq_prev = v->last.seq;

    v->last.seq      = v->buf[1];
    v->last.mode     = v->buf[2];
    v->last.flags    = v->buf[3];
    v->last.dx_mm    = vision_read_i32_le(&v->buf[4]);
    v->last.dy_mm    = vision_read_i32_le(&v->buf[8]);
    v->last.yaw_mrad = vision_read_i16_le(&v->buf[12]);

    /* ---- 统计 ---- */
    v->stats.frames_ok++;

    /* 序号跳变：正常应该 +1（模 256），否则说明中间丢帧。
     * 只在已经收到过帧之后才统计，避免第一帧从 0 开始被误判。 */
    if (v->ever_seen != 0U)
    {
        uint8_t expect = (uint8_t)(seq_prev + 1U);
        if (v->last.seq != expect)
        {
            /*
             * 【2026-11-17 交叉审查改】
             *
             * 原来只 seq_gaps++，于是：
             *   seq 从 2 直接跳到 5（丢了 3 帧）→ gaps = 1
             * 但"丢帧次数"应该是 3，不是 1。
             *
             * 改成累计实际丢失的帧数：diff = (actual - expect) mod 256
             *
             * ⚠️ 这是统计精度问题，**不影响功能**。
             *    只在排错时看"到底丢了多少帧"才有区别。
             *    seq_gaps 的语义从"跳变次数"改成"累计丢帧数"。
             */
            uint8_t diff = (uint8_t)(v->last.seq - expect);
            v->stats.seq_gaps += (uint32_t)diff;
        }
    }

    v->ever_seen  = 1U;
    v->last_ok_ms = now_ms;

    return 1U;
}

uint8_t vision_feed(vision_t *v, uint8_t byte, uint32_t now_ms)
{
    if (v == 0) return 0U;

    /* ---- 情况 1：还没开始拼帧，等帧头 ---- */
    if (v->idx == 0U)
    {
        if (byte == VISION_HEAD)
        {
            v->buf[0] = byte;
            v->idx = 1U;
        }
        else
        {
            /* 不是帧头就丢。这不算错误，只是还没同步上。 */
            v->stats.bytes_dropped++;
        }
        return 0U;
    }

    /* ---- 情况 2：正在拼帧，收下这一字节 ---- */
    v->buf[v->idx] = byte;
    v->idx++;

    if (v->idx < VISION_FRAME_LEN)
    {
        return 0U;   /* 还没收满 */
    }

    /* ---- 情况 3：收满 16 字节，尝试解析 ---- */
    if (vision_try_parse(v, now_ms) != 0U)
    {
        v->idx = 0U;
        return 1U;
    }

    /*
     * ---- 情况 4：解析失败，重新同步 ----
     *
     * 这一步是本模块的关键，不能简单清零。
     *
     * 为什么：CRC 失败可能是"真正帧的前面多了一个垃圾字节"造成的，
     * 比如收到：[垃圾] 5A 01 02 ... (15 字节)
     * 这 16 字节里其实含有完整帧，只是偏移了 1 字节。
     * 如果直接清零，就白白丢掉了一整帧，而且下一帧会继续错位。
     *
     * 正确做法：从 buf[1] 开始重新找 0x5A。
     * 找到就把剩余字节前移，继续拼；找不到才清零。
     */
    {
        uint8_t i;
        uint8_t found_at = 0xFFU;

        for (i = 1U; i < VISION_FRAME_LEN; i++)
        {
            if (v->buf[i] == VISION_HEAD)
            {
                found_at = i;
                break;
            }
        }

        if (found_at != 0xFFU)
        {
            uint8_t remain = (uint8_t)(VISION_FRAME_LEN - found_at);
            uint8_t t;

            /* 把找到的帧头及其后字节移到开头 */
            for (t = 0U; t < remain; t++)
            {
                v->buf[t] = v->buf[found_at + t];
            }

            v->idx = remain;
            v->stats.bytes_dropped += found_at;
        }
        else
        {
            v->idx = 0U;
            v->stats.bytes_dropped += VISION_FRAME_LEN;
        }
    }

    return 0U;
}

/* ==================== 查询 ==================== */

uint8_t vision_is_lost(const vision_t *v, uint32_t now_ms)
{
    if (v == 0) return 1U;

    /* 从来没收到过有效帧，也算丢失（不能因为"还没开始"就当作正常，
     * 否则上电后视觉没接上的话，车会以为视觉正常而乱动） */
    if (v->ever_seen == 0U)
    {
        return 1U;
    }

    /* 🔴 2026-11-22 修：原来 (uint32_t)(now_ms - v->last_ok_ms) 在
     * now_ms < last_ok_ms（主循环缓存值 vs 中断更新值）时下溢成
     * 0xFFFFFFFFU，误判视觉丢失。用 time_is_timeout() 统一处理。
     * 详见 firmware/f405/App/utils/time_util.h 的语义论证。 */
    if (time_is_timeout(now_ms, v->last_ok_ms, VISION_TIMEOUT_MS) != 0U)
    {
        return 1U;
    }

    return 0U;
}

const vision_frame_t *vision_last(const vision_t *v)
{
    if (v == 0) return 0;
    return &v->last;
}

uint8_t vision_has_flag(const vision_t *v, uint8_t bit)
{
    if (v == 0) return 0U;
    return ((v->last.flags & bit) != 0U) ? 1U : 0U;
}

uint32_t vision_silence_ms(const vision_t *v, uint32_t now_ms)
{
    if (v == 0) return 0xFFFFFFFFU;

    /*
     * 【2026-11-17 交叉审查后改】
     *
     * 原来这里返回 0U，语义有歧义：
     *   "0ms 静默" = 刚刚收到帧（新鲜）
     *   但实际是"从未收到过"
     *
     * 如果调用者写 `if (silence_ms < timeout) { 用数据 }`，
     * 会在从未收到帧时误判为"数据新鲜"，然后拿全 0 的 last 去控制。
     *
     * 改成返回 UINT32_MAX：
     *   - 任何合理的超时比较都会判为"过期"
     *   - 也明确表达"无穷久之前"
     *
     * ⚠️ 注意：本函数目前固件里**零调用**，只是 API 层面的防御。
     *    判断视觉是否可用应该用 vision_is_lost()，那是唯一权威。
     */
    if (v->ever_seen == 0U) return 0xFFFFFFFFU;

    return time_elapsed_ms(now_ms, v->last_ok_ms);
}

const vision_stats_t *vision_get_stats(const vision_t *v)
{
    if (v == 0) return 0;
    return &v->stats;
}

/* ==================== 状态回传组帧 ==================== */

void vision_build_status(uint8_t *out, uint8_t seq, uint8_t state, uint8_t cmd)
{
    uint16_t crc;

    if (out == 0) return;

    out[0] = VISION_STATUS_HEAD;
    out[1] = seq;
    out[2] = state;
    out[3] = cmd;

    /* CRC 覆盖前 4 字节（docs/03 第 2 节：crc16 在偏移 4，共 6 字节帧） */
    crc = vision_crc16(out, 4U);
    vision_write_u16_le(&out[4], crc);
}
