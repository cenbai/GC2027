// ── 臂端相机消息层实现 ────────────────────────────────────────────────
// 分层：arm_link（0xAA + len + payload + CRC）→ 本模块（13 字节头 + 消息分派）。
// 头注与字段语义见 arm_cam.h 与 docs/机械臂模块设计.md §7.2/§7.3。
//
// 打印纪律：诊断打印限流 1Hz 且仅在有活动时——printf 风暴会挤占 USB CDC 带宽。

#include "arm_cam.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <string.h>

#include "arm_link.h"

#ifndef ARM_CAM_VERBOSE
#define ARM_CAM_VERBOSE 1   // 1Hz 统计行；排障后可在 platformio.ini 关掉
#endif

// 诊断用：把所有候选（含环心白盘 IS_BALL 项）逐项打出，1Hz。
// 用途：核对"环框中心 cu/cv"与"环心白盘中心"的偏差 —— 残余测量误差的主要来源之一。
// 默认 0（只打 item0、5s 一行）；排障时置 1 重新构建，排障完改回 0。
#ifndef ARM_CAM_ITEM_DUMP
#define ARM_CAM_ITEM_DUMP 0
#endif

static arm_cam_stats_t s_st;
static bool s_have_vision_stamp = false;
static uint32_t s_vision_stamp = 0;
struct VisionSnapshot { arm_cam_item_t items[ARM_CAM_MAX_ITEMS]; uint8_t n; uint32_t rx_ms, id; };
static VisionSnapshot s_queue[8];
static uint8_t s_q_read=0, s_q_count=0;
void arm_cam_clear_queue(void){ s_q_read=0;s_q_count=0; }
bool arm_cam_pop(arm_cam_item_t *out,uint8_t *n,uint32_t *age,uint32_t *id){
    if(s_q_count==0)return false;
    // 只取**最新**一帧，不按 FIFO 逐帧消费：相机帧率高于控制拍，FIFO 会让队列长期积满，
    // 每次决策都拿到旧位姿（命令已下发、机械已在动，反馈还是动之前的画面 → 振荡）。
    // 丢积压只损失未被消费的旧帧，不损失当前信息。
    if(s_q_count>1){
        s_st.stale_drop+=(uint32_t)(s_q_count-1);
        s_q_read=(uint8_t)((s_q_read+s_q_count-1)%8);
        s_q_count=1;
    }
    const VisionSnapshot &f=s_queue[s_q_read];
    if(out)memcpy(out,f.items,f.n*sizeof(arm_cam_item_t));
    if(n)*n=f.n;if(age)*age=millis()-f.rx_ms;if(id)*id=f.id;
    s_q_read=(s_q_read+1)%8;--s_q_count;return true;
}

static inline int16_t be_i16(const uint8_t *p) {
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

const arm_cam_stats_t *arm_cam_stats(void) { return &s_st; }

static void parse_items(const uint8_t *body, uint8_t body_len) {
    if (body_len < 2) { s_st.bad_len++; return; }
    const uint8_t n = body[0];
    const uint8_t bf = body[1];
    if(bf & ~(ARM_CAM_BODY_F_POSE_ECHO | ARM_CAM_BODY_F_CENTER_Q4)){++s_st.bad_len;return;}
    const float center_scale=(bf & ARM_CAM_BODY_F_CENTER_Q4) ? 1.0f/16.0f : 1.0f;
    uint16_t need = (uint16_t)2 + (uint16_t)n * ARM_CAM_ITEM_LEN;
    if (bf & ARM_CAM_BODY_F_POSE_ECHO) need += 4;
    if (need != (uint16_t)body_len) { s_st.bad_len++; return; }

    uint8_t keep = (n > ARM_CAM_MAX_ITEMS) ? (uint8_t)ARM_CAM_MAX_ITEMS : n;
    const uint8_t *p = &body[2];
    for (uint8_t i = 0; i < keep; ++i, p += ARM_CAM_ITEM_LEN) {
        arm_cam_item_t *it = &s_st.items[i];
        it->dx_0p1mm    = be_i16(p + 0);
        it->dy_0p1mm    = be_i16(p + 2);
        it->x_0p1mm     = be_i16(p + 4);
        it->y_0p1mm     = be_i16(p + 6);
        it->w_px        = (uint16_t)(((uint16_t)p[8] << 8) | p[9]);
        it->h_px        = (uint16_t)(((uint16_t)p[10] << 8) | p[11]);
        it->score_pct   = p[12];
        it->target_slot = p[13];
        it->ring_no     = p[14];
        it->flags       = p[15];
        it->cu_px       = be_i16(p + 16)*center_scale;
        it->cv_px       = be_i16(p + 18)*center_scale;
    }
    s_st.n_items = keep;
    s_st.vision_items += keep;
    s_st.last_vision_ms = millis();
    s_st.vision++;
    if(s_q_count==8){s_q_read=(s_q_read+1)%8;--s_q_count;} // 跳号仍由消费方重置验收
    VisionSnapshot &f=s_queue[(s_q_read+s_q_count)%8];
    f.n=keep;f.rx_ms=s_st.last_vision_ms;f.id=s_st.vision;
    memcpy(f.items,s_st.items,keep*sizeof(arm_cam_item_t));++s_q_count;
}

// 单帧回调（已过 CRC）。仅做分派与缓存，不做运动。
static void on_frame(const uint8_t *payload, uint8_t len) {
    s_st.rx_frames++;
    arm_msg_t m;
    if (!arm_msg_parse(payload, len, &m)) {
        s_st.not_structured++;   // 文本诊断帧或残帧
        return;
    }
    if (m.src != ARM_MSG_SRC_CAMERA || (m.dst != ARM_MSG_SRC_ESP32 && m.dst != 0xFF)) return;
    s_st.last_seq = m.seq;
    switch (m.type) {
    case ARM_MSG_HELLO: {
        s_have_vision_stamp = false; // 相机重启的新发送时钟
        s_st.hello++;
        s_st.last_hello_ms = millis();
        // HELLO_ACK：body = [proto_ver u8]
        const uint8_t ver = 1;
        arm_link_send_msg(ARM_MSG_SRC_CAMERA, ARM_MSG_HELLO_ACK, 0, &ver, 1);
        break;
    }
    case ARM_MSG_VSYNC:
        s_st.vsync++;
        break;
    case ARM_MSG_VISION_RESULT: {
        // 相机当前seq恒为0，发送ts_ms才是可用的消息身份；拒绝重复/逆序帧。
        // 两设备时钟不同，不能把发送时间直接减本机millis充当端到端延迟。
        if (s_have_vision_stamp && (int32_t)(m.ts_ms - s_vision_stamp) <= 0) break;
        const uint32_t previous = s_st.vision;
        parse_items(m.body, m.body_len);
        if (s_st.vision != previous) { s_have_vision_stamp = true; s_vision_stamp = m.ts_ms; }
        break;
    }
    case ARM_MSG_ACK: {
        // 相机回执：body = [被确认的 cmd][回显字段…]（见 maixcam-detect/app/detect_stream.py）。
        // 只做"相机说它记下了什么"的落账，不做判据；校验在 arm_cam_expected_palette_acked。
        s_st.ack++;
        if (m.body_len >= 4 && m.body[0] == ARM_MSG_CMD_EXPECTED_PALETTE) {
            s_st.palette_ack[0] = m.body[1];
            s_st.palette_ack[1] = m.body[2];
            s_st.palette_ack[2] = m.body[3];
            s_st.palette_ack_ms = millis() ? millis() : 1u;
        } else if (m.body_len >= 2 && m.body[0] == ARM_MSG_CMD_EXPECTED_COLOR) {
            s_st.color_ack = m.body[1];
            s_st.color_ack_ms = millis() ? millis() : 1u;
        }
        break;
    }
    case ARM_MSG_EVENT:
        s_st.event++;
        break;
    case ARM_MSG_ERROR:
        s_st.err++;
        break;
    case ARM_MSG_LOG:
        s_st.log++;
        break;
    default:
        s_st.unknown_type++;
        break;
    }
}

bool arm_cam_init(void) {
    memset(&s_st, 0, sizeof(s_st));
    s_have_vision_stamp = false;
    arm_cam_clear_queue();
    arm_link_set_handler(on_frame);
    return arm_link_stats()->inited;
}

void arm_cam_tick(void) {
    arm_link_tick();

#if ARM_CAM_VERBOSE
    static uint32_t next_ms = 0;
    static uint32_t next_item_ms = 0;
    static uint32_t last_rx = 0xFFFFFFFFu, last_crc = 0xFFFFFFFFu;
    const uint32_t now = millis();
    if (now < next_ms) return;
    next_ms = now + 1000;   // 统计行 1Hz（链路健康必须能及时看出来）
    const arm_link_stats_t *ls = arm_link_stats();
    const bool active = (ls->rx_frames != last_rx) || (ls->rx_crc_err != last_crc);
    last_rx = ls->rx_frames;
    last_crc = ls->rx_crc_err;
    if (!active) return;   // 无新数据不刷屏（"从未收到"由 5s 健康行负责）
    const uint32_t age = (s_st.last_vision_ms == 0)
                             ? 0xFFFFFFFFu : (now - s_st.last_vision_ms);
    LOG.printf("[AC] fr=%lu crc=%lu txt=%lu unk=%lu | vis=%lu it=%lu age=%lums"
                  " | hello=%lu vsync=%lu ev=%lu err=%lu log=%lu\n",
                  (unsigned long)ls->rx_frames, (unsigned long)ls->rx_crc_err,
                  (unsigned long)s_st.not_structured, (unsigned long)s_st.unknown_type,
                  (unsigned long)s_st.vision, (unsigned long)s_st.vision_items,
                  (unsigned long)age,
                  (unsigned long)s_st.hello, (unsigned long)s_st.vsync,
                  (unsigned long)s_st.event, (unsigned long)s_st.err,
                  (unsigned long)s_st.log);
    // item0 逐项明细降频到 5s：它只是"最新一帧观测长什么样"，1Hz 一行纯刷屏；
    // 链路是否在收帧由上面的统计行负责（1Hz，含 vis/age）。
#if ARM_CAM_ITEM_DUMP
    // 全候选逐项（环 + 环心白盘 + 物料）：同一帧的多个框中心可以直接对比。
    if (s_st.n_items > 0 && now >= next_item_ms) {
        next_item_ms = now + 1000;
        for (uint8_t i = 0; i < s_st.n_items; ++i) {
            const arm_cam_item_t *it = &s_st.items[i];
            LOG.printf("[AC] item%u cu=%.1f cv=%.1f w=%u h=%u score=%u no=%u fl=0x%02X\n",
                       (unsigned)i, (double)it->cu_px, (double)it->cv_px,
                       it->w_px, it->h_px, it->score_pct, it->ring_no, it->flags);
        }
    }
#else
    if (s_st.n_items > 0 && now >= next_item_ms) {
        next_item_ms = now + 5000;
        const arm_cam_item_t *it = &s_st.items[0];
        LOG.printf("[AC] item0 cu=%.3f cv=%.3f w=%u h=%u score=%u no=%u fl=0x%02X\n",
                      (double)it->cu_px, (double)it->cv_px, it->w_px, it->h_px,
                      it->score_pct, it->ring_no, it->flags);
    }
#endif
#endif
}

bool arm_cam_set_capture_mode(uint8_t mode) {
    if (mode > ARM_CAP_ON_DEMAND) return false;
    const uint8_t body[1] = { mode };
    arm_link_send_msg(ARM_MSG_SRC_CAMERA, ARM_MSG_CMD_CAPTURE_MODE, 0, body, 1);
    s_st.last_cap_mode = mode;
    return true;
}

bool arm_cam_set_expected_color(uint8_t color_id) {
    if (color_id > 6) return false;
    const uint8_t body[1] = { color_id };
    arm_link_send_msg(ARM_MSG_SRC_CAMERA, ARM_MSG_CMD_EXPECTED_COLOR, 0, body, 1);
    return true;
}

bool arm_cam_set_expected_palette(const uint8_t colors[3]) {
    if (!colors) return false;
    if (colors[0] < 1 || colors[0] > 6 || colors[1] < 1 || colors[1] > 6 ||
        colors[2] < 1 || colors[2] > 6 || colors[0] == colors[1] ||
        colors[0] == colors[2] || colors[1] == colors[2]) return false;
    arm_link_send_msg(ARM_MSG_SRC_CAMERA, ARM_MSG_CMD_EXPECTED_PALETTE, 0, colors, 3);
    return true;
}

bool arm_cam_expected_palette_acked(const uint8_t colors[3], uint32_t since_ms) {
    if (!colors) return false;
    if (s_st.palette_ack_ms == 0u) return false;
    // 相机重启过（HELLO 晚于这条回执）⇒ 旧回执描述的是上一个相机进程的状态，
    // 不能拿它证明"现在相机里还有这份 palette"（palette 在相机 RAM 里，重启即丢）。
    if (s_st.last_hello_ms != 0u &&
        (int32_t)(s_st.last_hello_ms - s_st.palette_ack_ms) >= 0) return false;
    // millis() 回绕按无符号差值判：ack 在 since 之后（含相等）才算这次下发的回执。
    if ((int32_t)(s_st.palette_ack_ms - since_ms) < 0) return false;
    return s_st.palette_ack[0] == colors[0] && s_st.palette_ack[1] == colors[1] &&
           s_st.palette_ack[2] == colors[2];
}

bool arm_cam_vision_ready(uint32_t ttl_ms) {
    if (!arm_link_stats()->inited) return false;
    if (s_st.last_vision_ms == 0) return false;      // 从未收到 ⇒ fail-safe false
    if (ttl_ms == 0) ttl_ms = ARM_CAM_FRAME_TTL_MS;
    return (uint32_t)(millis() - s_st.last_vision_ms) <= ttl_ms;
}

bool arm_cam_latest(arm_cam_item_t *out, uint8_t *n_items, uint32_t *age_ms) {
    if (s_st.last_vision_ms == 0) return false;
    if (out != NULL && n_items != NULL) {
        const uint8_t n = s_st.n_items;
        memcpy(out, s_st.items, (size_t)n * sizeof(arm_cam_item_t));
        *n_items = n;
    }
    if (age_ms != NULL) *age_ms = (uint32_t)(millis() - s_st.last_vision_ms);
    return true;
}
