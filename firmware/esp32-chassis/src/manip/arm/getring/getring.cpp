// ── getring：对外入口与模块状态 ─────────────────────────────────────────
// 职责：模块生命周期、本站三环位姿流程的启动/中止/状态、环表只读出口。
// 单位：mm / 度 / ms；模块内不出现像素或 counts（那属于 scan/align 与 ctrl）。
// 依赖：getring_internal.h（模块内共享面）、ring_geom.h（半径口径）。
// 禁止：不做像素→位姿换算；不做安全判定；不设累计时间/次数放弃判据；
//       不在环表里存"历史站点的位姿"——环表只属于最近一次到站事务（本次停靠）。

#include "manip/arm/getring/getring.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>

#include "chassis_config.h"
#include "manip/arm/getring/getring_internal.h"

getring_status_t          s_gr;
getring_station_request_t s_gr_st_req;
uint8_t                   s_gr_st_ring = 0;
bool                      s_gr_aligning = false;
bool                      s_gr_active = false;
uint32_t                  s_gr_t0 = 0;
getring_ring_t            s_gr_rings[GETRING_RING_SLOTS];
uint8_t                   s_gr_ring_n = 0;
arm_ring_pose_result_t    s_gr_ring1_res, s_gr_ring2_res, s_gr_ring3_res;
float                     s_gr_pred_psi_deg = 0.0f, s_gr_pred_d_mm = 0.0f;
float                     s_gr_pred_z_mm = 0.0f, s_gr_pred_r_mm = 0.0f;

// 环表的下标顺序：环3、环2、环1（与航向量测点集口径一致，见 arm_locate_ring_get）。
static const uint8_t GR_ORDER[GETRING_RING_SLOTS] = {3u, 2u, 1u};

bool getring_init(void) {
    memset(&s_gr, 0, sizeof(s_gr));
    memset(&s_gr_st_req, 0, sizeof(s_gr_st_req));
    memset(&s_gr_ring1_res, 0, sizeof(s_gr_ring1_res));
    memset(&s_gr_ring2_res, 0, sizeof(s_gr_ring2_res));
    memset(&s_gr_ring3_res, 0, sizeof(s_gr_ring3_res));
    s_gr.state = GETRING_IDLE;
    s_gr_active = false;
    s_gr_aligning = false;
    s_gr_st_ring = 0;
    s_gr_pred_psi_deg = s_gr_pred_d_mm = s_gr_pred_z_mm = s_gr_pred_r_mm = 0.0f;
    getring_ring_table_clear();
    return true;
}

// 伸缩读数 → 真实平面半径：换算本体在 ring_geom.h（唯一口径），此处只是出口。
float getring_ring_radius_mm(float retract_mm) { return ring_radius_mm(retract_mm); }

// ── 启动本站三环位姿获取 ─────────────────────────────────────────────────
// 一次流程只服务一个停靠点：入口先清环表（上一站/上一轮结果一律作废）。
bool getring_station_start(const getring_station_request_t *req) {
    if (!req) return false;
    if (s_gr_active) {
        LOG.println("[GR!] 三环位姿获取启动被拒：上一轮还在跑");
        return false;
    }
    if (scan_busy() || align_busy()) {
        LOG.println("[GR!] 三环位姿获取启动被拒：扫描/对中仍在跑");
        return false;
    }
    if (!getring_axes_ready()) {
        LOG.println("[GR!] 三环位姿获取启动被拒：臂未校准或轴离线");
        return false;
    }
    if (!getring_axes_idle()) {
        LOG.println("[GR!] 三环位姿获取启动被拒：轴还在收尾");
        return false;
    }

    s_gr_st_req = *req;
    // 暂存区替代通道：只有本请求带 allow_material 时才放开（默认所有站关闭）。
    align_allow_material(req->allow_material != 0u);
    scan_allow_material(req->allow_material != 0u);
    // 码垛批次：只认物料框（环框不参与选框）——与 allow_material 是两档不同的口径。
    align_allow_material_only(req->material_only != 0u);
    scan_allow_material_only(req->material_only != 0u);
    getring_ring_table_clear();
    memset(&s_gr_ring1_res, 0, sizeof(s_gr_ring1_res));
    memset(&s_gr_ring2_res, 0, sizeof(s_gr_ring2_res));
    memset(&s_gr_ring3_res, 0, sizeof(s_gr_ring3_res));
    s_gr_pred_psi_deg = s_gr_pred_d_mm = s_gr_pred_z_mm = s_gr_pred_r_mm = 0.0f;

    s_gr.reason = 0;
    s_gr.poses_verified = 0;
    s_gr.diag_kind = GETRING_DIAG_NONE;
    s_gr.diag_step_ring = 0;
    s_gr.diag_seen_ring = 0;
    s_gr_t0 = millis();
    s_gr.elapsed_ms = 0;
    s_gr_active = true;
    s_gr_aligning = false;

    LOG.println("[GR] 本站三环位姿获取启动：环2 → 环3 → 环1（三环全实测）");
    getring_flow_start_ring(2u);
    if (s_gr.state == GETRING_FAILED) {
        s_gr_active = false;
        return false;
    }
    return true;
}

void getring_abort(void) {
    scan_abort();
    align_abort();
    s_gr.state = GETRING_FAILED;
    s_gr.reason = 2;
    s_gr_active = false;
    s_gr_aligning = false;
}

bool getring_busy(void) {
    return s_gr_active || scan_busy() || align_busy();
}

bool getring_get_status(getring_status_t *out) {
    getring_update_elapsed();
    if (out) *out = s_gr;
    return true;
}

uint8_t getring_ring_count(void) { return s_gr_ring_n; }

bool getring_ring_by_no(uint8_t ring_no, getring_ring_t *out) {
    if (ring_no < 1u || ring_no > (uint8_t)GETRING_RING_SLOTS) return false;
    const getring_ring_t &r = s_gr_rings[ring_no - 1u];
    if (r.ring_no == 0u) return false;
    if (out) *out = r;
    return true;
}

bool getring_ring_get(uint8_t idx, getring_ring_t *out) {
    if (idx >= (uint8_t)GETRING_RING_SLOTS) return false;
    return getring_ring_by_no(GR_ORDER[idx], out);
}
