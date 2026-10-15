#include "manip/arm/getring/scan/scan.h"
#include "manip/arm/ctrl/ctrl.h"
#include "link/arm_cam.h"
#include "chassis_config.h"
#include <Arduino.h>
#include <string.h>

static arm_next_scan_status_t s;
static arm_next_scan_config_t c;
static arm_ring_hint_t q[8];
static uint8_t qn;
static bool moving;
static uint32_t t0;

bool arm_next_scan_init(void) { memset(&s,0,sizeof(s)); s.state=SCAN_IDLE; return true; }

void arm_next_scan_tick(void) {
    if (s.state != SCAN_MOVING && s.state != SCAN_OBSERVING) return;
    arm_next_ctrl_tick();
    if (arm_next_ctrl_pose_busy()) return;
    if (!moving) { s.state=SCAN_OBSERVING; moving=true; }
    arm_cam_item_t items[ARM_CAM_MAX_ITEMS]; uint8_t n=0; uint32_t age=0, id=0;
    if (arm_cam_pop(items,&n,&age,&id) && age<=ARM_CAM_FRAME_TTL_MS) {
        for (uint8_t i=0;i<n && qn<8;i++) {
            const arm_cam_item_t &it=items[i];
            if (!(it.flags&ARM_CAM_IF_VALID) || (it.flags&ARM_CAM_IF_IS_BALL)) continue;
            arm_ring_hint_t &h=q[qn++];
            h.track_id=qn; h.ring_no=it.ring_no; h.center_u_px=it.cu_px; h.center_v_px=it.cv_px;
            h.width_px=it.w_px; h.height_px=it.h_px; h.score_pct=it.score_pct;
            h.edge_flags=it.flags&ARM_CAM_IF_EDGE_MASK; h.frame_id=id;
            h.observe_lower_mm=c.lower_mm; h.observe_retract_mm=c.retract_mm;
            h.observe_rotate_cmd_deg=s.current_rotate_cmd_deg;
            const float side=(float)(it.w_px>it.h_px?it.w_px:it.h_px);
            const float k=ARM_VIS_K_PSI*side/ARM_VIS_CAL_W_PX;
            h.bearing_deg=k>1.0f ? s.current_rotate_cmd_deg-(it.cu_px-ARM_VIS_CX_PX)/k : s.current_rotate_cmd_deg;
        }
    }
    if (s.current_rotate_cmd_deg >= c.rotate_end_deg-0.01f) { s.state=SCAN_DONE; return; }
    s.current_rotate_cmd_deg += c.step_deg;
    if (s.current_rotate_cmd_deg > c.rotate_end_deg) s.current_rotate_cmd_deg=c.rotate_end_deg;
    if (!arm_next_ctrl_rotate_to_deg(s.current_rotate_cmd_deg)) { s.state=SCAN_FAILED; return; }
    moving=false; ++s.steps; s.state=SCAN_MOVING;
}

bool arm_next_scan_start(const arm_next_scan_config_t *cfg) {
    if (!cfg || cfg->step_deg<=0 || cfg->rotate_end_deg<cfg->rotate_start_deg) return false;
    arm_pose_t p={cfg->lower_mm,cfg->retract_mm,cfg->rotate_start_deg};
    if (!arm_next_ctrl_pose_start(&p)) return false;
    c=*cfg; memset(&s,0,sizeof(s)); s.state=SCAN_MOVING; s.current_rotate_cmd_deg=c.rotate_start_deg;
    s.elapsed_ms=0; t0=millis(); qn=0; moving=false; return true;
}
void arm_next_scan_abort(void) { arm_next_ctrl_stop(); s.state=SCAN_FAILED; }
bool arm_next_scan_busy(void) { return s.state==SCAN_MOVING||s.state==SCAN_OBSERVING; }
bool arm_next_scan_get_status(arm_next_scan_status_t *out) { if(out){*out=s;out->elapsed_ms=millis()-t0;} return true; }
bool arm_next_scan_hint_available(void) { return qn>0; }
bool arm_next_scan_pop_hint(arm_ring_hint_t *out) { if(!qn)return false; if(out)*out=q[0]; memmove(q,q+1,(qn-1)*sizeof(q[0])); --qn; return true; }
