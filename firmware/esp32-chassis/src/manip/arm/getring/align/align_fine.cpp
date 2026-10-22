// ── 对中低位精修：判据 + 在线增益估计 + 逼近 + 终态稳定 ─────────────────
// 职责：在视觉工作高度把残余像素误差收敛进停准带：横向用"阻尼比例步"逼近、
//       纵向用"有界速度脉冲 + 停车重测"，最后交终态观察窗（逐新帧验收）。
// 单位：像素（px）、度（ψ）、mm/s（速度）、ms（定时）；计数值只在 ctrl 边界出现。
// 依赖：align_internal.h、ctrl.h、link/arm_cam.h。
// 禁止：不按半径带夹带行进（半径只在到点复核验收）；不设累计时间/次数失败门。

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>

#include "manip/arm/getring/align/align_internal.h"
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"

// 精修窗合格判据：窗口均值与抖动都进带才算收敛（不是失败判据，只是"这一窗可用"）。
bool align_fine_window_ok(float mu_px, float mv_px, float su_px, float sv_px){
    // 纵向门用"动作门限"同一个值：否则会出现"不达标但又不动作"的死循环。
    return fabsf(mu_px)<=ARM_VIS_FINE_SETTLE_PX && fabsf(mv_px)<=ARM_VIS_FINE_V_ACT_PX &&
           su_px<=ARM_VIS_FINE_SIGMA_MAX_PX && sv_px<=ARM_VIS_FINE_SIGMA_MAX_PX;
}
// 纵向像素↔伸缩位移：高位(w=133)实测 0.65px/mm，按当前框宽线性换算；
// 有低位实测估计(s.kd_est)时优先用实测值。
float align_k_d_px_per_mm(void){
    return s.kd_est>1.0f ? s.kd_est : ARM_VIS_K_D*(float)s.w_px/ARM_VIS_K_D_CAL_W_PX;
}
// 低位伸缩：按残差换算位移、一次有界脉冲后停车重测。
// 旧"连续速度 + 固定时长"在高位算出的位移只有零点几像素，等于没动，纵向残差永远消不掉。
bool align_fine_extend_pulse(float mv_px){
    // 上一条脉冲走完后核对"是否真的动了"：连续无进展=真实故障（软限位/丢帧/堵转），
    // 如实失败而不是无限发脉冲。
    if (s.fine_d_pulse_active) {
        if (millis() - s.fine_drive_ms < s.fine_drive_dur_ms + ALIGN_FINE_D_PULSE_TAIL_MS) return true; // 上一脉冲还在走
        const int32_t dnow = ctrl_axis_counts(ARM_AXIS_EXTEND);
        const int32_t moved = dnow > s.fine_d_pulse_start ? dnow - s.fine_d_pulse_start
                                                          : s.fine_d_pulse_start - dnow;
        if (moved <= ALIGN_FINE_D_NOPROG_COUNTS) {
            if (++s.fine_d_no_prog >= ALIGN_FINE_D_NOPROG_N) {
                LOG.printf("[AV!] 伸缩脉冲连续无进展（d=%ld 不动）⇒ MOVE_FAIL\n", (long)dnow);
                align_finish(ALIGN_R_MOVE_FAIL);
                return false;
            }
        } else {
            s.fine_d_no_prog = 0;
        }
        s.fine_d_pulse_active = false;
    }
    // 阻尼 0.7：低位 kd 实测 2.6..3.9px/mm 之间跳，满量修正必然过冲；
    // 让每段只走七成残差，2~3 段单调收敛，比来回振荡快。
    // 大残差（>动作门）用满量修正：脉冲本身受"最小 150ms + 斜坡"限制会欠交付。
    const float damp = (fabsf(mv_px) > ARM_VIS_FINE_V_BIG_PX) ? ARM_VIS_FINE_D_DAMP_BIG : ARM_VIS_FINE_D_DAMP;
    // 进精修后的**第一条**纵向脉冲补一次空程：伸缩轴实测 ≈0.62mm 空程（齿系一次性重新啮合）。
    // 只在第一条补，不能按"每次换向"补：那 0.62mm 不是每条换向脉冲都要付的回差，
    // 按换向补会让纵向来回振荡（每次过冲 ≈0.6·kd 正好又触发下一次动作）。
    const bool rev = (s.fine_d_n==0 && s.ext_dir!=0);
    const float slack = rev ? ARM_VIS_FINE_D_SLACK_MM : 0.0f;
    const float mm=damp*fabsf(mv_px)/align_k_d_px_per_mm() + slack;
    const float sp=clampf(fabsf(mv_px)*ARM_VIS_FINE_V_D_PER_PX,
                          ARM_VIS_FINE_D_MM_S_MIN,ARM_VIS_FINE_D_MM_S);
    float ms=clampf(mm/sp*1000.0f,
                          ARM_VIS_FINE_D_PULSE_MS,ARM_VIS_FINE_D_PULSE_MAX_MS);
    // ⚠ 精修纵向脉冲**不夹半径带**：夹带宽会把伸缩送到带边界，与 drive_extend 的夹带
    // 叠加成死锁（d 被冻在带边界，每拍不发脉冲）。半径是否对只在到点复核验收判一次。
    // ⚠ 本行符号是实测正确的（mv>0 ⇒ 加大收回读数），不要再按日志推断翻它：
    // 反号会让 v 一路跑到一屏外、d 冲到行程尽头。
    s.fine_d_pulse_start=ctrl_axis_counts(ARM_AXIS_EXTEND);
    s.fine_d_pulse_active=true;
    if(!align_velocity(ARM_AXIS_EXTEND,mv_px>0?sp:-sp)){ s.fine_d_pulse_active=false; return false; }
    ++s.fine_d_n;
    s.fine_drive_ms=millis();s.fine_drive_dur_ms=(uint32_t)ms;
    // 每次低位伸缩决策打一行：脉冲参数与产生它的残差必须能对上，否则调参无依据。
    LOG.printf("[AV] EXT脉冲 v=%.2fpx kd=%.3fpx/mm %.1fmm/s %lums %s 起点d=%ld%s\n",(double)mv_px,
                  (double)align_k_d_px_per_mm(),(double)sp,(unsigned long)ms,mv_px>0?"缩回":"伸出",
                  (long)ctrl_axis_counts(ARM_AXIS_EXTEND), rev?" 含空程补偿":"");
    return true;
}
void align_do_fine(uint32_t now) {
    if (!align_single_large()) {
        align_stop_velocity(); s.fine_n = 0;
        if (align_multi_persist(now)) { s.bad_rings_ms = 0; align_enter(ALIGN_RANGE); }
        return; // 瞬时多环：停轴等下一帧，不把闪烁当成"目标不在了"
    }
    s.bad_rings_ms = 0;
    // 下降段可能留下了升降连续速度：进入精修必须显式退出（连续速度不会自己停）。
    ctrl_release_lower_velocity();
    if (!align_psi_ready(now)) { ctrl_release_retract_velocity(); return; }
    if (s.approach_phase == 1) {
        // 最终减角这条也走快速观察：落点精度由紧随其后的精修窗负责，
        // 再套一整段稳定窗只是把每段逼近拉长。
        s.approach_phase=2;
        align_command_psi_deg(s.approach_goal-s.psi_deg,true,true);return;
    }
    if (s.approach_phase == 2) {
        // 观察窗从**命令下发时刻**起算：上一段快观察窗已经等过，这里不重复付静默。
        s.approach_phase=0;s.fine_n=0;s.quiet_ms=s.psi_ms;
        return;
    }
    // 纵向脉冲模式：走满定时后停车重测（停车再决策）。
    if (s.fine_drive_ms != 0) {
        const bool done = (now - s.fine_drive_ms >= s.fine_drive_dur_ms);
        if (!done) return;
        ctrl_release_retract_velocity();s.fine_drive_ms=0;s.fine_drive_dur_ms=0;
        s.quiet_ms=now;s.fine_n=0;return;
    }
    ctrl_release_retract_velocity();
    if(s.quiet_ms==0)s.quiet_ms=now;
    if(now-s.quiet_ms<ARM_VIS_CMD_HOLD_MS)return;
    // 窗口按**新帧**采样，不按控制拍：同一帧重复计入 N 次只是把 20ms 的拍数
    // 冒充成 N 个独立样本，白等时间、又不增加信息。
    if(s.fine_last_frame==s.frame_id)return;
    s.fine_last_frame=s.frame_id;
    if(s.fine_n==0)s.fine_since=now;
    if(s.fine_n==ARM_VIS_FINE_SAMPLES){
        memmove(s.fine_cu,s.fine_cu+1,(ARM_VIS_FINE_SAMPLES-1)*sizeof(float));
        memmove(s.fine_cv,s.fine_cv+1,(ARM_VIS_FINE_SAMPLES-1)*sizeof(float));s.fine_n=ARM_VIS_FINE_SAMPLES-1;
    }
    s.fine_cu[s.fine_n]=s.u;s.fine_cv[s.fine_n]=s.v;
    if(++s.fine_n<ARM_VIS_FINE_SAMPLES || now-s.fine_since<ARM_VIS_FINE_WINDOW_MS)return;
    float mu=0,mv=0;for(int i=0;i<ARM_VIS_FINE_SAMPLES;++i){mu+=s.fine_cu[i];mv+=s.fine_cv[i];}
    mu/=ARM_VIS_FINE_SAMPLES;mv/=ARM_VIS_FINE_SAMPLES;
    float vu=0,vv=0;for(int i=0;i<ARM_VIS_FINE_SAMPLES;++i){vu+=(s.fine_cu[i]-mu)*(s.fine_cu[i]-mu);vv+=(s.fine_cv[i]-mv)*(s.fine_cv[i]-mv);}
    const float su=sqrtf(vu/ARM_VIS_FINE_SAMPLES),sv=sqrtf(vv/ARM_VIS_FINE_SAMPLES);
    // ⚠ 抖动过大的窗不能用来决策：目标还在动时按它算出的均值是瞬态，
    //    会把单向逼近带进"越零"来回。
    if(su>ARM_VIS_FINE_SIGMA_MAX_PX*ALIGN_FINE_WINDOW_SIGMA_TOL || sv>ARM_VIS_FINE_SIGMA_MAX_PX*ALIGN_FINE_WINDOW_SIGMA_TOL){
        LOG.printf("[AV] 精修窗抖动过大 mu=%.2f mv=%.2f su=%.2f sv=%.2f 丢弃重采\n",
                      (double)mu,(double)mv,(double)su,(double)sv);
        s.fine_n=0;s.fine_since=0;return;
    }
    s.fine_n=0;s.fine_since=0;
    // 实测伸缩增益：只有本窗与上一窗之间确实动过伸缩才算，Δd足够大才有信噪比。
    const int32_t d_now=ctrl_axis_counts(ARM_AXIS_EXTEND);
    if(s.kd_have_prev){
        const float dd_mm=(float)(d_now-s.kd_prev_d)/ARM_EXTEND_COUNTS_PER_MM;
        if(fabsf(dd_mm)>ALIGN_FINE_KD_MIN_MOVE_MM){
            const float kd=fabsf((mv-s.kd_prev_mv)/dd_mm);
            // 低位 kd 实测 2.5~2.9px/mm。夹持带必须收窄：一旦估成 0.3，
            // 脉冲就放大 8 倍（一条脉冲走 3.5~10mm），纵向来回冲、u 被耦合带跑。
            if(kd>ALIGN_KD_MIN_PX_PER_MM && kd<ALIGN_KD_MAX_PX_PER_MM)
                s.kd_est=clampf((1.0f-ALIGN_FINE_KD_EMA)*s.kd_est+ALIGN_FINE_KD_EMA*kd,
                                ALIGN_KD_MIN_PX_PER_MM,ALIGN_KD_MAX_PX_PER_MM);
        }
    }
    s.kd_prev_d=d_now;s.kd_prev_mv=mv;s.kd_have_prev=true;
    // 停滞只记水平步：横向一步仍无改善才计一次（纵向脉冲走完的落点不算）。
    // 越过零点时即使两侧 |u| 相近，也确实移动了，不算停滞。
    const float au=fabsf(mu);
    if(s.fine_horiz_pending){
        s.fine_horiz_pending=false;
        // 越零判据：等价于"本窗均值在正侧且一步位移达到 IMPROVE_PX"。
        const bool crossed = (mu >= ARM_VIS_FINE_IMPROVE_PX);
        if(au < s.fine_horiz_u0 - ARM_VIS_FINE_IMPROVE_PX || crossed) s.fine_stall=0;
        else if(s.fine_stall<ALIGN_FINE_STALL_SAT) ++s.fine_stall;
    }
    // 统计只决定"该动谁"；最终放行仍是 SETTLE 逐新帧验收，不用均值代替验收。
    s.fine_margin_ok=align_fine_window_ok(mu,mv,su,sv);
    // age = 帧到达本机到被本拍消费的毫秒数；dt = 上一窗到本窗的间隔（诊断）。
    const uint32_t wdt = s.fine_prev_t ? (now - s.fine_prev_t) : 0;
    s.fine_prev_t = now;
    LOG.printf("[AV] 精修窗 mu=%.2f mv=%.2f su=%.2f sv=%.2f age=%ums dt=%ums %s d=%ld z=%ld\n",(double)mu,(double)mv,
                  (double)su,(double)sv,(unsigned)s_frame_age,(unsigned)wdt,s.fine_margin_ok?"->SETTLE":"->动作",
                  (long)ctrl_axis_counts(ARM_AXIS_EXTEND),(long)ctrl_axis_counts(ARM_AXIS_LIFT));
    // ① 已进半格带：停稳交 SETTLE 判定（每帧±验收带、单环、宽高比、贴边仍全部成立）。
    if(s.fine_margin_ok && align_centered()){align_stop_velocity();align_enter(ALIGN_SETTLE);return;}
    // ② 纵向：有界脉冲 + 阻尼。连续闭环会因 EMA 滞后冲过头（v 在带内来回、触发停滞），
    //    脉冲+阻尼是单调收敛的。
    if(fabsf(mv)>ARM_VIS_FINE_V_ACT_PX){
        // 该向已被器件软限位钳死（servo_velocity 会静默把速度钳 0）：别再发无效脉冲，
        // 纵向残余交给结果位姿反算（kd_est）。反向能动的仍照常脉冲收敛。
        const int32_t de = ctrl_axis_counts(ARM_AXIS_EXTEND);
        const bool stuck = (mv > 0.0f)
            ? (de >= ARM_EXTEND_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2)
            : (de <= ARM_EXTEND_MIN_PULSES + ARM_SERVO_VEL_MARGIN_C2);
        if (!stuck) { align_fine_extend_pulse(mv); return; }
        s.kd_probe_done = true;   // 顶到极限：探针无意义（反方向只会更远），直接靠现有 kd 反算
    }
    // ③ 水平：阻尼比例步（固定增益、不补回差、不做换向/越零特判）。
    //    同一方向连续步进自然穿透回差；每步只走七成残差，构造上不越零。
    if(fabsf(mu)>ARM_VIS_FINE_SETTLE_PX){
        // 停在验收带内、且上一段逼近没能改善落点 ⇒ 已到机构极限，交 SETTLE 逐帧判。
        if(au<=ARM_VIS_DZ_PX && s.fine_stall>=1){s.fine_margin_ok=true;align_stop_velocity();align_enter(ALIGN_SETTLE);return;}
        const float g = align_k_psi_px_per_deg() * ARM_VIS_FINE_G_SCALE;
        const float want_dir = (mu > 0.0f) ? -1.0f : 1.0f;
        float mag = ARM_VIS_FINE_PROP_DAMP * fabsf(mu) / g;
        mag = clampf(mag, ARM_VIS_PSI_MIN_STEP_DEG * ALIGN_FINE_MIN_STEP_PWM, ARM_VIS_FINE_CONT_STEP_MAX_DEG);
        const float dpsi_deg = want_dir * mag;
        s.fine_horiz_u0 = fabsf(mu);
        s.fine_horiz_pending = true;
        LOG.printf("[AV] 精修比例步 mu=%.2f g=%.2f 步=%.2f°(≈%.1fpx)\n",
                      (double)mu, (double)g, (double)dpsi_deg, (double)(mag * g));
        if (!align_begin_approach(ctrl_rotate_quantized_deg(s.psi_deg + dpsi_deg))) {
            LOG.printf("[AV!] 精修转臂步被拒 步=%.2f° ψ=%.2f ⇒ MOVE_FAIL\n",
                          (double)dpsi_deg, (double)s.psi_deg);
            align_finish(ALIGN_R_MOVE_FAIL);
        }
        return;
    }
    // ④ 两轴都已进带（兜底；不同时动两个轴）。
    // ⚠ 必须同时把 fine_margin_ok 置真：SETTLE 的判据是 !centered() || !fine_margin_ok，
    //   从这条路径进 SETTLE 时窗口均值未必达标，留着 false 就保证观察窗后被踢回精修。
    if(align_centered()){s.fine_margin_ok=true;align_stop_velocity();align_enter(ALIGN_SETTLE);}
}
void align_do_settle(uint32_t now) {
    align_stop_velocity();
    if (!align_single_large()) {
        s.hold = 0;
        if (align_multi_persist(now)) { s.bad_rings_ms = 0; align_enter(ALIGN_RANGE); }
        return;
    }
    s.bad_rings_ms = 0;
    // 终态在验收带边缘抖动时，单帧出带就踢回精修会让 FINE↔SETTLE 互相踢；
    // 单帧出带只重置计数，持续（>=KICK_FRAMES 且观察够久）才回精修。
    if (!align_centered() || !s.fine_margin_ok) {
        // 单帧越带不能验收，但也不能让真实偏心在 SETTLE 里无限重攒。
        s.hold = 0;
        if (s.settle_bad_count < 255) ++s.settle_bad_count;
        if (s.bad_center_ms == 0) s.bad_center_ms = now;
        // 至少观察一段时间、累计足够多独立越带帧后再判落点偏置，避免正常量化抖动
        // 被过早踢回精修。原有连续出带路径继续兜底。
        if ((s.settle_bad_count < ALIGN_SETTLE_KICK_FRAMES || now - s.t_state < ALIGN_SETTLE_MIN_OBS_MS) &&
            now - s.bad_center_ms < ARM_VIS_SETTLE_KICK_MS) return;
        s.bad_center_ms = 0;
        align_enter(ALIGN_FINE); return;
    }
    s.bad_center_ms = 0;
    if (ctrl_rotate_busy() || s.psi_pending) return;
    // 每拍都检验，中间超差立即重置；终态观察窗按**新帧数**（与 manip.h 对该窗口声明的
    // "按新帧数保证，不靠时长"口径一致），ARM_VIS_SETTLE_MS 只作兜底上限（帧断流时不会无限等）。
    if ((uint32_t)(s.frame_id - s.settle_frame0) < ALIGN_SETTLE_MIN_FRAMES &&
        now - s.t_state < ARM_VIS_SETTLE_MS) return;
    if (++s.hold >= ARM_VIS_N_HOLD) { s.verify_iter = 0; align_begin_verify(); }   // 先到点复核再交付
}
