// ── 对中低位精修：判据 + 在线增益/回差估计 + 逼近 + SETTLE ─────────────
// 从旧 arm_visual.cpp 按职责切出并迁入 align（判据与常量未变）。

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>

#include "manip/arm/getring/align/align_internal.h"
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"

bool fine_window_ok(float mu,float mv,float su,float sv){
    // 纵向闸用"动作门限"同一个值：否则会出现"不达标但又不动作"的死循环。
    return fabsf(mu)<=ARM_VIS_FINE_SETTLE_PX && fabsf(mv)<=ARM_VIS_FINE_V_ACT_PX &&
           su<=ARM_VIS_FINE_SIGMA_MAX_PX && sv<=ARM_VIS_FINE_SIGMA_MAX_PX;
}
// 纵向像素↔伸缩位移：B01在w=133测得0.65px/mm，按当前框宽线性换算。
float k_d_px_per_mm(void){
    return s.kd_est>1.0f ? s.kd_est : ARM_VIS_K_D*(float)s.w_px/ARM_VIS_K_D_CAL_W_PX;
}
// 低位伸缩：按残差换算位移、一次有界脉冲后停车重测。
// 旧实现 gain×px×120ms ≈ 0.06px，等于没动，纵向残差永远消不掉。
bool fine_drive_extend(float mv){
    s.fine_step_stale=true;   // 脉冲会耦合改 u，之后不能再用旧落点判水平步有效性
    // 上一条脉冲走完后核对"是否真的动了"：连续无进展=真实故障（软限位/丢帧/堵转），
    // 如实失败而不是无限发脉冲（实测曾因伸缩顶到行程端卡死 4 分钟无任何结论）。
    if (s.fine_d_pulse_active) {
        if (millis() - s.fine_drive_ms < s.fine_drive_dur_ms + 80U) return true; // 上一脉冲还在走
        const int32_t dnow = ctrl_axis_counts(ARM_AXIS_EXTEND);
        const int32_t moved = dnow > s.fine_d_pulse_start ? dnow - s.fine_d_pulse_start
                                                          : s.fine_d_pulse_start - dnow;
        if (moved <= 40) {
            if (++s.fine_d_no_prog >= 3U) {
                LOG.printf("[AV!] 伸缩脉冲连续无进展（d=%ld 不动）⇒ MOVE_FAIL\n", (long)dnow);
                finish(ALIGN_R_MOVE_FAIL);
                return false;
            }
        } else {
            s.fine_d_no_prog = 0;
        }
        s.fine_d_pulse_active = false;
    }
    // 阻尼 0.7：实测 kd 在 2.6..3.9px/mm 之间跳，满量修正必然过冲（t98 振荡→停滞失败）；
    // 0.7 让每段只走七成残差，2~3 段单调收敛，比来回振荡快。
    // 大残差（>3px）用满量修正：脉冲本身受"最小 150ms + 斜坡"限制会欠交付，
    // 0.7 阻尼下 t420_1 花了三段（−3.88→−2.08→−0.53）；kd 实测 2.6~3.9，
    // 满量在最坏 3.9 时也只过冲 ~1.7px，仍在动作门 2px 内。
    const float damp = (fabsf(mv) > ARM_VIS_FINE_V_BIG_PX) ? ARM_VIS_FINE_D_DAMP_BIG : ARM_VIS_FINE_D_DAMP;
    // 进精修后的**第一条**纵向脉冲补一次空程：伸缩轴实测 ≈0.62mm 空程（t441_6：第一条
    // 0.677mm 脉冲只换来 0.20px，同向第二条 0.248mm 换来 0.85px ⇒ 空程≈0.62mm）。
    // 只在第一条补，不能按"每次换向"补：那 0.62mm 是进精修时齿系一次性的重新啮合，
    //    不是每条换向脉冲都要付的回差。按换向补会让纵向来回振荡 −2.38→+2.32→−2.38
    //    （t462_2/t462_6 各烧掉 4 条脉冲，每次过冲 0.6·kd≈2.2px 正好又触发下一次动作）。
    const bool rev = (s.fine_d_n==0 && s.ext_dir!=0);
    const float slack = rev ? ARM_VIS_FINE_D_SLACK_MM : 0.0f;
    const float mm=damp*fabsf(mv)/k_d_px_per_mm() + slack;
    const float sp=clampf(fabsf(mv)*ARM_VIS_FINE_V_D_PER_PX,
                          ARM_VIS_FINE_D_MM_S_MIN,ARM_VIS_FINE_D_MM_S);
    float ms=clampf(mm/sp*1000.0f,
                          ARM_VIS_FINE_D_PULSE_MS,ARM_VIS_FINE_D_PULSE_MAX_MS);
    // ⚠ 精修纵向脉冲**不夹半径带**（2026-10-21 已撤）。
    // 曾经在这里把脉宽缩短到带边界，结果是精修无法把伸缩送到目标环的读数，
    // 与 drive_extend 的夹带叠加成死锁（d 被冻在带边界，每拍不发脉冲）。
    // 半径是否对只在 do_verify 验收判一次。
    // ⚠ 2026-10-11 试过反号（据 t333 的 d/mv 序列推断"d 增大⇒v 更负"），实测 6/6 跑飞：
    //    v 一路掉到 −22px、d 从 37k 冲到 41k 后超时。那条推断把 d 的变化错记在脉冲头上，
    //    实际是粗段纵向回收在动 d。**本行符号是实测正确的，不要再按日志推断翻它。**
    s.fine_d_pulse_start=ctrl_axis_counts(ARM_AXIS_EXTEND);
    s.fine_d_pulse_active=true;
    if(!velocity(ARM_AXIS_EXTEND,mv>0?sp:-sp)){ s.fine_d_pulse_active=false; return false; }
    ++s.fine_d_n;
    s.fine_drive_ms=millis();s.fine_drive_dur_ms=(uint32_t)ms;
    // 每次低位伸缩决策打一行：脉冲参数与产生它的残差必须能对上，否则调参无依据。
    LOG.printf("[AV] EXT脉冲 v=%.2fpx kd=%.3fpx/mm %.1fmm/s %lums %s 起点d=%ld%s\n",(double)mv,
                  (double)k_d_px_per_mm(),(double)sp,(unsigned long)ms,mv>0?"缩回":"伸出",
                  (long)ctrl_axis_counts(ARM_AXIS_EXTEND), rev?" 含空程补偿":"");
    return true;
}
// 记录"本档位实测落点"；同一档位多次测量取平均，供下次选角度。
void record_landing(float mu){
    if(s.land_n==0 || fabsf(s.land_deg[s.land_n-1]-s.psi_deg)>0.005f){
        if(s.land_n<12){s.land_deg[s.land_n]=s.psi_deg;s.land_u[s.land_n]=mu;s.land_samples[s.land_n]=1;++s.land_n;}
    }else{const int j=s.land_n-1;s.land_u[j]=(s.land_u[j]*s.land_samples[j]+mu)/(s.land_samples[j]+1);++s.land_samples[j];}
}
// 实测局部增益：用最近两次"角度差足够大"的落点求斜率；没有就返回0。
float learned_gain_psi(void){
    for(int i=s.land_n-1;i>=1;--i)
        for(int j=i-1;j>=0;--j){
            const float dd=s.land_deg[i]-s.land_deg[j],du=s.land_u[i]-s.land_u[j];
            if(fabsf(dd)>0.25f && fabsf(du)>1.0f){
                const float g=du/dd;
                if(g>1.0f && g<20.0f)return g;
            }
        }
    return 0.0f;
}
// 用于决策的增益：有实测就用实测；只有模型时先除以先验阻尼（模型偏低约30%）。
float gain_psi_use(void){
    const float g=learned_gain_psi();
    return g>0.0f ? g : k_psi()/ARM_VIS_PSI_PRIOR_DAMP;
}
// 目标角：两侧落点都有就线性内插过零点，否则按局部增益一步修正。
float psi_goal_from_records(float mu){
    int neg=-1,pos=-1;
    for(int i=0;i<s.land_n;++i){
        if(s.land_u[i]<=0 && (neg<0 || fabsf(s.land_u[i])<fabsf(s.land_u[neg])))neg=i;
        if(s.land_u[i]>0  && (pos<0 || fabsf(s.land_u[i])<fabsf(s.land_u[pos])))pos=i;
    }
    if(neg>=0 && pos>=0 && fabsf(s.land_deg[pos]-s.land_deg[neg])>0.05f){
        const float lo=s.land_deg[neg],hi=s.land_deg[pos];
        // 插值直接给零点。试过加 0.7 阻尼（ARM_VIS_FINE_PSI_DAMP），实测反而更差
        // （t104 FAIL/t105 9.7s vs t101 4.87s DONE）——阻尼让每段都改不动落点，直接触发逼近停滞。
        return lo+(hi-lo)*(0.0f-s.land_u[neg])/(s.land_u[pos]-s.land_u[neg]);
    }
    return s.psi_deg-mu/gain_psi_use();
}
void do_fine(uint32_t now) {
    if (!single_large()) {
        stop_velocity(); s.fine_n = 0;
        if (multi_persist(now)) { s.bad_rings_ms = 0; enter(ALIGN_RANGE); }
        return; // 瞬时多环：停轴等下一帧，不把闪烁当成"目标不在了"
    }
    s.bad_rings_ms = 0;
    ctrl_release_lower_velocity();
    if (!psi_ready(now)) { ctrl_release_retract_velocity(); return; }
    if (s.approach_phase == 1) {
        // 不能用"预置段实测增益"重算最终目标：预置是加角（上向），最终段是减角（下向），
        //    实测两者斜率差~50%（t73：上向4.25px/°、下向6.7px/°）⇒ 会把目标算过头。
        //    有意义的实测增益只能来自同向（减角）落点，即下方 record/割线那一套。
        s.approach_phase=2;
        // 最终减角这条也走快速观察：落点精度由紧随其后的精修窗（12样本/300ms）负责，
        // 再套一整段稳定窗只是把每段逼近从 ~0.9s 拉到 ~1.5s（t114 三段逼近白花 ~1.8s）。
        command_psi(s.approach_goal-s.psi_deg,true,true);return;
    }
    if (s.approach_phase == 2) {
        // CMD_HOLD 从**命令下发时刻**起算：上一段的快观察窗已经等过 ≥250ms（≫60ms），
        // 这里从本拍重算等于把同一份静默再付一遍（每条逼近白花 60ms）。
        s.approach_phase=0;s.fine_normalized=true;s.fine_n=0;s.quiet_ms=s.psi_ms;
        return;
    }
    // EXT不因单帧出带永久抢占水平：一次有界位移脉冲后停车采样，再决策。
    if (s.fine_drive_ms != 0) {
        // 连续模式：残差进带即收；脉冲模式：走满定时。两者都以"停轴+重测"收尾。
        const bool done = (now - s.fine_drive_ms >= s.fine_drive_dur_ms) ||
                          (s.fine_drive_cont && fabsf(s.v) <= ARM_VIS_FINE_V_STOP_PX);
        if (!done) {
            if (s.fine_drive_cont) {
                const float sp=clampf(fabsf(s.v)*ARM_VIS_FINE_V_D_PER_PX,
                                      ARM_VIS_FINE_D_MM_S_MIN,ARM_VIS_FINE_D_MM_S);
                if(!velocity(ARM_AXIS_EXTEND,s.v>0?sp:-sp))return; // TTL 300ms，每拍刷新
            }
            return;
        }
        ctrl_release_retract_velocity();s.fine_drive_ms=0;s.fine_drive_dur_ms=0;s.fine_drive_cont=false;
        s.quiet_ms=now;s.fine_n=0;return;
    }
    ctrl_release_retract_velocity();
    if(s.quiet_ms==0)s.quiet_ms=now;
    if(now-s.quiet_ms<ARM_VIS_CMD_HOLD_MS)return;
    // 窗口按**新帧**采样，不按控制拍：同一帧重复计入 12 次只是把 20ms 的拍数
    // 冒充成 12 个独立样本，白等时间、又不增加信息（相机实测 58.9FPS）。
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
    // ⚠ 抖动过大的窗不能用来决策：实测 t173 有一窗 su=1.56（目标还在动），
    //    按它算出来的 mu=-3.27 是瞬态，直接把单向扫描带进"越零"死循环。
    if(su>ARM_VIS_FINE_SIGMA_MAX_PX*1.5f || sv>ARM_VIS_FINE_SIGMA_MAX_PX*1.5f){
        LOG.printf("[AV] 精修窗抖动过大 mu=%.2f mv=%.2f su=%.2f sv=%.2f 丢弃重采\n",
                      (double)mu,(double)mv,(double)su,(double)sv);
        s.fine_n=0;s.fine_since=0;return;
    }
    s.fine_n=0;s.fine_since=0;
    // 换向回差在线标定（先于本轮决策）：用上一条换向步的落点残差反解 b。
    // gt 取模型的 ARM_VIS_FINE_GT_FRAC 倍（实机量到 7.2px/° vs 模型 8.03）。
    if (s.fine_step_pending) {
        s.fine_step_pending = false;
        const float dpsi = s.psi_deg - s.fine_step_psi0;
        const float du = mu - s.fine_step_mu;
        // 通用换向步恒等式（run=发步前已累积的同向命令，m=本步角度）：
        //   run+m > b_true 时 Δu = −sign(u0)·gt·(run+m−b_true)  ⇒  b_true = run+m+Δu·sign(u0)/gt
        // ・起/折返 run=0；・续步 run=psi_run。
        // 两条分支，判据是 |Δu|：
        //  · >0.15px ⇒ 已穿透回差，用恒等式直接解出 b_true。阈值必须小：起步常只挪
        //    0.15~0.3px，卡 0.3 就不更新，b 停在旧值 1.35，下一步按 1.35 补回差一步冲出
        //    10px（t463_2/t463_9 都是这条链）。
        //  · ≤0.15px ⇒ 只说明 run+m ≲ b_true，解不出真值，只能把**下界**抬到 span+0.4。
        // 不要把下界分支的阈值抬高到 0.5px 去"接住噪声"：0.15~0.5px 的续步本来可以
        //    解出真值（常常是 b 偏小的方向），改判成下界会把 b 一路顶到 2.5 上限，
        //    随后一步过冲（t469 加了这条：9 轮里 3 轮 >5s）。
        if (!s.fine_step_stale && fabsf(dpsi) > 0.05f) {
            const float span = s.fine_step_run + fabsf(dpsi);
            const float gt = k_psi() * ARM_VIS_FINE_GT_FRAC;
            const float su0 = (s.fine_step_mu > 0.0f) ? 1.0f : -1.0f;
            const float along = -du * su0;   // >0 = 朝减小 |mu| 的方向移动
            float nb = s.fine_b_est;
            if (fabsf(du) > 0.15f) {
                // 落点对得上方向 ⇒ 用恒等式直接解 b_true（含换向步与已啮合的续步）。
                nb = clampf(span + du * su0 / gt, 0.3f, 2.5f);
            } else {
                // 基本没动 ⇒ 只得到下界。
                // ⚠ 这里试过的四种改法全部实测更差，不要再动：
                //   · "已啮合就不更新"闸门      → t474 7/10 DONE
                //   · 单步限幅 0.5°             → t470 4/9 <5s
                //   · 判据改成"相对期望位移<10%" → t485 1/10 <5s（median 5.67s）
                //   · 大误差粗段走满量           → FINE 1600→2390ms，整体更差
                nb = clampf(fmaxf(s.fine_b_est, span + ARM_VIS_PSI_SLIP_MARGIN_DEG), 0.3f, 2.5f);
            }
            (void)along;
            if (fabsf(nb - s.fine_b_est) > 0.03f)
                LOG.printf("[AV] 回差在线 b=%.2f→%.2f (mu %.2f→%.2f 步%.2f°%s)\n",
                              (double)s.fine_b_est,(double)nb,(double)s.fine_step_mu,(double)mu,(double)dpsi,
                              fabsf(du) > 0.15f ? "" : " 下界");
            s.fine_b_est = nb;
        }
    }
    // 实测伸缩增益：只有本窗与上一窗之间确实动过伸缩才算，Δd足够大才有信噪比。
    const int32_t d_now=ctrl_axis_counts(ARM_AXIS_EXTEND);
    if(s.kd_have_prev){
        const float dd_mm=(float)(d_now-s.kd_prev_d)/ARM_EXTEND_COUNTS_PER_MM;
        if(fabsf(dd_mm)>0.5f){ // 位移太小则信噪比不足，宁可不更新（t63曾把2.6估成4.1）
            const float kd=fabsf((mv-s.kd_prev_mv)/dd_mm);
            // 低位 kd 实测 2.5~2.9px/mm。原夹持 [0.3,8.0] 太宽：一旦估成 0.3，
            // 脉冲就放大 8 倍（实测 t252 一条脉冲走 3.5~10mm），纵向来回冲、u 被耦合带跑。
            if(kd>1.2f && kd<6.0f) s.kd_est=clampf(0.7f*s.kd_est+0.3f*kd,1.2f,6.0f);
        }
    }
    s.kd_prev_d=d_now;s.kd_prev_mv=mv;s.kd_have_prev=true;
    // 记录"最好落点/连续无改善次数"：转臂在小角度上可能根本不动，反复逼近只是空耗时间。
    const float au=fabsf(mu);
    if(au < s.fine_best_u) s.fine_best_u = au;
    // 停滞只记水平步；越过零点时即使两侧 |u| 相近，也确实移动了。
    // t493_6: -2.75→+2.65px 走了 5.4px，原判据却记作第四次停滞并失败。
    // 此时交给后面的折返分支；修正次数和耗时仅统计，不作为失败条件。
    if(s.fine_horiz_pending){
        s.fine_horiz_pending=false;
        const bool crossed = (mu > 0.0f) != (s.fine_step_mu > 0.0f) &&
                             fabsf(mu - s.fine_step_mu) >= ARM_VIS_FINE_IMPROVE_PX;
        if(au < s.fine_horiz_u0 - ARM_VIS_FINE_IMPROVE_PX || crossed) s.fine_stall=0;
        else if(s.fine_stall<200) ++s.fine_stall;
    }
    s.fine_seen_u=true;
    // 统计只决定"该动谁"；最终放行仍是SETTLE逐新帧±2px+单环+几何，不用均值代替验收。
    s.fine_margin_ok=fine_window_ok(mu,mv,su,sv);
    // age = 帧到达本机(中断收帧)到被本拍消费的毫秒数，用来实测"链路+排队"时延。
    // dt = 上一窗到本窗的间隔。省时间的第一步是知道每个 0.4~0.5s 花在哪，而不是继续猜参数。
    const uint32_t wdt = s.fine_prev_t ? (now - s.fine_prev_t) : 0;
    s.fine_prev_t = now;
    LOG.printf("[AV] 精修窗 mu=%.2f mv=%.2f su=%.2f sv=%.2f age=%ums dt=%ums %s d=%ld z=%ld\n",(double)mu,(double)mv,
                  (double)su,(double)sv,(unsigned)s_frame_age,(unsigned)wdt,s.fine_margin_ok?"->SETTLE":"->动作",
                  (long)ctrl_axis_counts(ARM_AXIS_EXTEND),(long)ctrl_axis_counts(ARM_AXIS_LIFT));
    // ① 已进半格带：停稳交SETTLE判定（每帧±2px、单环、宽高比、贴边仍全部成立）。
    if(s.fine_margin_ok && centered()){stop_velocity();enter(ALIGN_SETTLE);return;}
    // ② 纵向：有界脉冲 + 阻尼。连续闭环在实测里因 EMA 滞后会冲过头（t98：v 在
    //    ±2px 之间来回，触发逼近停滞直接失败），脉冲+阻尼是单调收敛的。
    if(fabsf(mv)>ARM_VIS_FINE_V_ACT_PX){
        // 该向已被器件软限位钳死（servo_velocity 会静默把速度钳 0）：别再发无效脉冲，
        // 纵向残余交给结果位姿反算（kd_est）。反向能动的仍照常脉冲收敛。
        const int32_t de = ctrl_axis_counts(ARM_AXIS_EXTEND);
        const bool stuck = (mv > 0.0f)
            ? (de >= ARM_EXTEND_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2)
            : (de <= ARM_EXTEND_MIN_PULSES + ARM_SERVO_VEL_MARGIN_C2);
        if (!stuck) { fine_drive_extend(mv); return; }
        s.kd_probe_done = true;   // 顶到极限：探针无意义（反方向只会更远），直接靠现有 kd 反算
    }
    // ③ 水平：记录本档位实测落点→选下一个可执行档位；已是最优档不原地重发。
    if(fabsf(mu)>ARM_VIS_FINE_SETTLE_PX){
        // 修正次数/像素无改善不是物理故障：安全反馈正常时继续，无累计截止。
        // 已在验收带内、且上一段逼近没能改善落点 ⇒ 到机构极限，交SETTLE逐帧判，不再空转。
        if(au<=ARM_VIS_DZ_PX && s.fine_stall>=1){s.fine_margin_ok=true;stop_velocity();enter(ALIGN_SETTLE);return;}
        // 像素无改善仅用于诊断，不等同于编码器堵转，不能截断修正。
        record_landing(mu);
        // ── 简化精修水平策略（2026-10-17）──
        // 阻尼比例步：固定增益、不补回差、不做换向/越零特判。同一方向连续步进
        // 自然穿透回差；每步只走七成残差，构造上不越零。
        if (1) {   // 阻尼比例步（回差由同向累积自然穿透）
            const float g = k_psi() * ARM_VIS_FINE_G_SCALE;
            const float want_dir = (mu > 0.0f) ? -1.0f : 1.0f;
            float mag = ARM_VIS_FINE_PROP_DAMP * fabsf(mu) / g;
            // 不回差补偿：固定加回差会在"每步都换向"时把极限环放大（实测 ±10px 振荡）。
            mag = clampf(mag, ARM_VIS_PSI_MIN_STEP_DEG * 2.0f, ARM_VIS_FINE_CONT_STEP_MAX_DEG);
            const float dpsi = want_dir * mag;
            s.psi_run = dpsi;
            s.fine_scan_dir = want_dir;
            s.fine_mu_prev = mu;
            s.fine_step_pending = false;   // 不再做回差在线估计
            s.fine_step_stale = true;
            s.fine_horiz_u0 = fabsf(mu);
            s.fine_horiz_pending = true;
            LOG.printf("[AV] 精修比例步 mu=%.2f g=%.2f 步=%.2f°(≈%.1fpx)\n",
                          (double)mu, (double)g, (double)dpsi, (double)(mag * g));
            if (!begin_approach(ctrl_rotate_quantized_deg(s.psi_deg + dpsi))) {
                LOG.printf("[AV!] 精修转臂步被拒 步=%.2f° ψ=%.2f ⇒ MOVE_FAIL\n",
                              (double)dpsi, (double)s.psi_deg);
                finish(ALIGN_R_MOVE_FAIL);
            }
            return;
        }
        // 旧策略（回差在线估计 + 换向/续步补偿）保留但停用：
        if (0) {
            // 回差是"方向确定"的，不是随机的：只要始终朝同一方向逼近，回差在第一次
            // 反向移动时被一次性吃掉，之后每步落点 = 角度 − 固定回差，可复现。
            // 实测（t158/t159）低位回差 >1.2°（≈10px@w=255），来回换向必然跳 13px，
            // 这就是"固定步长/自适应步长都在噪声里打转"的根因。
            // 精修一律用**模型**增益，不用被污染的实测割线：割线被回差/耦合压到 0.6×模型以下
            // （t400 实测 g=4.74~4.94），而模型 k=4.66·w/148 在 w=255 给 8.03px/°，
            // 实机直接量到 gt≈7.2px/°（与 15 条换向步反解一致）。取模型 ⇒ 每步略欠冲、不越零；
            // 只有越零才触发换向，换向才付回差——回差用大了就是 t400 的 ±3~5px 极限环。
            const float g=k_psi();
            const float want_dir=(mu>0.0f)?-1.0f:1.0f;
            if (s.fine_scan_dir==0.0f) {
                s.fine_scan_dir=want_dir; s.fine_mu_prev=mu;
                // 首步是否补回差按 psi_direction 判：同向说明回差多半已被粗段吃掉，补了就是过冲。
                // （一律补 b 会在 b 真值≈0.3° 的批次里把 1.5px 的误差打成 13px，见 t455_1。）
                float mag=fabsf(mu)/g;
                const bool reverse=(s.psi_direction!=0 && (float)s.psi_direction!=want_dir);
                if (reverse) mag+=s.fine_b_est;   // 换向：先把回差吃掉
                mag=clampf(mag,ARM_VIS_PSI_MIN_STEP_DEG*2.0f,ARM_VIS_PSI_FINE_STEP_MAX_DEG);
                const float dpsi=want_dir*mag;
                s.psi_run=dpsi; s.fine_step_run=0.0f;
                s.fine_step_mu=mu; s.fine_step_psi0=s.psi_deg; s.fine_step_rev=reverse; s.fine_step_pending=true;
                s.fine_step_b=reverse?s.fine_b_est:0.0f;
                s.fine_horiz_u0=fabsf(mu); s.fine_horiz_pending=true; s.fine_step_stale=false;
                LOG.printf("[AV] 精修扫描起 mu=%.2f g=%.2f b=%.2f 步=%.2f°(≈%.1fpx)%s\n",(double)mu,(double)g,
                              (double)s.fine_b_est,(double)dpsi,(double)(mag*g),reverse?" 含回差补偿":"");
                begin_approach(ctrl_rotate_quantized_deg(s.psi_deg+dpsi));
                return;
            }
            if ((mu>0.0f)!=(s.fine_mu_prev>0.0f)) {
                // 越过零点。不能直接交 SETTLE：SETTLE 发现不居中会踢回 FINE，而 FINE 一进来
                //    又判"越零"→ 死循环（实测 t173 就是这样耗到失败的）。
                // 已经在验收带内才交 SETTLE；否则反向回来半步（换向要补回差），继续收敛。
                if (fabsf(mu)<=ARM_VIS_FINE_ACCEPT_PX+0.6f && centered()){
                    LOG.printf("[AV] 精修扫描越零 mu=%.2f（上一步 %.2f）交SETTLE\n",(double)mu,(double)s.fine_mu_prev);
                    s.fine_margin_ok=true; stop_velocity(); enter(ALIGN_SETTLE); return;
                }
                s.fine_scan_dir=-s.fine_scan_dir;
                s.fine_mu_prev=mu;
                const float mag=clampf(fabsf(s.fine_mu_prev)/g+s.fine_b_est,
                                       ARM_VIS_PSI_MIN_STEP_DEG*2.0f,ARM_VIS_PSI_FINE_STEP_MAX_DEG);
                s.psi_run=s.fine_scan_dir*mag; s.fine_step_run=0.0f;   // 换向 ⇒ 同向累积命令清零重算
                s.fine_step_mu=mu; s.fine_step_psi0=s.psi_deg; s.fine_step_rev=true; s.fine_step_pending=true;
                s.fine_step_b=s.fine_b_est;
                s.fine_horiz_u0=fabsf(mu); s.fine_horiz_pending=true; s.fine_step_stale=false;
                LOG.printf("[AV] 精修扫描折返 mu=%.2f b=%.2f 步=%.2f°\n",(double)mu,(double)s.fine_b_est,(double)(s.fine_scan_dir*mag));
                begin_approach(ctrl_rotate_quantized_deg(s.psi_deg+s.fine_scan_dir*mag));
                return;
            }
            s.fine_mu_prev=mu;
            // 末段收细：|mu|<4px 时只走 1 个 PWM 步（低位 ≈1.3px）。
            // 固定 2 步（2.6px）会在 ±2.6px 处落地，正好卡在 ±2px 验收带外——
            // 实测 t199/t202 两次失败都停在 |u|=2.3~2.6px。
            // 最小步固定 2 个 PWM 步(0.34°≈1.8px)：1 步(0.17°)在低位**低于转臂分辨率**，
            // 实测 t243 连发 6 次 0.17° 而 mu 纹丝不动（-4.16→-3.76→-3.30→-3.81→-4.00），纯空耗。
            // 同向续步**不付回差**（回差在换向那一步已被吃掉），落点 = gt·Δψ，
            // 所以直接按 |mu|/g 一步到位，比固定 2 个 PWM 步(0.34°≈2.4px)少走几步。
            // ⚠ "回差已被吃掉"只是个假设：从粗段/下降段进精修时，转臂上次命令的方向与
            //   实际齿系啮合方向未必一致。t430_6 实测：起 0.34° 落点纹丝不动（−2.35→−2.55），
            //   再一条 0.34° 却一次跳 5.9px。所以先看**上一步实际挪了多少**：
            //   几乎没挪 ⇒ 回差还没吃掉 ⇒ 这次把它补上（补上之后才是真续步）。
            // 只有"上一步是同向续步、且这一步确实没怎么动"才补回差。两个排除项都是实测踩出来的：
            //  · 换向步本来就欠冲一个 b（落点差 b·gt≈10~16px），拿它当"没动"会再加一次 b，
            //    一步冲出 2b·gt：t451_1 的续步 2.00° 把 u 从 −1.90 直接打到 +14.25。
            //  · 纵向脉冲会通过轴间耦合改 u，脉冲之后的落点不能拿来判水平步是否有效：
            //    t451_5 的续步因此被判"没动"，加了 b 后从 1.30 冲到 −8.90。
            // 回差按**同向累积命令**算，不按"上一步动没动"。落点对回差是不敏感的：
            // 回差刚好吃满时位移也只有 0.2~0.3px，与"回差远大于估计"从落点上看一模一样。
            // 实测 t459_2：起 1.73°→0.30px，续 0.38°→0.15px，第三条续 1.76°→11.9px；
            // 唯一自洽的解释是"累积 3.82° 刚好过掉 b≈2.1°"，而"上次没动就补 b"的写法会在
            // 第二条就补 1.35°，总命令同样 3.82° 但落点多冲一截，随即 stall 判死。
            // psi_run = 本轮同向累积命令 ⇒ 剩余回差 = max(b − psi_run, 0)，构造上不会多补。
            const float dir=s.fine_scan_dir;
            const float run_before=(s.psi_run*dir>0.0f)?fabsf(s.psi_run):0.0f;
            float add=fmaxf(s.fine_b_est-run_before,0.0f);
            float mag=fabsf(mu)/g+add;
            const float cont=clampf(mag,ARM_VIS_PSI_MIN_STEP_DEG*2.0f,ARM_VIS_FINE_CONT_STEP_MAX_DEG);
            const float dpsi=dir*cont;
            s.fine_step_run=run_before;
            s.psi_run=(run_before>0.0f)?s.psi_run+dpsi:dpsi;
            s.fine_step_mu=mu; s.fine_step_psi0=s.psi_deg; s.fine_step_rev=(add>0.0f); s.fine_step_pending=true;
            s.fine_step_b=add;
            s.fine_horiz_u0=fabsf(mu); s.fine_horiz_pending=true; s.fine_step_stale=false;
            LOG.printf("[AV] 精修扫描续 mu=%.2f 步=%.2f°(≈%.1fpx)%s\n",(double)mu,(double)dpsi,(double)(fabsf(dpsi)*g),add>0.0f?" 补回差":"");
            begin_approach(ctrl_rotate_quantized_deg(s.psi_deg+dpsi));
            return;
        }
        const float cur=ctrl_rotate_quantized_deg(s.psi_deg);
        float goal=ctrl_rotate_quantized_deg(psi_goal_from_records(mu));
        // 定步长下限：一步小于两个PWM步（≈0.33°≈2.6px）时落点根本改不动，
        // 会被"逼近停滞"判死。饱和框下插值零点常常正好落在这个区间里（实测 t103/t107）。
        // 最小步必须**大于换向回差**，否则整步被回差吃掉、u 纹丝不动：
        // t358 连发 −1.51°+0.34°+0.34°（2.19°）u 只动 0.15px，空耗到停滞。
        const float minstep=fmaxf(ARM_VIS_PSI_MIN_STEP_DEG*2.0f,ARM_VIS_PSI_BACKLASH_DEG+0.3f);
        if(fabsf(goal-cur)<minstep){
            // 已在验收带内就地交SETTLE；否则至少推两个PWM步，保证每一步都"动得了"。
            if(fabsf(mu)<=ARM_VIS_FINE_ACCEPT_PX){s.fine_margin_ok=true;stop_velocity();enter(ALIGN_SETTLE);return;}
            goal=ctrl_rotate_quantized_deg(s.psi_deg+(mu>0 ? -minstep : minstep));
            if(fabsf(goal-cur)<0.01f){s.fine_margin_ok=true;stop_velocity();enter(ALIGN_SETTLE);return;}
        }
        begin_approach(goal);return;
    }
    // ④ 两轴都已进带（上面兜底；不同时动两个轴）。
    // ⚠ 必须同时把 fine_margin_ok 置真：SETTLE 的判据是 !centered() || !fine_margin_ok，
    //   从这条路径进 SETTLE 时窗口均值未必达标（t420_6：mu=−1.10 但 sv=1.40>σ门），
    //   留着 false 就保证 400ms 后被踢回精修，白跑一个来回（实测 0.83s）。
    if(centered()){s.fine_margin_ok=true;stop_velocity();enter(ALIGN_SETTLE);}
}
void do_settle(uint32_t now) {
    stop_velocity();
    if (!single_large()) {
        s.hold = 0;
        if (multi_persist(now)) { s.bad_rings_ms = 0; enter(ALIGN_RANGE); }
        return;
    }
    s.bad_rings_ms = 0;
    // 终态在验收带边缘抖动时，单帧出带就踢回精修会让 FINE↔SETTLE 互相踢到超时
    // （实测 t174：u=0.5 却跑了 21 条命令 12s）。单帧出带只重置计数，持续才回精修。
    if (!centered() || !s.fine_margin_ok) {
        // 单帧越带不能验收，但也不能让真实偏心在 SETTLE 里无限重攒：
        // t494_3 已进 SETTLE，却因 u 在 -1..-3px 反复越带停了 4.1s。
        s.hold = 0;
        if (s.settle_bad_count < 255) ++s.settle_bad_count;
        if (s.bad_center_ms == 0) s.bad_center_ms = now;
        // 至少观察 800ms、累计 8 个独立越带帧后再判落点偏置，避免正常量化抖动
        // 被过早踢回精修。原有连续 400ms 出带路径继续兜底。
        if ((s.settle_bad_count < 8 || now - s.t_state < 800) &&
            now - s.bad_center_ms < ARM_VIS_SETTLE_KICK_MS) return;
        s.bad_center_ms = 0;
        s.fine_scan_dir=0.0f; s.psi_run=0.0f; s.fine_step_pending=false;
        enter(ALIGN_FINE); return;
    }
    s.bad_center_ms = 0;
    if (ctrl_rotate_busy() || s.psi_pending) return;
    // 每拍都检验，中间超差立即重置；时间窗之后还需连续N个独立新帧。
    if (now - s.t_state < ARM_VIS_SETTLE_MS) return;
    if (++s.hold >= ARM_VIS_N_HOLD) { s.verify_iter = 0; align_begin_verify(); }   // 先到点复核再交付
}
