// ── 故障锁存：分类 + 显式清除入口 + 软类自动恢复网 ──────────────────────
// 为什么需要本文件（2026-10-21 实机缺陷，非推测）：
//   锁存的**置位点**在 device_axis.cpp 的闭环收尾（servo_finish / 零速失败），
//   但它的**解除路径**过去只有两条：0x25 完整校准（软接触把两轴顶到机械硬限位
//   持续堵转：升降实测 1692~1860mA、伸缩 1141mA）与整机复位（ARM_CAL_AUTO_EN=1
//   上电就自动做完整校准，同样顶硬限位）。两条都是明确的机械损伤风险动作。
//   ⇒ 任何一次瞬态 CAN BUS_OFF（实测 [C!] BUS_OFF tx=128 rx=0 no_ack=0 →
//     [C!] TX fail id=0x500 err=259 → [A!] LIFT 速度闭环停车：速度命令TX失败）
//     都会把该轴此后**全部**运动锁死：dev_check_base 一看到 fail 就返回
//     ARM_SAFE_AXIS_FAULT，而 device_servo_begin 里那行"新命令清除故障锁存"
//     位于所有闸门之后，永远执行不到——锁存自己把自己的清除路径挡住了。
//     实机后果：链式取放在环2 失败后，第 3/4/5 轮 0x26 全部被 403 拒绝。
//
// 分类（置位处的物理含义见 device_axis.cpp 的 servo_finish 调用点）：
//   软类＝瞬态通信/位置类，没有任何"机械卡住"的证据，可由受约束的恢复动作自解：
//     · SOFT_TX   速度/零速命令的 CAN 帧入队失败（BUS_OFF、TX fail err=259）
//     · SOFT_FB   位置回读 120ms 失联（ARM_SERVO_FB_TIMEOUT_MS）
//   硬类＝有机械/电气证据，只能人工确认后清：
//     · HARD_MOTOR 电机状态位 0x08 堵转保护 / 0x80 过流过温（device.cpp 事件路由）
//     · HARD_STALL 给了非零速度但 900ms 位置无进展（顶住/跳齿）
//     · HARD_LIMIT 位置越过软限位 + 允许越界带（ARM_SERVO_LIMIT_SLACK_C2）
//
// 恢复网（软类自动解除必须同时满足，三条都不是"次数/时长"门）：
//   ① 方向：只允许"退出危险侧"的那一侧。**危险侧按几何地图算，不只看机械止挡**：
//      升降：只许上行（counts 减小）。上端定位块是设计内的轻接触（待机位
//        15000 counts 实测仅 85mA）；下行＝驶向底盘/地面，且 lower_mm 增大只会
//        更晚离开"包络适用区"（lower_mm > 72mm），反向一律拒绝。
//      伸缩：常规只许收回（counts 增大；零点在伸出端挡块，收回端由软限位兜住）。
//        例外——当前位姿已被几何地图判为"末端在底盘投影区内"时，伸出才是离开
//        危险侧的方向（见 2026-10-21 实测：ψ=128.80° 包络 56.20mm、收回读数
//        98.53mm ⇒ 已超出 42.33mm，此时"收回"只会更深地压进底盘）。
//   ② 行程：锁存未清时首条 <= 2mm（探路）；进入恢复网后不再限行程
//      （已在 1/8 限速 + 安全方向下，再限距离只会误杀"故障后第一步恰好是长动作"）。
//   ③ 限速：恢复网内一律压到 15mm/s（= 正常 120mm/s 的 1/8），
//      直到该轴**正常到位一次**（servo_finish 无故障）才解除。
//   ⇒ 即使那条"故障"其实是真堵转，最坏后果也只是以 15mm/s 试探后被
//     ARM_SERVO_STALL_MS(900ms) 无进展判据或电机自身堵转保护再次锁住：
//     不会满速大幅运动，也不会朝撞机械限位的方向运动。
//   ⚠ 恢复网不是重试配额：它不因"等久了/试多了"放行，只按几何与速度判据放行。

#include "manip/arm/ctrl/device_internal.h"
#include "manip/arm/ctrl/safe_geometry.h"   // ctrl 私有，同层可含：恢复网方向判据要用实测包络表

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>

#include "chassis_config.h"

// 恢复网参数（唯一出处）。刻意不落 config/manip.h：那里正被单变量 A/B 实验占用，
// 而这三个值属本文件私有判据，改它们必须同时改本文件的注释依据。
static const float   k_rec_first_mm  = 2.0f;   // 锁存未清时的首条恢复行程（探路）
static const float   k_rec_mm_s      = 15.0f;  // 恢复网限速（mm/s，= 正常 120 的 1/8）
static const uint8_t k_hard_confirm_n = 3;     // 硬类：同轴连续确认几次后按强制清除

// 每轴锁存元数据。fail 布尔仍在 s_ax[]（对外快照/链路依赖它），这里是它的"为什么"。
typedef struct {
    arm_fault_kind_t kind;        // 锁存类别（ARM_FAULT_NONE = 无锁存）
    bool             recovery;    // 是否处于恢复网（限速 + 限行程）
    uint8_t          clear_tries; // 0x3B 人工确认次数（仅硬类用）
} arm_fault_state_t;

static arm_fault_state_t s_flt[ARM_AXIS_COUNT];

static const char *kind_name(arm_fault_kind_t k) {
    switch (k) {
    case ARM_FAULT_SOFT_TX:    return "瞬态通信失败（命令帧 TX 未入队）";
    case ARM_FAULT_SOFT_FB:    return "位置回读失联";
    case ARM_FAULT_HARD_MOTOR: return "电机故障位（堵转保护/过流过温）";
    case ARM_FAULT_HARD_STALL: return "长时间无进展（顶住/堵转？）";
    case ARM_FAULT_HARD_LIMIT: return "越软限位";
    default:                   return "无";
    }
}

static bool kind_hard(arm_fault_kind_t k) {
    return k == ARM_FAULT_HARD_MOTOR || k == ARM_FAULT_HARD_STALL ||
           k == ARM_FAULT_HARD_LIMIT;
}

static int axis_idx(arm_axis_t axis) {
    return (axis >= 0 && axis < ARM_AXIS_COUNT) ? (int)axis : -1;
}

static float cpm(int i) {
    return (i == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM : ARM_EXTEND_COUNTS_PER_MM;
}

static bool latched(int i) { return s_ax[i].fail; }

// ── 对外分类查询 ────────────────────────────────────────────────
// kind==0 但 fail=true（来源未知）一律按硬类处理：未知来源不得被自动放行。
bool device_fault_hard(uint8_t axis) {
    const int i = (int)axis;
    if (i < 0 || i >= ARM_AXIS_COUNT) return false;
    if (!latched(i)) return false;
    return s_flt[i].kind == ARM_FAULT_NONE || kind_hard(s_flt[i].kind);
}

// 校准建立新零点后调用：锁存的前提（"这个位置/这条链路不可信"）已整体改变，
// 但仍然集中在本文件改 s_flt，避免另一处再写出一份口径。
void device_fault_reset(int i) {
    if (i < 0 || i >= ARM_AXIS_COUNT) return;
    if (s_ax[i].fail) {
        LOG.printf("[A] %s 故障锁存随置零/校准作废（原：%s）\n",
                      s_ax[i].name, kind_name(s_flt[i].kind));
    }
    s_ax[i].fail = false;
    s_flt[i].kind = ARM_FAULT_NONE;
    s_flt[i].recovery = false;
    s_flt[i].clear_tries = 0;
}

// ── 置位（唯一入口；调用点的"为什么"在 device_axis.cpp）────────────
void device_fault_latch(int i, arm_fault_kind_t kind, const char *why) {
    if (i < 0 || i >= ARM_AXIS_COUNT || kind == ARM_FAULT_NONE) return;
    s_ax[i].fail = true;
    s_flt[i].kind = kind;
    // 锁存即退出恢复网：下次必须先重新过"首条 2mm / 只许安全方向"这一关，
    // 不能让同一条 50mm 的恢复动作在故障反复时反复满幅执行。
    s_flt[i].recovery = false;
    s_flt[i].clear_tries = 0;
    const bool hard = kind_hard(kind);
    LOG.printf("[A!] %s 故障锁存：%s（%s）⇒ %s\n",
                  s_ax[i].name, kind_name(kind), why ? why : "-",
                  hard ? "硬类：需 0x3B ARM_FAULT_CLEAR 人工确认"
                       : "软类：只许安全方向的恢复动作自动清除，限速 15mm/s");
}

// ── 软类自动清除（被"合法且符合恢复网"的新命令调用）──────────────────
void device_fault_clear_soft(int i, const char *why) {
    if (i < 0 || i >= ARM_AXIS_COUNT) return;
    if (!latched(i) || device_fault_hard((uint8_t)i)) return;
    LOG.printf("[A] %s 故障锁存自动清除（软类：%s；由 %s 触发）⇒ 进入恢复网："
                  "只许%s、限速 %.0fmm/s，直到正常到位一次\n",
                  s_ax[i].name, kind_name(s_flt[i].kind), why ? why : "-",
                  (i == ARM_AXIS_LIFT) ? "上行" : "收回", (double)k_rec_mm_s);
    s_ax[i].fail = false;
    s_flt[i].kind = ARM_FAULT_NONE;
    s_flt[i].recovery = true;
    s_flt[i].clear_tries = 0;
}

void device_recovery_done(int i) {
    if (i < 0 || i >= ARM_AXIS_COUNT || !s_flt[i].recovery) return;
    s_flt[i].recovery = false;
    LOG.printf("[A] %s 恢复网结束：本条动作正常到位 ⇒ 解除限速，恢复常规转速/行程\n",
                  s_ax[i].name);
}

// 伸缩轴：当前位姿是否已被几何地图判为"末端在底盘投影区内"（危险侧）。
// 判据全部复用 safe_geometry 的实测包络表（safe_geometry_lift_over_chassis），
// 不引入任何新阈值：只在 lower_mm > ARM_SAFE_ENVELOPE_MIN_DEPTH_MM（72mm，
// 包络适用区）且 retract_mm 已超出该转臂角的实测包络时成立。
// 实测成立点＝卡死构型：ψ=128.80°、lower=144.65mm、retract=98.53mm、
// 包络 56.20mm ⇒ 超出 42.33mm；该点上伸出（retract 变小）是唯一离开危险侧的方向。
static bool ext_extend_leaves_geometry(int32_t cur_counts) {
    const float lower_mm = (float)s_ax[ARM_AXIS_LIFT].pos / ARM_LIFT_COUNTS_PER_MM;
    if (!(lower_mm > ARM_SAFE_ENVELOPE_MIN_DEPTH_MM)) return false;   // 包络不适用
    const float retract_mm = (float)cur_counts / ARM_EXTEND_COUNTS_PER_MM;
    return safe_geometry_lift_over_chassis(device_rotate_command_deg(), retract_mm);
}

// ── 恢复网判据（三条同时成立才放行）──────────────────────────────
// 用编码器计数比较（与软限位同口径，避免公共层出现 counts）。
bool device_recovery_window_ok(arm_axis_t axis, int32_t target_counts) {
    const int i = axis_idx(axis);
    if (i < 0) return false;
    // 硬类：任何入口都不放行（含恢复网内）。
    if (device_fault_hard((uint8_t)i)) {
        LOG.printf("[A!] %s 运动拒绝：硬类故障锁存（%s），需 0x3B 人工确认\n",
                      s_ax[i].name, kind_name(s_flt[i].kind));
        return false;
    }
    // 既没锁存也不在恢复网 ⇒ 正常路径，不受任何额外约束。
    if (!latched(i) && !s_flt[i].recovery) return true;

    // ① 方向：只允许"退出危险侧"的那一侧。两轴的**危险端不同**，必须分别写死：
    //    升降：上行（counts 减小）安全、下行（counts 增大）危险。理由——
    //      零点在上端定位块，而收拢待机位 manip.h:436 实测 15000 counts 处只有
    //      85mA（1692→85），即"顶到定位块"是设计内的低电流轻接触；反之 counts
    //      增大＝下降＝驶向底盘/地面，途中受 ψ-guard 与 72/170mm 深度上限约束，
    //      一旦故障恰好发生在这条链路上，再往同一方向走就是撞机复现。
    //    伸缩：常规｜回收（counts 增大）安全、伸出（counts 减小）危险。理由——
    //      零点就在伸长端机械限位（manip.h:391），伸出方向= 顶向该挡块；收回端
    //      没有机械挡块、由软限位兜住（manip.h:400-409），所以收回总是可控的。
    //    **例外（2026-10-21 实测缺陷，本判据原本在几何上是反的）**：
    //      只在机械止挡视角下"收回总是可控"不成立。卡死构型 ψ=128.80°、
    //      lower=144.65mm（>72mm ⇒ 包络适用）、收回读数 98.53mm，而该角包络
    //      只有 56.20mm ⇒ 已超出 42.33mm、末端深入底盘投影区。此时"收回"
    //      （counts 增大、retract 变大）只会更深地压进底盘；实测唯一走通的
    //      脱困顺序是先抬 LIFT（144.65→63.91mm，包络整条失效）再收 EXT
    //      （98.42→103.35mm，5 次全部到位），在此之前发伸出被 403 拒绝。
    //      ⇒ 当几何地图已判定"末端在底盘投影区内"时，伸出（counts 减小）
    //        才是离开危险侧的方向，予以放行。放宽的只是方向本身：
    //        限速 15mm/s、首条 2mm 探路、软限位、每拍 900ms 无进展判据一条未动。
    const int32_t cur = s_ax[i].pos;
    bool dir_ok;
    const char *dir_name;
    if (i == ARM_AXIS_LIFT) {
        dir_ok = (target_counts < cur);        // 上行
        dir_name = "上行";
    } else if (target_counts > cur) {          // 收回（常规）
        dir_ok = true;
        dir_name = "收回";
    } else {                                   // 伸出：仅在几何危险侧放行
        dir_ok = ext_extend_leaves_geometry(cur);
        dir_name = dir_ok ? "伸出（几何脱困）" : "收回";
    }
    if (!dir_ok) {
        LOG.printf("[A!] %s 恢复动作拒绝：只允许%s方向（当前 %ld → 目标 %ld counts）\n",
                      s_ax[i].name, dir_name, (long)cur, (long)target_counts);
        return false;
    }
    // ② 行程：**只有"锁存未清"的首条限 2mm**（探路——链路是否真的恢复了还不知道，
    //    所以只许走一小步试探）。探路成功即进入恢复网，此后**不再限行程**：
    //    恢复网已经把速度压到 15mm/s，而行程又只允许朝离开硬端的方向，
    //    再叠一个距离上限只会把"故障后第一步恰好是长动作"（链式实测有 79mm 的
    //    高度差）判死，把可用性换成了并不存在的安全性。
    //    真正兜住"卡住"的是三道机械判据，不是距离：限速 1/8、方向只朝离开硬端、
    //    以及每拍都在跑的 ARM_SERVO_STALL_MS(900ms) 无进展 + 电机自身堵转保护。
    if (latched(i)) {
        const float d_mm = fabsf((float)(target_counts - cur) / cpm(i));
        if (d_mm > k_rec_first_mm + 0.01f) {
            LOG.printf("[A!] %s 恢复动作拒绝：锁存未清时首条只能 %.0fmm（本条 %.2fmm）；"
                          "先探一小步确认链路已恢复\n",
                          s_ax[i].name, (double)k_rec_first_mm, (double)d_mm);
            return false;
        }
    }
    return true;
}

// 预检侧入口（mm）：与 device_servo_begin 的结构性兜底同源，这里只做"提前判"。
bool device_soft_fault_ok_mm(arm_axis_t axis, float target_mm, arm_safe_error_t *e) {
    const int i = axis_idx(axis);
    if (i < 0) return false;
    // 本条动作是不是"上行脱困"：升降轴、且目标比当前**更浅**（counts 减小）。
    // 这是唯一被实测证明能把臂整体带出底盘危险区的方向（见下方跨轴放行说明）。
    const float cur_mm = (float)s_ax[i].pos / cpm(i);
    const bool escape_up = (i == ARM_AXIS_LIFT) && (target_mm < cur_mm);
    for (int k = 0; k < ARM_AXIS_COUNT; ++k) {
        if (!latched(k)) continue;
        const bool hard = device_fault_hard((uint8_t)k);
        // 本轴锁存：硬类一律拦（真堵转/过流，只能人工确认后清）。
        if (k == i) {
            if (hard) {
                LOG.printf("[A!] 运动拒绝：%s 硬类故障锁存（%s），需 0x3B 人工确认\n",
                              s_ax[k].name, kind_name(s_flt[k].kind));
                if (e) *e = ARM_SAFE_AXIS_FAULT;
                return false;
            }
            continue;   // 本轴软类：交给下面的恢复网窗口判据（方向/行程/限速）
        }
        // 另一轴锁存：软类按原规则拒绝——两根轴同时处于"未验证"状态时，任何一条
        // 恢复动作失败都无法归因是哪根轴，而故障后第一件事应当是确定"到底哪根轴/
        // 哪段链路坏了"。**但上行脱困是唯一的例外**，理由见下。
        //
        // 跨轴连坐把唯一正确方向反锁（2026-10-21 实测缺陷）：
        //   卡死构型 ψ=128.80°、lower=144.65mm、收回读数 98.53mm，该角实测包络
        //   只有 56.20mm ⇒ 末端深入底盘投影区 42.33mm；EXT 锁存为**硬类**（900ms
        //   无进展）。此时唯一正确的脱困动作是抬 LIFT（lower 降到 ≤72mm 后整条
        //   包络失效），而它被"另一轴硬类 ⇒ 拦掉一切"这条连坐判据拒绝（实测：
        //   清 force=1 后发伸出 → 403；发 dir=0 抬 LIFT → 成功，即必须先清锁存才
        //   能抬 LIFT，而抬 LIFT 才能脱困）。
        //   ⇒ 上行脱困不受另一轴锁存影响：上行方向远离底盘/地面，不受 ψ-guard
        //     约束（ψ-guard 只限下行），也不会加深包络越界量。放行时把本轴一并
        //     纳入恢复网，速度由 device_recovery_rpm_cap（15mm/s）压住，
        //     软限位/几何判定/每拍 900ms 无进展判据一条未动。
        if (escape_up) {
            if (!s_flt[i].recovery) {
                s_flt[i].recovery = true;
                LOG.printf("[A] %s 上行脱困放行：另一轴 %s 锁存中（%s），本条目标 %.2fmm"
                              "（当前 %.2fmm）离开危险侧 ⇒ 纳入恢复网，限速 %.0fmm/s\n",
                              s_ax[i].name, s_ax[k].name, kind_name(s_flt[k].kind),
                              (double)target_mm, (double)cur_mm, (double)k_rec_mm_s);
            }
            continue;
        }
        LOG.printf("[A!] 运动拒绝：另一轴 %s 故障锁存待恢复，先把它退出故障位\n",
                      s_ax[k].name);
        if (e) *e = ARM_SAFE_AXIS_FAULT;
        return false;
    }
    // 本轴：锁存探路 / 恢复网 / 正常三种形态统一由窗口判据决定（含方向与行程）。
    // 另一轴若有软类锁存，上面那个循环已经拒绝：一次只恢复一根轴，避免两轴同时
    // 在"未验证"状态下动。
    if (!device_recovery_window_ok(axis, (int32_t)lroundf(target_mm * cpm(i)))) {
        if (e) *e = ARM_SAFE_AXIS_FAULT;
        return false;
    }
    return true;
}

// 转臂预检：没有目标行程，恢复网无从判定 ⇒ 只要有锁存就拒绝。
bool device_soft_fault_ok_rotate(arm_safe_error_t *e) {
    for (int k = 0; k < ARM_AXIS_COUNT; ++k) {
        if (!latched(k)) continue;
        LOG.printf("[A!] 转臂命令拒绝：%s 仍有故障锁存（%s），先退出故障位\n",
                      s_ax[k].name, kind_name(s_flt[k].kind));
        if (e) *e = ARM_SAFE_AXIS_FAULT;
        return false;
    }
    return true;
}

// 恢复网那一档限速的 rpm 值，恒有值（不看是否在恢复网内）。
// 单独成一个函数是为了让"越包络的连续速度"也能复用同一档限速：
// 越包络的位姿不一定带故障锁存（2026-10-21 实测卡死前就没有锁存），
// 而限速值必须与恢复网同一出处 k_rec_mm_s（15mm/s），不得另立常量。
uint16_t device_recovery_limit_rpm(int i) {
    if (i < 0 || i >= ARM_AXIS_COUNT) return 0;
    const float v = k_rec_mm_s * cpm(i);
    int32_t rpm = (int32_t)(v / 1092.0f);
    if (rpm < 1) rpm = 1;
    return (uint16_t)rpm;
}

// 恢复网限速（rpm）：0 = 不限制。只降不升，由 device_servo_begin 取 min。
uint16_t device_recovery_rpm_cap(int i) {
    if (i < 0 || i >= ARM_AXIS_COUNT || !s_flt[i].recovery) return 0;
    return device_recovery_limit_rpm(i);
}

// ── 显式清除入口（0x3B ARM_FAULT_CLEAR）──────────────────────────
// 语义：force=0 只清软类，硬类要求人工确认（同轴连续 k_hard_confirm_n 次后按强制清除，
//   因为"轴在线、未在动、且人已连续确认"这条组合本身就是人工判断，不引入新的失败门）；
//   force=1 直接清（现场确认机械无卡滞/顶死后的通道）。
// 清后一律进入恢复网（方向只许离开硬端 + 限速 15mm/s，直到正常到位一次）。
// 安全兜底：电机自身的堵转/过流保护始终生效，真卡滞会在下一条动作里再次锁存。
bool device_fault_clear(bool force) {
    // 清锁存不是运动命令，但必须在"轴真的停住"之后做：半途清掉锁存会让
    // 还在跑的闭环失去故障记录，事后无法审计。
    if (device_is_busy()) {
        LOG.println("[A!] 清故障锁存被拒：有轴未停（等停止确认后再清）");
        return false;
    }
    bool any = false;
    bool all_ok = true;
    for (int i = 0; i < ARM_AXIS_COUNT; ++i) {
        if (!latched(i)) continue;
        any = true;
        if (!s_ax[i].present) {
            LOG.printf("[A!] %s 故障锁存未清：轴离线（先查 CAN/接线，再清锁存）\n",
                          s_ax[i].name);
            all_ok = false;
            continue;
        }
        if (s_stop[i].pending) {
            LOG.printf("[A!] %s 故障锁存未清：停止未确认（等 ACK 或位置静止判据）\n",
                          s_ax[i].name);
            all_ok = false;
            continue;
        }
        const bool hard = device_fault_hard((uint8_t)i);
        if (hard && !force) {
            s_flt[i].clear_tries++;
            if (s_flt[i].clear_tries < k_hard_confirm_n) {
                LOG.printf("[A!] %s 故障锁存（%s）需人工确认：%u/%u。"
                              "确认机械无卡滞/无顶死后发 force=1\n",
                              s_ax[i].name, kind_name(s_flt[i].kind),
                              (unsigned)s_flt[i].clear_tries, (unsigned)k_hard_confirm_n);
                all_ok = false;
                continue;
            }
            LOG.printf("[A!] %s 已连续 %u 次人工确认且轴在线/已停 ⇒ 按强制清除处理（%s）\n",
                          s_ax[i].name, (unsigned)s_flt[i].clear_tries,
                          kind_name(s_flt[i].kind));
        }
        LOG.printf("[A] %s 故障锁存清除（%s，%s）⇒ 下一条动作进入恢复网："
                      "只许%s、限速 %.0fmm/s，直到正常到位一次\n",
                      s_ax[i].name, kind_name(s_flt[i].kind), force ? "force" : "确认",
                      (i == ARM_AXIS_LIFT) ? "上行" : "收回", (double)k_rec_mm_s);
        s_ax[i].fail = false;
        s_flt[i].kind = ARM_FAULT_NONE;
        s_motor_fault[i].store(false);   // 电机故障位一并作废，否则下一拍立刻重新锁存
        // **必须进恢复网**：清了锁存不等于这条轴可信。若这里落成 recovery=false，
        // device_recovery_window_ok 会按"无锁存且不在网"直接放行 ⇒ 硬类（真堵转）
        // 被人工清掉后的第一条动作就能满速朝任意方向走，比清之前更危险。
        // 恢复网内：方向只许离开硬端 + 限速 15mm/s，直到正常到位一次。
        // 这里刻意不要求 2mm 探路：探路是为了"验证链路是否真恢复"，而本路径的前提
        // 就是人已经到机器前确认过机械状态，且电机自身的堵转/过流保护始终在。
        s_flt[i].recovery = true;
        s_flt[i].clear_tries = 0;
    }
    if (!any) LOG.println("[A] 0x3B 清故障：当前两轴均无故障锁存");
    return all_ok;
}
