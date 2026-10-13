#ifndef MANIP_ARM_SCAN_OBSERVE_H
#define MANIP_ARM_SCAN_OBSERVE_H

#include "link/arm_cam.h"

// 纯观测排除器：不发送转臂、伸缩、升降或对中命令。
// 只在已追踪的已确认环仍可唯一关联时，报告同帧另一只不相交的环。
// 由上层提供连续的实际帧序号；运动期间逐帧跟踪允许目标漂移，不能把命令角当机械角。
// 模糊、丢帧或重叠时保持 UNKNOWN，绝不以编号或固定臂角猜测。
typedef enum {
    ARM_SCAN_UNKNOWN = 0,
    ARM_SCAN_KNOWN_ONLY,
    ARM_SCAN_NEW_VISIBLE
} arm_scan_observation_t;

typedef struct {
    arm_cam_item_t known;
    bool have_known;
    uint32_t pose_epoch; // 固定姿态观察版本；非连续观察时动作会更换版本
    uint32_t frame_id;   // 仅连续逐帧模式使用，跳帧即撤销身份；0 表示未播种
} arm_scan_tracker_t;

void arm_scan_seed(arm_scan_tracker_t *tracker, const arm_cam_item_t *confirmed, uint32_t pose_epoch);
arm_scan_observation_t arm_scan_observe(arm_scan_tracker_t *tracker,
    const arm_cam_item_t *items, uint8_t n, uint32_t pose_epoch, uint8_t *candidate_index);
// 连续实际帧可跨运动姿态关联：只有 frame_id 严格连续、已知框唯一重叠时才能排除。
// 缺帧/失去已知框一律 UNKNOWN，不以舵机命令角推断机械位置。首次 frame_id 可任意非零。
void arm_scan_seed_frame(arm_scan_tracker_t *tracker, const arm_cam_item_t *confirmed, uint32_t frame_id);
arm_scan_observation_t arm_scan_observe_frame(arm_scan_tracker_t *tracker,
    const arm_cam_item_t *items, uint8_t n, uint32_t frame_id, uint8_t *candidate_index);

// ── 多目标跟踪：连续扫描去重的正解 ──────────────────────────────────
// 单目标排除器每帧都重报“另一个框”，同一物理环会被反复当成新环（实机 998 帧重放
// 报出 590 次）。扫描要的是“不同的物理环”，所以必须记住看过哪些框：逐帧把检测框
// 关联到已有轨迹，关联不上才新建，连续 N 帧命中的轨迹才算“确认的环”。
// 身份只来自图像域连续性与尺寸连续性，不用 ring_no、不用命令角。
// 实机 998 帧（ψ190→205→220→205→190→175→160→145）重放给出两条硬结论：
//  ① “另一个框=新环”会重复计数（同一环被报 590 次）⇒ 必须做多目标跟踪；
//  ② 来回扫描（220→145 再回）会把同一环第二次计入 ⇒ 单向 ψ220→145 得 3 个不同环，
//     双向得 4 个。扫描方向必须单调，这是去重前提，不是优化。
// 身份只来自图像域连续性+尺寸连续性；不用 ring_no、不用命令角。
// 确认过的环离开视场后**退役存档**（不再匹配、也不再被当新环），这是“不同环”计数的关键。
// 一个环的“最清晰观测”：框 + 当时的转臂命令角。扫描的几何判据用它。
typedef struct {
    arm_cam_item_t box;
    float psi_deg;      // 该次观测时的转臂命令角（不是机械角）
} arm_scan_candidate_t;

#define ARM_SCAN_MAX_TRACKS    6
#define ARM_SCAN_MAX_RETIRED   8
#define ARM_SCAN_TRACK_CONFIRM 3    // 连续命中这么多帧才确认为一个环
#define ARM_SCAN_TRACK_MAX_MISS 12  // 连续这么多帧未见即退役（快转时目标会短暂丢失）

typedef struct {
    arm_cam_item_t box;   // 最近一次观测框
    uint8_t hits;         // 命中帧数（饱和）
    uint8_t missed;       // 连续未命中帧数
    bool confirmed;       // hits 曾达到 ARM_SCAN_TRACK_CONFIRM
    uint8_t slot;         // 记录槽：跨创建/退役保留“这个环的最清晰观测”
    // 方位角一致性：真环的方位角 B=ψ−u/k 与 ψ **无关**，所以在两个不同转臂角上
    // 各算一次必须吻合；贴着视角动的垃圾框/被切到变形的框过不了这一关。
    // 这是“发现→就地交给对中”的前提：对中**没有时间失败门**，对到垃圾会无限等。
    bool  have_b0;
    float b_psi0, b_th0;
    bool  bearing_ok;
} arm_scan_track_t;

typedef struct {
    arm_scan_track_t tracks[ARM_SCAN_MAX_TRACKS];
    uint8_t n;
    arm_cam_item_t retired[ARM_SCAN_MAX_RETIRED];  // 已确认且已离开视场
    uint8_t n_retired;
    // “记录”：每个已确认环最清晰一次观测（面积最大）＋当时的转臂命令角。
    // 几何判据用它，不用某一随机帧；这是跨来回剔除重复环的键。
    arm_scan_candidate_t best[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    uint16_t best_area[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    bool best_clipped[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    bool best_used[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    uint8_t n_best;
    uint32_t frame_id;
    bool have_frame;
} arm_scan_multi_t;

// 用一帧检测更新多目标跟踪；返回**当前累计确认的不同环数**（含已退役）。
// 不发送任何运动命令；调用方负责喂真实帧序号并保持单向扫描。
void arm_scan_multi_reset(arm_scan_multi_t *multi);
uint8_t arm_scan_multi_update(arm_scan_multi_t *multi,
    const arm_cam_item_t *items, uint8_t n, uint32_t frame_id);
uint8_t arm_scan_confirmed_count(const arm_scan_multi_t *multi);
// 取第 idx 个已确认环（0..confirmed_count-1，含退役）的观测框；越界返回 false。
bool arm_scan_confirmed_box(const arm_scan_multi_t *multi, uint8_t idx, arm_cam_item_t *out);
// 需要“记录”时每帧调用：把该帧的观测与转臂命令角记进各环的最清晰槽位。
// psi_deg 传**命令角**（固件没有机械角反馈）；同一环来回经过时取面积最大那次，
// 因此重复通过不会新增记录。纯记录，不做任何判定或运动。
void arm_scan_record_sightings(arm_scan_multi_t *multi, float psi_deg);
// 取已记录的第 idx 条（0..n_best-1）；越界返回 false。
bool arm_scan_best(const arm_scan_multi_t *multi, uint8_t idx, arm_scan_candidate_t *out);

// ── 三环几何自检/剔除（判据＝共线等间距）────────────────────────────
// 剔除的目标不是“凑到3个”，而是：剩下三个必须共线且间隔相同。
// 圆环等间距共线 ⇒ 以中间环为原点，两侧环的**臂系方位角**应对称：
//   θ = ψ + (cu − ARM_VIS_CX_PX) / k_ψ(w)     （k_ψ 与对中同一套增益模型）
// 枚举哪个候选当中间环，取 | |θ−θa| − |θb−θ| | 最小的一组；残差超门或凑不满
// 三个 → 返回 0（不猜、不硬凑）。纯计算，不发任何运动命令。
// 判据是**近似**共线等间距（用户口径），用相对量而不是绝对角度门：
//   对称残差 = | |θ−θa| − |θb−θ| | ÷ ((|θ−θa|+|θb−θ|)/2) ≤ ARM_SCAN_SYM_MAX_REL
// 两侧角距还必须都大于 ARM_SCAN_MIN_SPACING_DEG，防两个几乎重合的噪声框被当成对称。
// 这两个门与停靠距离无关：θ 已经把“停多远”包含进去了，换停靠不用改数。
#define ARM_SCAN_SYM_MAX_REL    0.50f   // 两侧角距相对差 ≤50% 视为近似等间距
// 方位角一致性门（判据/交接共用）：两次观测的转臂角至少差这么多度才算“跨姿态”，
// 两次算出的方位角差不超过容差才算同一个真环。
#define ARM_SCAN_BEARING_BASE_DEG 4.0f
#define ARM_SCAN_BEARING_TOL_DEG  4.0f
// “强观测”：未裁切 + 面积够大 ⇒ 一定是个真环，允许直接就地对中。存在的理由：
// 环常在扫描末段才以满屏未裁切框（如 255×255）出现，只在一个姿态上出现过 ⇒
// 跨姿态一致性永远不成立，会把第三个环挡在交接之外（实测 对中=2 而非 3）。
#define ARM_SCAN_STRONG_AREA 12000
#define ARM_SCAN_MIN_SPACING_DEG 4.0f   // 单侧角距下限：低于它不构成“另一侧的环”

// 成功返回 3，并把三个候选在原数组中的下标按 [左, 中, 右] 写入 idx（θ 升序）。
// 失败返回 0。rel_dev 非空时回填相对对称残差（供上报/整定）。
uint8_t arm_scan_select_triplet(const arm_scan_candidate_t *cands, uint8_t n,
    uint8_t idx[3], float *rel_dev);

// 该记录槽对应的环是否已通过“跨姿态方位角一致”。idx 是 arm_scan_best 的槽号。
bool arm_scan_bearing_ok(const arm_scan_multi_t *m, uint8_t idx);
// 该记录槽是否是一条“强观测”（未裁切且面积够大）。见 ARM_SCAN_STRONG_AREA。
bool arm_scan_strong_record(const arm_scan_multi_t *m, uint8_t idx);

// 臂系方位角 B = ψ − (cu−CX)/k（k = ARM_VIS_K_PSI·w/ARM_VIS_CAL_W_PX），即“这个环在
// 转臂坐标系的哪个方向”。判据与日志**必须**共用本函数：曾各自算一套（日志留加号、
// 判据改减号），日志显示的和判据实际用的不是同一个角度，排查被误导。
float arm_scan_bearing_deg(const arm_scan_candidate_t &c);
// 同一算法的“框+命令角”直算版（跟踪器逐姿态算一致性时用，拿不到 candidate）。
float arm_scan_bearing_deg(const arm_cam_item_t &box, float psi_deg);

#endif
