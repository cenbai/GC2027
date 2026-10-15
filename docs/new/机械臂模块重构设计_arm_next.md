# 机械臂模块重构设计（arm_next 规划案）

> 状态：接口与数据流设计冻结稿，尚未实现。
> 本文记录 arm_next 分支当前确认的模块边界、机构语义、公共数据和数据流。
> 这是规划案；实现前仍需逐项对照当前源码、主机回归和实机约束。

## 一、已确认决策

1. arm 是 manip 下的独立子系统。
2. ctrl、device、safe 分别负责控制、器件适配和臂域局部安全。
3. getring 只负责定位，不负责夹取或放置。
4. scan 只负责快速扫描，输出圆环粗略方向和观测提示。
5. align 负责精确对齐，输出可直接执行的目标位姿。
6. task 负责抓取、放置和车载物料盘使用。
7. 视觉观测到可执行位姿只在 align 中换算一次；ctrl 不重新解释视觉坐标。
8. 上层只使用机构语义的 mm 和度，不保留旧 counts/pulses 公共接口。
9. 新扫描采用方案一：扫描一次，再按需要逐个 align；扫描不调用完整对中，也不返回扫描半径继续扫描。
10. 旧 arm_scan_start_center() 不作为新主流程。
11. 全机导航—操纵互锁和急停继续归 exec，不移入 arm/safe。

## 二、机构语义与零点

| 公共语义 | 当前机构零点 | 数值增大方向 | 机构效果 |
|---|---|---|---|
| lower_mm | 升降轴上端收拢定位块 | 离开零点 | 下降 |
| retract_mm | 伸缩轴伸长端机械限位 | 离开零点 | 回缩 |
| rotate_cmd_deg | 转臂命令角 | 由舵机命令定义 | 转臂按正方向旋转 |

当前转臂无机械位置反馈，rotate_cmd_deg 不是实测机械角。
lower_mm 和 retract_mm 是校准零点坐标下的绝对位置，不是相对增量。

公共目标位姿：

~~~cpp
typedef struct {
    float lower_mm;          // 从升降零点向下的绝对距离，增大 = 下降
    float retract_mm;        // 从伸缩零点向回缩方向的绝对距离，增大 = 回缩
    float rotate_cmd_deg;    // 转臂命令角，不代表机械实测角
} arm_pose_t;
~~~

相对动作使用机构语义：

~~~cpp
ctrl_lower_by_mm(delta_mm);
ctrl_raise_by_mm(delta_mm);
ctrl_retract_by_mm(delta_mm);
ctrl_extend_by_mm(delta_mm);
ctrl_rotate_to_deg(deg);
~~~

新公共契约禁止使用 z_mm、d_mm、lift_pulses、extend_pulses、轴编号、ZDT 地址、counts 或 pulses。
底层实现仍可使用协议单位，但不得泄漏到 scan、align、getring、task 和 ctrl 公共接口。

## 三、目录结构

~~~text
manip/
└── arm/
    ├── arm.h
    ├── arm.cpp
    ├── arm_types.h
    ├── ctrl/
    │   ├── ctrl.h
    │   ├── ctrl.cpp
    │   ├── device.h
    │   ├── device.cpp
    │   ├── safe.h
    │   └── safe.cpp
    ├── getring/
    │   ├── getring.h
    │   ├── getring.cpp
    │   ├── scan/
    │   │   ├── scan.h
    │   │   └── scan.cpp
    │   └── align/
    │       ├── align.h
    │       └── align.cpp
    └── task/
        ├── task.h
        └── task.cpp
~~~

现有 devices/servo、zdt_motor、can 和 link/arm_* 仍是全局底层模块；新 device.cpp 只是 arm 域适配层，不重新实现底层协议。
旧 arm.cpp、arm_axis.cpp、arm_home.cpp、arm_visual.cpp、arm_vis_*、arm_scan.cpp、arm_scan_observe.cpp、manip.cpp、tray.cpp 先作为行为基线，不直接成为新主流程。

## 四、公共数据模型

### 1. 机械臂状态

~~~cpp
typedef struct {
    arm_pose_t commanded_pose;
    arm_pose_t measured_pose;
    bool lower_feedback_valid;
    bool retract_feedback_valid;
    bool rotate_command_valid;
    bool rotate_busy;
    bool lower_busy;
    bool retract_busy;
    bool lower_present;
    bool retract_present;
    bool lower_fault;
    bool retract_fault;
    bool calibrated;
    bool released;
    bool stop_pending;
} arm_state_t;
~~~

measured_pose.rotate_cmd_deg 只能表示最近命令角快照，不能宣称为转臂实测位置。

### 2. 扫描提示

~~~cpp
typedef struct {
    uint16_t track_id;
    uint8_t ring_no;                  // 1..3；未知为0
    float bearing_deg;                // 臂系粗略方向，不是最终转臂目标角
    float observe_rotate_cmd_deg;
    float observe_lower_mm;
    float observe_retract_mm;
    float center_u_px;
    float center_v_px;
    uint16_t width_px;
    uint16_t height_px;
    uint8_t score_pct;
    uint8_t edge_flags;
    uint32_t frame_id;
} arm_ring_hint_t;
~~~

observe_* 是观测快照，不是目标位姿；bearing_deg 只服务于粗定位和跟踪。

### 3. 精确定位结果

~~~cpp
typedef struct {
    uint16_t track_id;
    uint8_t ring_no;
    arm_pose_t pose;
    bool pose_valid;
    bool verified;
    float residual_u_px;
    float residual_v_px;
    uint16_t final_width_px;
    uint16_t final_height_px;
    uint8_t final_ring_count;
    uint32_t source_frame_id;
    uint32_t elapsed_ms;
} arm_ring_pose_result_t;
~~~

只有 verified=true 的结果才允许进入抓取。pose 是定位完成瞬间的绝对位姿快照，后续 task 移动后不代表机械臂仍停在那里。

## 五、模块职责与接口

### 1. arm：顶层门面

arm.cpp 只负责初始化、tick 调度、事件路由、状态汇总和急停分发，不拥有扫描、对中或抓取控制律。

~~~cpp
bool arm_init(void);
void arm_tick(void);
void arm_handle_zdt_event(const zdt_event_t *event);
bool arm_calibrate(arm_calib_result_t *out);
bool arm_stop(void);
bool arm_is_busy(void);
bool arm_is_faulted(void);
bool arm_is_calibrated(void);
bool arm_get_status(arm_state_t *out);
~~~

### 2. device：器件适配

device 调用现有 devices/servo、ZDT/CAN 和反馈实现，完成机构语义到协议单位的唯一转换。

~~~cpp
bool device_init(void);
void device_tick(void);
void device_handle_zdt_event(const zdt_event_t *event);
bool device_lower_to_mm(float lower_mm);
bool device_retract_to_mm(float retract_mm);
bool device_rotate_to_deg(float rotate_cmd_deg);
bool device_lower_velocity(float mm_s);
bool device_retract_velocity(float mm_s);
bool device_release_lower_velocity(void);
bool device_release_retract_velocity(void);
bool device_gripper_open(void);
bool device_gripper_close(void);
bool device_tray_select(uint8_t slot);
bool device_stop_all(void);
bool device_get_state(arm_state_t *out);
~~~

### 3. safe：臂域局部安全

safe 只判断，不发运动命令。它负责行程、校准、轴在线、故障、维护态、转臂—升降机械护栏和夹爪/物料盘局部条件。全机互锁和急停继续由 exec 负责。

~~~cpp
typedef enum {
    ARM_SAFE_OK = 0,
    ARM_SAFE_NOT_CALIBRATED,
    ARM_SAFE_RELEASED,
    ARM_SAFE_LOWER_RANGE,
    ARM_SAFE_RETRACT_RANGE,
    ARM_SAFE_ROTATE_RANGE,
    ARM_SAFE_AXIS_OFFLINE,
    ARM_SAFE_AXIS_FAULT,
    ARM_SAFE_STOP_PENDING,
    ARM_SAFE_MECHANICAL_GUARD,
    ARM_SAFE_BUSY,
} arm_safe_error_t;

bool safe_validate_pose(const arm_pose_t *pose,
                        const arm_state_t *state,
                        arm_safe_error_t *error);
~~~

### 4. ctrl：唯一运动控制入口

ctrl 调用 safe，通过后调用 device，管理异步运动和完成判定。

~~~cpp
bool ctrl_init(void);
void ctrl_tick(void);
bool ctrl_pose_start(const arm_pose_t *pose);
bool ctrl_pose_busy(void);
bool ctrl_pose_get_status(ctrl_status_t *out);
bool ctrl_lower_to_mm(float lower_mm);
bool ctrl_retract_to_mm(float retract_mm);
bool ctrl_rotate_to_deg(float rotate_cmd_deg);
bool ctrl_lower_by_mm(float delta_mm);
bool ctrl_raise_by_mm(float delta_mm);
bool ctrl_retract_by_mm(float delta_mm);
bool ctrl_extend_by_mm(float delta_mm);
bool ctrl_gripper_open(void);
bool ctrl_gripper_close(void);
bool ctrl_tray_select(uint8_t slot);
bool ctrl_stop(void);
~~~

### 5. scan：快速发现

scan 只负责单向转臂扫描、相机帧消费、目标跟踪、去重和输出 arm_ring_hint_t。
它固定 lower_mm 和 retract_mm，只通过 ctrl_rotate_to_deg() 改变转臂命令角。
scan 不调用 align，不执行完整对中，不返回扫描半径，不维护 n_centered 或 centered_pose。

~~~cpp
typedef struct {
    float rotate_start_deg;
    float rotate_end_deg;
    float step_deg;
    float lower_mm;
    float retract_mm;
    uint8_t expected_ring_count;
    uint32_t max_hints;
} scan_config_t;

bool scan_init(void);
void scan_tick(void);
bool scan_start(const scan_config_t *config);
void scan_abort(void);
bool scan_busy(void);
bool scan_get_status(scan_status_t *out);
bool scan_hint_available(void);
bool scan_pop_hint(arm_ring_hint_t *out);
~~~

### 6. align：唯一视觉到位姿换算点

align 接受 arm_ring_hint_t，根据新视觉帧、机构状态和标定参数计算 arm_pose_t，调用 ctrl_pose_start()，再进行视觉确认。task 不得重新使用像素误差或 bearing_deg 计算位姿。

~~~cpp
typedef struct {
    arm_ring_hint_t hint;
    bool allow_lower_adjust;
    bool allow_retract_adjust;
    bool allow_rotate_adjust;
} align_request_t;

bool align_init(void);
void align_tick(void);
bool align_start(const align_request_t *request);
void align_abort(void);
bool align_busy(void);
bool align_get_status(align_status_t *out);
bool align_result_available(void);
bool align_take_result(arm_ring_pose_result_t *out);
~~~

### 7. getring：scan 到 align 的定位协调

新主流程：

~~~text
GETRING_SCANNING
  → scan 完成，得到多个 arm_ring_hint_t
  → GETRING_ALIGNING
  → align 按任务需要逐个定位
  → 输出 arm_ring_pose_result_t
  → GETRING_DONE
~~~

扫描只执行一次；align 不返回 scan 继续扫描。

~~~cpp
bool getring_init(void);
void getring_tick(void);
bool getring_start(const getring_request_t *request);
void getring_abort(void);
bool getring_busy(void);
bool getring_get_status(getring_status_t *out);
bool getring_result_available(void);
bool getring_take_result(arm_ring_pose_result_t *out);
~~~

### 8. task：抓取、放置和物料盘

task 是当前 manip.cpp 的新归宿，负责抓取、放置、夹爪、车载物料盘槽位和动作编排。它只调用 getring 和 ctrl，禁止直接调用 device、servo_set_deg、arm_move、arm_rot_set_deg 或相机帧接口。

~~~cpp
typedef struct {
    arm_task_type_t type;
    uint8_t ring_no;
    uint8_t tray_slot;
    arm_ring_pose_result_t ring_result;
} arm_task_request_t;

bool task_init(void);
void task_tick(void);
bool task_start(const arm_task_request_t *request);
void task_abort_freeze(void);
bool task_busy(void);
bool task_get_status(task_status_t *out);
~~~

## 六、依赖关系

~~~text
arm.cpp
 ├── ctrl
 ├── getring
 └── task

getring.cpp
 ├── scan
 └── align

scan.cpp
 ├── ctrl
 └── arm_cam

align.cpp
 ├── ctrl
 └── arm_cam

ctrl.cpp
 ├── safe
 └── device

device.cpp
 ├── devices/servo
 ├── zdt_motor / can
 └── 当前轴反馈实现

exec
 └── 全机互锁与急停，不进入 arm/safe
~~~

禁止 device 反向依赖业务层，禁止 scan 调用 align，禁止 task 直接调用 device，禁止业务模块直控 ZDT/CAN/servo。

## 七、端到端数据流

### 1. 视觉输入与扫描

~~~text
臂端相机
  ↓ UART0
arm_link
  ↓ 帧解析 / CRC
arm_cam
  ↓ 最新 VISION_RESULT
scan
  ↓ arm_ring_hint_t[]
getring
~~~

当前相机侧输出仍以像素框中心、宽高、置信度、环号和边缘标志为主；当前 dx/dy/x/y 臂系毫米字段留为 0。因此视觉观测到可执行位姿的唯一换算必须在 ESP32 的 align 完成。

### 2. 精确定位

~~~text
arm_ring_hint_t
  ↓
align 计算
  ↓ arm_pose_t
ctrl_pose_start()
  ↓ safe
  ↓ device
升降 / 伸缩 / 转臂
  ↓
arm_cam 新帧
  ↓ align 验证
  ↓ arm_ring_pose_result_t
~~~

### 3. 抓取与放置

~~~text
task
  ↓ getring_result.pose
ctrl_pose_start()
  ↓ ctrl_gripper_open/close()
  ↓ ctrl_tray_select(slot)
  ↓ ctrl_pose_start()
~~~

## 八、迁移原则

1. 先冻结新公共语义，再迁移实现；不先修改旧 arm.h，避免新旧单位混杂。
2. 先迁移控制适配，再迁移策略；先收敛轴反馈、连续速度、安全和舵机命令，再迁移 scan/align。
3. scan 只复用当前扫描的跟踪、去重和几何判据，不迁移 ARM_SCAN_CENTER 路径。
4. align 先建立单目标闭环；它输出唯一 arm_pose_t，task 不再次解释视觉数据。
5. task 最后迁移；把当前 manip.cpp 的步表和物料盘动作改为 ctrl 调用。
6. exec 不移入 arm；全机互锁和 STOP 仍由 exec 管理。
7. 不保留历史兼容公共接口；旧接口只作为迁移参考，避免两套语义并存。
8. 每阶段以主机回归和实机单变量验证为准。

## 九、待进一步冻结项

1. arm_types.h 的完整错误码、状态码和结果码。
2. scan_hint 的轨迹生命周期、环号未知时的身份规则。
3. align 的快速接近控制律和最终验证条件。
4. ctrl_pose_start 三轴并行动作的完成条件。
5. task 的抓取/放置状态表和中间安全位姿。
6. 物料盘槽位表的最终存放位置和标定接口。
7. 新协议是否完全替换现有 0x20、0x2E、0x38 调试入口。
