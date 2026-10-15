#include "Arduino.h"
#include <cassert>
#include <cstdio>
#include "../../src/exec/exec.cpp"

static bool arm_busy = false, nav_busy = false;
static int freeze_calls = 0, locate_abort_calls = 0, scan_abort_calls = 0;
static int align_abort_calls = 0, arm_stop_calls = 0, nav_disarm_calls = 0, wheel_stop_calls = 0;

bool arm_is_busy() { return arm_busy; }
bool nav_is_busy() { return nav_busy; }
void arm_action_abort_freeze() { ++freeze_calls; }
void arm_locate_abort() { ++locate_abort_calls; }
void arm_scan_stop() { ++scan_abort_calls; }
void arm_align_abort() { ++align_abort_calls; }
bool arm_stop() { ++arm_stop_calls; return true; }
void map_nav_disarm() { ++nav_disarm_calls; }
bool mecanum_stop() { ++wheel_stop_calls; return true; }

int main() {
    assert(exec_nav_allowed() && exec_manip_allowed());
    arm_busy = true;
    assert(!exec_nav_allowed() && !exec_manip_allowed()); // 独立扫描/对中/定位同一忙口径
    arm_busy = false; nav_busy = true;
    assert(exec_nav_allowed() && !exec_manip_allowed());
    assert(exec_estop());
    assert(nav_disarm_calls == 1 && freeze_calls == 1 && locate_abort_calls == 1);
    assert(scan_abort_calls == 1 && align_abort_calls == 1 && arm_stop_calls == 1);
    assert(wheel_stop_calls == 1);
    puts("PASS: exec interlock covers arm activity and STOP aborts all arm flows");
}
