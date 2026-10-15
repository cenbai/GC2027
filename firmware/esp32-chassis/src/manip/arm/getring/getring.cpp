#include "manip/arm/getring/getring.h"
#include <string.h>
static arm_next_getring_status_t s;
static arm_next_getring_request_t req;
static arm_ring_hint_t hints[8]; static uint8_t hn; static bool active;
bool arm_next_getring_init(void){memset(&s,0,sizeof(s));s.state=GETRING_IDLE;active=false;return true;}
void arm_next_getring_tick(void){if(!active)return; if(arm_next_scan_busy())return; while(arm_next_scan_hint_available()&&hn<8)arm_next_scan_pop_hint(&hints[hn++]); if(s.state==GETRING_SCANNING){if(hn==0){s.state=GETRING_FAILED;s.reason=1;active=false;return;}s.hints_found=hn;s.state=GETRING_DONE;s.poses_verified=0;active=false;}}
bool arm_next_getring_start(const arm_next_getring_request_t*r){if(active||!r)return false;req=*r;hn=0;s.state=GETRING_SCANNING;s.reason=0;s.hints_found=0;s.poses_verified=0;active=arm_next_scan_start(&req.scan);return active;}
void arm_next_getring_abort(void){arm_next_scan_abort();s.state=GETRING_FAILED;s.reason=2;active=false;}
bool arm_next_getring_busy(void){return active||arm_next_scan_busy();}
bool arm_next_getring_get_status(arm_next_getring_status_t*out){if(out)*out=s;return true;}
bool arm_next_getring_result_available(void){return hn>0;}
bool arm_next_getring_take_result(arm_ring_pose_result_t*out){(void)out;return false;}
