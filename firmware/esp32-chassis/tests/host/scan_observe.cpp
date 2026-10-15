#include <cassert>
#include "../../src/manip/arm/getring/scan/scan_observe.cpp"

static arm_cam_item_t ring(float x, float y, uint8_t w, uint8_t h, uint8_t number) {
    arm_cam_item_t a = {}; a.cu_px=x; a.cv_px=y; a.w_px=w; a.h_px=h;
    a.flags=ARM_CAM_IF_VALID; a.ring_no=number; return a;
}
int main() {
    arm_scan_tracker_t t = {}; uint8_t which=42;
    auto centered=ring(129,154,255,255,2); // 截图A：独立姿态，不能直接拿去关联B
    arm_scan_seed(&t,&centered,1);
    auto old210=ring(105,85,210,170,2);
    auto new210=ring(309,242,22,155,2); // 截图B近似框：两个物体都报2
    arm_cam_item_t pair[]={old210,new210};
    assert(arm_scan_observe(&t,pair,2,2,&which)==ARM_SCAN_UNKNOWN && !t.have_known);
    // 截图本身没有跨姿态身份标签：已确认目标由外部在B姿态正确标记后，
    // 才能在同一观察构型内排除另一只物体，不能将此播种视作已解决跨姿态关联。
    arm_scan_seed(&t,&old210,2);
    // 截图B右下22×155的裁切条不符合真实环形状门，不能凭截图判新环。
    assert(arm_scan_observe(&t,pair,2,2,&which)==ARM_SCAN_KNOWN_ONLY && which==UINT8_MAX);
    arm_cam_item_t swapped[]={new210,old210};
    assert(arm_scan_observe(&t,swapped,2,2,&which)==ARM_SCAN_KNOWN_ONLY && which==UINT8_MAX);
    auto old225=ring(113,90,226,180,1);
    auto new225=ring(291,258,58,124,1); // 截图C：又转过舵机，编号不可靠
    arm_cam_item_t next[]={old225,new225};
    assert(arm_scan_observe(&t,next,2,3,&which)==ARM_SCAN_UNKNOWN && !t.have_known);
    arm_scan_seed(&t,&old225,3);
    assert(arm_scan_observe(&t,next,2,3,&which)==ARM_SCAN_NEW_VISIBLE && which==1);
    arm_cam_item_t only[]={old225};
    assert(arm_scan_observe(&t,only,1,3,&which)==ARM_SCAN_KNOWN_ONLY && which==UINT8_MAX);
    // 合并框、失去已确认环、物料球：不能靠编号/角度猜测身份。
    arm_cam_item_t merged[]={ring(160,154,255,255,3),ring(230,154,150,150,2)};
    assert(arm_scan_observe(&t,merged,2,3,&which)==ARM_SCAN_UNKNOWN && which==UINT8_MAX);
    arm_scan_seed(&t,&old225,3);
    arm_cam_item_t missing[]={ring(310,250,19,70,2)};
    assert(arm_scan_observe(&t,missing,1,3,&which)==ARM_SCAN_UNKNOWN && !t.have_known);
    assert(arm_scan_observe(&t,next,2,3,&which)==ARM_SCAN_UNKNOWN);
    arm_scan_seed(&t,&old225,3);
    auto ball=ring(305,255,30,30,2); ball.flags |= ARM_CAM_IF_IS_BALL;
    arm_cam_item_t mixed[]={old225,ball};
    assert(arm_scan_observe(&t,mixed,2,3,&which)==ARM_SCAN_KNOWN_ONLY);
    // 210°真实帧：主环201×256，另一框125×11 是顶部伪条，绝不能计入新环。
    auto left210=ring(100,164,201,255,2);
    auto sliver210=ring(255,5.5f,125,11,0);
    arm_cam_item_t image210[]={left210,sliver210};
    arm_scan_seed(&t,&left210,5);
    assert(arm_scan_observe(&t,image210,2,5,&which)==ARM_SCAN_KNOWN_ONLY && which==UINT8_MAX);
    // 2026-10-13 实机200°同帧：原始检测 trace 首帧两项
    // [0,56,113,256,0.96875,1] 与 [231,212,88,108,0.9609375,null]。
    // 对中/跨姿态物理身份不是这条 trace 能证明的，以下仅验证该位姿内的排除。
    auto left200=ring(56.5f,184.0f,113,255,1);
    auto right200=ring(275.0f,266.0f,88,108,0);
    arm_cam_item_t real200[]={left200,right200};
    arm_scan_seed(&t,&left200,4);
    assert(arm_scan_observe(&t,real200,2,4,&which)==ARM_SCAN_NEW_VISIBLE && which==1);
    arm_scan_seed(&t,&right200,4);
    assert(arm_scan_observe(&t,real200,2,4,&which)==ARM_SCAN_NEW_VISIBLE && which==0);
    // 真实逐帧图像可跨转臂运动跟踪：200°双框后旧框逐帧连续漂移。
    arm_scan_seed_frame(&t,&left200,148556);
    assert(arm_scan_observe_frame(&t,real200,2,148557,&which)==ARM_SCAN_NEW_VISIBLE && which==1);
    auto moving=ring(77,173,151,252,2);
    arm_cam_item_t moving_frame[]={moving};
    assert(arm_scan_observe_frame(&t,moving_frame,1,148558,&which)==ARM_SCAN_KNOWN_ONLY);
    assert(arm_scan_observe_frame(&t,moving_frame,1,148560,&which)==ARM_SCAN_UNKNOWN && !t.have_known);
    arm_scan_seed_frame(&t,&left200,148556);
    assert(arm_scan_observe_frame(&t,real200,2,148556,&which)==ARM_SCAN_UNKNOWN);
    arm_scan_seed_frame(&t,&left200,148556);
    assert(arm_scan_observe_frame(&t,image210,2,148557,&which)==ARM_SCAN_KNOWN_ONLY);

    // ── 多目标跟踪：实机单向扫描段必须得出 3 个不同环 ──────────────
    // 数据来自 temp/scan_facts/live_sweep_140_220_trace.json 的 ψ220→145 单向段
    // （760 帧，z≈238236/d≈36836 实测）。同一实拍若含回程会数成 4 个，所以扫描单向。
    // 几何取实测尺度：框约150px、两环心相距≥230px（200°实测 (56,184)/(275,266)）。
    arm_scan_multi_t m; arm_scan_multi_reset(&m);
    uint8_t peak = 0; uint32_t fid = 175363;
    for (int k = 0; k < 3; ++k) {
        arm_cam_item_t one[]={{}};
        one[0].flags=ARM_CAM_IF_VALID; one[0].w_px=150; one[0].h_px=150;
        one[0].cu_px=(float)(60 + k*240); one[0].cv_px=200.0f;
        for (int n = 0; n < 3; ++n, ++fid) {
            uint8_t c=arm_scan_multi_update(&m,one,1,fid);
            if(c>peak)peak=c;
        }
    }
    assert(peak==3 && arm_scan_confirmed_count(&m)==3);
    // 跳帧不得把同一环重复计数（帧号必须严格连续）。
    arm_scan_multi_reset(&m);
    arm_cam_item_t dup[]={{}};
    dup[0].flags=ARM_CAM_IF_VALID; dup[0].w_px=200; dup[0].h_px=200; dup[0].cu_px=100; dup[0].cv_px=200;
    for (uint32_t f=10; f<13; ++f) arm_scan_multi_update(&m,dup,1,f);
    assert(arm_scan_confirmed_count(&m)==1);
    arm_scan_multi_update(&m,dup,1,99);          // 大跳号：只关联，不新增环
    assert(arm_scan_confirmed_count(&m)==1);

    // ── 近似共线等间距剔除：实机全段幸存的 4 个候选里必须挑出 3 个 ──
    // 数据来自 temp/scan_facts/live_sweep_140_220_trace.json（含来回，z≈238236/d≈36836）。
    arm_scan_candidate_t cand[4] = {};
    auto put=[&](int i,float cu,float cv,uint8_t w,uint8_t h,float psi){cand[i].box.cu_px=cu;cand[i].box.cv_px=cv;cand[i].box.w_px=w;cand[i].box.h_px=h;cand[i].box.flags=ARM_CAM_IF_VALID;cand[i].psi_deg=psi;};
    put(0,186,236,255,167,175);   // 中间环
    put(1,68,181,135,252,205);
    put(2,283,273,70,93,205);     // 右侧被画面切掉的碎片，应被剔
    put(3,244,110,151,220,145);
    uint8_t tri[3]; float rel=0;
    assert(arm_scan_select_triplet(cand,4,tri,&rel)==3 && rel<=ARM_SCAN_SYM_MAX_REL);
    assert(tri[1]==0);            // 中间环是 (186,236)
    assert((tri[0]==1&&tri[2]==3)||(tri[0]==3&&tri[2]==1));
    // 三个不同尺寸/位置的噪声框不得被硬凑成“等间距”。
    arm_scan_candidate_t noise[3]={};
    noise[0]=cand[1]; noise[1]=cand[2]; noise[2]=cand[3];
    assert(arm_scan_select_triplet(noise,3,tri,&rel)==0);

    // ── 候选枚举必须覆盖全部记录槽（偏移/画面变乱时碎框会排到前面）──
    // 前 6 个是密集噪声（角距全 <4°，凑不出合法三环），真三环排在第 7~9 个。
    // 只枚举前 ARM_SCAN_MAX_TRACKS 个候选的实现会在此返回 0 —— 那是漏环，不是没环。
    // 构造上必须让**唯一**合法三元组就是第 7~9 个：
    //  · 前 6 个噪声转臂角相同(ψ=200) ⇒ 任何含两个噪声的三元组被“角度必须互异”挡掉；
    //  · 噪声方位角挪到 −80..−75（远离真三环 0/20/40）⇒ 一噪声+两真环也凑不出等间距。
    arm_scan_candidate_t many[9] = {};
    // 方位角 B = ψ − u/k（对中粗修对 u>0 是减 ψ）⇒ 造 B=theta 的点要 cu = CX − k(θ−ψ)。
    auto put9=[&](int i,float psi,float theta){many[i].box.cu_px=ARM_VIS_CX_PX-ARM_VIS_K_PSI*(theta-psi);
        many[i].box.cv_px=160; many[i].box.w_px=(uint8_t)ARM_VIS_CAL_W_PX; many[i].box.h_px=160;
        many[i].box.flags=ARM_CAM_IF_VALID; many[i].psi_deg=psi;};
    for(int i=0;i<6;++i) put9(i,200.0f,-80.0f+(float)i);  // 同角、远处噪声
    put9(6,0.0f,0.0f); put9(7,20.0f,20.0f); put9(8,40.0f,40.0f);  // 真三环：等间距 20°/20°
    assert(arm_scan_select_triplet(many,9,tri,&rel)==3);
    assert(tri[1]==7 && ((tri[0]==6&&tri[2]==8)||(tri[0]==8&&tri[2]==6)));
    assert(rel<0.01f);

    // ── 方位角符号：B = ψ − u/k（现场真值钉死）──
    // 2026-10-13 ψ180 d=11040 现场唯一检出 cu=189.5 ⇒ 该环在对中闭环实测 172.95°；
    // 加号得 187.5，三环间隔变成 47.7/22.2（rel 0.73，判据拒收），减号得 172.55。
    // 三条用现场真实框构造：ψ140(128) / ψ180(189.5) / ψ210(127.5)，宽均 255。
    {
        arm_scan_candidate_t sg[3] = {};
        auto puts=[&](int i,float psi,float cu){sg[i].box.cu_px=cu; sg[i].box.cv_px=160;
            sg[i].box.w_px=255; sg[i].box.h_px=255;   // 现场框宽 255 ⇒ k=4.66·255/148=8.03
            sg[i].box.flags=ARM_CAM_IF_VALID; sg[i].psi_deg=psi;};
        puts(0,140.0f,128.0f); puts(1,180.0f,189.5f); puts(2,210.0f,127.5f);
        float rel2=0;
        assert(arm_scan_select_triplet(sg,3,tri,&rel2)==3 && rel2<0.25f);
    }

    // ── 尺度取 max(w,h)：被切的那一维不是真实直径 ──
    // 2026-10-13 现场三条框：ψ140(132,130)255×255 / ψ180(182,232)255×173 / ψ200(64,172)129×255。
    // 第三条贴左边、宽度被切：用 w=129 得 B=216.0（对中真值 208.54），用 h=255 得 B=208.2。
    // 用 max(w,h) 后三条 = 139.7/173.5/208.2，间隔 33.8/34.7、rel≈0.026；
    // 退回 w 则是 139.7/173.5/216.0、rel≈0.234 ⇒ 本回归用 rel<0.10 卡住。
    {
        arm_scan_candidate_t cl[3] = {};
        auto putc=[&](int i,float psi,float cu,float cv,uint16_t w,uint16_t hh){
            cl[i].box.cu_px=cu; cl[i].box.cv_px=cv; cl[i].box.w_px=(uint8_t)w; cl[i].box.h_px=(uint8_t)hh;
            cl[i].box.flags=ARM_CAM_IF_VALID; cl[i].psi_deg=psi;};
        putc(0,140.0f,132.0f,130.0f,255,255);
        putc(1,180.0f,182.0f,232.0f,255,173);
        putc(2,200.0f,64.0f,172.0f,129,255);
        float rel3=0;
        assert(arm_scan_select_triplet(cl,3,tri,&rel3)==3 && rel3<0.10f);
    }

    // ── 同一视角里数出的三个斑不算“扫到三环” ──
    // 角度间隔完美，但三条记录来自同一个转臂角 ⇒ 返回 0（这不是扫描结果）。
    arm_scan_candidate_t same[3] = {};
    auto put3=[&](int i,float theta){same[i].box.cu_px=ARM_VIS_CX_PX-ARM_VIS_K_PSI*theta;
        same[i].box.cv_px=160; same[i].box.w_px=(uint8_t)ARM_VIS_CAL_W_PX; same[i].box.h_px=160;
        same[i].box.flags=ARM_CAM_IF_VALID; same[i].psi_deg=140.0f;};
    put3(0,-20.0f); put3(1,0.0f); put3(2,20.0f);
    assert(arm_scan_select_triplet(same,3,tri,&rel)==0);

    // ── 细长碎角不得成为候选 ──
    // 实测 ψ200 的 34×69（长边 69 过旧门）被判进“三环”，报出 rel=0.063 的假成功。
    arm_scan_multi_t mm; arm_scan_multi_reset(&mm);
    arm_cam_item_t sliver={{}};
    sliver.flags=ARM_CAM_IF_VALID; sliver.w_px=34; sliver.h_px=69; sliver.cu_px=17; sliver.cv_px=34;
    for(uint32_t f=1;f<=6;++f) arm_scan_multi_update(&mm,&sliver,1,f);
    assert(arm_scan_confirmed_count(&mm)==0);
    return 0;
}
