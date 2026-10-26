// 自动生成 —— 不要手改。
// 来源：temp/ilc/shared_vectors.json（traj-analyst 从 temp/landing/evidence 的 11 个
// 证据文件、22 次 code=0 到站量测回放出的真实 w 序列与逐轮期望）。
// 向量更新后必须重跑：python temp/ilc/gen_header.py
// 门参数见 shared_vectors.gate：N>=8、t_2D>3、sd_2D=sqrt((var_ux+var_uy)/2)。
#pragma once

typedef struct {
    const char *name;
    int n;
    const float *w;             // [2*n] 逐样本 w=(wx,wy)，场地系（c_comp 口径）
    const float *c_seq;         // [2*n] 逐轮判决后的 c（新门口径）
    const unsigned char *en2d;  // [n]   逐轮 en_2D（新门口径）
} ilc_vector_t;

static const float vec_4_5_w[22] = {
    17.9930f, -6.0220f,
    -8.0690f, 18.7710f,
    -52.1800f, 25.2360f,
    -26.4970f, 14.4050f,
    -61.5140f, -62.0850f,
    -30.2690f, 25.2370f,
    -51.5170f, 25.1710f,
    18.0960f, 14.2550f,
    10.9570f, 5.2900f,
    44.4780f, -42.4330f,
    42.4550f, -13.5300f,
};
static const float vec_4_5_c[22] = {
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
};
static const unsigned char vec_4_5_en[11] = {0,0,0,0,0,0,0,0,0,0,0};

static const float vec_5_4_w[22] = {
    -56.0680f, 39.6520f,
    -15.2750f, -61.3560f,
    -8.7430f, -42.9320f,
    -10.2900f, -61.4520f,
    -25.9120f, 49.5410f,
    -39.2100f, -44.1390f,
    -38.9080f, -48.5930f,
    -19.0370f, -30.2400f,
    -55.8350f, 5.0200f,
    -47.4030f, -30.7070f,
    -9.8720f, -46.2930f,
};
static const float vec_5_4_c[22] = {
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    0.0000f, 0.0000f,
    -26.6800f, -24.9400f,
    -32.8840f, -24.3820f,
    -37.6250f, -27.4530f,
    -38.5220f, -31.6610f,
};
static const unsigned char vec_5_4_en[11] = {0,0,0,0,0,0,0,1,1,1,1};

static const ilc_vector_t ilc_vectors[] = {
    { "4->5", 11, vec_4_5_w, vec_4_5_c, vec_4_5_en },
    { "5->4", 11, vec_5_4_w, vec_5_4_c, vec_5_4_en },
};
static const int ilc_vector_count = (int)(sizeof(ilc_vectors) / sizeof(ilc_vectors[0]));
