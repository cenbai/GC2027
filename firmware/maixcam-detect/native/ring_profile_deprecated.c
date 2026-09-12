/* ring_profile_deprecated.c — 黑环检测核心剖面的 C 加速实现（供 ctypes 调用）。
 *
 * 【已废弃 · deprecated】仅配合 ring_detector_deprecated.py 留档，不再维护。
 *
 * 替代 numpy 版 _radial_profile / dir_profiles：
 *   numpy 版在 MaixCAM A53 上因 mgrid/sqrt/arctan2/bincount 多次
 *   数组分配极慢（dir_profiles ~150ms）。C 版一次遍历 ROI 像素，
 *   直接累加 sum/count，同一份代码覆盖两个函数。
 *
 * 编译（Zig 交叉编译，目标 MaixCAM riscv64-musl）：
 *   zig cc -target riscv64-linux-musl -O2 -shared -fPIC \
 *        -o ring_profile_deprecated.so ring_profile_deprecated.c
 *
 * 接口（ctypes）：
 *   void radial_profile(const uint8_t* gray, int h, int w,
 *                       int cx, int cy, int rmax,
 *                       double* prof, int* counts);
 *   void dir_profiles(const uint8_t* gray, int h, int w,
 *                     int cx, int cy, int rmax, int nb,
 *                     double* prof, int* counts);
 * counts[i]==0 的 bin 对应 prof 为 NaN（无像素）。
 */
#include <math.h>
#include <stdint.h>
#include <stddef.h>

static void accumulate(const uint8_t* gray, int h, int w,
                       int cx, int cy, int rmax, int nb,
                       double* sum, int* count, int* bin_idx)
{
    int half = rmax + 10;
    int x0 = cx - half; if (x0 < 0) x0 = 0;
    int y0 = cy - half; if (y0 < 0) y0 = 0;
    int x1 = cx + half + 1; if (x1 > w) x1 = w;
    int y1 = cy + half + 1; if (y1 > h) y1 = h;
    double scale = nb / (2.0 * 3.14159265358979323846);
    for (int y = y0; y < y1; ++y) {
        int dy = y - cy;
        for (int x = x0; x < x1; ++x) {
            int dx = x - cx;
            double r = sqrt((double)(dx*dx + dy*dy));
            int ri = (int)r;
            if (ri >= rmax) continue;
            int b;
            if (bin_idx != NULL) {
                double ang = atan2((double)dy, (double)dx) + 3.14159265358979323846;
                int ti = (int)(ang * scale) % nb;  /* 与 numpy 的 %nb 一致 */
                b = ti * rmax + ri;
            } else {
                b = ri;
            }
            sum[b] += gray[(size_t)y * w + x];
            count[b] += 1;
        }
    }
}

void radial_profile(const uint8_t* gray, int h, int w,
                    int cx, int cy, int rmax,
                    double* prof, int* counts)
{
    for (int i = 0; i < rmax; ++i) { prof[i] = 0.0; counts[i] = 0; }
    accumulate(gray, h, w, cx, cy, rmax, 1, prof, counts, NULL);
    for (int i = 0; i < rmax; ++i) {
        if (counts[i] > 0) prof[i] /= counts[i];
    }
}

void dir_profiles(const uint8_t* gray, int h, int w,
                  int cx, int cy, int rmax, int nb,
                  double* prof, int* counts)
{
    int total = nb * rmax;
    for (int i = 0; i < total; ++i) { prof[i] = 0.0; counts[i] = 0; }
    accumulate(gray, h, w, cx, cy, rmax, nb, prof, counts, (int*)1);
    for (int i = 0; i < total; ++i) {
        if (counts[i] > 0) prof[i] /= counts[i];
    }
}
