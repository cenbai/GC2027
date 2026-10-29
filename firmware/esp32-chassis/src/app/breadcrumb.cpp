// app/breadcrumb.cpp — 复位面包屑（RTC 保留内存）
//
// 契约见 app/breadcrumb.h。实现要点：
//   · 4 个槽环形写：tag(4 字符) + extra(u32) + millis(u32) + 序号；掉电才丢；
//   · setup 最前面调用 Bc_InitAtBoot()：魔数不符 → 视为冷启动（清空并写魔数）；
//     魔数相同 → 说明是**热复位**，把上次留下的 4 条打出来（这就是崩溃前的现场）。
#include "breadcrumb.h"

#include <Arduino.h>
#include <string.h>

#include "esp_attr.h"   // RTC_NOINIT_ATTR

#define BC_MAGIC 0x42433237u   // "BC27"

typedef struct {
    char     tag[4];
    uint32_t extra;
    uint32_t ms;
} bc_ent_t;

RTC_NOINIT_ATTR static uint32_t s_magic;
RTC_NOINIT_ATTR static uint32_t s_seq;
RTC_NOINIT_ATTR static bc_ent_t s_ent[BC_SLOTS];

void Bc_InitAtBoot(void) {
    const bool warm = (s_magic == BC_MAGIC);
    Serial.printf("[BC] 复位类型：%s（esp_reset_reason=%d）%s\n",
                  warm ? "热复位（崩溃/看门狗/软件复位）" : "冷启动（上电）",
                  (int)esp_reset_reason(), warm ? "" : "（面包屑为空）");
    if (warm) {
        for (int i = 0; i < BC_SLOTS; ++i) {
            const bc_ent_t *e = &s_ent[i];
            if (e->tag[0] == 0) continue;
            Serial.printf("[BC] #%d %.4s extra=%lu ms=%lu\n",
                          i, e->tag, (unsigned long)e->extra, (unsigned long)e->ms);
        }
    }
    s_magic = BC_MAGIC;
    s_seq = 0;
    memset((void *)s_ent, 0, sizeof(s_ent));
}

void Bc_Note(const char *tag4, uint32_t extra) {
    if (s_magic != BC_MAGIC) {          // setup 之前调用：先立魔数，避免把冷启动误判成热复位
        s_magic = BC_MAGIC;
        memset((void *)s_ent, 0, sizeof(s_ent));
    }
    const uint32_t i = s_seq % BC_SLOTS;
    for (int k = 0; k < 4; ++k) s_ent[i].tag[k] = tag4[k];
    s_ent[i].extra = extra;
    s_ent[i].ms = millis();
    ++s_seq;
}

void Bc_Dump(const char *why) {
    Serial.printf("[BC] dump(%s) seq=%lu\n", why, (unsigned long)s_seq);
    for (int i = 0; i < BC_SLOTS; ++i) {
        const bc_ent_t *e = &s_ent[i];
        if (e->tag[0] == 0) continue;
        Serial.printf("[BC] #%d %.4s extra=%lu ms=%lu\n",
                      i, e->tag, (unsigned long)e->extra, (unsigned long)e->ms);
    }
}
