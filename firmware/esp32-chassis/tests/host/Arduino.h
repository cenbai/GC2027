#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
void delay(uint32_t ms);
struct FakeSerial { template<typename... T> void printf(const char*, T...) {} void println(const char* = "") {} };
extern FakeSerial Serial;
uint32_t millis();
