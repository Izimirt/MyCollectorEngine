#pragma once

#include <Arduino.h>

#define NO_TIME (ce_time_t*)(1)

typedef struct
{
    uint8_t bgnSpeed;
    uint8_t dstSpeed;
    uint32_t time_ms;
    uint32_t period_ms;
} ce_accel_t;

typedef struct
{
    ce_accel_t* startAccel;
    ce_accel_t* finishAccel;
} ce_move_t;

typedef struct
{
    uint32_t time_ms;
    uint32_t undertime_ms;
    uint32_t overtime_ms;
} ce_time_t;
