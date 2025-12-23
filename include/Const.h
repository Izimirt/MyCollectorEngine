#pragma once

typedef enum
{
    UNDERMOVE = 0b1,
    OVERMOVE = 0b10
} ce_err_t;

typedef enum
{
    START,
    ACCELERATION_AND_GO,
    DECELERATION
} ce_phase_t;

typedef enum
{
    BWD,
    FWD
} ce_dir_t;