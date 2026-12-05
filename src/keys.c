#include <stdint.h>
#include "keys.h"
#include "emr.h"
#include "settings.h"

static uint8_t decode_ladder(int v, uint8_t lo_bit, uint8_t hi_bit)
{
    int lo_max = CFG(KEY_LO_MAX), hi_min = CFG(KEY_HI_MIN), hi_max = CFG(KEY_HI_MAX);
    if (v <= lo_max) return lo_bit;
    if (v >= hi_min && v <= hi_max) return hi_bit;
    return 0;
}

uint8_t keys_read(void)
{
    static uint8_t stable, prev_raw;
    int idle = CFG(KEY_IDLE);
    int a = emr_adc_read(0), b = emr_adc_read(1);
    uint8_t raw = 0;
    if (a < idle) raw |= decode_ladder(a, 1, 2);
    if (b < idle) raw |= decode_ladder(b, 4, 8);
    if (raw == prev_raw) stable = raw;
    prev_raw = raw;
    return stable;
}
