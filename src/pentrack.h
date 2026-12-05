#ifndef PENTRACK_H
#define PENTRACK_H
#include <stdint.h>

typedef struct {
    int in_range;
    int tip;
    uint32_t x, y;            // 0..33020, 0..20320
    uint16_t pressure;        // 0..8191
} pen_sample_t;

// One unit of scan work. Returns 1 when `s` has a new sample (also once when the pen leaves range).
int pentrack_step(pen_sample_t *s);
int pentrack_has_pen(void);          // 1 while actively tracking a pen
int pentrack_res_due(void);          // 1 when a pre-scan resonance sub-step should run at t=0
void pentrack_res_step(void);        // runs 1 resonance measurement right after SOF (t~2..158 us)
uint32_t pentrack_scan_us(void);     // exact expected duration of the next pentrack_step() position scan (us)
// called during search so USB stays responsive
extern void (*pentrack_idle_hook)(void);

// call after the settings changed (main loop only)
void pentrack_settings_changed(void);

#endif
