// Pen tracker: finds the pen, follows it coil by coil, estimates position and pressure.
// X has 30 coil positions and Y has 19, but only 16 physical coils each (the positions wrap around and share coils).
// Position: ratio of the amplitudes of the coils around the peak.
// Pressure: the pen's resonance frequency shifts when pressed; it is found by measuring 3 neighbouring burst frequencies.
#include <stdint.h>
#include "pentrack.h"
#include "emr.h"
#include "settings.h"

#define DET_FREQ         8          // burst frequency used to find the pen

#define X_MAX 33020
#define Y_MAX 20320

static int pos_x, pos_y;            // tracked coil positions
static int fc;                      // tracked resonance burst frequency
static int have_pen, tip;
static int f256_smooth, phase;
static int res_stage, res_cooldown, res_sa, res_sb, res_fc;   // post-scan split resonance (1 freq every 2nd frame)
static int res_invalid_run;         // resonance checks in a row without a peak
static int release_run, press_run;  // checks in a row that say the tip is up / down
static uint32_t last_x, last_y;     // last reported position
static int lim_x0, lim_x1, lim_y0, lim_y1;          // coil positions the tracker may use: the area plus one coil
static long area_x0, area_x1, area_y0, area_y1;     // the active area in raw position units (before mirroring)
static int was_in;                                  // the last report said "in range"
static long sx, sy;                 // previous filter output, before flipping
static int ma_cnt[2];
static long ma_buf[2][4];
static long ma_out[2];              // latest moving-averaged position per axis
static int ema_inited;

static uint8_t first_x[X_COILS_N], first_y[Y_COILS_N];   // first position that uses the same physical coil
static int inited;

static void init_alias(void)
{
    for (int i = 0; i < X_COILS_N; i++) {
        first_x[i] = (uint8_t)i;
        for (int j = 0; j < i; j++)
            if (X_COILS[j].pb_and == X_COILS[i].pb_and && X_COILS[j].pa_or == X_COILS[i].pa_or) { first_x[i] = (uint8_t)j; break; }
    }
    for (int i = 0; i < Y_COILS_N; i++) {
        first_y[i] = (uint8_t)i;
        for (int j = 0; j < i; j++)
            if (Y_COILS[j].pb_and == Y_COILS[i].pb_and && Y_COILS[j].pa_or == Y_COILS[i].pa_or) { first_y[i] = (uint8_t)j; break; }
    }
    inited = 1;
}

static int coil_pos(long raw, int off, int pitch, int n)
{
    if (raw < off) return 0;
    int p = (int)((raw - off) / pitch) + 1;
    return p < n ? p : n - 1;
}

// The active area is set in reported coordinates; the tracker works in raw ones, so undo the mirroring.
static void area_update(void)
{
    long x0 = CFG(AREA_X0), x1 = CFG(AREA_X1), y0 = CFG(AREA_Y0), y1 = CFG(AREA_Y1);
    if (CFG(FLIP_X)) { long t = X_MAX - x1; x1 = X_MAX - x0; x0 = t; }
    if (CFG(FLIP_Y)) { long t = Y_MAX - y1; y1 = Y_MAX - y0; y0 = t; }
    area_x0 = x0; area_x1 = x1; area_y0 = y0; area_y1 = y1;
    lim_x0 = coil_pos(x0, 4, 1179, X_COILS_N) - 1; if (lim_x0 < 0) lim_x0 = 0;
    lim_x1 = coil_pos(x1, 4, 1179, X_COILS_N) + 1; if (lim_x1 > X_COILS_N - 1) lim_x1 = X_COILS_N - 1;
    lim_y0 = coil_pos(y0, 2, 1195, Y_COILS_N) - 1; if (lim_y0 < 0) lim_y0 = 0;
    lim_y1 = coil_pos(y1, 2, 1195, Y_COILS_N) + 1; if (lim_y1 > Y_COILS_N - 1) lim_y1 = Y_COILS_N - 1;
}

static inline uint16_t mx(int p, int f) { return p < 0 || p >= X_COILS_N ? 0 : emr_self(&X_COILS[p], f); }
static inline uint16_t my(int p, int f) { return p < 0 || p >= Y_COILS_N ? 0 : emr_self(&Y_COILS[p], f); }

// Position with the largest 3-coil sum. Wrapped positions share a coil, but their neighbours are quiet, so they lose.
static int best_window(const uint16_t *amp, int n)
{
    int best = 0, bs = -1;
    for (int p = 0; p < n; p++) {
        int s = amp[p] * 2 + (p > 0 ? amp[p - 1] : 0) + (p + 1 < n ? amp[p + 1] : 0);
        if (s > bs) { bs = s; best = p; }
    }
    return best;
}

static int lost_thr = 150;      // below this amplitude the pen is gone (kept above the coil-to-coil leakage)
static int leak_est;

// The search drives and listens on the same coil, so the coil's own ringing must die out first.
struct fastcfg { uint16_t sa, sb, per; uint8_t mean, burst; };
static struct fastcfg use_slow(void)
{
    struct fastcfg c = { emr_settle_a, emr_settle_b, emr_period_us, emr_mean_n, emr_burst_cycles };
    emr_settle_a = 27; emr_settle_b = 30; emr_mean_n = 0; emr_burst_cycles = (uint8_t)CFG(SEARCH_BURST); emr_period_us = 0;
    return c;
}
static void restore_fast(struct fastcfg c)
{
    emr_settle_a = c.sa; emr_settle_b = c.sb; emr_period_us = c.per; emr_mean_n = c.mean; emr_burst_cycles = c.burst;
}

void (*pentrack_idle_hook)(void);
#define IDLE_HOOK() do { if (pentrack_idle_hook) pentrack_idle_hook(); } while (0)

static int search(void)
{
    struct fastcfg saved = use_slow();
    uint16_t ax[X_COILS_N], ay[Y_COILS_N];
    uint16_t px = 0, py = 0;
    for (int i = 0; i < X_COILS_N; i++) {
        ax[i] = first_x[i] == i ? mx(i, DET_FREQ) : ax[first_x[i]];
        if (ax[i] > px) px = ax[i];
    }
    IDLE_HOOK();
    for (int i = 0; i < Y_COILS_N; i++) {
        ay[i] = first_y[i] == i ? my(i, DET_FREQ) : ay[first_y[i]];
        if (ay[i] > py) py = ay[i];
    }
    IDLE_HOOK();
    restore_fast(saved);
    for (int i = 0; i < X_COILS_N; i++) if (i < lim_x0 || i > lim_x1) ax[i] = 0;     // ignore coils outside the active area
    for (int i = 0; i < Y_COILS_N; i++) if (i < lim_y0 || i > lim_y1) ay[i] = 0;
    px = py = 0;
    for (int i = 0; i < X_COILS_N; i++) if (ax[i] > px) px = ax[i];
    for (int i = 0; i < Y_COILS_N; i++) if (ay[i] > py) py = ay[i];
    if (px < CFG(DET_THRESHOLD) || py < CFG(DET_THRESHOLD)) {
        // No pen: measure the coil-to-coil leakage of the fast cross-scan
        int l = 0;
        for (int i = 0; i < 4; i++) {
            int v = emr_measure(&Y_COILS[3 + 3 * i], &X_COILS[4 + 5 * i], DET_FREQ);
            int w = emr_measure(&X_COILS[4 + 5 * i], &Y_COILS[3 + 3 * i], DET_FREQ);
            if (v > l) l = v;
            if (w > l) l = w;
        }
        leak_est = l > leak_est ? l : leak_est * 15 / 16;
        lost_thr = leak_est * 2 + 80;
        if (lost_thr < CFG(LOST_THRESHOLD)) lost_thr = CFG(LOST_THRESHOLD);
        if (lost_thr > 600) lost_thr = 600;
        return 0;
    }
    pos_x = best_window(ax, X_COILS_N);
    pos_y = best_window(ay, Y_COILS_N);
    fc = DET_FREQ;
    return 1;
}

// Cross-scan: for an X window the Y coil at the pen transmits and the X coils only listen (and the other way round).
// Every measurement then excites the pen the same way, so its leftover ringing cancels in the amplitude ratios.
static int fcur;
static uint16_t gx(int off)
{
    int p = pos_x + off;
    return p < 0 || p >= X_COILS_N ? 0 : emr_measure(&Y_COILS[pos_y], &X_COILS[p], fcur);
}
static uint16_t gy(int off)
{
    int p = pos_y + off;
    return p < 0 || p >= Y_COILS_N ? 0 : emr_measure(&X_COILS[pos_x], &Y_COILS[p], fcur);
}

// Signal limiter: changes the burst length only when the amplitude is far too high or too low.
// Inside the normal range it stays put, because the amplitude varies as the pen crosses coils and following it would disturb the position.
static uint8_t burst_n = 18;

static void agc_update(int amp)
{
    if (amp > CFG(AMP_HIGH) && burst_n > CFG(BURST_MIN)) burst_n--;
    else if (amp < CFG(AMP_LOW) && burst_n < CFG(BURST_MAX)) burst_n++;
    emr_burst_cycles = burst_n;
}

// Position estimator: a, b, c = amplitudes of the coil before, at and after the peak; s = coil pitch.
// The offset inside the coil is the average of a168() and either an edge rule or alt().
static int a168(int a, int b, int c, int s)
{
    int den = (b - a) + (b - c);
    if (den <= 0) return s / 2;
    int num = (b - a) * s;
    int r = num >= 0 ? (num + den / 2) / den : (num - den / 2) / den;
    return r < 0 ? 0 : r > s ? s : r;
}

static int alt(int a, int b, int c, int s, int ext)      // ext: the next coil out on the stronger side
{
    int r;
    if (c >= a) {
        int den = (b - ext) + (c - a);
        r = (den > 0 ? ((c - a) * s + den / 2) / den : 0) + s / 2;
    } else {
        int den = (b - ext) + (a - c);
        r = s / 2 - (den > 0 ? ((a - c) * s + den / 2) / den : 0);
    }
    return r < -0x95 ? -0x95 : r > s + 0x96 ? s + 0x96 : r;
}

// mode 0: normal coil, 1: second coil of the axis, 2: second-last coil
static int estimate(int a, int b, int c, int s, int mode, int ext)
{
    int e1;
    if ((mode == 1 && c < a) || (mode == 2 && c > a)) e1 = a168(a, b, c, s);
    else if (b < c) e1 = s;
    else if (b < a) e1 = 0;
    else e1 = alt(a, b, c, s, ext);
    return (e1 + a168(a, b, c, s) + 1) >> 1;
}

// Zero-lag spike gate: passes all normal motion through with 0 ms latency.
// Only suppresses an isolated single-sample acceleration glitch (> 4 mm in 1 update) for 1 sample.
static long spike_prev[2], spike_prev2[2];
static int spike_cnt[2], spike_held[2];
static long despike_axis(int ax, long v)                  // call only when the axis has a new value
{
    if (spike_cnt[ax] < 2) {
        spike_prev2[ax] = spike_prev[ax];
        spike_prev[ax] = v;
        spike_cnt[ax]++;
        spike_held[ax] = 0;
        return v;
    }
    long pred = 2 * spike_prev[ax] - spike_prev2[ax];
    long err = v > pred ? v - pred : pred - v;
    if (err > 800 && !spike_held[ax]) {
        spike_held[ax] = 1;
        return spike_prev[ax];
    }
    spike_held[ax] = 0;
    spike_prev2[ax] = spike_prev[ax];
    spike_prev[ax] = v;
    return v;
}

// Position filter: per-axis moving average (called on axis update), then an exponential filter,
// with a hover dead-zone that freezes the output for tiny movements.
static long moving_avg_axis(int ax, long v)
{
    int n = CFG(SMOOTH_MA);
    if (ma_cnt[ax] < n) {
        ma_buf[ax][ma_cnt[ax]++] = v;
    } else {
        for (int i = 0; i < n - 1; i++) ma_buf[ax][i] = ma_buf[ax][i + 1];
        ma_buf[ax][n - 1] = v;
    }
    long sum = 0;
    for (int i = 0; i < ma_cnt[ax]; i++) sum += ma_buf[ax][i];
    return (sum + ma_cnt[ax] / 2) / ma_cnt[ax];
}

static long ema(long cur, long prev, int w)
{
    if (cur < prev) return prev - ((prev - cur) * w + 0x80) / 256;
    if (cur > prev) return prev + ((cur - prev) * w + 0x80) / 256;
    return prev;
}

static void filter_position(long *x, long *y, int amp_sum, int amp_min, int hover)
{
    long ax = *x, ay = *y;
    if (!ema_inited) { sx = ax; sy = ay; ema_inited = 1; }
    long speed = (ax > sx ? ax - sx : sx - ax) + (ay > sy ? ay - sy : sy - ay);
    // Dead-zone radius depends on signal strength. The two stronger bands are wider than the original's (20, 60) because this scan is noisier.
    int freeze = hover && ((amp_sum > 0x5aa && speed <= CFG(HOVER_ZONE_HI)) ||
                           (amp_sum > 0x320 && amp_sum <= 0x5aa && speed <= CFG(HOVER_ZONE_MID)) ||
                           (amp_sum <= 0x320 && speed <= CFG(HOVER_ZONE_LO)));
    // weaker signal = more smoothing
    int w = CFG(SMOOTH_EMA);
    if (amp_min < CFG(SMOOTH_FULL_AMP)) {
        int min_w = CFG(SMOOTH_MIN_W);
        if (min_w > w) min_w = w;
        w = w * amp_min / CFG(SMOOTH_FULL_AMP);
        if (w < min_w) w = min_w;
    }
    if (!freeze) { sx = ema(ax, sx, w); sy = ema(ay, sy, w); }
    *x = sx; *y = sy;
}

// Adaptive 5-measurement window (1 dedicated dummy + 3 centre coils + 1 outer coil on the stronger side).
// When 10 measurements fit in 1 USB frame (emr_period_us <= 91 us), both X and Y scan every 1 ms (true 1000 Hz/axis).
static int turn_x;                                       // which axis single-axis mode scans next
static long raw_x, raw_y;                                // latest despiked position per axis
static int amp_x, amp_y;                                 // latest centre amplitudes
static int first_scan;

static int dual_axis_fits(void)
{
    return emr_period_us > 0 && (8u * (uint32_t)emr_period_us + 2u * (uint32_t)emr_meas_us + 90u) <= 1000u;
}

static void scan_y(void)
{
    emr_grid_reset();
    // Dummy burst with same TX coil (pre-rings the pen) and a quiet outer RX coil (avoids charging the peak detector before m0)
    int dy = pos_y >= 3 ? pos_y - 3 : pos_y + 3;
    (void)emr_measure(&X_COILS[pos_x], &Y_COILS[dy], fcur);

    int m0 = gy(-1), m1 = gy(0), m2 = gy(1);
    int a, b, c, ext;

    // Small hysteresis (+24 counts) prevents coil ping-pong when resting right on a coil midpoint
    if (m0 > m1 + 24 && m0 >= m2 && pos_y > lim_y0) {
        pos_y--;
        b = m0; c = m1;
        a = gy(-1);
        ext = (a > c) ? gy(-2) : m2;
    } else if (m2 > m1 + 24 && m2 > m0 && pos_y < lim_y1) {
        pos_y++;
        a = m1; b = m2;
        c = gy(1);
        ext = (c >= a) ? gy(2) : m0;
    } else {
        a = m0; b = m1; c = m2;
        ext = (c >= a) ? gy(2) : gy(-2);
    }

    int j = pos_y + 1;
    long yy;
    if (j == 1) yy = 0;
    else if (j == Y_COILS_N) yy = Y_MAX;
    else if (j == 2) yy = estimate(a, b, c, 1197, 1, ext);
    else if (j == Y_COILS_N - 1) yy = 19122L + estimate(a, b, c, 1198, 2, ext);
    else yy = 1195L * (j - 3) + 1197 + estimate(a, b, c, 1195, 0, ext);
    if (yy < 0) yy = 0; if (yy > Y_MAX) yy = Y_MAX;
    raw_y = despike_axis(1, yy);
    ma_out[1] = moving_avg_axis(1, raw_y);
    amp_y = b;
}

static void scan_x(void)
{
    emr_grid_reset();
    int dx = pos_x >= 3 ? pos_x - 3 : pos_x + 3;
    (void)emr_measure(&Y_COILS[pos_y], &X_COILS[dx], fcur);

    int m0 = gx(-1), m1 = gx(0), m2 = gx(1);
    int a, b, c, ext;

    if (m0 > m1 + 24 && m0 >= m2 && pos_x > lim_x0) {
        pos_x--;
        b = m0; c = m1;
        a = gx(-1);
        ext = (a > c) ? gx(-2) : m2;
    } else if (m2 > m1 + 24 && m2 > m0 && pos_x < lim_x1) {
        pos_x++;
        a = m1; b = m2;
        c = gx(1);
        ext = (c >= a) ? gx(2) : m0;
    } else {
        a = m0; b = m1; c = m2;
        ext = (c >= a) ? gx(2) : gx(-2);
    }

    int k = pos_x + 1;
    long xx;
    if (k == 1) xx = 0;
    else if (k == X_COILS_N) xx = X_MAX;
    else if (k == 2) xx = estimate(a, b, c, 1183, 1, ext);
    else if (k == X_COILS_N - 1) xx = 31837L + estimate(a, b, c, 1183, 2, ext);
    else xx = 1179L * (k - 3) + 1183 + estimate(a, b, c, 1179, 0, ext);
    if (xx < 0) xx = 0; if (xx > X_MAX) xx = X_MAX;
    raw_x = despike_axis(0, xx);
    ma_out[0] = moving_avg_axis(0, raw_x);
    amp_x = b;
}

// settings changed while running: reset what depends on them
void pentrack_settings_changed(void)
{
    burst_n = (uint8_t)CFG(BURST_DEF);
    emr_burst_cycles = burst_n;
    ma_cnt[0] = ma_cnt[1] = 0;
    ema_inited = 0;
    res_stage = 0;
    res_cooldown = 0;
    area_update();
    if (have_pen && (pos_x < lim_x0 || pos_x > lim_x1 || pos_y < lim_y0 || pos_y > lim_y1))
        have_pen = 0;
    lost_thr = CFG(LOST_THRESHOLD);
    leak_est = 0;
}

static void finish_resonance(int sa, int sb, int sc)
{
    int den = sa - 2 * sb + sc;
    if (den < 0 && sb > sa && sb > sc) {      // peak inside the window: interpolate it
        int off = 128 * (sa - sc) / den;
        int f256 = res_fc * 256 + (off < -256 ? -256 : off > 256 ? 256 : off);
        f256_smooth = (f256_smooth + f256) / 2;
        if (f256_smooth > res_fc * 256 + 160 && fc < EMR_FREQS - 2) fc++;
        else if (f256_smooth < res_fc * 256 - 160 && fc > 1) fc--;
        res_invalid_run = 0;
    } else {
        if (res_invalid_run < 100) res_invalid_run++;
        if (sc > sb && sc >= sa && sb > 0) {      // peak moved out of the window: follow it
            if (fc < EMR_FREQS - 2) fc++;
        } else if (sa > sb && sb > 0) {
            if (fc > 1) fc--;
        }
    }

    // Tip is down above TIP_ON, and only if the last two checks found a real peak (without one the value means nothing).
    if (tip) {
        // letting go needs several checks in a row, otherwise one noisy check makes a double click
        int up = res_invalid_run >= CFG(TIP_INVALID_CHECKS) || f256_smooth < 256 * CFG(TIP_OFF) / 1000;
        if (!up) release_run = 0;
        else if (++release_run >= CFG(TIP_RELEASE_CHECKS)) tip = 0;
    } else if (res_invalid_run < 2 && f256_smooth > 256 * CFG(TIP_ON) / 1000) {
        if (++press_run >= CFG(TIP_PRESS_CHECKS)) {
            tip = 1;
            release_run = 0;
            press_run = 0;
        }
    } else {
        press_run = 0;
    }
}

int pentrack_has_pen(void) { return have_pen; }
int pentrack_res_due(void) { return have_pen && res_stage > 0 && !res_cooldown; }

// Runs ONE of the 3 resonance frequencies (sa / sb / sc) immediately after SOF (t ~ 2..158 us),
// leaving ~360 us of quiet PB_GAIN=0 recovery before the fixed-phase position scan (~515..980 us).
void pentrack_res_step(void)
{
    if (!have_pen || res_stage == 0) return;
    const coil_t *cx = &X_COILS[pos_x], *cy = &Y_COILS[pos_y];
    uint8_t keep_burst = emr_burst_cycles;
    uint16_t keep_period = emr_period_us;
    uint8_t keep_mean = emr_mean_n;
    emr_burst_cycles = (uint8_t)CFG(FREQ_BURST);
    emr_period_us = 0;
    emr_mean_n = 1;
    emr_set_gain(1);
    delay_us((uint32_t)CFG(GAIN_SETTLE_US));
    if (res_stage == 1) {
        res_fc = fc;
        res_sa = emr_measure(cx, cy, res_fc - 1);
        res_stage = 2;
    } else if (res_stage == 2) {
        res_sb = emr_measure(cx, cy, res_fc);
        res_stage = 3;
    } else {
        int sc = emr_measure(cx, cy, res_fc + 1);
        res_stage = 0;
        finish_resonance(res_sa, res_sb, sc);
    }
    emr_set_gain(0);
    emr_burst_cycles = keep_burst;
    emr_period_us = keep_period;
    emr_mean_n = keep_mean;
    emr_grid_reset();
    res_cooldown = 1;
}

uint32_t pentrack_scan_us(void)
{
    if (!have_pen) return 0;
    int dual = first_scan || (dual_axis_fits() && !pentrack_res_due() && !res_cooldown);
    if (dual) return 8u * (uint32_t)emr_period_us + 2u * (uint32_t)emr_meas_us + 16u;
    return 4u * (uint32_t)emr_period_us + (uint32_t)emr_meas_us + 8u;
}

int pentrack_step(pen_sample_t *s)
{
    if (!inited) { init_alias(); area_update(); }

    if (!have_pen) {
        if (!search())
            return 0;
        have_pen = 1; tip = 0; release_run = 0; press_run = 0; f256_smooth = fc * 256; phase = 0;
        res_stage = 0; res_cooldown = 0;
        ma_cnt[0] = ma_cnt[1] = 0; ema_inited = 0;
        spike_cnt[0] = spike_cnt[1] = 0; spike_held[0] = spike_held[1] = 0;
        burst_n = (uint8_t)CFG(BURST_DEF);              // the burst length only limits the signal
        emr_burst_cycles = burst_n;
        turn_x = 0; first_scan = 1;                      // the first report scans both axes
        return 0;
    }

    fcur = fc;
    int passes = (first_scan || (dual_axis_fits() && !pentrack_res_due() && !res_cooldown)) ? 2 : 1;
    first_scan = 0;
    res_cooldown = 0;                                    // cooldown frame completed its quiet recovery before this scan
    int scanned;
    for (int pass = 0; pass < passes; pass++) {
        if (turn_x) { scan_x(); scanned = amp_x; } else { scan_y(); scanned = amp_y; }
        turn_x ^= 1;
    }
    int x1 = amp_x, y1 = amp_y;

    if (passes == 2) {
        int hi = x1 > y1 ? x1 : y1;
        int lo = x1 < y1 ? x1 : y1;
        if (hi > CFG(AMP_HIGH) && burst_n > CFG(BURST_MIN)) burst_n--;
        else if (lo < CFG(AMP_LOW) && burst_n < CFG(BURST_MAX)) burst_n++;
        emr_burst_cycles = burst_n;
    } else {
        agc_update(scanned);
    }

    int min_amp = passes == 2 ? (x1 < y1 ? x1 : y1) : scanned;
    if (min_amp < lost_thr) {
        have_pen = 0;
        tip = 0;
        res_stage = 0;
        res_cooldown = 0;
        if (!was_in) return 0;                        // already reported as out of range
        was_in = 0;
        s->in_range = 0; s->tip = 0; s->pressure = 0;
        s->x = last_x; s->y = last_y;                 // out of range at the last position, not at 0, 0 (the cursor would jump to the corner)
        return 1;
    }

    if (++phase >= CFG(FREQ_EVERY)) {
        phase = 0;
        if (res_stage == 0) res_stage = 1;            // start a 3-step post-scan resonance check
    }

    int f_rest256 = 256 * CFG(F_REST) / 1000, f_full256 = 256 * CFG(F_FULL) / 1000;
    int pr = (f256_smooth - f_rest256) * 8191 / (f_full256 - f_rest256);
    if (pr < 0) pr = 0;
    if (pr > 8191) pr = 8191;
    if (!tip) pr = 0;

    long xx = ma_out[0], yy = ma_out[1];
    filter_position(&xx, &yy, x1 + y1, x1 < y1 ? x1 : y1, !tip);      // dead-zone only while hovering
    if (xx > X_MAX) xx = X_MAX;
    if (yy > Y_MAX) yy = Y_MAX;
    // Outside the active area the pen counts as out of range (leaving needs 0.5 mm more than entering, so the edge does not flicker)
    long m = was_in ? 100 : 0;
    if (xx < area_x0 - m || xx > area_x1 + m || yy < area_y0 - m || yy > area_y1 + m) {
        tip = 0; release_run = 0; press_run = 0;
        if (!was_in) return 0;
        was_in = 0;
        s->in_range = 0; s->tip = 0; s->pressure = 0;
        s->x = last_x; s->y = last_y;
        return 1;
    }
    was_in = 1;
    if (CFG(FLIP_X)) xx = X_MAX - xx;
    if (CFG(FLIP_Y)) yy = Y_MAX - yy;

    s->in_range = 1; s->tip = tip; s->pressure = (uint16_t)(CFG(PRESSURE_GRADED) ? pr : (tip ? 8191 : 0));
    s->x = last_x = (uint32_t)xx; s->y = last_y = (uint32_t)yy;
    return 1;
}

