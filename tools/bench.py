"""Latency, report-rate, and raw-jitter benchmark tool for the Gaomon S620 CFW.

Usage:
  py tools/bench.py                       run full raw benchmark (temporarily disables blending filters in RAM)
  py tools/bench.py --keep-settings       benchmark with your current tablet settings untouched
  py tools/bench.py --sweep               sweep SETTLE / BURST / GRID_MARGIN in RAM to find the hardware floor
  py tools/bench.py --quick               quick 3-second single capture (timing + static jitter)
  py tools/bench.py --save baseline.json  save results to JSON for before/after comparison
  py tools/bench.py --compare a.json b.json   compare two saved benchmark runs
  py tools/bench.py --restore             restore settings backed up before an interrupted run

Close OpenTabletDriver before running so the tool can open the tablet's HID interfaces.
Needs: pip install hidapi numpy
"""
import argparse
import ctypes
import io
import json
import os
import re
import struct
import sys
import time
import numpy as np

if hasattr(sys.stdout, 'buffer'):
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')

VID, PID = 0x256C, 0x006F
USAGE_PAGE, REPORT_ID, PAYLOAD = 0xFF02, 0x30, 95
UNITS_PER_MM = 200.0
UM_PER_UNIT = 1000.0 / UNITS_PER_MM  # 5.0 um per tablet unit

HERE = os.path.dirname(os.path.abspath(__file__))
BACKUP = os.path.join(HERE, 'bench_backup.json')


# ---- Windows 1 ms multimedia timer helper ----

class HiResTimer:
    def __enter__(self):
        self._winmm = None
        if sys.platform == 'win32':
            try:
                self._winmm = ctypes.windll.winmm
                self._winmm.timeBeginPeriod(1)
            except OSError:
                self._winmm = None
        return self

    def __exit__(self, *_):
        if self._winmm is not None:
            try:
                self._winmm.timeEndPeriod(1)
            except OSError:
                pass


# ---- Settings protocol (matches src/settings.h & tools/pressure_cal.py) ----

def load_table():
    text = open(os.path.join(HERE, '..', 'src', 'settings.h'), encoding='utf-8').read()
    version = int(re.search(r'#define SETTINGS_VERSION\s+(\d+)', text).group(1))
    rows = re.findall(r'X\((\w+),\s*(\d+),\s*(\d+),\s*(\d+),\s*"[^"]*"\)', text)
    return version, [(n, int(d), int(lo), int(hi)) for n, d, lo, hi in rows]


VERSION, TABLE = load_table()
NAMES = [t[0] for t in TABLE]


class TabletSettings:
    def __init__(self):
        import hid
        for i in hid.enumerate(VID, PID):
            if i.get('usage_page') == USAGE_PAGE:
                self.dev = hid.device()
                self.dev.open_path(i['path'])
                return
        sys.exit('Settings interface not found. Is the custom firmware flashed, tablet plugged in, and OpenTabletDriver closed?')

    def set_raw_mode(self, enable):
        try:
            self.dev.get_indexed_string(200 if enable else 205)
        except OSError:
            pass

    def close(self):
        try:
            self.dev.close()
        except OSError:
            pass

    def read(self):
        r = bytes(self.dev.get_feature_report(REPORT_ID, PAYLOAD + 1))
        if len(r) < PAYLOAD + 1:
            sys.exit(f'Short settings report ({len(r)} bytes).')
        ver, count, handled = r[2], r[3], r[4]
        if ver != VERSION or count != len(TABLE):
            sys.exit(f'Tablet has settings v{ver} ({count} values), expected v{VERSION} ({len(TABLE)}).')
        return dict(zip(NAMES, struct.unpack_from(f'<{count}H', r, 5))), handled

    def apply(self, values):
        _, before = self.read()
        pl = bytearray(PAYLOAD)
        pl[0], pl[1], pl[2] = 1, VERSION, len(TABLE)
        struct.pack_into(f'<{len(TABLE)}H', pl, 4, *[values[n] for n in NAMES])
        self.dev.send_feature_report(bytes([REPORT_ID]) + bytes(pl))
        for _ in range(40):
            time.sleep(0.05)
            now, handled = self.read()
            if handled != before:
                return now
        sys.exit('Tablet did not acknowledge settings write.')


# ---- High-precision pen stream capture ----

def parse_pen_report(r):
    """Returns (in_range, tip, x, y, pressure) or None."""
    if not r:
        return None
    rid = r[0]
    if rid == 0x0A and len(r) >= 10:
        in_range = bool(r[1] & 0x40)
        tip = bool(r[1] & 1)
        x = r[2] | (r[3] << 8)
        y = r[4] | (r[5] << 8)
        p = r[6] | (r[7] << 8)
        return in_range, tip, x, y, p
    if rid == 0x08 and len(r) >= 12:
        if r[1] == 0xE0:  # express key report
            return None
        in_range = bool(r[1] & 0x80)
        tip = bool(r[1] & 1)
        x = r[2] | (r[3] << 8) | (r[8] << 16)
        y = r[4] | (r[5] << 8) | (r[9] << 16)
        p = r[6] | (r[7] << 8)
        return in_range, tip, x, y, p
    return None


def find_active_pen_device(timeout_s=15.0):
    """Opens non-settings HID interfaces and locks onto the one actively streaming pen reports."""
    import hid
    candidates = []
    for info in hid.enumerate(VID, PID):
        if info.get('usage_page') == USAGE_PAGE:
            continue
        try:
            d = hid.device()
            d.open_path(info['path'])
            d.set_nonblocking(True)
            while d.read(64):
                pass
            candidates.append((d, info))
        except (OSError, ValueError):
            pass
    if not candidates:
        sys.exit('No pen HID interface found. Close OpenTabletDriver and try again.')

    print('Bring the pen into range (hover or touch) to lock onto the pen stream...', end='', flush=True)
    deadline = time.perf_counter() + timeout_s
    active = None
    active_info = None
    while time.perf_counter() < deadline:
        for d, info in candidates:
            try:
                r = d.read(64)
            except OSError:
                continue
            if r:
                q = parse_pen_report(r)
                if q and q[0]:
                    active = d
                    active_info = info
                    break
        if active is not None:
            break
        time.sleep(0.002)

    for d, _ in candidates:
        if d is not active:
            try:
                d.close()
            except OSError:
                pass

    if active is None:
        sys.exit('\nTimed out waiting for pen input. Make sure OpenTabletDriver is closed and the pen is near the tablet.')

    # Switch to blocking reads with short timeout for microsecond-accurate wakeup timestamps
    active.set_nonblocking(False)
    print(f' locked (usage_page=0x{active_info.get("usage_page", 0):04X}, interface={active_info.get("interface_number", "?")}).')
    return active


def flush_hid(dev, drain_ms=80):
    dev.set_nonblocking(True)
    end = time.perf_counter() + drain_ms / 1000.0
    while time.perf_counter() < end:
        r = dev.read(64)
        if not r:
            time.sleep(0.001)
    dev.set_nonblocking(False)


def capture(dev, seconds, settle_s=0.15):
    """Captures in-range pen reports with QPC nanosecond timestamps.
    Returns structured dict of numpy arrays: t_ms, x, y, p, tip.
    """
    flush_hid(dev, drain_ms=60)
    rows = []
    t_start = time.perf_counter_ns()
    t_end = t_start + int((seconds + settle_s) * 1e9)
    while True:
        r = dev.read(64, timeout_ms=5)
        t_ns = time.perf_counter_ns()
        if t_ns >= t_end:
            break
        if not r:
            continue
        q = parse_pen_report(r)
        if q and q[0]:
            _, tip, x, y, p = q
            rows.append((t_ns, x, y, p, int(tip)))
    if not rows:
        return None
    arr = np.array(rows, dtype=np.int64)
    t_ms = (arr[:, 0] - arr[0, 0]) / 1e6
    mask = t_ms >= (settle_s * 1000.0)
    if np.sum(mask) < 20:
        return None
    arr = arr[mask]
    t_ms = (arr[:, 0] - arr[0, 0]) / 1e6
    return {
        't_ms': t_ms,
        'x': arr[:, 1].astype(np.float64),
        'y': arr[:, 2].astype(np.float64),
        'p': arr[:, 3].astype(np.float64),
        'tip': arr[:, 4].astype(np.int32),
    }


# ---- Signal processing & metrics ----

def highpass_moving_avg(sig, window):
    """Zero-phase moving-average high-pass filter to separate electronic jitter from slow hand tremor."""
    if len(sig) < window + 4:
        return sig - np.mean(sig)
    w = int(window) | 1
    kernel = np.ones(w, dtype=np.float64) / w
    pad = w // 2
    padded = np.pad(sig, pad, mode='edge')
    trend = np.convolve(padded, kernel, mode='valid')
    return sig - trend


def analyze_timing(cap):
    t = cap['t_ms']
    x, y = cap['x'], cap['y']
    n = len(t)
    dur_s = (t[-1] - t[0]) / 1000.0
    dt = np.diff(t)

    drop_15 = dt > 1.5
    drop_25 = dt > 2.5
    drop_idx = np.where(drop_15)[0]
    drop_spacing = float(np.median(np.diff(drop_idx))) if len(drop_idx) >= 3 else 0.0

    dx = np.diff(x) != 0
    dy = np.diff(y) != 0
    both = int(np.sum(dx & dy))
    only_x = int(np.sum(dx & ~dy))
    only_y = int(np.sum(~dx & dy))
    neither = int(np.sum(~dx & ~dy))

    return {
        'samples': int(n),
        'duration_s': round(dur_s, 3),
        'rate_hz': round((n - 1) / dur_s, 2) if dur_s > 0 else 0.0,
        'dt_mean_ms': round(float(np.mean(dt)), 4),
        'dt_p50_ms': round(float(np.percentile(dt, 50)), 4),
        'dt_p95_ms': round(float(np.percentile(dt, 95)), 4),
        'dt_p99_ms': round(float(np.percentile(dt, 99)), 4),
        'dt_max_ms': round(float(np.max(dt)), 4),
        'dt_std_us': round(float(np.std(dt) * 1000.0), 1),
        'drops_gt_1_5ms': int(np.sum(drop_15)),
        'drops_gt_1_5ms_pct': round(float(np.mean(drop_15) * 100.0), 3),
        'drops_gt_2_5ms': int(np.sum(drop_25)),
        'drop_median_spacing_reports': round(drop_spacing, 1),
        'axis_both_pct': round(both * 100.0 / max(len(dt), 1), 1),
        'axis_only_x_pct': round(only_x * 100.0 / max(len(dt), 1), 1),
        'axis_only_y_pct': round(only_y * 100.0 / max(len(dt), 1), 1),
        'axis_neither_pct': round(neither * 100.0 / max(len(dt), 1), 1),
    }


def analyze_static(cap):
    t = cap['t_ms']
    x_um = cap['x'] * UM_PER_UNIT
    y_um = cap['y'] * UM_PER_UNIT
    rate = (len(t) - 1) / ((t[-1] - t[0]) / 1000.0) if t[-1] > t[0] else 1000.0

    # Total (includes hand tremor if held by hand)
    x_tot = x_um - np.mean(x_um)
    y_tot = y_um - np.mean(y_um)
    r_tot = np.hypot(x_tot, y_tot)

    # High-pass electronic jitter (~>8 Hz cutoff: 125 ms window) isolates pure tablet/EMR noise
    win = max(15, int(round(rate * 0.125)))
    xh = highpass_moving_avg(x_um, win)
    yh = highpass_moving_avg(y_um, win)
    rh = np.hypot(xh, yh)

    # Spike detector: single-sample excursion > max(50 um, 5 * std) on either axis
    sx = max(float(np.std(xh)), 1.0)
    sy = max(float(np.std(yh)), 1.0)
    spikes = int(np.sum((np.abs(xh) > max(50.0, 5.0 * sx)) | (np.abs(yh) > max(50.0, 5.0 * sy))))

    # Dominant noise frequency via FFT (ignore DC..5 Hz)
    fft_freq = 0.0
    fft_amp_um = 0.0
    if len(xh) >= 256:
        n = len(xh)
        win_fn = np.hanning(n)
        spec_x = np.abs(np.fft.rfft(xh * win_fn)) * (2.0 / np.sum(win_fn))
        spec_y = np.abs(np.fft.rfft(yh * win_fn)) * (2.0 / np.sum(win_fn))
        spec = np.hypot(spec_x, spec_y)
        freqs = np.fft.rfftfreq(n, d=1.0 / rate)
        valid = freqs >= 8.0
        if np.any(valid):
            idx = int(np.argmax(spec * valid))
            fft_freq = float(freqs[idx])
            fft_amp_um = float(spec[idx])

    return {
        'total_rms_um': round(float(np.sqrt(np.mean(r_tot ** 2))), 2),
        'elec_x_rms_um': round(float(np.std(xh)), 2),
        'elec_y_rms_um': round(float(np.std(yh)), 2),
        'elec_2d_rms_um': round(float(np.sqrt(np.mean(rh ** 2))), 2),
        'elec_2d_p95_um': round(float(np.percentile(rh, 95)), 2),
        'elec_2d_p99_um': round(float(np.percentile(rh, 99)), 2),
        'elec_2d_max_um': round(float(np.max(rh)), 2),
        'x_p2p_um': round(float(np.ptp(xh)), 1),
        'y_p2p_um': round(float(np.ptp(yh)), 1),
        'spikes': spikes,
        'spikes_pct': round(spikes * 100.0 / len(xh), 3),
        'fft_peak_hz': round(fft_freq, 1),
        'fft_peak_um': round(fft_amp_um, 2),
    }


def local_quad_residual(t_ms, sig_um, half_win=7):
    """Fits a local quadratic polynomial around each point and returns the center residual.
    Captures coil-crossing steps, alternating-axis staircase, and dynamic jitter while ignoring smooth hand motion.
    """
    n = len(sig_um)
    if n < 2 * half_win + 3:
        return np.zeros(0)
    res = np.empty(n - 2 * half_win, dtype=np.float64)
    for i in range(half_win, n - half_win):
        ts = t_ms[i - half_win:i + half_win + 1] - t_ms[i]
        ys = sig_um[i - half_win:i + half_win + 1]
        # Quadratic fit at t=0 gives the intercept c0 directly via 3x3 normal equations
        t2 = ts * ts
        A = np.array([
            [len(ts), np.sum(ts), np.sum(t2)],
            [np.sum(ts), np.sum(t2), np.sum(t2 * ts)],
            [np.sum(t2), np.sum(t2 * ts), np.sum(t2 * t2)],
        ])
        b = np.array([np.sum(ys), np.sum(ts * ys), np.sum(t2 * ys)])
        try:
            c0 = np.linalg.solve(A, b)[0]
        except np.linalg.LinAlgError:
            c0 = ys[half_win]
        res[i - half_win] = ys[half_win] - c0
    return res


def analyze_drag(cap):
    t = cap['t_ms']
    x_um = cap['x'] * UM_PER_UNIT
    y_um = cap['y'] * UM_PER_UNIT

    # Only evaluate moving segments (speed > 30 mm/s = 30 um/ms over a 10-sample window)
    dt10 = t[10:] - t[:-10]
    dist10 = np.hypot(x_um[10:] - x_um[:-10], y_um[10:] - y_um[:-10])
    speed = dist10 / np.maximum(dt10, 0.1)  # um/ms == mm/s

    rx = local_quad_residual(t, x_um, half_win=7)
    ry = local_quad_residual(t, y_um, half_win=7)
    # Align speed mask to residual indices [7 .. n-8]
    m_speed = speed[2:2 + len(rx)] if len(speed) >= 2 + len(rx) else np.ones(len(rx)) * 100.0
    moving = m_speed > 30.0
    if np.sum(moving) < 50:
        moving = np.ones(len(rx), dtype=bool)

    rxm, rym = rx[moving], ry[moving]
    rm = np.hypot(rxm, rym)

    # Step-to-step velocity consistency on moving segments (detects SOF-vs-scan beat aliasing)
    step = np.hypot(np.diff(x_um), np.diff(y_um))
    dt = np.maximum(np.diff(t), 0.1)
    inst_v = step / dt  # mm/s
    # Compare instantaneous speed against 15 ms smoothed speed
    smooth_v = np.convolve(inst_v, np.ones(15) / 15.0, mode='same')
    fast = smooth_v > 50.0
    vel_cv_pct = float(np.std((inst_v[fast] - smooth_v[fast]) / smooth_v[fast]) * 100.0) if np.sum(fast) > 50 else 0.0

    # Measure total travel in mm and coils crossed (~6 mm/coil)
    travel_mm = float(np.sum(step) / 1000.0)

    return {
        'travel_mm': round(travel_mm, 1),
        'moving_samples': int(np.sum(moving)),
        'quad_x_rms_um': round(float(np.std(rxm)), 2),
        'quad_y_rms_um': round(float(np.std(rym)), 2),
        'quad_2d_rms_um': round(float(np.sqrt(np.mean(rm ** 2))), 2),
        'quad_2d_p95_um': round(float(np.percentile(rm, 95)), 2),
        'quad_2d_p99_um': round(float(np.percentile(rm, 99)), 2),
        'quad_2d_max_um': round(float(np.max(rm)), 2),
        'velocity_jitter_cv_pct': round(vel_cv_pct, 1),
    }


def print_timing(label, tm):
    print(f'\n[{label} — USB Timing & Report Cadence]')
    print(f'  Rate:         {tm["rate_hz"]:7.2f} Hz  ({tm["samples"]} reports in {tm["duration_s"]} s)')
    print(f'  Interval dt:  mean {tm["dt_mean_ms"]:.3f} ms | p50 {tm["dt_p50_ms"]:.3f} | p95 {tm["dt_p95_ms"]:.3f} | p99 {tm["dt_p99_ms"]:.3f} | max {tm["dt_max_ms"]:.3f} ms | std {tm["dt_std_us"]:.1f} us')
    drop_note = f' (every ~{tm["drop_median_spacing_reports"]} reports)' if tm["drop_median_spacing_reports"] > 0 else ''
    print(f'  Frame drops:  >1.5ms: {tm["drops_gt_1_5ms"]} ({tm["drops_gt_1_5ms_pct"]:.2f}%){drop_note} | >2.5ms: {tm["drops_gt_2_5ms"]}')
    print(f'  Axis updates: both {tm["axis_both_pct"]:4.1f}% | X-only {tm["axis_only_x_pct"]:4.1f}% | Y-only {tm["axis_only_y_pct"]:4.1f}% | same {tm["axis_neither_pct"]:4.1f}%')


def print_static(label, st):
    print(f'\n[{label} — Static Jitter (High-Pass Electronic Noise, 1 unit = 5 um)]')
    print(f'  Electronic RMS:  2D {st["elec_2d_rms_um"]:6.2f} um  (X {st["elec_x_rms_um"]:.2f} um, Y {st["elec_y_rms_um"]:.2f} um)  |  total w/ hand: {st["total_rms_um"]:.2f} um')
    print(f'  Radius dist:     p95 {st["elec_2d_p95_um"]:5.2f} um | p99 {st["elec_2d_p99_um"]:5.2f} um | max {st["elec_2d_max_um"]:5.2f} um  (p2p X {st["x_p2p_um"]:.1f}, Y {st["y_p2p_um"]:.1f} um)')
    print(f'  Spikes (>5s/50u): {st["spikes"]} ({st["spikes_pct"]:.3f}%)  |  FFT peak: {st["fft_peak_um"]:.2f} um @ {st["fft_peak_hz"]:.1f} Hz')


def print_drag(label, dg):
    print(f'\n[{label} — Dynamic Drag Smoothness & Coil-Crossing Linearity]')
    print(f'  Travel:          {dg["travel_mm"]:6.1f} mm  ({dg["moving_samples"]} moving samples)')
    print(f'  Linearity RMS:   2D {dg["quad_2d_rms_um"]:6.2f} um  (X {dg["quad_x_rms_um"]:.2f} um, Y {dg["quad_y_rms_um"]:.2f} um)')
    print(f'  Residual dist:   p95 {dg["quad_2d_p95_um"]:5.2f} um | p99 {dg["quad_2d_p99_um"]:5.2f} um | max {dg["quad_2d_max_um"]:5.2f} um')
    print(f'  Velocity jitter: {dg["velocity_jitter_cv_pct"]:5.1f}% CV (lower = less SOF/scan beat & axis staircase)')


def compare_runs(path_a, path_b):
    a = json.load(open(path_a, encoding='utf-8'))
    b = json.load(open(path_b, encoding='utf-8'))
    print(f'Comparing:\n  A: {path_a}\n  B: {path_b}\n')
    for section in ('timing_drag', 'static_touch', 'static_hover', 'drag'):
        if section not in a or section not in b:
            continue
        print(f'=== {section} ===')
        for k in a[section]:
            va, vb = a[section][k], b[section].get(k)
            if isinstance(va, (int, float)) and isinstance(vb, (int, float)):
                diff = vb - va
                pct = f' ({diff / va * 100:+.1f}%)' if va != 0 else ''
                print(f'  {k:28s}: {va:9.3f} -> {vb:9.3f}  [{diff:+.3f}{pct}]')


def run_sweep(tablet, dev, base_raw, auto=False):
    print('\n=== HARDWARE LIMIT SWEEP (RAM only, original settings restored on exit) ===')
    if not auto:
        print('Rest the pen completely still on the tablet surface (lean it against something if possible).')
        input('Press Enter to start the sweep (~25 seconds)... ')

    # (settle, burst_def, burst_max, grid_margin, freq_every)
    combos = [
        (22, 24, 25, 16, 12),   # s620.json recommended (single-axis JIT)
        (18, 18, 19,  6,  6),   # firmware defaults (single-axis JIT)
        (18, 18, 19,  4, 12),   # single-axis JIT
        (18, 18, 19,  1, 12),   # dual-axis boundary
        (17, 17, 18,  2, 12),   # dual-axis 1000Hz X+Y
        (16, 16, 17,  3, 12),   # dual-axis 1000Hz X+Y
        (15, 16, 17,  2, 12),   # dual-axis 1000Hz X+Y
        (14, 16, 17,  2, 12),   # dual-axis 1000Hz X+Y
        (14, 14, 16,  2, 12),   # dual-axis 1000Hz X+Y
        (12, 14, 16,  2, 12),
        (16, 16, 17,  3, 50),   # dual-axis 1000Hz X+Y, rare freq check
        (14, 14, 16,  2, 50),
    ]

    print(f'\n{"SET":>3s} {"BST":>3s} {"MRG":>3s} {"FRQ":>3s} | {"Rate Hz":>8s} {"Drop%":>6s} {"MaxDt":>6s} | {"2D RMS":>8s} {"P99":>7s} {"Max":>7s} {"Spk":>4s} | {"FFT peak":>13s}')
    print('-' * 92)
    results = []
    for settle, bdef, bmax, margin, fevery in combos:
        cfg = dict(base_raw, SETTLE=settle, BURST_DEF=bdef, BURST_MAX=bmax, GRID_MARGIN=margin, FREQ_EVERY=fevery)
        tablet.apply(cfg)
        time.sleep(0.12)
        cap = capture(dev, seconds=1.5, settle_s=0.1)
        if cap is None:
            print(f'{settle:3d} {bdef:3d} {margin:3d} {fevery:3d} |   NO PEN DATA')
            continue
        tm = analyze_timing(cap)
        st = analyze_static(cap)
        results.append({'params': {'SETTLE': settle, 'BURST_DEF': bdef, 'BURST_MAX': bmax, 'GRID_MARGIN': margin, 'FREQ_EVERY': fevery}, 'timing': tm, 'static': st})
        print(f'{settle:3d} {bdef:3d} {margin:3d} {fevery:3d} | {tm["rate_hz"]:8.2f} {tm["drops_gt_1_5ms_pct"]:5.2f}% {tm["dt_max_ms"]:6.2f} | '
              f'{st["elec_2d_rms_um"]:6.2f}um {st["elec_2d_p99_um"]:5.1f}um {st["elec_2d_max_um"]:5.1f}um {st["spikes"]:4d} | '
              f'{st["fft_peak_um"]:5.1f}um@{st["fft_peak_hz"]:4.0f}Hz')
    return results


def run_diag(tablet, dev, base_raw, auto=False):
    print('\n=== NOISE SOURCE ISOLATION DIAGNOSTIC (RAM only, ~15 seconds) ===')
    if not auto:
        print('Rest the pen completely still near the center of the tablet (hands off if possible).')
        input('Press Enter to run... ')

    cases = [
        ('1. Defaults (18/18/6, FRQ=6, KEYS=1)',     dict(SETTLE=18, BURST_DEF=18, BURST_MAX=19, GRID_MARGIN=6,  FREQ_EVERY=6,   KEYS_ENABLED=1, FREQ_PAUSE_US=40)),
        ('2. Keys OFF (18/18/6, FRQ=6, KEYS=0)',     dict(SETTLE=18, BURST_DEF=18, BURST_MAX=19, GRID_MARGIN=6,  FREQ_EVERY=6,   KEYS_ENABLED=0, FREQ_PAUSE_US=40)),
        ('3. Res rare (18/18/6, FRQ=100, KEYS=0)',   dict(SETTLE=18, BURST_DEF=18, BURST_MAX=19, GRID_MARGIN=6,  FREQ_EVERY=100, KEYS_ENABLED=0, FREQ_PAUSE_US=40)),
        ('4. Res long pause (18/18/6, FRQ=6, P=300)',dict(SETTLE=18, BURST_DEF=18, BURST_MAX=19, GRID_MARGIN=6,  FREQ_EVERY=6,   KEYS_ENABLED=0, FREQ_PAUSE_US=300)),
        ('5. Dual-axis (16/16/3, FRQ=100, KEYS=1)',  dict(SETTLE=16, BURST_DEF=16, BURST_MAX=17, GRID_MARGIN=3,  FREQ_EVERY=100, KEYS_ENABLED=1, FREQ_PAUSE_US=40)),
        ('6. Dual-axis (16/16/3, FRQ=100, KEYS=0)',  dict(SETTLE=16, BURST_DEF=16, BURST_MAX=17, GRID_MARGIN=3,  FREQ_EVERY=100, KEYS_ENABLED=0, FREQ_PAUSE_US=40)),
        ('7. Dual-axis (18/18/1, FRQ=100, KEYS=0)',  dict(SETTLE=18, BURST_DEF=18, BURST_MAX=19, GRID_MARGIN=1,  FREQ_EVERY=100, KEYS_ENABLED=0, FREQ_PAUSE_US=40)),
        ('8. High-SNR  (22/24/16, FRQ=100, KEYS=0)', dict(SETTLE=22, BURST_DEF=24, BURST_MAX=25, GRID_MARGIN=16, FREQ_EVERY=100, KEYS_ENABLED=0, FREQ_PAUSE_US=40)),
        ('9. High-SNR  (22/24/16, FRQ=12, KEYS=0)',  dict(SETTLE=22, BURST_DEF=24, BURST_MAX=25, GRID_MARGIN=16, FREQ_EVERY=12,  KEYS_ENABLED=0, FREQ_PAUSE_US=40)),
        ('10. High-SNR (22/24/16, FRQ=12, KEYS=1)',  dict(SETTLE=22, BURST_DEF=24, BURST_MAX=25, GRID_MARGIN=16, FREQ_EVERY=12,  KEYS_ENABLED=1, FREQ_PAUSE_US=40)),
    ]

    print(f'\n{"Case":42s} | {"Hz":>7s} {"Both%":>5s} | {"2D RMS":>8s} {"P99":>7s} {"Max":>7s} | {"FFT peak":>14s}')
    print('-' * 102)
    for label, patch in cases:
        cfg = dict(base_raw, **patch)
        tablet.apply(cfg)
        time.sleep(0.12)
        cap = capture(dev, seconds=1.3, settle_s=0.1)
        if cap is None:
            print(f'{label:42s} | NO PEN DATA')
            continue
        tm = analyze_timing(cap)
        st = analyze_static(cap)
        print(f'{label:42s} | {tm["rate_hz"]:7.2f} {tm["axis_both_pct"]:4.1f}% | '
              f'{st["elec_2d_rms_um"]:6.2f}um {st["elec_2d_p99_um"]:5.1f}um {st["elec_2d_max_um"]:5.1f}um | '
              f'{st["fft_peak_um"]:5.1f}um@{st["fft_peak_hz"]:5.1f}Hz')


def main():
    ap = argparse.ArgumentParser(description='Gaomon S620 CFW Latency & Raw-Jitter Benchmark')
    ap.add_argument('--keep-settings', action='store_true', help='do not bypass smoothing/hover filters (benchmark current settings)')
    ap.add_argument('--quick', action='store_true', help='single 3-second static + timing capture')
    ap.add_argument('--auto', action='store_true', help='non-interactive mode (no Enter prompts, for hands-off AFK runs)')
    ap.add_argument('--sweep', action='store_true', help='sweep SETTLE/BURST/GRID_MARGIN/FREQ_EVERY to find the hardware floor')
    ap.add_argument('--diag', action='store_true', help='isolate exact noise contributions of keys, resonance check, dual-axis, and settle/burst')
    ap.add_argument('--save', metavar='FILE', help='save benchmark JSON report to FILE')
    ap.add_argument('--compare', nargs=2, metavar=('A', 'B'), help='compare two saved JSON benchmark reports')
    ap.add_argument('--restore', action='store_true', help='restore settings backed up before an interrupted run')
    args = ap.parse_args()

    if args.compare:
        compare_runs(args.compare[0], args.compare[1])
        return

    tablet = TabletSettings()
    if args.restore:
        if not os.path.exists(BACKUP):
            sys.exit('No backup file found.')
        with open(BACKUP, encoding='utf-8') as f:
            tablet.apply(json.load(f))
        print('Original settings restored.')
        return

    original, _ = tablet.read()
    with open(BACKUP, 'w', encoding='utf-8') as f:
        json.dump(original, f, indent=2)

    raw_cfg = dict(
        original,
        SMOOTH_EMA=256,
        SMOOTH_MIN_W=256,
        SMOOTH_MA=1,
        HOVER_ZONE_HI=0,
        HOVER_ZONE_MID=0,
        HOVER_ZONE_LO=0,
        MAX_RATE=1000,
    )

    dev = None
    out = {'mode': 'current' if args.keep_settings else 'raw_unfiltered', 'original_settings': original}
    try:
        with HiResTimer():
            if not args.keep_settings:
                tablet.apply(raw_cfg)
                print('Filters bypassed in RAM (SMOOTH_EMA=256, SMOOTH_MA=1, HOVER_ZONE=0, MAX_RATE=1000).')
            else:
                print(f'Benchmarking current settings (SMOOTH_EMA={original["SMOOTH_EMA"]}, SMOOTH_MA={original["SMOOTH_MA"]}).')

            tablet.set_raw_mode(True)   # switch tablet to raw vendor stream (0x08 on 0xFF00, unlocked on Windows)
            dev = find_active_pen_device()

            if args.diag:
                run_diag(tablet, dev, raw_cfg if not args.keep_settings else original, auto=args.auto)
            elif args.sweep:
                out['sweep'] = run_sweep(tablet, dev, raw_cfg if not args.keep_settings else original, auto=args.auto)
            elif args.quick:
                if not args.auto:
                    input('\nHold pen STILL on the tablet, then press Enter (3 s)... ')
                cap = capture(dev, seconds=3.0)
                if cap is None:
                    sys.exit('No pen data captured.')
                out['timing_static'] = analyze_timing(cap)
                out['static_touch'] = analyze_static(cap)
                print_timing('Static Touch', out['timing_static'])
                print_static('Static Touch', out['static_touch'])
            else:
                print('\n--- STEP 1/3: Static Touch (pen resting STILL on surface) ---')
                input('Rest the pen still on the tablet (near the center), then press Enter (3 s)... ')
                cap_touch = capture(dev, seconds=3.0)
                if cap_touch is None:
                    sys.exit('No pen data captured in Step 1.')
                out['timing_touch'] = analyze_timing(cap_touch)
                out['static_touch'] = analyze_static(cap_touch)
                print_timing('Static Touch', out['timing_touch'])
                print_static('Static Touch', out['static_touch'])

                print('\n--- STEP 2/3: Static Hover (pen held STILL ~5 mm above surface) ---')
                input('Hold the pen still ~5 mm above the tablet, then press Enter (3 s)... ')
                cap_hover = capture(dev, seconds=3.0)
                if cap_hover is None:
                    sys.exit('No pen data captured in Step 2.')
                out['timing_hover'] = analyze_timing(cap_hover)
                out['static_hover'] = analyze_static(cap_hover)
                print_static('Static Hover', out['static_hover'])

                print('\n--- STEP 3/3: Dynamic Drag (smooth diagonal strokes across coils) ---')
                input('Make smooth continuous diagonal strokes across the middle of the tablet, press Enter (4 s)... ')
                cap_drag = capture(dev, seconds=4.0)
                if cap_drag is None:
                    sys.exit('No pen data captured in Step 3.')
                out['timing_drag'] = analyze_timing(cap_drag)
                out['drag'] = analyze_drag(cap_drag)
                print_timing('Dynamic Drag', out['timing_drag'])
                print_drag('Dynamic Drag', out['drag'])

            if args.save:
                with open(args.save, 'w', encoding='utf-8') as f:
                    json.dump(out, f, indent=2)
                print(f'\nSaved report to {args.save}')
    finally:
        if dev is not None:
            try:
                dev.close()
            except OSError:
                pass
        tablet.set_raw_mode(False)  # restore Windows digitizer mode (0x0A)
        if not args.keep_settings:
            try:
                tablet.apply(original)
                print('\nRestored your original tablet settings.')
            except BaseException as e:
                print(f'\nWarning: could not restore settings automatically ({e}). Run `py tools/bench.py --restore`.')
        tablet.close()


if __name__ == '__main__':
    main()
