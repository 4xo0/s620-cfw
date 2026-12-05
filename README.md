# s620-cfw

Fork of [arin2115/gaomon-s620-cfw](https://github.com/arin2115/gaomon-s620-cfw) tuned for the lowest possible latency and raw unfiltered jitter on the Gaomon S620 (GD32F350).

## Performance (raw, no blending filters)

Measured on real hardware with `SMOOTH_EMA=256`, `SMOOTH_MA=1`, `HOVER_ZONE_*=0`, `MAX_RATE=1000` (default `SETTLE=18`, `BURST_DEF=18`, `GRID_MARGIN=6`, `FREQ_EVERY=6`):

- **Report rate:** `1000.00 Hz` (`0.00%` dropped frames, `max dt ~1.13 ms`)
- **Latency:** `0.0 ms` despiker lag (replaced the upstream 3-sample median `+2.0 ms` delay with a zero-lag outlier gate) + `~22 µs` scan-to-USB sample age (SOF-locked JIT scanning instead of free-running)
- **Raw jitter (hands-off):** `~14–15 µm` 2D RMS (`~8 µm` Y / `~12 µm` X), `~32–35 µm` P99, `~39–41 µm` max, `0` spikes, flat `~5 µm` FFT floor
- **tabletfirmware.com/inputtest (in pen holder):** `1000 Hz`, `0%` drops, `~0.025 mm` avg / `~0.094 mm` max, clean circular distribution

On the S620's 12-bit GD32F350 ADC, 1 LSB is already `~3 µm`, and the SAR ADC's own thermal/quantization noise is `~2–3 LSB`. At `8–12 µm` per axis and `1000.00 Hz / 0.00%` drops with zero smoothing or deadzone, this is basically the physical floor of the hardware — no silicon lottery needed. (Any test showing `0.000x mm` on this chip is using a deadzone or smoothing filter, not raw output.)

## What changed from upstream

- **SOF-locked JIT frame scheduler (`src/main.c`):** scans finish ~22 µs before each 1 ms USB SOF while the USB bus is quiet, killing the ~60 Hz USB-vs-EMR beat wave and frame-pacing jitter.
- **Post-scan split resonance check (`src/pentrack.c`):** splits the 3 pressure frequencies across frames after the position scan so `PB_GAIN` settles across the SOF boundary without dropping USB frames.
- **5-coil adaptive window + zero-lag spike gate (`src/pentrack.c`):** cuts 6 coils to 5 with a quiet outer dummy burst, fixes `+1` coil-crossing `ext` and active-area edge clamping, adds `+24` coil-shift hysteresis, and unlocks automatic 1000 Hz dual-axis (both X & Y per frame) if you set `SETTLE=14, BURST_DEF=14, BURST_MAX=16, GRID_MARGIN=2`.
- **12 MHz / 13.5-cycle 4-sample trimmed-mean ADC (`src/emr.c`):** tuned on live hardware to sit right on the envelope peak; fixed grid calibration and TX mux order.
- **Noise & USB fixes (`src/main.c`, `src/keys.c`, `src/usb.c`, `src/settings.c`):** 18 kHz low-slew LED PWM (static GPIO at 0/1000), non-blocking 2-poll key debounce (removes 200 µs key-hold stall), hardened EP0 FIFO/interrupt ordering, and RAM-resident `SCMD_BOOTLOADER` for software DFU reboot.
- **Tools (`tools/`):** `tools/bench.py` (raw timing/jitter/FFT/sweep benchmark) and `tools/dfu_flash.py` (CLI auto-DFU flasher).

## Flashing

- **App-only flashers** (starting at `0x08004000`, preserves bootloader + saved settings): flash `build/app.bin`
- **Full 64 KB flashers** (starting at `0x08000000`): flash `dist/s620.bin`
- **CLI flasher** (Windows with WinUSB on `28E9:0189`, or Linux with udev rule):
  ```bash
  pip install pyusb libusb-package hidapi
  py tools/dfu_flash.py
  ```

For DFU entry instructions, Zadig/udev setup, web configurator, and calibration (`tools/pressure_cal.py`), see [docs/DEVELOPER.md](docs/DEVELOPER.md) or the upstream [gaomon-s620-cfw](https://github.com/arin2115/gaomon-s620-cfw) README.

## Building & benchmarking

```bash
pip install ziglang
py build.py                  # builds build/app.bin and dist/s620.bin

pip install hidapi numpy
py tools/bench.py            # close OpenTabletDriver first
```

## Credits & license

Original firmware, bootloader documentation, web tool, and calibration script by [arin2115/gaomon-s620-cfw](https://github.com/arin2115/gaomon-s620-cfw).

Licensed under **GPL-3.0** — see [LICENSE](LICENSE). The resident bootloader (`bootloader/`) and stock firmware image (`dist/s620_original.bin`) belong to Gaomon/Huion and are not covered by the GPL.
