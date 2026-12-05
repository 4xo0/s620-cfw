# s620-cfw

Modified version of [arin2115/gaomon-s620-cfw](https://github.com/arin2115/gaomon-s620-cfw) for the Gaomon S620 (GD32F350), tuned for minimum latency and raw jitter without any blending filters or deadzone.

## Numbers

Tested raw (`SMOOTH_EMA=256`, `SMOOTH_MA=1`, `HOVER_ZONE_*=0`, `MAX_RATE=1000`, default `18/18/6`, `FREQ_EVERY=6`):

- 1000.00 Hz, 0% dropped frames (max interval ~1.13 ms)
- ~2.5 ms lower latency than upstream (removed the 3-sample median lag, locked scans to finish ~22 us before USB SOF)
- ~14-15 um raw 2D RMS hands-off (~8 um Y, ~12 um X), ~39-41 um max, 0 spikes
- ~0.025 mm avg / ~0.094 mm max on tabletfirmware.com/inputtest in a pen holder, 1000 Hz, 0% drops

1 LSB on the GD32F350's 12-bit ADC is already ~3 um and its own ADC noise is ~2-3 LSB, so ~8-12 um per axis at 1000 Hz / 0% drops is pretty much the physical limit of the hardware without silicon lottery. If you see 0.000x mm on an S620, that firmware has a deadzone or smoothing filter turned on.

## What was changed

- Scans are locked to the USB SOF so they finish ~22 us before each frame while the USB bus is quiet (gets rid of the ~60 Hz USB beat noise).
- Pressure/resonance checks are split across frames after the position scan so the gain switch settles across the SOF boundary without dropping frames.
- Shrunk the coil window from 6 to 5 with a quiet outer dummy burst, fixed coil-crossing and active-area edge bugs, added small coil-shift hysteresis, and replaced the 3-sample median with a zero-lag outlier gate. Setting `SETTLE=14, BURST_DEF=14, BURST_MAX=16, GRID_MARGIN=2` automatically enables 1000 Hz on both X and Y per frame.
- Tuned ADC sampling to 12 MHz / 13.5 cycles with a 4-sample trimmed mean.
- Bumped LED PWM to 18 kHz with lowest GPIO slew rate (static GPIO at 0/1000), made express key debouncing non-blocking, fixed USB EP0 FIFO/interrupt ordering, and added software reboot-to-DFU (`SCMD_BOOTLOADER`).
- Added `tools/bench.py` for raw timing/jitter/FFT benchmarks and `tools/dfu_flash.py` for CLI flashing.

## Flashing & building

- App-only flashers (`0x08004000`, keeps bootloader and saved settings): `build/app.bin`
- Full 64 KB flashers (`0x08000000`): `dist/s620.bin`
- CLI flasher (needs WinUSB on `28E9:0189` on Windows):

```
pip install pyusb libusb-package hidapi
py tools/dfu_flash.py
```

Build and benchmark:

```
pip install ziglang
py build.py

pip install hidapi numpy
py tools/bench.py
```

For DFU mode, Zadig/udev setup, web configurator, and calibration see [docs/DEVELOPER.md](docs/DEVELOPER.md) or the original [gaomon-s620-cfw](https://github.com/arin2115/gaomon-s620-cfw) repo.

## Credit & license

Based on [arin2115/gaomon-s620-cfw](https://github.com/arin2115/gaomon-s620-cfw). GPL-3.0, see [LICENSE](LICENSE). The bootloader (`bootloader/`) and stock firmware (`dist/s620_original.bin`) belong to Gaomon/Huion.
