"""Automated CLI DFU flasher for the Gaomon S620 custom firmware.

Usage:
  py tools/dfu_flash.py                     auto-reboot into DFU (if in app mode), flash build/app.bin, verify, reboot
  py tools/dfu_flash.py path/to/app.bin     flash a specific app-only binary (at 0x08004000, max 47104 bytes)
  py tools/dfu_flash.py --no-verify         skip readback verification

Requires WinUSB on the DFU device (28E9:0189), which is already installed if Chrome WebUSB flashing works.
Needs: pip install pyusb libusb-package hidapi
"""
import argparse
import os
import struct
import sys
import time
import usb.core
import usb.util
import libusb_package

DFU_VID, DFU_PID = 0x28E9, 0x0189
APP_VID, APP_PID = 0x256C, 0x006F
USAGE_PAGE, REPORT_ID, PAYLOAD = 0xFF02, 0x30, 95
FLASH_START = 0x08000000
APP_START = 0x08004000
MAX_APP_SIZE = 0xB800  # 47104 bytes before protected settings page at 0x0800F800
PAGE_SIZE = 1024
WRITE_CHUNK = 1024
UPLOAD_CHUNK = 2048  # GD32 DFU bootloader wTransferSize for REQ_UPLOAD block addressing

REQ_DNLOAD = 1
REQ_UPLOAD = 2
REQ_GETSTATUS = 3
REQ_CLRSTATUS = 4
REQ_ABORT = 6

STATE_DFU_IDLE = 2
STATE_DN_BUSY = 4
STATE_ERROR = 10

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_BIN = os.path.join(HERE, '..', 'build', 'app.bin')


def trigger_bootloader():
    """Sends SCMD_BOOTLOADER (cmd=7, magic 0xDF 0x55) over HID report 0x30 to reboot straight into DFU."""
    import hid
    for info in hid.enumerate(APP_VID, APP_PID):
        if info.get('usage_page') == USAGE_PAGE:
            dev = hid.device()
            dev.open_path(info['path'])
            pl = bytearray(PAYLOAD)
            pl[0] = 7       # SCMD_BOOTLOADER
            pl[4] = 0xDF    # safety magic
            pl[5] = 0x55
            try:
                dev.send_feature_report(bytes([REPORT_ID]) + bytes(pl))
            except OSError:
                pass  # device may detach immediately
            try:
                dev.close()
            except OSError:
                pass
            return True
    return False


def find_dfu(timeout_s=10.0):
    end = time.time() + timeout_s
    while time.time() < end:
        dev = libusb_package.find(idVendor=DFU_VID, idProduct=DFU_PID)
        if dev is not None:
            return dev
        time.sleep(0.2)
    return None


def wait_for_app(timeout_s=10.0):
    import hid
    end = time.time() + timeout_s
    while time.time() < end:
        for info in hid.enumerate(APP_VID, APP_PID):
            if info.get('usage_page') == USAGE_PAGE:
                return True
        time.sleep(0.2)
    return False


class DfuFlasher:
    def __init__(self, dev):
        self.dev = dev
        self.iface = 0
        try:
            dev.set_configuration()
        except usb.core.USBError:
            pass
        cfg = dev.get_active_configuration()
        for intf in cfg:
            if intf.bInterfaceClass == 0xFE and intf.bInterfaceSubClass == 0x01:
                self.iface = intf.bInterfaceNumber
                break
        usb.util.claim_interface(dev, self.iface)

    def close(self):
        try:
            usb.util.release_interface(self.dev, self.iface)
        except Exception:
            pass
        try:
            usb.util.dispose_resources(self.dev)
        except Exception:
            pass

    def _out(self, req, val, data=b''):
        return self.dev.ctrl_transfer(0x21, req, val, self.iface, data, timeout=5000)

    def _in(self, req, val, length):
        return bytes(self.dev.ctrl_transfer(0xA1, req, val, self.iface, length, timeout=5000))

    def get_status(self):
        d = self._in(REQ_GETSTATUS, 0, 6)
        poll_ms = d[1] | (d[2] << 8) | (d[3] << 16)
        return d[0], poll_ms, d[4]

    def ensure_idle(self):
        for _ in range(6):
            _, poll_ms, state = self.get_status()
            if state == STATE_DFU_IDLE:
                return
            if state == STATE_ERROR:
                self._out(REQ_CLRSTATUS, 0)
            elif state == STATE_DN_BUSY:
                time.sleep(max(poll_ms, 10) / 1000.0)
            else:
                self._out(REQ_ABORT, 0)
            time.sleep(0.01)
        _, _, state = self.get_status()
        if state != STATE_DFU_IDLE:
            raise RuntimeError(f'Bootloader not idle (state {state})')

    def poll_ready(self):
        for _ in range(3000):
            status, poll_ms, state = self.get_status()
            if status != 0:
                try:
                    self._out(REQ_CLRSTATUS, 0)
                except Exception:
                    pass
                raise RuntimeError(f'Bootloader error (status={status}, state={state})')
            if state != STATE_DN_BUSY:
                return
            time.sleep(max(poll_ms, 1) / 1000.0)
        raise RuntimeError('Bootloader timeout')

    def cmd(self, opcode, addr):
        self._out(REQ_DNLOAD, 0, struct.pack('<BI', opcode, addr))
        self.poll_ready()

    def write_app(self, data):
        self.ensure_idle()
        pages = (len(data) + PAGE_SIZE - 1) // PAGE_SIZE
        print(f'Erasing {pages} pages ({pages} KB) at 0x{APP_START:08X}...', flush=True)
        for i in range(pages):
            self.cmd(0x41, APP_START + i * PAGE_SIZE)

        print(f'Writing {len(data)} bytes...', flush=True)
        for off in range(0, len(data), WRITE_CHUNK):
            chunk = data[off:off + WRITE_CHUNK]
            self.cmd(0x21, APP_START + off)
            self._out(REQ_DNLOAD, 2, chunk)
            self.poll_ready()

    def read_app(self, length):
        self.ensure_idle()
        self.cmd(0x21, APP_START)
        self._out(REQ_ABORT, 0)
        self.ensure_idle()
        out = bytearray()
        block = 2
        while len(out) < length:
            chunk = self._in(REQ_UPLOAD, block, min(UPLOAD_CHUNK, length - len(out)))
            if not chunk:
                raise RuntimeError('Empty readback chunk from bootloader')
            out.extend(chunk)
            block += 1
        try:
            self._out(REQ_ABORT, 0)
        except Exception:
            pass
        return bytes(out)

    def leave(self):
        self.ensure_idle()
        self.cmd(0x21, FLASH_START)
        try:
            self._out(REQ_DNLOAD, 0, b'')
            self.get_status()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser(description='CLI DFU flasher for Gaomon S620 CFW')
    ap.add_argument('bin', nargs='?', default=DEFAULT_BIN, help='path to app.bin (default: build/app.bin)')
    ap.add_argument('--no-verify', action='store_true', help='skip flash readback verification')
    args = ap.parse_args()

    data = open(args.bin, 'rb').read()
    if len(data) == 0x10000:
        # If passed full 64 KB image, extract app region (never touch bootloader or settings)
        data = data[0x4000:0xF800].rstrip(b'\xff')
    if len(data) > MAX_APP_SIZE:
        sys.exit(f'Binary too large: {len(data)} bytes (max {MAX_APP_SIZE})')
    sp, rst = struct.unpack_from('<II', data, 0)
    if (sp & 0x2FFE0000) != 0x20000000 or not (APP_START <= rst < APP_START + len(data)):
        sys.exit(f'Invalid app binary header: SP=0x{sp:08X} RST=0x{rst:08X}')

    t0 = time.time()
    dev = libusb_package.find(idVendor=DFU_VID, idProduct=DFU_PID)
    if dev is None:
        print('Tablet in app mode — sending SCMD_BOOTLOADER to enter DFU...', flush=True)
        if not trigger_bootloader():
            sys.exit('Tablet not found in DFU (28E9:0189) or app mode (256C:006F). Close OTD or enter DFU manually.')
        dev = find_dfu(timeout_s=10.0)
        if dev is None:
            sys.exit('Timed out waiting for DFU device (28E9:0189).')

    dfu = DfuFlasher(dev)
    try:
        dfu.write_app(data)
        if not args.no_verify:
            print('Verifying...', flush=True)
            back = dfu.read_app(len(data))
            if back != data:
                sys.exit('VERIFICATION FAILED! Tablet is still in DFU mode; retry flashing.')
            print('Verified OK.', flush=True)
        print('Rebooting into firmware...', flush=True)
        dfu.leave()
    finally:
        dfu.close()

    if wait_for_app(timeout_s=10.0):
        print(f'Done in {time.time() - t0:.1f}s — tablet is online in app mode (256C:006F).')
    else:
        print(f'Flashed in {time.time() - t0:.1f}s (waiting for OS re-enumeration).')


if __name__ == '__main__':
    main()
