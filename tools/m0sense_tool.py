#!/usr/bin/env python3
"""
AIreka-Tinymaix Host & Termux USB Utility for Sipeed M0sense (BL702).

Supports both standard serial ports (/dev/ttyACM0, COMx) AND direct Android Termux
USB-OTG file descriptors (`termux-usb -r -E -e "python3 tools/m0sense_tool.py ..." /dev/bus/usb/...`):

  1. upload-model  Hot-load any MaixHub / TinyMaix .tmdl binary into M0sense XIP Flash (0x70000)
  2. cmd           Send a shell command (ai_status, ai_bench, ai_mode, mic_spec, tmdl_info)
  3. record-imu    Record 6-axis IMU CSV dataset from M0sense for gesture training
  4. monitor       Interactive USB-CDC console monitor
  5. flash-uf2     Copy .uf2 firmware to mounted M0SENSE USB drive
"""
import argparse
import ctypes
import os
import shutil
import struct
import sys
import time
import zlib

LIBUSB_PATH = "/data/data/com.termux/files/usr/lib/libusb-1.0.so"
LIBUSB_OPTION_NO_DEVICE_DISCOVERY = 2


class LibusbEndpointDesc(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8), ("bDescriptorType", ctypes.c_uint8),
        ("bEndpointAddress", ctypes.c_uint8), ("bmAttributes", ctypes.c_uint8),
        ("wMaxPacketSize", ctypes.c_uint16), ("bInterval", ctypes.c_uint8),
        ("bRefresh", ctypes.c_uint8), ("bSynchAddress", ctypes.c_uint8),
        ("extra", ctypes.c_void_p), ("extra_length", ctypes.c_int),
    ]


class LibusbInterfaceDesc(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8), ("bDescriptorType", ctypes.c_uint8),
        ("bInterfaceNumber", ctypes.c_uint8), ("bAlternateSetting", ctypes.c_uint8),
        ("bNumEndpoints", ctypes.c_uint8), ("bInterfaceClass", ctypes.c_uint8),
        ("bInterfaceSubClass", ctypes.c_uint8), ("bInterfaceProtocol", ctypes.c_uint8),
        ("iInterface", ctypes.c_uint8), ("endpoint", ctypes.POINTER(LibusbEndpointDesc)),
        ("extra", ctypes.c_void_p), ("extra_length", ctypes.c_int),
    ]


class LibusbInterface(ctypes.Structure):
    _fields_ = [("altsetting", ctypes.POINTER(LibusbInterfaceDesc)), ("num_altsetting", ctypes.c_int)]


class LibusbConfigDesc(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8), ("bDescriptorType", ctypes.c_uint8),
        ("wTotalLength", ctypes.c_uint16), ("bNumInterfaces", ctypes.c_uint8),
        ("bConfigurationValue", ctypes.c_uint8), ("iConfiguration", ctypes.c_uint8),
        ("bmAttributes", ctypes.c_uint8), ("MaxPower", ctypes.c_uint8),
        ("interface", ctypes.POINTER(LibusbInterface)),
        ("extra", ctypes.c_void_p), ("extra_length", ctypes.c_int),
    ]


class TermuxCdcTransport:
    """Direct libusb CDC-ACM transport over Android TERMUX_USB_FD."""

    def __init__(self, fd: int):
        self.L = ctypes.CDLL(LIBUSB_PATH)
        self.L.libusb_set_option.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.L.libusb_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self.L.libusb_wrap_sys_device.argtypes = [ctypes.c_void_p, ctypes.c_ssize_t, ctypes.POINTER(ctypes.c_void_p)]
        self.L.libusb_get_device.argtypes = [ctypes.c_void_p]
        self.L.libusb_get_device.restype = ctypes.c_void_p
        self.L.libusb_get_active_config_descriptor.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.POINTER(LibusbConfigDesc))]
        self.L.libusb_free_config_descriptor.argtypes = [ctypes.POINTER(LibusbConfigDesc)]
        self.L.libusb_detach_kernel_driver.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.L.libusb_claim_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.L.libusb_release_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.L.libusb_control_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8,
            ctypes.c_uint16, ctypes.c_uint16, ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint,
        ]
        self.L.libusb_bulk_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_void_p,
            ctypes.c_int, ctypes.POINTER(ctypes.c_int), ctypes.c_uint,
        ]

        self.ctx = ctypes.c_void_p()
        self.L.libusb_set_option(None, LIBUSB_OPTION_NO_DEVICE_DISCOVERY)
        self.L.libusb_init(ctypes.byref(self.ctx))
        self.h = ctypes.c_void_p()
        rc = self.L.libusb_wrap_sys_device(self.ctx, ctypes.c_ssize_t(fd), ctypes.byref(self.h))
        if rc != 0:
            raise RuntimeError(f"libusb_wrap_sys_device failed: {rc}")

        dev = self.L.libusb_get_device(self.h)
        cfg_p = ctypes.POINTER(LibusbConfigDesc)()
        if self.L.libusb_get_active_config_descriptor(dev, ctypes.byref(cfg_p)) != 0:
            raise RuntimeError("Failed to read USB config descriptor")

        cfg = cfg_p.contents
        self.ctrl_if = 0
        self.data_if = 0
        self.ep_in = 0x82
        self.ep_out = 0x01
        for i in range(cfg.bNumInterfaces):
            if cfg.interface[i].num_altsetting == 0:
                continue
            alt = cfg.interface[i].altsetting[0]
            if alt.bInterfaceClass == 0x02:
                self.ctrl_if = alt.bInterfaceNumber
            for e in range(alt.bNumEndpoints):
                ep = alt.endpoint[e]
                if (ep.bmAttributes & 0x03) == 2:
                    self.data_if = alt.bInterfaceNumber
                    if ep.bEndpointAddress & 0x80:
                        self.ep_in = ep.bEndpointAddress
                    else:
                        self.ep_out = ep.bEndpointAddress
        self.L.libusb_free_config_descriptor(cfg_p)

        for intf in {self.ctrl_if, self.data_if}:
            self.L.libusb_detach_kernel_driver(self.h, intf)
            self.L.libusb_claim_interface(self.h, intf)

        # Assert CDC DTR | RTS
        self.L.libusb_control_transfer(self.h, 0x21, 0x22, 0x03, self.ctrl_if, None, 0, 500)
        self._rx_buf = (ctypes.c_uint8 * 512)()

    def write(self, data: bytes):
        off = 0
        xfer = ctypes.c_int(0)
        while off < len(data):
            chunk = data[off : off + 64]
            buf = ctypes.create_string_buffer(chunk, len(chunk))
            rc = self.L.libusb_bulk_transfer(self.h, self.ep_out, buf, len(chunk), ctypes.byref(xfer), 2000)
            if rc != 0:
                raise RuntimeError(f"USB bulk write failed: {rc}")
            off += xfer.value

    def read_available(self, timeout_ms: int = 80) -> bytes:
        xfer = ctypes.c_int(0)
        rc = self.L.libusb_bulk_transfer(self.h, self.ep_in, self._rx_buf, 512, ctypes.byref(xfer), timeout_ms)
        if rc == 0 and xfer.value > 0:
            return bytes(self._rx_buf[:xfer.value])
        return b""

    def close(self):
        for intf in {self.data_if, self.ctrl_if}:
            self.L.libusb_release_interface(self.h, intf)


class PySerialTransport:
    def __init__(self, port: str, baud: int = 2000000):
        sys.platform = "linux" if sys.platform == "android" else sys.platform
        import serial
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.08)

    def write(self, data: bytes):
        self.ser.write(data)
        self.ser.flush()

    def read_available(self, timeout_ms: int = 80) -> bytes:
        self.ser.timeout = timeout_ms / 1000.0
        return self.ser.read(1024)

    def close(self):
        self.ser.close()


def open_transport(port: str | None):
    if port:
        return PySerialTransport(port)
    fd_str = os.environ.get("TERMUX_USB_FD")
    if fd_str:
        return TermuxCdcTransport(int(fd_str))
    for cand in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0"):
        if os.path.exists(cand):
            return PySerialTransport(cand)
    raise RuntimeError("No serial port found and TERMUX_USB_FD not set")


def drain_text(tr, duration: float = 0.6, wait_for: str | None = None) -> str:
    t0 = time.time()
    acc = bytearray()
    while time.time() - t0 < duration:
        chunk = tr.read_available(60)
        if chunk:
            acc.extend(chunk)
            txt = acc.decode("utf-8", "replace")
            if wait_for and wait_for in txt:
                return txt
    return acc.decode("utf-8", "replace")


def do_upload_model(args):
    raw = open(args.model, "rb").read()
    if len(raw) < 64 or raw[:4] != b"MAIX":
        raise ValueError(f"{args.model} is not a valid TinyMaix .tmdl binary (missing 'MAIX' magic)")
    crc = zlib.crc32(raw) & 0xFFFFFFFF
    name = (args.name or os.path.splitext(os.path.basename(args.model))[0]).replace(" ", "_")[:31]
    labels = args.labels.replace(" ", "_")

    tr = open_transport(args.port)
    try:
        tr.write(b"\r\n")
        drain_text(tr, 0.2)
        cmd = f"tmdl_upload {len(raw)} 0x{crc:08x} {args.task} {name} {labels} {args.mean} {args.std}\r\n"
        print(f"[m0sense] Sending: {cmd.strip()}")
        tr.write(cmd.encode())
        resp = drain_text(tr, 3.0, wait_for="READY_BINARY")
        if "READY_BINARY" not in resp:
            raise RuntimeError(f"M0sense did not enter binary upload mode:\n{resp}")

        print(f"[m0sense] Streaming {len(raw)} bytes (CRC32=0x{crc:08x})...")
        t0 = time.time()
        tr.write(raw)
        done_txt = drain_text(tr, 4.0, wait_for="XIP Flash")
        print(done_txt.strip())
        print(f"[m0sense] Completed in {time.time()-t0:.2f}s")
    finally:
        tr.close()


def do_cmd(args):
    tr = open_transport(args.port)
    try:
        tr.write((args.command + "\r\n").encode())
        print(drain_text(tr, args.wait))
    finally:
        tr.close()


def do_record_imu(args):
    tr = open_transport(args.port)
    try:
        tr.write(f"imu_read {args.samples}\r\n".encode())
        txt = drain_text(tr, max(2.0, args.samples * 0.03 + 1.5))
        lines = [ln.strip() for ln in txt.splitlines() if "," in ln and (ln[0].isdigit() or ln.startswith("t_ms"))]
        with open(args.output, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        print(f"[m0sense] Saved {max(0, len(lines)-1)} IMU samples to {args.output}")
    finally:
        tr.close()


def do_monitor(args):
    tr = open_transport(args.port)
    print("[m0sense] Monitoring USB-CDC (Ctrl+C to exit)...")
    try:
        tr.write(b"ai_status\r\n")
        while True:
            chunk = tr.read_available(100)
            if chunk:
                sys.stdout.write(chunk.decode("utf-8", "replace"))
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        tr.close()


def do_flash_uf2(args):
    candidates = [args.mount] if args.mount else [
        "/mnt/M0SENSE", "/media/M0SENSE", f"/media/{os.environ.get('USER','')}/M0SENSE",
        "/Volumes/M0SENSE",
    ]
    for c in candidates:
        if c and os.path.isdir(c):
            dst = os.path.join(c, os.path.basename(args.uf2))
            shutil.copyfile(args.uf2, dst)
            print(f"[m0sense] Flashed {args.uf2} -> {dst} (M0sense will auto-reboot)")
            return
    raise RuntimeError("M0SENSE UF2 mass-storage mount not found (hold BOOT, tap RESET, or specify --mount)")


def main():
    ap = argparse.ArgumentParser(description="AIreka-Tinymaix M0sense USB & Model Tool")
    ap.add_argument("--port", help="Serial device (e.g. /dev/ttyACM0); omit to auto-use TERMUX_USB_FD")
    sub = ap.add_subparsers(dest="sub", required=True)

    p_up = sub.add_parser("upload-model", help="Hot-upload a MaixHub .tmdl model to M0sense XIP Flash")
    p_up.add_argument("model", help="Path to .tmdl model file")
    p_up.add_argument("--name", default="", help="Short display name")
    p_up.add_argument("--labels", default="class0,class1", help="Comma-separated class labels")
    p_up.add_argument("--task", choices=["cls", "fomo"], default="cls", help="MaixHub task type")
    p_up.add_argument("--mean", type=float, default=128.0, help="Preprocess mean (from MaixHub report.json)")
    p_up.add_argument("--std", type=float, default=1.0, help="Preprocess std (from MaixHub report.json)")
    p_up.set_defaults(fn=do_upload_model)

    p_cmd = sub.add_parser("cmd", help="Run a USB-CDC shell command on M0sense")
    p_cmd.add_argument("command", help="Command string, e.g. 'ai_bench' or 'ai_status'")
    p_cmd.add_argument("--wait", type=float, default=1.5, help="Response listen duration (s)")
    p_cmd.set_defaults(fn=do_cmd)

    p_imu = sub.add_parser("record-imu", help="Capture 6-axis IMU CSV dataset from M0sense")
    p_imu.add_argument("output", help="Output CSV path")
    p_imu.add_argument("--samples", type=int, default=150, help="Number of 50Hz samples (1..500)")
    p_imu.set_defaults(fn=do_record_imu)

    p_mon = sub.add_parser("monitor", help="Monitor live USB-CDC output")
    p_mon.set_defaults(fn=do_monitor)

    p_uf2 = sub.add_parser("flash-uf2", help="Copy .uf2 image onto mounted M0SENSE UF2 drive")
    p_uf2.add_argument("uf2", help="Path to .uf2 firmware")
    p_uf2.add_argument("--mount", default="", help="Mount path of M0SENSE drive")
    p_uf2.set_defaults(fn=do_flash_uf2)

    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
