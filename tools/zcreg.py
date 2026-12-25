#!/usr/bin/env python3
"""Read and write ZC030x bridge and sensor registers while the camera streams.

Uses usbfs control transfers, which need no interface claim, so the kernel
driver keeps running. Needs write access to the camera's /dev/bus/usb node.

  zcreg.py r 0x0002 0x0011        read bridge registers
  zcreg.py w 0x0002 0x04          write a bridge register
  zcreg.py sr 0x01 0x21           read sensor registers
  zcreg.py sw 0x21 0xa8           write a sensor register
"""
import ctypes, fcntl, glob, os, sys, time

USBDEVFS_CONTROL = 0xC0185500


class Ctrl(ctypes.Structure):
    _fields_ = [("rt", ctypes.c_uint8), ("req", ctypes.c_uint8),
                ("val", ctypes.c_uint16), ("idx", ctypes.c_uint16),
                ("len", ctypes.c_uint16), ("timeout", ctypes.c_uint32),
                ("data", ctypes.c_void_p)]


class Cam:
    def __init__(self, vid="046d", pid="08ad"):
        for d in glob.glob("/sys/bus/usb/devices/*/idVendor"):
            d = os.path.dirname(d)
            rd = lambda f: open(os.path.join(d, f)).read().strip()
            if rd("idVendor") == vid and rd("idProduct") == pid:
                node = "/dev/bus/usb/%03d/%03d" % (int(rd("busnum")), int(rd("devnum")))
                self.fd = os.open(node, os.O_RDWR)
                return
        sys.exit("camera not found")

    def r(self, reg):
        b = ctypes.create_string_buffer(1)
        fcntl.ioctl(self.fd, USBDEVFS_CONTROL,
                    Ctrl(0xC0, 0xA1, 1, reg, 1, 500, ctypes.addressof(b)))
        return b.raw[0]

    def w(self, reg, val):
        fcntl.ioctl(self.fd, USBDEVFS_CONTROL, Ctrl(0x40, 0xA0, val, reg, 0, 500, None))

    def sr(self, reg):
        self.w(0x92, reg)
        self.w(0x90, 0x02)
        time.sleep(0.02)
        return self.r(0x95)

    def sw(self, reg, val):
        self.w(0x92, reg)
        self.w(0x93, val)
        self.w(0x94, 0)
        self.w(0x90, 0x01)
        time.sleep(0.002)


if __name__ == "__main__":
    if len(sys.argv) < 3 or sys.argv[1] not in ("r", "w", "sr", "sw"):
        sys.exit(__doc__)
    cam, op, a = Cam(), sys.argv[1], [int(x, 0) for x in sys.argv[2:]]
    if op in ("r", "sr"):
        for reg in a:
            print("%#06x = %#04x" % (reg, getattr(cam, op)(reg)))
    else:
        getattr(cam, op)(*a)
