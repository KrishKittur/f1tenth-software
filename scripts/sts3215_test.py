"""Feetech STS3215 bus-servo test (serial SCS protocol, 1 Mbps half-duplex).
  python3 sts3215_test.py [--port /dev/ttyUSB0] scan           find servos (all IDs, common bauds)
  python3 sts3215_test.py [--port ...] [--id 1] info           position, speed, voltage, temperature
  python3 sts3215_test.py [--port ...] [--id 1] spin 1000 [3]  wheel mode, steps/s (4096 = 1 rev/s, max ~3400), seconds
  python3 sts3215_test.py [--port ...] [--id 1] pos 2048       position mode, 0..4095 = 0..360 deg
Works through a USB bus-servo adapter or the Jetson UART (/dev/ttyTHS1) wired half-duplex; the UART's own echo is skipped."""
import argparse
import sys
import time

import serial

PING, READ, WRITE = 0x01, 0x02, 0x03
MODE, TORQUE, ACC, GOAL_POS, GOAL_SPEED, LOCK = 33, 40, 41, 42, 46, 55
PRESENT_POS, PRESENT_SPEED, LOAD, VOLTAGE, TEMP = 56, 58, 60, 62, 63


class Bus:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.05)

    def _send(self, sid, instr, params=b""):
        body = bytes([sid, len(params) + 2, instr]) + bytes(params)
        pkt = b"\xff\xff" + body + bytes([~sum(body) & 0xFF])
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        self.ser.flush()
        return pkt

    def _reply(self, pkt, sid):
        buf = self.ser.read(len(pkt) + 64)
        if buf.startswith(pkt):   # half-duplex echo of our own packet
            buf = buf[len(pkt):]
        i = buf.find(b"\xff\xff" + bytes([sid]))
        if i < 0 or len(buf) < i + 5:
            return None
        n = buf[i + 3]
        frame = buf[i + 2:i + 4 + n]
        if len(frame) < n + 2 or (~sum(frame[:-1]) & 0xFF) != frame[-1]:
            return None
        return frame[2], frame[3:-1]   # error byte, data

    def ping(self, sid):
        return self._reply(self._send(sid, PING), sid) is not None

    def read(self, sid, reg, n):
        r = self._reply(self._send(sid, READ, [reg, n]), sid)
        if r is None:
            raise IOError(f"no reply from servo {sid}")
        return r[1]

    def write(self, sid, reg, data):
        r = self._reply(self._send(sid, WRITE, [reg, *data]), sid)
        if r is None:   # settings (EEPROM) writes can answer late: retry once
            r = self._reply(self._send(sid, WRITE, [reg, *data]), sid)
        if r is None:
            raise IOError(f"no reply from servo {sid}")
        if r[0]:
            print(f"  servo status error bits 0x{r[0]:02x}")

    def u16(self, sid, reg):
        d = self.read(sid, reg, 2)
        return d[0] | d[1] << 8


def signed(v):   # STS sign-magnitude, bit 15 = negative
    return -(v & 0x7FFF) if v & 0x8000 else v


def signed_load(v):   # load: bit 10 = direction, 0.1 % units
    return -(v & 0x3FF) if v & 0x400 else v & 0x3FF


def enc(v):
    m = min(abs(int(v)), 0x7FFF)
    return [m & 0xFF, (m >> 8) | (0x80 if v < 0 else 0)]


def set_mode(bus, sid, mode):
    bus.write(sid, TORQUE, [0])
    bus.write(sid, LOCK, [0])
    bus.write(sid, MODE, [mode])
    bus.write(sid, LOCK, [1])
    bus.write(sid, TORQUE, [1])


def info(bus, sid):
    pos = bus.u16(sid, PRESENT_POS)
    print(f"id {sid}: pos {pos} ({pos * 360 / 4096:.1f} deg), speed {signed(bus.u16(sid, PRESENT_SPEED))}, "
          f"load {signed_load(bus.u16(sid, LOAD)) / 10:.1f}%, {bus.read(sid, VOLTAGE, 1)[0] / 10:.1f} V, "
          f"{bus.read(sid, TEMP, 1)[0]} C, mode {bus.read(sid, MODE, 1)[0]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("cmd", choices=["scan", "info", "spin", "pos"])
    ap.add_argument("value", nargs="?", type=float)
    ap.add_argument("seconds", nargs="?", type=float, default=3.0)
    a = ap.parse_args()

    if a.cmd == "scan":
        found = False
        for baud in (1000000, 500000, 115200, 57600, 38400):
            bus = Bus(a.port, baud)
            ids = [i for i in range(254) if bus.ping(i)]
            bus.ser.close()
            print(f"{baud}: {ids or 'none'}")
            found |= bool(ids)
        sys.exit(0 if found else 1)

    bus = Bus(a.port, a.baud)
    if a.cmd == "info":
        info(bus, a.id)
    elif a.cmd == "spin":
        speed = 1000 if a.value is None else a.value
        set_mode(bus, a.id, 1)
        bus.write(a.id, ACC, [50])
        bus.write(a.id, GOAL_SPEED, enc(speed))
        try:
            t_end = time.time() + a.seconds
            while time.time() < t_end:
                info(bus, a.id)
                time.sleep(0.5)
        finally:
            bus.write(a.id, GOAL_SPEED, enc(0))
            print("stopped")
    elif a.cmd == "pos":
        set_mode(bus, a.id, 0)
        bus.write(a.id, ACC, [50])
        bus.write(a.id, GOAL_SPEED, enc(1500))
        bus.write(a.id, GOAL_POS, enc(max(0, min(4095, a.value or 2048))))
        time.sleep(1.5)
        info(bus, a.id)


if __name__ == "__main__":
    main()
