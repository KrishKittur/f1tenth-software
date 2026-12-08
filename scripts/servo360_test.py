"""Spin test for a 360 (continuous rotation) servo on the camera-mount PCA9685 channel.
Run on the car:  python3 servo360_test.py [--channel 0] [--neutral 1500]
Commands:  <speed -100..100>  spin (0 = stop)   |  us <pulse>  raw pulse in microseconds
           n <pulse>  set neutral (stop) pulse  |  off  no pulses  |  q  quit (always turns PWM off)"""
import argparse
import time

from smbus2 import SMBus

MODE1, PRESCALE, LED0_ON_L = 0x00, 0xFE, 0x06
FREQ_HZ = 50


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bus", type=int, default=1)
    ap.add_argument("--address", type=lambda s: int(s, 0), default=0x41)
    ap.add_argument("--channel", type=int, default=0)
    ap.add_argument("--neutral", type=float, default=1500.0, help="pulse (us) where the servo stops")
    ap.add_argument("--span", type=float, default=500.0, help="pulse change (us) for full speed")
    args = ap.parse_args()

    bus = SMBus(args.bus)
    prescale = round(25e6 / (4096 * FREQ_HZ)) - 1
    period_us = 1e6 * (prescale + 1) * 4096 / 25e6
    bus.write_byte_data(args.address, MODE1, 0x10)           # sleep to set the prescale
    bus.write_byte_data(args.address, PRESCALE, prescale)
    bus.write_byte_data(args.address, MODE1, 0x20)           # wake, auto-increment
    time.sleep(0.01)
    bus.write_byte_data(args.address, MODE1, 0xA0)           # restart

    def pulse(us):
        off = 0 if us <= 0 else max(0, min(4095, round(us / period_us * 4096)))
        bus.write_i2c_block_data(args.address, LED0_ON_L + 4 * args.channel, [0, 0, off & 0xFF, off >> 8])
        return off

    neutral = args.neutral
    pulse(0)
    print(__doc__.split("\n", 2)[2])
    print(f"PCA9685 0x{args.address:02x} ch{args.channel} at {1e6 / period_us:.1f} Hz, neutral {neutral:.0f} us. PWM is off.")
    try:
        while True:
            cmd = input("> ").strip().split()
            if not cmd:
                continue
            if cmd[0] == "q":
                break
            if cmd[0] == "off":
                pulse(0)
                print("PWM off")
            elif cmd[0] == "us" and len(cmd) == 2:
                us = float(cmd[1])
                print(f"pulse {us:.0f} us (count {pulse(us)})")
            elif cmd[0] == "n" and len(cmd) == 2:
                neutral = float(cmd[1])
                print(f"neutral {neutral:.0f} us (count {pulse(neutral)})")
            else:
                try:
                    speed = max(-100.0, min(100.0, float(cmd[0])))
                except ValueError:
                    print("bad command")
                    continue
                us = neutral + speed / 100.0 * args.span
                print(f"speed {speed:+.0f}% -> {us:.0f} us (count {pulse(us)})")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        pulse(0)
        bus.close()
        print("PWM off, bye")


if __name__ == "__main__":
    main()
