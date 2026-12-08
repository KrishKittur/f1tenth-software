#!/usr/bin/env python3
# /// script
# requires-python = ">=3.9,<3.14"   # pygame has no prebuilt wheels for 3.14 yet
# dependencies = ["pygame"]
# ///
"""Drive the f1tenth car with the arrow keys or a gamepad plugged into this laptop (talks to TeleopComms over UDP).

    uv run scripts/keyboard_drive.py            # tries 192.168.55.1 (USB), then 192.168.203.15 (Wi-Fi)
    uv run scripts/keyboard_drive.py --host 10.0.0.5

Keep the window focused:
    Up / Down       hold to drive forward / backward
    Left / Right    hold to steer; neither or both held = straight
    W / S           speed setting +/- 0.1 m/s
    A / D           steering setting +/- 0.05 rad
    Space           stop
    Esc / close     stop and quit

Gamepad (PS4 / any SDL game controller, USB or Bluetooth to this laptop):
    R2 / L2         analog throttle forward / reverse, full trigger = gamepad top speed (--max-speed)
    Left stick X    analog steering, full stick = steering setting
    D-pad up/down   gamepad top speed +/- 0.5 m/s  D-pad left/right  steering setting -/+ 0.05 rad
    Cross / Circle  stop while held
Arrow keys win while one is held. Unplugging the gamepad mid-drive stops the car.

Commands are sent at 30 Hz. The car only drives while it keeps receiving them (the app's teleop
command goes stale after 250 ms), so losing the link or closing this window stops the car.
Needs "teleop" and "vesc" enabled in the car's f1tenth_config.json.
"""
import argparse
import json
import socket
import time

import pygame

SEND_HZ = 30
LINK_TIMEOUT_S = 0.5
DEADZONE = 0.08


def open_pad():
    """First connected game controller, or None."""
    from pygame._sdl2 import controller
    controller.init()
    for i in range(controller.get_count()):
        if controller.is_controller(i):
            return controller.Controller(i)
    return None


def pad_command(pad, speed_setting, steer_setting):
    """(speed, steer) from triggers and left stick; axes are -32768..32767, triggers 0..32767."""
    def axis(a):
        v = pad.get_axis(a) / 32767.0
        return 0.0 if abs(v) < DEADZONE else max(-1.0, min(1.0, v))
    if pad.get_button(pygame.CONTROLLER_BUTTON_A) or pad.get_button(pygame.CONTROLLER_BUTTON_B):
        return 0.0, 0.0
    throttle = axis(pygame.CONTROLLER_AXIS_TRIGGERRIGHT) - axis(pygame.CONTROLLER_AXIS_TRIGGERLEFT)
    return speed_setting * throttle, -steer_setting * axis(pygame.CONTROLLER_AXIS_LEFTX)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", action="append", help="car address, tried in order (default: USB, then Wi-Fi)")
    p.add_argument("--port", type=int, default=5600)
    p.add_argument("--speed", type=float, default=0.3, help="initial speed setting, m/s")
    p.add_argument("--max-speed", type=float, default=3.0,
                   help="full-trigger speed and upper bound for the W key, m/s (the car also caps at vesc/max_speed_mps)")
    p.add_argument("--steer", type=float, default=0.3, help="steering setting, rad")
    p.add_argument("--check-pad", action="store_true", help="only print the gamepad's command, send nothing")
    a = p.parse_args()
    hosts = a.host or ["192.168.55.1", "192.168.203.15"]

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)

    pygame.init()
    screen = pygame.display.set_mode((560, 290))
    pygame.display.set_caption("f1tenth keyboard drive")
    font = pygame.font.SysFont("monospace", 18)
    clock = pygame.time.Clock()
    pad = open_pad()

    host_idx, seq = 0, 0
    speed_setting, steer_setting = a.speed, a.steer
    pad_max = a.max_speed
    last_ack, host_since = 0.0, time.time()
    running = True

    def send(speed, steer):
        nonlocal seq
        seq += 1
        msg = json.dumps({"seq": seq, "speed": speed, "steer": steer}).encode()
        try:
            sock.sendto(msg, (hosts[host_idx], a.port))
        except OSError:
            pass   # unreachable network: counts as no ack

    if a.check_pad:
        print("gamepad:", pad.name if pad else "none found")
        while pad and running:
            for event in pygame.event.get():
                running = event.type != pygame.QUIT
            print("\rspeed {:+.2f}  steer {:+.2f}   ".format(*pad_command(pad, pad_max, steer_setting)), end="")
            clock.tick(10)
        return

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.CONTROLLERDEVICEADDED and pad is None:
                pad = open_pad()
            elif event.type == pygame.CONTROLLERDEVICEREMOVED:
                pad = None   # its stale axes would keep driving
                pad = open_pad()
            elif event.type == pygame.CONTROLLERBUTTONDOWN:
                if event.button == pygame.CONTROLLER_BUTTON_DPAD_UP:
                    pad_max = min(a.max_speed, round(pad_max + 0.5, 2))
                elif event.button == pygame.CONTROLLER_BUTTON_DPAD_DOWN:
                    pad_max = max(0.5, round(pad_max - 0.5, 2))
                elif event.button == pygame.CONTROLLER_BUTTON_DPAD_RIGHT:
                    steer_setting = min(0.34, round(steer_setting + 0.05, 2))
                elif event.button == pygame.CONTROLLER_BUTTON_DPAD_LEFT:
                    steer_setting = max(0.05, round(steer_setting - 0.05, 2))
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_w:
                    speed_setting = min(a.max_speed, round(speed_setting + 0.1, 2))
                elif event.key == pygame.K_s:
                    speed_setting = max(0.1, round(speed_setting - 0.1, 2))
                elif event.key == pygame.K_d:
                    steer_setting = min(0.34, round(steer_setting + 0.05, 2))
                elif event.key == pygame.K_a:
                    steer_setting = max(0.05, round(steer_setting - 0.05, 2))

        keys = pygame.key.get_pressed()
        arrows = keys[pygame.K_UP] or keys[pygame.K_DOWN] or keys[pygame.K_LEFT] or keys[pygame.K_RIGHT]
        if pad is not None and not arrows:
            speed, steer = pad_command(pad, pad_max, steer_setting)
        else:
            speed = speed_setting * (keys[pygame.K_UP] - keys[pygame.K_DOWN])
            # only left: left, only right: right, none or both: straight
            steer = steer_setting * (keys[pygame.K_LEFT] - keys[pygame.K_RIGHT])
        if keys[pygame.K_SPACE]:
            speed = 0.0
        send(speed, steer)

        # Acks tell us the car is there; without one, try the next address
        try:
            while True:
                sock.recvfrom(256)
                last_ack = time.time()
        except (BlockingIOError, OSError):
            pass
        now = time.time()
        linked = now - last_ack < LINK_TIMEOUT_S
        if not linked and now - host_since > 1.5:
            host_idx = (host_idx + 1) % len(hosts)
            host_since = now

        screen.fill((20, 20, 20))
        lines = [
            (f"car {hosts[host_idx]}:{a.port}  " + ("LINK OK" if linked else "NO LINK"),
             (80, 220, 80) if linked else (230, 70, 70)),
            (f"speed cmd {speed:+.2f} m/s    (setting {speed_setting:.1f}, W/S)", (230, 230, 230)),
            (f"steer cmd {steer:+.2f} rad    (setting {steer_setting:.2f}, A/D)", (230, 230, 230)),
            ("keys seen: " + (" ".join(n for k, n in ((pygame.K_UP, "UP"), (pygame.K_DOWN, "DOWN"),
                                                         (pygame.K_LEFT, "LEFT"), (pygame.K_RIGHT, "RIGHT"))
                                     if keys[k]) or "-"), (230, 200, 80)),
            ("gamepad: " + (f"{pad.name}, top speed {pad_max:.1f} m/s (D-pad)" if pad else "none (plug one in any time)"),
             (150, 150, 150)),
            ("arrows/R2 L2: drive  stick: steer  space/X: stop", (150, 150, 150)),
        ]
        for i, (text, color) in enumerate(lines):
            screen.blit(font.render(text, True, color), (14, 14 + 44 * i))
        pygame.display.flip()
        clock.tick(SEND_HZ)

    for _ in range(5):          # make sure the car sees a stop before we go
        send(0.0, 0.0)
        time.sleep(0.02)
    pygame.quit()


if __name__ == "__main__":
    main()
