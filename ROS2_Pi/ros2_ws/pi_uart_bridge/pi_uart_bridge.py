#!/usr/bin/env python3
"""
Raspberry Pi to ESP32 UART bridge.

The only process that writes to the UART going to the wave_rover_driver board. It sends:
 - Xbox controller frames, while the ground station sends them:  S|LX:0|LY:0|...|E\n
 - a status line, once per second, always:                        $PI,<uptime_s>,<flags>*<checksum>\n
 - a draw request line, for each draw request that arrives:       $DRAW,<seq>,<glyph>*<checksum>\n

The Xbox controller is connected to the ground station (the handheld Raspberry Pi 5), not to
this Pi. The ground station sends each frame as one UDP packet over the wfb-ng IP tunnel, every
20 ms (wave_rover_wireless repo, control/controller_tx.py). This bridge passes the newest frame
on to the ESP32 unchanged, every 10 ms, and stops when frames stop arriving.

Draw requests come from the ground station (wave_rover_wireless repo), on the same UDP port.
Each one asks the RoArm-M3 arm to draw a glyph in the air. Every copy that arrives is passed on at
once; the ground station repeats each request so a lost packet does not lose it, and the driver
board acts on each <seq> once (wave_rover_driver repo).
"""

import re
import select
import socket
import subprocess
import sys
import threading
import time
from periphery import Serial

# --- Configuration ---
UART_PORT = "/dev/ttyS0"  # Serial Port (UART) connected to the ESP32 when the RPi is inserted onto the waverover top-controller pin header. Allows comms between the two.
BAUD_RATE = 921600

# Frames from the ground station. Listening on the tunnel address only, so nothing on another
# network (e.g. the home WiFi) can send driving commands. The port is chosen by us and must
# match controller_tx.py.
LISTEN_ADDR = ("10.5.0.2", 5800)  # robot end of the wfb-ng tunnel (drone-wfb)

# Draw request from the ground station: D|<seq>|<glyph>|E\n
#   seq    request number, decimal (the same in every copy of one request)
#   glyph  one printable ASCII character, e.g. a digit
# Up to 9 digits, so the number fits the driver board's unsigned int.
DRAW_REQUEST = re.compile(rb"D\|(\d{1,9})\|([!-~])\|E\n")

# How often the newest frame is passed on to the ESP32. 10 ms, faster than frames arrive (20 ms),
# so a lost tunnel packet does not leave a gap: the motor controller stops its motors after
# 100 ms without a command (MOTOR_WATCHDOG_TIMEOUT_MS, wave_rover_motor_driver repo).
SEND_INTERVAL = 0.01  # s

# Stop passing a frame on when it is older than this. Measured 2026-12-05 (wave_rover_wireless
# SETUP_LOG.md): while the robot sends video, ~21% of tunnel packets towards it are lost, at most
# 3 in a row; at 50 Hz the longest gap was 80 ms. 300 ms is a pragmatic margin over that: the
# robot stops at most ~0.3 s after the controller, the ground station or the radio link goes away.
FRAME_TIMEOUT = 0.3  # s

# Sent once when frames stop, so the ESP32 sees centred sticks and released buttons.
NEUTRAL_FRAME = ("S|LX:0|LY:0|RX:0|RY:0|LT:0|RT:0|DPX:0|DPY:0|A:0|B:0|X:0|Y:0"
                 "|LB:0|RB:0|BACK:0|START:0|GUIDE:0|E\n").encode()

# Status line, shown by the wave_rover_driver board in the Raspberry Pi row of its STATUS panel.
# The driver board shows the Pi as offline after 3 s without one.
#
# Format: $PI,<uptime_s>,<flags>*<checksum>\n
#   uptime_s  seconds since the Pi booted, decimal
#   flags     sum of the STATUS_FLAG_ values below, decimal
#   checksum  XOR of all characters between '$' and '*', two uppercase hex digits
#
# The flag values must match ROBOT_PI_FLAG_ in robot_status.h of the wave_rover_driver repo.
STATUS_INTERVAL = 1.0  # seconds
STATUS_FLAG_CONTROLLER_ACTIVE = 0x01  # Controller frames are being sent (a frame arrived within FRAME_TIMEOUT)
# ros2_camera_feed.service is not in the list: it is disabled on purpose.
STATUS_SERVICES = [  # (systemd unit, flag set when the unit is active)
    ("ros2_serial_nodes.service", 0x04),
    ("ros2_imu_parser.service",   0x08),
    ("ros2_gps_parser.service",   0x10),
]

# The main thread sends controller frames and the status thread sends status lines.
# Each one is written while holding this lock, so they can't get mixed on the wire.
uart_write_lock = threading.Lock()

# Set by the main thread, read by the status thread
controller_active = False


def uart_send(uart, data):
    """Write bytes to the ESP32, never in the middle of a status line."""
    try:
        with uart_write_lock:
            uart.write(data)
    except Exception as e:
        print(f"Error writing to serial: {e}", flush=True)


def build_status_line():
    """
    Build the status line: Pi uptime, whether a controller is active and which services run.
    """
    with open('/proc/uptime') as uptime_file:
        uptime_s = int(float(uptime_file.read().split()[0]))

    flags = STATUS_FLAG_CONTROLLER_ACTIVE if controller_active else 0

    # systemctl prints one state per unit, in the order the units were given.
    # Its exit code is not checked: it is non-zero whenever any unit is not active.
    units = [unit for unit, _ in STATUS_SERVICES]
    result = subprocess.run(["systemctl", "is-active"] + units,
                            capture_output=True, text=True, timeout=2)
    states = result.stdout.split()
    if len(states) != len(units):
        raise RuntimeError(f"systemctl is-active returned {len(states)} states for {len(units)} units")
    for (_, flag), state in zip(STATUS_SERVICES, states):
        if state == "active":
            flags |= flag

    payload = f"PI,{uptime_s},{flags}"
    checksum = 0
    for character in payload:
        checksum ^= ord(character)
    return f"${payload}*{checksum:02X}\n"


def status_task(uart):
    """
    Thread: send the status line once per second, whatever the controller is doing.
    """
    last_error = None

    while True:
        try:
            status_line = build_status_line()
            with uart_write_lock:
                uart.write(status_line.encode('utf-8'))
            error = None
        except Exception as e:
            error = str(e)

        # Print only when the result changes, not once per second
        if error != last_error:
            if error is not None:
                print(f"Status line not sent: {error}", flush=True)
            else:
                print("Status line is being sent again", flush=True)
            last_error = error

        time.sleep(STATUS_INTERVAL)


def build_draw_line(seq, glyph):
    """
    Build the draw request line for the driver board: $DRAW,<seq>,<glyph>*<checksum>\n,
    checksum as in the status line (XOR of all characters between '$' and '*', two hex digits).
    """
    payload = f"DRAW,{seq},{glyph}"
    checksum = 0
    for character in payload:
        checksum ^= ord(character)
    return f"${payload}*{checksum:02X}\n"


def open_listen_socket():
    """
    Open the UDP socket on the tunnel address. Waits until that works: at boot the tunnel
    interface (drone-wfb, created by wifibroadcast@drone) may not have its address yet.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    last_error = None
    while True:
        try:
            sock.bind(LISTEN_ADDR)
            print(f"Listening for controller frames and draw requests on {LISTEN_ADDR[0]}:{LISTEN_ADDR[1]}", flush=True)
            return sock
        except OSError as e:
            if str(e) != last_error:
                print(f"Cannot listen on {LISTEN_ADDR[0]}:{LISTEN_ADDR[1]} yet ({e}), retrying", flush=True)
                last_error = str(e)
            time.sleep(2)


def main():
    """
    1. Open the UART to the ESP32 and start the status line.
    2. Receive controller frames from the ground station.
    3. Every SEND_INTERVAL, pass the newest frame on to the ESP32, as long as it is not older
       than FRAME_TIMEOUT. When frames stop, send one neutral frame and then nothing.
    4. Pass each draw request on to the ESP32 as soon as it arrives.
    """
    global controller_active

    print("Starting Pi UART Bridge...", flush=True)

    try:
        serial_port = Serial(UART_PORT, BAUD_RATE)
        print(f"Successfully opened serial port {UART_PORT} at {BAUD_RATE} baud.", flush=True)
    except Exception as e:
        print(f"Could not open serial port {UART_PORT}: {e}", flush=True)
        sys.exit(1)

    # Status line thread. A daemon thread, so it ends when the main thread does.
    threading.Thread(target=status_task, args=(serial_port,), daemon=True).start()
    print(f"Status line started (every {STATUS_INTERVAL} s)", flush=True)

    sock = open_listen_socket()
    frame = None            # newest valid frame from the ground station
    frame_time = 0.0        # time.monotonic() when it arrived
    next_send = time.monotonic()
    last_draw_seq = None    # <seq> of the last draw request printed, so each is printed once

    while True:
        ready, _, _ = select.select([sock], [], [], max(0.0, next_send - time.monotonic()))
        if ready:
            data, _ = sock.recvfrom(256)
            # Only frames of the known shape are passed on; anything else is ignored.
            if data.startswith(b"S|") and data.endswith(b"|E\n"):
                frame, frame_time = data, time.monotonic()
                if not controller_active:
                    print("Controller frames arriving", flush=True)
                    controller_active = True
            else:
                draw = DRAW_REQUEST.fullmatch(data)
                if draw:
                    seq, glyph = int(draw.group(1)), draw.group(2).decode()
                    uart_send(serial_port, build_draw_line(seq, glyph).encode())
                    if seq != last_draw_seq:
                        print(f"Draw request {seq}: glyph '{glyph}' passed on", flush=True)
                        last_draw_seq = seq
            continue

        next_send += SEND_INTERVAL
        if next_send < time.monotonic():  # fell behind (e.g. the Pi was busy): don't send a burst
            next_send = time.monotonic()

        if controller_active:
            if time.monotonic() - frame_time <= FRAME_TIMEOUT:
                uart_send(serial_port, frame)
            else:
                uart_send(serial_port, NEUTRAL_FRAME)
                controller_active = False
                print(f"No controller frame for {FRAME_TIMEOUT} s: sent neutral, stopped sending", flush=True)


if __name__ == "__main__":
    main()
