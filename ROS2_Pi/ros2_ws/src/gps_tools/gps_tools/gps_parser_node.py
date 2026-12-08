#!/usr/bin/env python3
"""
GPS node: reads the u-blox NEO-M8L on /dev/ttyAMA5 (PI_SETUP.md §4) and
  1. publishes the position from each GGA sentence as sensor_msgs/NavSatFix on /gps/fix,
  2. forwards the GGA, RMC, GSA and GSV lines with a valid checksum, unchanged, by
     UDP to the handheld over the wfb-ng tunnel (GS_ADDR, GS_PORT),
  3. logs when the fix is acquired or lost (once per change).

Sources cited below:
  [RD]  u-blox 8 / u-blox M8 Receiver Description, UBX-13003221, R28 (30 January 2023)
  [MSG] sensor_msgs/msg/NavSatFix.msg and NavSatStatus.msg, ROS 2 Jazzy
"""
import math
import socket

import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

# Module's UART: uart5 on GPIO12/13 (PI_SETUP.md §4).
SERIAL_DEVICE = '/dev/ttyAMA5'
# Measured: the module talks at 9600 baud (tested 2026-12-05, PI_SETUP.md §4).
SERIAL_BAUD = 9600
# Pragmatic: readline() gives up after 2 s so a silent module is noticed and
# rclpy.ok() is checked at least that often on shutdown.
SERIAL_TIMEOUT_S = 2.0

# The handheld's (ground station's) address on the wfb-ng tunnel
# (wave_rover_wireless ARCHITECTURE.md §4, radio_port 32 table row).
GS_ADDR = '10.5.0.1'
# Pragmatic choice: the next free port after the controller frames (UDP 5800, GS -> robot).
GS_PORT = 5801

# GGA field indices [RD] §31.2.4.1, "Message Structure" table (field 0 is the message ID).
GGA_LAT, GGA_NS, GGA_LON, GGA_EW, GGA_QUALITY, GGA_NUMSV, GGA_HDOP, GGA_ALT, GGA_SEP = \
    2, 3, 4, 5, 6, 7, 8, 9, 11
# Sentences sent to the handheld for its map. GGA: position, fix quality, altitude
# ([RD] §31.2.4.1). RMC: speed and course over ground, and the date, which GGA lacks
# ([RD] §31.2.14.1). GSA: fix type, DOPs and which satellites are used ([RD] §31.2.11.1).
# GSV: satellites in view, 4 per line ([RD] §31.2.13.1). gpsd 3.22 sends its clients
# no satellite report (SKY: satellite count, HDOP) without GSV, and marks the used ones
# from GSA (checked by feeding a gpsd 3.22 made-up NMEA with and without GSV).
# With several GNSS in use the module sends one GSA, and one set of GSV, per GNSS
# for each fix ([RD] §31.1.7, §31.2.13.1).
# The module's other sentences are not sent: nothing uses them.
FORWARDED_SENTENCES = ('GGA', 'RMC', 'GSA', 'GSV')

# Quality 0 = no fix [RD] §31.1.6, Position fix flags, note (2).
GGA_QUALITY_NO_FIX = 0


def nmea_checksum_ok(line):
    """True if line is '$<body>*<2 hex digits>' and the XOR of the body bytes
    equals those digits (NMEA 0183 checksum; checked against the GGA example
    in [RD] §31.2.4.1, which gives 5B)."""
    if not line.startswith('$') or len(line) < 4 or line[-3] != '*':
        return False
    calc = 0
    for b in line[1:-3].encode('ascii', errors='replace'):
        calc ^= b
    try:
        return calc == int(line[-2:], 16)
    except ValueError:
        return False


def nmea_degrees(value, hemisphere):
    """'ddmm.mmmmm' / 'dddmm.mmmmm' + N/S/E/W to signed decimal degrees
    ([RD] §31.1.5, Latitude and longitude format)."""
    dot = value.index('.')
    degrees = float(value[:dot - 2]) + float(value[dot - 2:]) / 60.0
    return -degrees if hemisphere in ('S', 'W') else degrees


class GpsParserNode(Node):
    def __init__(self):
        super().__init__('gps_parser_node')
        self.publisher_ = self.create_publisher(NavSatFix, '/gps/fix', 10)
        # Opening fails with an exception if the port is missing; systemd restarts the service.
        self.serial = serial.Serial(SERIAL_DEVICE, SERIAL_BAUD, timeout=SERIAL_TIMEOUT_S)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Log state changes only, not every line, so the journal is not flooded at 1 line per sentence.
        self.udp_ok = True
        self.serial_silent = False
        # Fix state of the last GGA: None until the first one, then True/False.
        self.has_fix = None
        self.get_logger().info(
            f'Reading {SERIAL_DEVICE} at {SERIAL_BAUD} baud, forwarding {"/".join(FORWARDED_SENTENCES)} to {GS_ADDR}:{GS_PORT}')

    def run(self):
        while rclpy.ok():
            raw = self.serial.readline()
            if not raw:
                if not self.serial_silent:
                    self.get_logger().warn(f'No data from {SERIAL_DEVICE} for {SERIAL_TIMEOUT_S} s')
                    self.serial_silent = True
                continue
            if self.serial_silent:
                self.get_logger().info(f'Data from {SERIAL_DEVICE} again')
                self.serial_silent = False

            line = raw.decode('ascii', errors='replace').strip()
            if not nmea_checksum_ok(line):
                # Expected now and then: a line cut in half at start-up, or UBX binary answers.
                continue
            # Sentence type: '$' + 2-letter talker ID + type ([RD] §31.2.4.1, field 0).
            sentence = line[3:6]
            if sentence in FORWARDED_SENTENCES:
                self.forward(raw)
            if sentence == 'GGA':
                self.publish_fix(line)

    def forward(self, raw):
        try:
            self.udp.sendto(raw, (GS_ADDR, GS_PORT))
        except OSError as e:
            # e.g. no route to GS_ADDR. Keep reading the module so /gps/fix carries on.
            # A tunnel without a link does not land here: UDP sends succeed whether
            # or not anything receives them.
            if self.udp_ok:
                self.get_logger().warn(f'UDP to {GS_ADDR}:{GS_PORT} failed: {e}')
                self.udp_ok = False
            return
        if not self.udp_ok:
            self.get_logger().info(f'UDP to {GS_ADDR}:{GS_PORT} works again')
            self.udp_ok = True

    def publish_fix(self, line):
        f = line[:-3].split(',')
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gps_link'
        # GGA comes from the multi-GNSS solution and does not say which systems
        # were used ([RD] §31.2.4.1, Comment), so the service is unknown.
        msg.status.service = NavSatStatus.SERVICE_UNKNOWN
        # Only HDOP is available, not the variances [MSG].
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        try:
            quality = int(f[GGA_QUALITY])
        except (IndexError, ValueError):
            quality = GGA_QUALITY_NO_FIX
        if quality == GGA_QUALITY_NO_FIX:
            # Without a fix the module leaves the position fields empty ([RD] §31.1.8).
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.latitude = msg.longitude = msg.altitude = math.nan
        else:
            try:
                msg.latitude = nmea_degrees(f[GGA_LAT], f[GGA_NS])
                msg.longitude = nmea_degrees(f[GGA_LON], f[GGA_EW])
                # GGA alt is above mean sea level; NavSatFix wants it above the WGS 84
                # ellipsoid [MSG]: add the geoid separation ([RD] §31.2.4.1, fields 9 and 11).
                msg.altitude = float(f[GGA_ALT]) + float(f[GGA_SEP])
            except (IndexError, ValueError) as e:
                self.get_logger().error(f'Bad GGA sentence {line!r}: {e}')
                return
            # Any other quality (1, 2, 4, 5, 6) is some kind of fix ([RD] §31.1.6, note (2)).
            msg.status.status = NavSatStatus.STATUS_FIX
        self.log_fix_change(quality, f)
        self.publisher_.publish(msg)

    def log_fix_change(self, quality, f):
        """One journal line when the fix state changes, not one per sentence."""
        has_fix = quality != GGA_QUALITY_NO_FIX
        if has_fix == self.has_fix:
            return
        if has_fix:
            # Fields 7 and 8 exist: publish_fix() read field 11 before calling this.
            self.get_logger().info(
                f'Fix acquired: GGA quality {quality}, {f[GGA_NUMSV]} satellites, HDOP {f[GGA_HDOP]}')
        elif self.has_fix is None:
            self.get_logger().info('No fix yet')
        else:
            self.get_logger().warn('Fix lost')
        self.has_fix = has_fix


def main(args=None):
    rclpy.init(args=args)
    node = GpsParserNode()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
