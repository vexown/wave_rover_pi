# Robot's Raspberry Pi: setup checklist

The one place that lists what the robot's Pi needs, outside of the code in this
repo, and where each part is explained. Follow it top to bottom to set up a Pi
from scratch. When something changes on the Pi, update this file.

| | |
|---|---|
| Board | Raspberry Pi 4 Model B |
| OS | Ubuntu 24.04 LTS (64-bit), ROS 2 Jazzy |
| Host / user | `rpi4b` / `blankmcu` |
| Mounted on | the Waveshare General Driver board's 40-pin socket |

**Reaching the Pi's pins.** The Pi sits in the driver board's socket, so extra
wires go to the board's **second 40-pin header (P2)**. Its numbering is
**mirrored** compared with the Pi's own header. Pin numbers in this file are the
**Pi's** (Raspberry Pi 4 Model B datasheet, RP-008341-DS-1, Release 1.1,
§5.1.1 Figure 3), so translate them for P2.

## 1. Base software (this repo)

1. ROS 2 Jazzy: `Ubuntu_24_04_LTS_Install_ROS2_Jazzy.sh`.
2. Workspace: `ROS2_Pi/ROS2_CopyRepoToWorkspace.sh` copies `ROS2_Pi/ros2_ws` to
   `~/ros2_ws`, then build it there (`colcon build`).
3. Services: `sudo ROS2_Pi/systemd_services/SetupServices.sh`.

   | Service | Does |
   |---|---|
   | `pi_uart_bridge` | Xbox controller frames and the Pi's status line to the ESP32 (`/dev/ttyS0`). The frames come from the handheld controller over the FPV link's tunnel (UDP on `10.5.0.2:5800`, §3)|
   | `ros2_serial_nodes` | `serial_node`: text from the ESP32 to the `/uart_data` topic |
   | `ros2_imu_parser` | IMU data from `/uart_data` to `/imu/data` |
   | `ros2_gps_parser` | `gps_parser_node`: GNSS module (`/dev/ttyAMA5`) to `/gps/fix`, and its NMEA sentences by UDP to the handheld (`10.5.0.1:5801`, §4) |
   | `ros2_camera_feed` | ROS camera feed. Disabled on purpose: the camera is used by the FPV stream (§3) |

   After redeploying the workspace, restart `pi_uart_bridge` by hand so it
   loads the new script.

## 2. Boot configuration

`/boot/firmware` is **read-only** (power-cut protection, `wave_rover_wireless`
INSTALL.md §2.4). Edit it with `bootfs unlock` … `bootfs lock`, then reboot.

**`/boot/firmware/config.txt`**, the lines this robot relies on:

| Line | For |
|---|---|
| `enable_uart=1` | ESP32 link: `/dev/ttyS0` (mini UART) on GPIO14/15, pins 8/10, 921600 baud |
| `dtoverlay=uart5` | GNSS module: `/dev/ttyAMA5` on GPIO12/13, pins 32/33, 9600 baud (§4) |
| `dtparam=i2c_arm=on` | I2C on GPIO2/3, pins 3/5. On the driver board these pins are **the ESP32's I2C bus** (OLED, INA219s, IMU), so it is not a free bus for the Pi |
| `camera_auto_detect=0`, `dtoverlay=imx708` | Camera Module 3, see `wave_rover_wireless` INSTALL.md §6.2 |

Also in the file on 2026-12-05, purpose not recorded: `dtparam=spi=on` (claims
GPIO7–11, so uart4 cannot be used), `dtparam=audio=on`,
`dtoverlay=bcm2835-v4l2`, `dtoverlay=dwc2`.

**`/boot/firmware/cmdline.txt`**: no serial console on the ESP32 link. Remove
`console=serial0,115200` (or `console=ttyS0,…`), or the kernel writes its
console to the ESP32. Check:
`grep -o 'console=[^ ]*' /boot/firmware/cmdline.txt` must not list `serial0` or `ttyS0`.

**Pins in use** (Pi numbering):

| Pins | GPIO | Use |
|---|---|---|
| 2, 4 | – | 5 V from the driver board |
| 3, 5 | 2, 3 | I2C, shared with the ESP32 (see above) |
| 8, 10 | 14, 15 | ESP32 link (TX, RX) |
| 32, 33 | 12, 13 | GNSS (Pi TX, Pi RX) |
| 19, 21, 23, 24, 26 | 10, 9, 11, 8, 7 | SPI0, enabled by `dtparam=spi=on` |

## 3. FPV video and controller link (`wave_rover_wireless` repo)

The 5.8 GHz video link's radio driver, wfb-ng, the camera stream service, the
kernel package hold and the read-only boot partition (`bootfs`) are set up from
`wave_rover_wireless` INSTALL.md §2 (air side) and §6 (camera). wfb-ng also
creates the IP tunnel to the handheld (this Pi: `10.5.0.2`), which carries the
controller frames (INSTALL.md §3.6).

## 4. GNSS module

u-blox module on a GY-GPS6MV2 board, wired straight to the Pi's uart5
(GPIO12 = TXD5, GPIO13 = RXD5: datasheet §5.1.2, GPIO Alternate Functions).

The board was sold as a NEO-M8N and the module's sticker says M8N, but the
module reports itself as a **NEO-M8L** (`MOD=NEO-M8L-0`, firmware
`ADR 4.21`, protocol version 19.20) in its answer to a UBX-MON-VER poll.
ADR is u-blox's automotive dead-reckoning firmware. For plain position
output it behaves like any M8 receiver: the same NMEA sentences and the same
UBX protocol (u-blox M8 Receiver Description, UBX-13003221).

| GPS board | Pi |
|---|---|
| TX | pin 33 (GPIO13, RXD5) |
| RX | pin 32 (GPIO12, TXD5) |
| GND | GND |

Both sides use 3.3 V logic. The Pi's GPIO inputs take at most 3.3 V
(datasheet, VIH max = VDD IO = 3.3 V).

Tested 2026-12-05, both directions at 9600 baud:

- Module to Pi: NMEA sentences arrive on `/dev/ttyAMA5`.
- Pi to module: a UBX-MON-VER poll (`B5 62 0A 04 00 00 0E 34`, Receiver
  Description §32.16.13.1) is answered with the module's version.

A position fix has not been tested yet (indoors, 0 satellites).

Once, before a reboot, the module printed `More than 100 frame errors, UART RX
was disabled` every second. The module prints that message for each second
in which its receive line got more than 100 bad bytes (Receiver Description
§11.3). It has not come back since; the cause is unknown. If it returns,
check that GPIO12 is in alt4 (TXD5) and that the wire is on pin 32. Its
neighbours, pins 30 and 34, are both GND.

`gps_parser_node` (service `ros2_gps_parser`) is the only reader of
`/dev/ttyAMA5`. It:

- publishes each GGA sentence as `sensor_msgs/NavSatFix` on `/gps/fix`
  (status NO_FIX and NaN position while the module has no fix);
- forwards the GGA, RMC and GSA sentences (position, speed, course, date,
  satellites used, DOPs) with a valid checksum, unchanged, by UDP to the
  handheld over the FPV link's tunnel: `10.5.0.1:5801`. The module's other
  sentences are not sent. If a send fails it keeps reading, and logs the
  first failure and the first success after it. A tunnel without a radio
  link gives no error (UDP), so the node does not notice that;
- logs one line when the fix is acquired (GGA quality, satellites, HDOP) and
  one when it is lost.

Tested 2026-12-06:

- Indoors (no fix): `/gps/fix` reports NO_FIX, and the GGA and RMC sentences
  arrive at the handheld once a second each.
- Outdoors, with only GGA and RMC forwarded: the module got a fix a few
  minutes after the robot was taken outside (time to first fix not measured),
  and FoxtrotGPS on the handheld showed the robot's position. It showed 0
  satellites and no HDOP, which is why GSA is forwarded too.
- Not tested yet: GSA forwarding, the fix log lines, `/gps/fix` with a fix.
