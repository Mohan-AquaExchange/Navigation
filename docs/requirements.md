# Waypoint Boat: Requirements

Dec 23, 2026 · @Mohan Pushadapu

## Scope

The boat follows waypoints chosen on a map, using one ESP32, two sensors and two motors. It steers by driving the motors at different speeds.

*Diagram: Two sensors in, two motors out, one map to steer by (System overview · sensors, controller, motors, dashboard)*

+ Dashboard (phone or laptop browser) · Map, waypoint selection, start and stop · Connected over WiFi
+ BNO085 · Heading
+ NEO-M9N · Position, speed, course
+ ESP32 firmware (highlighted) · Web server · Waypoint navigation · Heading PID · Motor output, ESC or PWM
+ Left motor · FSESC, ESC or PWM driver
+ Right motor · FSESC, ESC or PWM driver
+ NEO-M9N → ESP32 firmware
+ BNO085 → ESP32 firmware
+ ESP32 firmware → Left motor
+ ESP32 firmware → Right motor
+ Dashboard (phone or laptop browser) ↔ ESP32 firmware
+ BNO085 — ESP32 firmware

Out of scope: RC control, manual joystick driving, anchor hold, return home on command, and battery, leak, capsize and obstacle monitoring.

## Hardware

| Part | Purpose | Connection |
| --- | --- | --- |
| ESP32 (Freenove WROVER) | Runs all firmware and hosts the dashboard |  |
| BNO085 | Heading | SPI: SCK 14, MISO 35, MOSI 27, CS 33, INT 34, RST 32 |
| u-blox NEO-M9N | Position, speed, course over ground | UART: ESP32 RX 18, TX 19 |
| Left and right motor, both reversible | Propulsion and steering | Through one of the three motor drivers below |
| Option 1: Flipsky dual FSESC75100 | Drives both motors, which must be three-phase brushless | UART: ESP32 TX 25, RX 26 and common ground to the left side; CAN from the left side to the right |
| Option 2: servo-pulse ESCs | One bidirectional ESC per motor | Signal: left GPIO 13, right GPIO 23 |
| Option 3: plain PWM drivers | One PWM and direction driver per motor | PWM: left GPIO 13, right GPIO 23. Direction: left GPIO 25, right GPIO 26 |

Three hardware facts shape the design:

- **BNO085 wiring:** Adafruit warns that its I2C does [not work well with the ESP32](https://assets.rs-online.com/v1703086866/Datasheets/69552f0124cd401718de8d1beae41e4a.pdf), so it is connected by SPI.
- **GPS accuracy:** the NEO-M9N is rated at about [2 m horizontally](https://learn.sparkfun.com/tutorials/sparkfun-gps-neo-m9n-hookup-guide/hardware-overview) and up to 25 fixes per second. An arrival radius much below 3 m would not be reliable.

* **FSESC75100 supply:** the dual driver needs a [14 to 84 V battery (4S to 20S)](https://flipsky.net/products/flipsky-dual-75100-with-aluminum-pcb-based-on-vesc-for-electric-skateboard-scooter-ebike-speed-controller) and is rated at 100 A continuous per motor, depending on mounting and cooling.

## Firmware requirements

Speeds, distances and PID gains are starting values, to be confirmed on the water.

### Sensor input

| ID | Requirement |
| --- | --- |
| SEN-1 | Read heading from the BNO085 at least 25 times per second |
| SEN-2 | Read position, speed, course over ground and fix status from the NEO-M9N at 5 Hz or faster |
| SEN-3 | Convert heading to true north using the launch site’s declination and the sensor’s mounting offset, and keep both through a restart |
| SEN-4 | Treat a GPS fix older than 2 s as lost |
| SEN-5 | While driving straight at 0.5 m/s or faster, gradually correct the BNO085 heading using GPS course over ground |

### Waypoint navigation

| ID | Requirement |
| --- | --- |
| NAV-1 | Store up to 20 waypoints and visit them in order |
| NAV-2 | Start only with a valid GPS fix, a valid heading and at least one waypoint |
| NAV-3 | Turn once to face each waypoint before driving to it, for at most 5 s |
| NAV-4 | Recalculate distance and bearing to the waypoint at least every 1.5 s |
| NAV-5 | Slow down within 6 m and count the waypoint as reached within 3 m |
| NAV-6 | Stop both motors when the last waypoint is reached, the mission is stopped or the route is cleared |
| NAV-7 | If the active waypoint is deleted, go to the next one, or stop if none remain |
| NAV-8 | Stop both motors while GPS or heading is lost, and resume when both return |
| NAV-9 | If no dashboard has been connected for 5 s during a mission, drive back to home, keep the route, and stop both motors within 3 m of home |
| NAV-10 | Set home to the boat’s position when START is first pressed after power-up |
| NAV-11 | If the dashboard reconnects during the return, keep driving home unless STOP or START is pressed |

### Heading PID

| ID | Requirement |
| --- | --- |
| PID-1 | Steer towards the waypoint bearing using the shortest-way heading error, from -180° to +180° |
| PID-2 | Start with Kp 0.45, Ki 0.02 and Kd 0.15, then tune on the water |
| PID-3 | Drive straight while the error is under 5° |
| PID-4 | Limit the integral term, and limit correction to about 17% of full output |
| PID-5 | Use one steering direction everywhere: to turn right, the left motor runs faster |
| PID-6 | Clear the PID history at the start of each leg |
| PID-7 | Run at a fixed 25 Hz, unaffected by web traffic |

### Web server

| ID | Requirement |
| --- | --- |
| WEB-1 | Serve the dashboard on port 80 and exchange live data over a WebSocket on port 81 |
| WEB-2 | Join the configured WiFi network, or start its own access point if that fails |
| WEB-3 | Send telemetry every 250 ms |
| WEB-4 | Reject invalid waypoint commands, and send the stored route back so the map shows what the boat holds |
| WEB-5 | Serve the map library from the ESP32, so the dashboard loads without internet |
| WEB-6 | Protect access with the WiFi password, including on the boat’s own access point; the dashboard has no separate login |

## Motor output requirements

Navigation must not know which motor hardware is fitted. It sends each motor a value from -100% to +100%, and the output layer converts that for the motor driver in use.

| ID | Requirement |
| --- | --- |
| MOT-1 | Accept -100% to +100% for each motor, where 0% is stopped |
| MOT-2 | Select the motor driver with one firmware setting: dual FSESC75100, servo-pulse ESC or plain PWM |
| MOT-3 | Limit every output to its safe range and allow a trim for each motor |
| MOT-4 | Hold both motors stopped from power-up until a mission starts |
| MOT-5 | Allow each motor’s direction to be reversed in settings |
| MOT-6 | Cruise at 47% output; use 37% for slow approach and as the limit when turning on the spot |
| MOT-7 | In FSESC mode, send a command to each side 25 times per second, addressing the right side by its CAN ID |
| MOT-8 | In FSESC mode, take at least 1 s to ramp from 0% to 100%; stop commands take effect at once |
| MOT-9 | In FSESC mode, have the driver itself stop its motors if commands stop arriving for 0.5 s |
| MOT-10 | In FSESC mode, end the mission and stop both motors if either side reports a fault or does not answer for 1 s, and show this on the dashboard |

|  | Dual FSESC75100 | Servo-pulse ESC | Plain PWM |
| --- | --- | --- | --- |
| Drives | Both motors from one unit | One motor per ESC | One motor per driver |
| ESP32 pins | TX and RX, shared by both motors | One signal per motor | One PWM and one direction per motor |
| Signal | VESC UART commands, 115200 baud | Servo pulse, 50 Hz | 20 kHz PWM |
| Stopped | 0 A, motor coasts | 1500 µs | 0% duty |
| Full forward | +95% duty | 1833 µs | 100% duty, direction forward |
| Full reverse | -95% duty | 1167 µs | 100% duty, direction reverse |
| At power-up | Send 0 A until both sides answer | Hold 1500 µs for at least 1.5 s to arm | Hold 0% duty |

Turning on the spot runs one motor forward and the other in reverse.

### FSESC75100 setup

The driver must be configured in VESC Tool before its first use on the boat, with the propellers removed:

1. Keep the factory firmware. Flipsky warns that [upgrading may damage the driver](https://flipsky.net/products/flipsky-dual-75100-with-aluminum-pcb-based-on-vesc-for-electric-skateboard-scooter-ebike-speed-controller). Do not restore default parameters.
2. If the firmware is 5.3 or later, turn the phase filter off.
3. Run motor detection on each side.
4. Set motor and battery current limits to suit the motors and battery, and keep the absolute maximum current below 250 A.
5. Set the left side to CAN ID 1 with UART control at 115200 baud, and the right side to CAN ID 2.
6. Confirm the two sides communicate over CAN; if they do not, wire CAN between them.
7. Set the command timeout to 0.5 s with no braking on timeout.
8. Check that each motor turns the right way, and stops when the UART cable is unplugged.

## Dashboard requirements

The dashboard is one page: a map, the waypoint list, a start/stop button and a short status line.

| ID | Requirement |
| --- | --- |
| UI-1 | Show the boat’s position and heading on a map |
| UI-2 | Add a waypoint by tapping the map |
| UI-3 | Show waypoints numbered in order, joined by a route line, with the active one highlighted |
| UI-4 | Delete one waypoint or clear them all |
| UI-5 | Start and stop the mission; STOP always stops both motors |
| UI-6 | Show connection, GPS fix, heading, speed, any motor driver fault, whether the boat is navigating, returning home or stopped, and the active waypoint and distance to it |
| UI-7 | Reconnect automatically 2 s after losing the connection |
| UI-8 | Stay usable when map tiles cannot load, showing the boat and route on a blank background |
| UI-9 | Load map tiles over the phone’s internet connection, which is available at the launch site |

## Interface

The dashboard sends the boat five JSON commands, each named in a cmd field:

| Command | Fields | Effect |
| --- | --- | --- |
| `add_wp_coords` | `lat`, `lng` | Add a waypoint to the end of the route |
| `delete_waypoint` | `idx`, from 0 | Delete one waypoint |
| `clear_waypoints` |  | Delete all waypoints and stop |
| `start_nav` |  | Start from the first waypoint |
| `stop_nav` |  | Stop the mission and both motors |

Telemetry back to the dashboard contains:

- **Position:** GPS validity, satellites, latitude, longitude, speed and course over ground
- **Heading:** true heading and whether it is valid
- **Mission:** navigating, returning home or stopped, home position, waypoint list, active waypoint, distance and bearing

* **Motor driver:** driver type and, for the FSESC75100, whether each side is answering and its fault code
