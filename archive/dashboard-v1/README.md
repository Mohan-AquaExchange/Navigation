# Waypoint boat

Firmware for a two-motor boat that follows waypoints tapped on a map. It runs on an ESP32-WROOM-32
dev board with a BNO085 heading sensor and a NEO-M9N GPS, and serves its own web dashboard, so a
phone needs only a browser.

- Follows up to 20 waypoints, turning on the spot at the start of each leg and steering with a PID
- Drives home if it loses contact with the dashboard
- Joystick for driving by hand
- Simulated GPS for testing on a bench
- Supports a dual FSESC75100, servo-pulse ESCs, plain PWM drivers, or one motor on an HW-039

> **Warning:** the motors can start as soon as a command arrives. Take the props off or tie the boat
> down for any work on a bench.

## Status

As of 28 December 2026, the firmware is set up for a **bench test with one motor on an HW-039
driver** (`MOTOR_OUTPUT` is `MOTOR_HW039`). Change that setting before using two motors.

The navigation logic has unit tests, but the current firmware has not yet been tested on the water,
and the present wiring and motor output still need a full hardware check.

## Quick start

You need [PlatformIO](https://platformio.org/) (the VS Code extension or the `pio` command) and a
USB cable.

1. Wire the parts as shown in [Wiring](#wiring).
2. If `include/secrets.h` is missing, copy `include/secrets.example.h` to that name. Set the WiFi
   network to join, and change the access point password (at least 8 characters). Git ignores this
   file; do not share it.
3. In `include/config.h`, set `MOTOR_OUTPUT` for your motor driver:

   | Value | Hardware |
   | --- | --- |
   | `MOTOR_HW039` | One brushed motor on an HW-039, for bench tests (set now) |
   | `MOTOR_FSESC_PWM` | Dual FSESC75100, one PPM signal per side |
   | `MOTOR_FSESC` | Dual FSESC75100 over UART, with fault reports |
   | `MOTOR_ESC` | One bidirectional servo-pulse ESC per motor |
   | `MOTOR_PWM` | One PWM and direction driver per motor |

4. Build, flash and open the serial monitor (115200 baud):

   ```
   pio run -t upload -t monitor
   ```

5. Open the dashboard address printed in the monitor. `http://boat.local` also works on most phones.

The boat joins the configured network, or after 15 s starts its own (`WaypointBoat` unless changed in
`secrets.h`, at `http://192.168.4.1`). Joining your phone's hotspot is the easiest way to have both
the boat and map tiles; on the boat's own network some phones stop using mobile data.

Before the boat goes in the water, work through [Before the first launch](#before-the-first-launch).

## Wiring

| Part | Pins |
| --- | --- |
| BNO085 (I2C) | SDA 21, SCL 22, 3.3 V and GND. Tie PS0 and PS1 to GND to select I2C. RST to 33 is recommended; INT is not used. Address 0x4A or 0x4B. |
| NEO-M9N (UART) | GPS TX to 16, GPS RX to 17, 3.3 V and GND |
| Dual FSESC75100, PWM | GPIO 13 to the left side's PPM signal, GPIO 27 to the right side's PPM signal, common ground. Leave the PPM 5 V pins unconnected. |
| Dual FSESC75100, UART | ESP32 TX 25 to left side RX, ESP32 RX 26 to left side TX, common ground. CAN joins the two sides. |
| HW-039, one motor (bench test) | RPWM 23 (forward), LPWM 19 (reverse), VCC 3.3 V, common ground. R_EN and L_EN must be tied to VCC. |
| Servo-pulse ESCs | Signal: left 13, right 27 |
| Plain PWM drivers | PWM: left 13, right 27. Direction: left 25, right 26 |

Connect only one of the motor options.

Mount the BNO085 flat, chip facing up. With its Y axis towards the bow, the mounting offset is 0.

## Dashboard

Tap the map to add a waypoint.

| Control | What it does |
| --- | --- |
| START | Drives the route from the first waypoint. Needs a GPS fix, a reliable heading and a working motor driver. |
| STOP | Stops the boat. The route is kept. |
| Centre | Centres the map on the boat |
| Clear | Stops the boat and deletes the route |
| Simulate GPS / Use real GPS | Switches the GPS source, see below |
| Record log / Save log | Records a log on the phone or laptop, see below |
| Joystick | Drives by hand, see below |

It also shows the GPS, heading and mission state, and the PWM % going to each motor. In HW-039 mode
the one motor is the left motor; the right value is shown but drives nothing.

The phone's browser downloads the satellite map tiles from Esri, so they need internet. Without it,
the boat and route still appear on a plain background.

### Logs

**Record log** starts a recording; **Save log** ends it and downloads a CSV file, which opens in Excel
or Google Sheets. The browser records the telemetry it already receives, so logging adds no work for
the ESP32 and stores nothing on it.

There are about four rows a second: time, mission state, GPS, heading, motor PWM, waypoint, distance,
bearing and driver problem. Rows with text in the `event` column mark commands sent from this
dashboard, refused commands, and lost or restored connections. Joystick movement appears as state
`manual` and the motor PWM. Times come from the phone or laptop. The serial monitor's messages are
not included.

**Keep the page open and the screen on until the log is saved.** Closing or reloading the page loses
it, and nothing is recorded while the boat is out of WiFi range.

### Joystick

Drag up for forward, down for reverse, sideways to turn; release to stop. Full travel is 47 % PWM
(`kManualMax` in `navigator.h`). It needs neither GPS nor heading. Moving it during a mission ends the
mission. The motors stop if the dashboard goes silent for 0.5 s, and STOP works even while the stick
is held.

### Simulated GPS

**Simulate GPS** replaces the GPS position with a simulated one. **The motors and the BNO085 heading
stay real.** The commanded PWM drives a simulated boat along the real heading, with momentum, so the
motors need not be connected. Turn the boat or the BNO085 by hand towards each waypoint.

It starts at the last GPS position, or at `kSimLat`, `kSimLng` in `config.h` if there has been none.
The other `kSim...` values set the speed, and optional water current and GPS error (both off). The
cruise speed is a guess until it is measured on the water.

**Use real GPS** stops the boat and deletes the route. Simulation is always off after power-up.

## How it behaves

- At the start of each leg the boat turns on the spot until it faces the waypoint, for 5 s at most,
  then drives at 47 % power. It slows to 37 % within 6 m.
- A waypoint counts as reached within 3 m. The boat stops after the last one.
- Losing GPS for 2 s or heading for 0.5 s stops the motors; the mission resumes when both are back.
- If no dashboard is heard for 5 s during a mission, the boat drives home. **Locking the phone or
  switching apps can trigger this**, so keep the page open and the screen on.
- Home is where START was first accepted after power-up, or after switching the GPS source.
- Deleting a waypoint does not interrupt a return home. STOP, START, Clear or the joystick does.
- **Only `MOTOR_FSESC` detects motor faults.** In the other modes the boat cannot tell that a motor
  has failed.

## Before the first launch

**Do steps 1 and 2 with the props off.**

1. Check each motor runs forward when it should. If one is backwards, set `kLeftReversed` or
   `kRightReversed` in `config.h`.
2. Start a mission with the bow pointing left of the waypoint. The left motor must run forward and
   the right in reverse. If it is the other way round, the motors are swapped.
3. Set the heading over the serial monitor. Both values are kept through a restart:
   - `set declination <deg>`: magnetic declination at the launch site, east positive.
   - `set mount <deg>`: added to the sensor's heading. Point the bow at a known true bearing, type
     `show`, and change it by the difference.
4. Turn the boat through a few circles and tilts until `show` reports accuracy 2 or 3.
   At accuracy 0 the heading is not used: START is refused, and a running mission pauses.

`set kp|ki|kd <value>` changes the PID gains. The output is in % of full motor output per degree.

## FSESC75100 setup

Do this in VESC Tool before first use, **with the props off**:

1. Keep the factory firmware (Flipsky warns that upgrading may damage the driver), and do not
   restore default parameters. On firmware 5.3 or later, turn the phase filter off.
2. Run motor detection on each side.
3. Set motor and battery current limits to suit your motors and battery. Keep the absolute maximum
   current below 250 A.
4. **Set the command timeout to 0.5 s, with no braking on timeout, on both sides.** This is what
   stops the motors if the ESP32 or its cable fails; the boat firmware cannot do it.
5. Set up the input for the mode you use, below.
6. With a mission running on the bench, unplug the control cable and check that both motors stop.
   In PWM mode, unplug each side's signal in turn.

### PWM mode (`MOTOR_FSESC_PWM`)

The FSESC takes servo-style pulses on its PPM ports: 50 Hz, 1.0 ms full reverse, 1.5 ms stopped,
2.0 ms full forward. It does not accept ordinary duty-cycle PWM. On **both** sides, set the app to
PPM and then:

| PPM setting | Value | Why |
| --- | --- | --- |
| Control type | Duty Cycle | The type with reverse that matches the boat's -100 to +100 % |
| Pulse start / centre / end | 1.0 / 1.5 / 2.0 ms | Matches the boat firmware |
| Input deadband | 3 % | The usual 15 % would ignore the boat's gentlest turns (13 %) |
| Multiple VESCs over CAN | **Off** | Otherwise the left side also drives the right motor |
| Safe start | On | Motors stay off until they have seen a stop signal |
| Positive and negative ramping time | 0 s | The boat firmware ramps; extra ramping would delay a stop |

This mode has no feedback. If one side faults, the boat does not know: that motor stays off, the
other keeps running and the boat will probably circle until you press STOP. Stopping also holds the
motors at 0 % duty, which brakes them, rather than letting them coast.

### UART mode (`MOTOR_FSESC`)

Left side: CAN ID 1, UART control at 115200 baud. Right side: CAN ID 2. Check the two sides see each
other over CAN; if not, wire CAN between them.

START is refused until both sides answer. A fault, or no answer for 1 s, ends the mission; the
dashboard shows the reason until the next START. A mission does not restart by itself.

## Test programs

These replace the boat firmware on the ESP32. Restore it with `pio run -t upload -t monitor`.

| Program | Command | What it does |
| --- | --- | --- |
| Motor test | `pio run -e motor_test -t upload -t monitor` | HW-039 only. Sweeps 0 to 100 % to -100 % to 0, and repeats. |
| I2C scanner | `pio run -e i2c_scanner -t upload -t monitor` | Lists the I2C devices on SDA 21, SCL 22 every 3 s. The BNO085 is 0x4A or 0x4B. |

**The motor test starts by itself 3 s after power-up, reaches full power both ways and has no stop
command.** Secure the motor and keep its supply switch within reach.

The unit tests run on the PC and need gcc: `pio test -e native`.

## Troubleshooting

| Problem | Check |
| --- | --- |
| Upload fails, port busy | Close any open serial monitor |
| Wrong port chosen | Set `upload_port` in `platformio.ini` |
| No heading | Run the I2C scanner. If the BNO085 is missing, check its wiring and that PS0 and PS1 are at GND. |
| START refused, "No reliable compass heading" | Turn the boat through circles and tilts until `show` reports accuracy above 0 |
| START refused, "No GPS fix" | Move to open sky; check GPS TX goes to 16 and RX to 17. Or use Simulate GPS. |
| HW-039 motor does not move | R_EN and L_EN at VCC, motor supply on B+ and B-, common ground |
| HW-039 motor turns one way only | The RPWM or LPWM wire for the missing direction |
| Map is blank | The phone has no internet; navigation still works |

## Code

| Path | Contents |
| --- | --- |
| `include/config.h` | Pins, motor driver choice, timing and simulation settings |
| `lib/boatcore` | Navigation, PID, heading, GPS protocol and JSON commands; no hardware code |
| `src` | Tasks, sensors, motors, web server, saved settings |
| `web` | Dashboard page and Leaflet 1.9.4, compiled into the firmware |
| `tools` | Motor test and I2C scanner |
| `test` | Unit tests and boat simulation |

The dashboard page is served on port 80. Commands and telemetry are JSON over a WebSocket on port 81,
defined in `lib/boatcore/src/protocol.h`; telemetry is sent every 250 ms.
