# Waypoint boat

Firmware for a two-motor boat that follows waypoints tapped on a map. It runs on an ESP32-WROOM-32
dev board with a BNO085 heading sensor and a NEO-M9N GPS, and serves its own web dashboard, so a
phone needs only a browser.

- Follows up to 150 waypoints, or covers a pond in parallel passes
- Holds position, returns home, and drives home if it loses contact with the dashboard
- Joystick for driving by hand
- Simulated GPS for testing on a bench, and logs saved as CSV
- Supports a dual FSESC75100, servo-pulse ESCs, plain PWM drivers, or one motor on an HW-039

> **Warning:** the motors can start as soon as a command arrives. Take the props off or tie the boat
> down for any work on a bench.

## Status

As of 28 December 2026, the firmware is set up for a **bench test with one motor on an HW-039
driver** (`MOTOR_OUTPUT` is `MOTOR_HW039`). Change that setting before using two motors.

The navigation logic has unit tests, but the current firmware has not yet been tested on the water,
and the present wiring and motor output still need a full hardware check.

## Requirements

[docs/requirements.md](docs/requirements.md) is the original requirements document, dated 23 December
2026. The IDs in the code comments, such as NAV-5, refer to it. Later decisions changed some of it,
and where they differ this README describes the boat as it is now:

- **Added:** joystick, hold, return home on request, pond covering, simulated GPS and logs. The
  document lists the first three as out of scope.
- **Hardware:** a standard ESP32-WROOM board with different pins, the BNO085 on I2C instead of SPI,
  and two more motor options: FSESC over PWM and the HW-039.
- **Dashboard:** HTTP requests instead of a WebSocket, a plain grid instead of map tiles, and up to
  150 waypoints instead of 20. The boat returns home after the last waypoint unless told otherwise.
- **Lost connection:** returning home is the default, but Setup can change it.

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
`secrets.h`, at `http://192.168.4.1`). The dashboard needs no internet, so either works.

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

The Aquabot console works without internet: the map is a plain grid with north up, showing the boat,
its trail, the route and the pond edge.

**First, set the home point:** Setup, then **Set home where the boat is now**. The boat keeps home,
the route and its settings only until it restarts. Waypoints and the pond edge are kept in the
browser.

| Mode | What the boat does |
| --- | --- |
| Manual | You drive with the joystick or arrow keys. Works without GPS or compass. |
| Waypoints | Follows the points you tap on the map, up to 150. At the end it returns home, holds, or repeats the route, as you choose. |
| Cover pond | Drives back and forth across the pond, 3 m from the edge, then returns home. Mark the edge in Setup first; the shape must not bend inwards. |
| Hold | Stays at the point where you pressed it |
| Return home | Drives straight home and stops |

**Stop motors**, or Esc on a keyboard, always stops the boat.

**Not fitted yet:** the Payloads buttons do nothing except say so, and Battery shows a dash. The boat
has no payload outputs or battery sensor, so there is no low-battery protection.

The PWM table shows what navigation asks for (Desired) and what is sent to the motors (Actual). In
HW-039 mode the one motor is the left motor; the right value drives nothing.

**Cruise speed** is only as accurate as `kCruiseMps` in `config.h`, the boat's speed at 47 % PWM. It
is a guess until you measure it on the water. Power is limited to 47 % whatever speed you ask for.

### Joystick

Press **Manual**, then drag up for forward, down for reverse, sideways to turn; release to stop. Full
travel is 47 % PWM (`kManualMax` in `navigator.h`). The motors stop if no joystick message arrives
for 0.5 s, and STOP works even while the stick is held.

### Logs

Logging starts by itself when the page connects to the boat. **Download log** in the Log tab saves
everything since then as a CSV file, which opens in Excel or Google Sheets. Logging carries on, so a
later download holds the earlier rows too. The browser records what the boat already sends it, so
this adds no work for the ESP32 and stores nothing on it.

There are about four rows a second: time, state, GPS, heading, speed, distance off track, desired and
actual motor PWM, waypoint and driver problem. Rows with text in the `event` column mark commands
sent from this page and events such as a lost connection. Times come from the phone or laptop. The
CSV does not include the serial log.

**Download the log before you close or reload the page**, which deletes it without asking. Nothing is
recorded while the phone is locked or the boat is out of WiFi range; a short loss of connection does
not start a new log.

### Serial log

With the ESP32 on USB, `pio device monitor` shows a status line every second, and mode changes,
dashboard commands, refusals, and GPS, compass and connection changes as they happen. Times are
seconds since power-up. `kLogPeriodMs` in `config.h` sets how often the status line appears.

### Simulated GPS

**Simulate GPS**, at the bottom of Setup, replaces the GPS position with a simulated one. **The motors
and the BNO085 heading stay real.** The commanded PWM drives a simulated boat along the real heading,
with momentum, so the motors need not be connected. The BNO085 must be connected, but it need not be
calibrated. Turn the boat or the BNO085 by hand towards each
waypoint.

It starts at the last GPS position, or at `kSimLat`, `kSimLng` in `config.h` if there has been none.
The other `kSim...` values set the momentum, and optional water current and GPS error (both off).

**Use real GPS** stops the boat and deletes the route and the pond edge. Simulation is always off
after power-up.

## How it behaves

- At the start of each leg the boat turns on the spot until it faces the waypoint, for 5 s at most,
  then drives at the cruise speed. Within 6 m it uses 37 % power at most.
- A waypoint counts as reached within 3 m. In Hold, the boat drives back once it is 6 m away.
- Losing GPS for 2 s or heading for 0.5 s stops the motors; an automatic mode resumes when both are
  back.
- If no dashboard is heard for 5 s, the boat does what **If the connection drops** in Setup says:
  return home (the default), hold, or finish the job. **Locking the phone or switching apps can
  trigger this**, so keep the page open and the screen on.
- **This includes Manual:** if the connection drops while Manual is selected, the boat drives home by
  itself. Press Stop motors before you put the phone away.
- If home is not set, it is set where a route is first started. With no home, the boat holds instead
  of returning.
- **Only `MOTOR_FSESC` detects motor faults.** In the other modes the boat cannot tell that a motor
  has failed.

## Before the first launch

**Do steps 1 and 2 with the props off.**

1. Check each motor runs forward when it should. If one is backwards, set `kLeftReversed` or
   `kRightReversed` in `config.h`.
2. Start a route with the bow pointing left of the waypoint. The left motor must run forward and
   the right in reverse. If it is the other way round, the motors are swapped.
3. Set the heading over the serial monitor. Both values are kept through a restart:
   - `set declination <deg>`: magnetic declination at the launch site, east positive.
   - `set mount <deg>`: added to the sensor's heading. Point the bow at a known true bearing, type
     `show`, and change it by the difference.
4. Turn the boat through a few circles and tilts until `show` reports accuracy 2 or 3.
   At accuracy 0 the heading is not used: routes are refused, and a running one pauses.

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
6. With a route running on the bench, unplug the control cable and check that both motors stop.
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

Driving is refused until both sides answer. A fault, or no answer for 1 s, stops the boat; the
dashboard shows the reason until you drive again. A route does not restart by itself.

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
| Page says "Compass not calibrated" | Turn and tilt the boat in slow circles until the message goes. Not needed with simulated GPS. |
| Page says "No compass data" | See "No heading" above |
| Page says "No GPS fix" | Move to open sky; check GPS TX goes to 16 and RX to 17. Or use Simulate GPS. |
| HW-039 motor does not move | R_EN and L_EN at VCC, motor supply on B+ and B-, common ground |
| HW-039 motor turns one way only | The RPWM or LPWM wire for the missing direction |
| Start asks for a home point | Set it in Setup, or choose Hold position for the end of the route |
| "No reliable compass heading" or "No GPS fix" during a job | The job goes on by itself when it is back |

## Code

| Path | Contents |
| --- | --- |
| `docs` | Requirements document |
| `include/config.h` | Pins, motor driver choice, timing and simulation settings |
| `lib/boatcore` | Navigation, PID, heading, GPS protocol and JSON commands; no hardware code |
| `src` | Tasks, sensors, motors, web server, saved settings |
| `web` | Dashboard page, compiled into the firmware |
| `tools` | Motor test and I2C scanner |
| `test` | Unit tests and boat simulation |
| `archive/dashboard-v1` | The first dashboard, with the satellite map, and the code it needs. `ABOUT.txt` says how to go back. |

The page polls the boat over HTTP on port 80, four times a second, or ten while driving by hand:

| Request | Answer |
| --- | --- |
| `GET /api` | The boat's state as JSON |
| `POST /api` | Runs commands, one per line, then answers with the state. Needs the header `X-Aquabot: 1`. |
| `GET /api/route` | The route on the boat |

Commands and state are defined in `lib/boatcore/src/protocol.h`.
