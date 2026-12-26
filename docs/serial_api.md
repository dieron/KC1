# KC1 Serial Configuration & Telemetry API (v3 / KC2)

## Changed in 0.5.2.0 (learned trim, straight-run GPS blending)

From the 2026-12-20 lake log. No parameters were added or removed and the
EEPROM layout is unchanged, so flashing keeps the stored configuration.

- **Standing trim is learned from the corrections actually applied.** `head_ki`
  is now the learning rate in 1/s (default 0.05): while a correction is running
  outside the deadband, the trim moves by `correction x head_ki` per second.
  If corrections keep coming from the same side (trolling, wind, uneven
  thrust), the trim converges on the steady offset that makes them
  unnecessary. The old integral reached about 10 command units after two
  minutes where about 150 were needed. The trim is held while on course, kept
  across `HEAD SET` and target nudges, and reset to zero by `HEAD ON`.
  It is still reported as `i=` in `TELEM HEADING` and the `HDG` stream.
- **Correction hysteresis.** A correction starts when the error leaves
  `heading_deadband_deg` and runs until the error is under half of it, so it
  ends near the middle of the band instead of at its edge.
- **GPS is blended into the gyro heading only while running straight**: five
  consecutive GPS samples with under 3 degrees of gyro heading change between
  them. A GPS course is a track over the last few metres, so after a correction
  the boat has to run on before GPS can show the new course. (Was: skipped only
  above 10 deg/s of turn rate.)
- **No forced minimum correction on raw GPS heading** (`src=2`): `hdg_min_corr`
  applies to the gyro-based sources only. Raw GPS lags, and phone receivers hold
  their course at low speed, so a forced push there overshoots.
- `y=` now reports the yaw command actually applied (correction plus trim).

## Changed in 0.5.1.0 (PID v2)

- New `hdg_min_corr` (U16, 0-500, default 180): outside the deadband the yaw
  correction magnitude is never below this — corrections are short decisive
  impulses (the gyro D-term brakes the turn) instead of weak prolonged nudges.
- Inside the deadband the **integral trim keeps being applied** to the motors
  (steady correction against wind/asymmetric thrust); the integrator is no
  longer bled to zero on reaching the target (only a slow ~30 s fade).
- `head_kp` range extended to 0-30, `head_kd` to 0-10.
- `TELEM HEADING` gained `i2cerr=` (last gyro-read I2C error: 0 ok, 2/3 NACK,
  5 bus timeout, 9 short read).
- **EEPROM config version bumped to v6: flashing 0.5.1.x resets parameters to
  defaults** — re-apply a saved bank from the app afterwards.

Baud: 9600 8N1
Line endings: LF or CRLF (both terminate). Prompt: `>` after each processed line.
Commands: Case-insensitive. Tokens separated by one or more spaces or tabs.

Responses:

- Success (state change or info): Specific line or `OK`
- Error: `ERR: <reason>` (generic reasons: `unknown`, `missing`, `bad number`, `feature disabled`)
- Asynchronous notices (may appear between responses): `WARN gps_lost`, `WARN hdg_lost`, `INFO gps_ok`, `INFO hdg_ok`

## Changed in KC2 (firmware 0.5.0.0)

- **`HDGEXT <deg>` is now actually implemented** (it was documented but missing from the parser in 0.4.x, so external GPS heading never worked). Negative value disables. `HEAD EXT <deg>` is an alias with the same semantics.
- **Magnetometer support removed.** The BNO055 always runs IMUPLUS (gyro+accel). Absolute reference comes from the external GPS course. `compass_correction_deg` removed.
- **`heading_mode` redefined**: 0 = FUSION (gyro integration + GPS drift correction, default), 1 = GYRO only, 2 = GPS raw.
- New params `hdg_ext_timeout_ms` (default 3000, replaces the hardcoded 2 s timeout) and `hdg_gps_blend`.
- Removed params: `head_boost_trigger_mult`, `head_max_boost` (adaptive boost removed), `compass_correction_deg`.
- Fixed `speed_high_frac` bug: the threshold was misread 1000x too small, so the high-speed one-sided yaw strategy was active at almost any speed.
- PID derivative now uses the gyro rate directly (smooth at 50 Hz); PID terms are reported in telemetry.
- New `TELEM STREAM <ms>` compact auto-telemetry for tuning-session logging.
- `TELEM HEADING` format changed (see below); `sys=`/`mag=` calibration fields dropped.
- On loss of every heading source during hold, motor outputs are **frozen** (boat continues roughly straight) instead of jumping to another heading source; hold resumes automatically when a source returns.
- **EEPROM config version bumped to v5: flashing 0.5.x over 0.4.x resets all parameters to defaults.** Save your current config to an app bank first and re-apply after flashing.

## Command Summary

```
HELP
VERSION
CFG LIST
CFG GET <name>
CFG META <name|ALL|JSON>
CFG SET <name> <value>
CFG RESET
CFG SAVE
TELEM STATUS
TELEM RC
TELEM MOTORS
TELEM HEADING
TELEM ALL
TELEM STREAM <ms>
HEAD ON
HEAD OFF
HEAD SET <deg>
HEAD TARGET
HEAD RESET
HEAD SRC
HEAD EXT <deg>
HEAD INT
HDGEXT <deg>
EXT <left> <right>
RESET
```

## VERSION Command

Returns firmware version, optional git hash, and build date/time:

```
VERSION api=0.5.0.0 git=6c61ac7 build=Jul  5 2026T12:34:56
```

## Configuration Parameters

All parameters have schema metadata including min/max bounds, step size, units, and descriptions. `CFG SET` automatically clamps values to valid ranges and quantizes to step increments.

### Parameter Schema Discovery

- `CFG META <name>` - Get metadata for one parameter
- `CFG META ALL` - Get metadata for all parameters (text format)
- `CFG META JSON` - Get metadata as JSON array for client UIs

Example metadata output:

```
META head_kp type=F32 def=3.5000 min=0.0000 max=10.0000 step=0.0500 units= desc="Heading PID gain"
```

JSON format returns an array of objects with fields: `name`, `type`, `min`, `max`, `step`, `default`, `units`, `desc`.

### Complete Parameter List

Names correspond exactly to internal storage fields (snake_case). All parameters enforce schema constraints.

| Name                 | Type | Min  | Max    | Step | Default | Description                                            |
| -------------------- | ---- | ---- | ------ | ---- | ------- | ------------------------------------------------------ |
| reverse_left         | U8   | 0    | 1      | 1    | 0       | Invert left motor output sign                          |
| reverse_right        | U8   | 0    | 1      | 1    | 0       | Invert right motor output sign                         |
| motor_expo_l         | U16  | 0    | 1000   | 1    | 400     | Expo shaping left motor (0 linear)                     |
| motor_expo_r         | U16  | 0    | 1000   | 1    | 400     | Expo shaping right motor                               |
| heading_hold_en      | U8   | 0    | 1      | 1    | 1       | Master enable for heading hold feature                 |
| heading_mode         | U8   | 0    | 2      | 1    | 0       | 0=FUSION (gyro+GPS), 1=GYRO only, 2=GPS raw            |
| heading_deadband_deg | F32  | 0.0  | 30.0   | 0.1  | 5.0     | Error band disabling corrections / bleeding integrator |
| head_kp              | F32  | 0.0  | 30.0   | 0.05 | 3.5     | Proportional gain deg -> command units                 |
| head_ki              | F32  | 0.0  | 2.0    | 0.01 | 0.05    | Standing-trim learning rate (1/s)                      |
| head_kd              | F32  | 0.0  | 10.0   | 0.01 | 0.8     | Derivative gain deg/s -> command                       |
| head_cmd_max         | F32  | 50.0 | 1000.0 | 5.0  | 400.0   | Absolute clamp on PID output (command units)           |
| speed_zero_thresh    | U16  | 0    | 200    | 1    | 50      | Avg cmd below => treat as stationary                   |
| speed_high_frac      | F32  | 0.0  | 1.0    | 0.01 | 0.80    | Fraction of full output considered "high speed"        |
| spin_cmd_min         | U16  | 0    | 1000   | 1    | 180     | Minimum spin command magnitude at rest                 |
| spin_cmd_max         | U16  | 0    | 1000   | 1    | 700     | Maximum spin command magnitude at rest                 |
| failsafe_stuck_thr   | U8   | 0    | 1      | 1    | 1       | Enable stuck-signal neutral hold heuristic             |
| stuck_delta_us       | U16  | 0    | 50     | 1    | 1       | Max pulse width delta to count as unchanged            |
| stuck_cycles         | U16  | 1    | 1000   | 1    | 75      | Consecutive stable cycles to trigger hold              |
| dead_center          | I16  | 0    | 500    | 1    | 50      | Stick deadband in command units                        |
| stale_timeout_ms     | U16  | 20   | 2000   | 10   | 100     | Channel stale threshold (ms)                           |
| air_gain_per_cycle   | I16  | 0    | 200    | 1    | 40      | Air mode setpoint increment scale                      |
| hdg_gain_per_cycle   | I16  | 0    | 200    | 1    | 15      | Heading mode forward speed increment scale             |
| motor_start_us_l     | U16  | 0    | 200    | 1    | 0       | Motor start offset left (µs equiv)                     |
| motor_start_us_r     | U16  | 0    | 200    | 1    | 0       | Motor start offset right (µs equiv)                    |
| motor_scale_l        | F32  | 0.5  | 1.5    | 0.01 | 1.0     | Motor scale factor left                                |
| motor_scale_r        | F32  | 0.5  | 1.5    | 0.01 | 1.0     | Motor scale factor right                               |
| motor_start_region   | U16  | 0    | 400    | 1    | 150     | Start region threshold                                 |
| hdg_ext_timeout_ms   | U16  | 500  | 10000  | 100  | 3000    | External GPS heading freshness timeout (ms)            |
| hdg_gps_blend        | F32  | 0.0  | 1.0    | 0.01 | 0.20    | Fraction of gyro->GPS error corrected per GPS sample   |
| hdg_min_corr         | U16  | 0    | 500    | 5    | 180     | Minimum yaw correction outside deadband (cmd units)    |

### CFG GET

```
CFG GET head_kp
CFG head_kp=3.5000
```

### CFG SET

```
CFG SET head_kp 4.2
OK head_kp=4.2000
```

Value is automatically clamped to schema min/max bounds and quantized to step increments. Reply shows the final stored value after validation.

### CFG RESET / CFG SAVE

- RESET: Restores all parameters to compiled defaults and persists (reply `OK`).
- SAVE: Forces EEPROM write of any pending change (usually unnecessary because SET auto-saves).

## Heading Sources (heading_mode)

The magnetometer is never used (too disturbed by motor current). Set via `CFG SET heading_mode <0|1|2>`:

- **Mode 0 (FUSION, default)**: BNO055 gyro is integrated at 50 Hz for a smooth, fast heading. Each fresh external GPS course (`HDGEXT`) pulls the gyro heading toward it by `hdg_gps_blend` (default 20% of the difference per sample), removing gyro drift. Blending happens only while running straight (five consecutive GPS samples with under 3° of gyro heading change between them), because a GPS course lags the bow and needs some distance travelled to show a new course. On the first GPS fix the gyro heading snaps to the GPS course; if hold is active the target is shifted by the same delta so motors don't jump.
- **Mode 1 (GYRO)**: Gyro integration only. Immune to everything but drifts ~1-2°/min. External heading is ignored for fusion (still used as fallback if the gyro dies).
- **Mode 2 (GPS)**: Raw external heading only, held between ~1 Hz updates. Mostly for A/B testing and BNO-less operation.

Effective source is reported as `src=` in telemetry: `0=FUSION 1=GYRO 2=GPS 3=NONE`. When the BNO055 is absent/dead, the source automatically falls back to GPS raw; when GPS is stale in FUSION mode, it falls back to GYRO with a one-shot `WARN gps_lost` (and `INFO gps_ok` on return).

**Loss of all sources during hold**: motor outputs are frozen at their last values (boat continues roughly straight), `WARN hdg_lost` is emitted once, and hold resumes automatically (`INFO hdg_ok`) when a source returns.

## Telemetry

All telemetry commands return a single line. Keys are fixed, order stable.

### TELEM STATUS

```
STATUS mode=<DIS|NRM|AIR|HDG|EXT> armed=<0|1> bno=<0|1> fsHold=<0|1> cmdL=<int> cmdR=<int> usL=<int> usR=<int>
```

Mode values: DIS (disarmed), NRM (normal), AIR (air mode), HDG (heading mode), EXT (external API control).

**Air Mode (AIR) Controls:**

- **Cruise mode** (default): Joystick incrementally adjusts latched speed/yaw setpoints
- **Click Air button**: Toggles manual override—joystick acts as **offset** from cruise (centered=maintain, deflection=temporary adjustment)
- Click again to resume cruise at the original setpoints

**Heading Mode (HDG) Controls:**

- **Throttle**: Incrementally adjusts forward cruise speed (center=hold, forward=accelerate, back=decelerate)
- **Yaw <80%**: Ignored—PID handles all yaw corrections automatically
- **Yaw >80%**: Manually adjusts target heading by 3° per trigger (immediate + every 1s while held). Right=clockwise, Left=counter-clockwise.

### TELEM RC

```
RC yawUs=<us> thrUs=<us> nUs=<us> aUs=<us> hUs=<us> yaw=<-1000..1000> thr=<-1000..1000> valid=<0|1>
```

### TELEM MOTORS

```
MOTORS cmdL=<int> cmdR=<int> usL=<int> usR=<int>
```

### TELEM HEADING

```
HEADING src=<0-3> bno=<0|1> gyro=<0-3> ext=<0|1> age=<ms|-1> fails=<uint> [cur=<deg>] hold=<0|1> [tgt=<deg> err=<deg> p=<int> i=<int> d=<int> y=<int>]
```

- `src`: Effective heading source: 0=FUSION, 1=GYRO, 2=GPS, 3=NONE
- `bno`: 1 if BNO055 detected, 0 if not found
- `gyro`: Gyroscope calibration (0-3)
- `ext`: 1 if external GPS heading is active (fresh HDGEXT), 0 otherwise
- `age`: Milliseconds since the last HDGEXT update (-1 if never received)
- `fails`: Consecutive gyro read failure count (0=healthy)
- `cur`: Current heading in degrees (0-360), only when a source is valid
- `hold`: 1 if heading hold active, 0 if inactive
- `tgt`, `err`: Target heading and error in degrees, only when hold active
- `p`, `i`, `d`, `y`: PID term contributions and clamped output in command units (rounded), only when hold active

### TELEM ALL

Combines STATUS, RC, MOTORS, HEADING into one line:

```
ALL mode=<DIS|NRM|AIR|HDG|EXT> armed=<0|1> hold=<0|1> bno=<0|1> fsHold=<0|1> yawUs=<us> thrUs=<us> nUs=<us> aUs=<us> hUs=<us> yaw=<-1000..1000> thr=<-1000..1000> cmdL=<int> cmdR=<int> usL=<int> usR=<int> [curH=<deg> [tgtH=<deg> errH=<deg>]]
```

`curH` is present whenever any heading source is valid (including GPS-only without a BNO055). Use `TELEM HEADING` for full diagnostics.

### TELEM STREAM (tuning log auto-stream)

```
TELEM STREAM <ms>
OK
```

- `<ms>` 100-2000 enables a compact `HDG` line every `<ms>` milliseconds; `0` disables. Off at boot (not persisted).
- Stream line format (~70 bytes):

```
HDG s=<0-3> h=<deg|-1> t=<deg> e=<deg> p=<int> i=<int> d=<int> y=<int> L=<int> R=<int>
```

`s`=source, `h`=current heading (-1 when invalid), `t`=target, `e`=error, `p/i/d/y`=PID terms and output, `L/R`=motor commands. Together with the phone app's telemetry log this reconstructs a full tuning session. Keep `TELEM ALL` polling at ≥500 ms while streaming at 500 ms to stay inside the 9600-baud budget.

## Heading Commands

| Command        | Effect                                                                   |
| -------------- | ------------------------------------------------------------------------ |
| HEAD ON        | Enable hold if a heading source is valid; capture current heading target |
| HEAD OFF       | Disable hold (target retained)                                           |
| HEAD SET <deg> | Normalize degree (wrap 0-360) and set target (resets integrator)         |
| HEAD TARGET    | Report current target                                                    |
| HEAD RESET     | Reinitialize BNO055 sensor (recovery from stuck/communication issues)    |
| HEAD SRC       | Report current heading source (EXTERNAL or INTERNAL)                     |
| HEAD EXT <deg> | Alias of HDGEXT (negative disables)                                      |
| HEAD INT       | Disable external heading (same as HDGEXT -1)                             |

Errors:

- `ERR: feature disabled` when `heading_hold_en=0`
- `ERR: not armed` when disarmed
- `ERR: no heading` when no heading source is valid
- `ERR: bad number` when SET argument invalid

## External GPS Heading (HDGEXT)

| Command      | Effect                                                        |
| ------------ | ------------------------------------------------------------- |
| HDGEXT <deg> | Set external GPS-derived heading (0-360°); negative disables  |

The `HDGEXT` command lets a phone or API client provide GPS course-over-ground as the absolute heading reference.

**Behavior:**

- Accepts heading in degrees (0-360), automatically normalized; **any negative value disables** external heading
- Freshness timeout is `hdg_ext_timeout_ms` (default 3000 ms). On expiry the firmware emits `WARN gps_lost` and continues on the gyro (FUSION/GYRO) or freezes outputs (GPS mode / no BNO055)
- `INFO gps_ok` is emitted when external heading (re)activates
- In FUSION mode each fresh value nudges the gyro heading by `hdg_gps_blend`; in GPS mode it is used directly
- **BNO055 is not required** — `HEAD ON` and heading corrections work with GPS as the sole heading source
- Recommended update rate: ~1 Hz while the kayak is moving

**Examples:**

```
> HDGEXT 45.5
INFO gps_ok
OK
> HEAD SRC
HEADING SRC=EXTERNAL
> TELEM HEADING
HEADING src=0 bno=1 gyro=3 ext=1 age=210 fails=0 cur=45.50 hold=0
> HDGEXT -1
OK
> HEAD SRC
HEADING SRC=INTERNAL
```

## EXT Commands (API Motor Control)

| Command            | Effect                                                                         |
| ------------------ | ------------------------------------------------------------------------------ |
| EXT <left> <right> | Set motor values directly (-1.0 to 1.0 floats); auto-arms and enters EXT mode |

The `EXT` command provides direct API control of motor outputs, useful for phone/Bluetooth control.

**Behavior:**

- Values are clamped to -1.0 to 1.0 range
- First `EXT` command auto-arms and enters `MODE_EXT`
- A 5-second watchdog zeros motors if no `EXT` command received
- Use `RESET` to disarm and exit EXT mode
- RC button presses can also exit EXT mode

**Examples:**

```
> EXT 0.5 0.5
OK                    # Both motors forward 50%
> EXT 0.3 -0.3
OK                    # Spin right
> EXT 0 0
OK                    # Stop motors
> RESET
OK                    # Disarm and exit EXT mode
```

## RESET Command

`RESET` disarms, outputs neutral (1500 µs), clears heading-hold state: reply `OK`.

## Examples

```
> version
VERSION api=0.5.0.0 git=6c61ac7 build=Jul  5 2026T12:34:56
> cfg meta head_kp
META head_kp type=F32 def=3.5000 min=0.0000 max=10.0000 step=0.0500 units= desc="Heading PID gain"
> cfg set head_kp 4.0
OK head_kp=4.0000
> head on
HEAD MODE ON tgt=42.15
> telem heading
HEADING src=1 bno=1 gyro=3 ext=0 age=-1 fails=0 cur=42.15 hold=1 tgt=42.15 err=0.00 p=0 i=0 d=0 y=0
> telem stream 500
OK
HDG s=0 h=42.3 t=90.0 e=47.7 p=166 i=3 d=-12 y=157 L=420 R=180
HDG s=0 h=44.1 t=90.0 e=45.9 p=160 i=5 d=-14 y=151 L=418 R=182
> telem stream 0
OK
```

## Implementation Notes

- Parser runs every loop; non-blocking buffered line input (64 bytes max).
- Backspace not currently implemented (simple append/terminate model); send a newline to reset buffer.
- `CFG SET` triggers immediate EEPROM write only when the value actually changes.
- Serial budget at 9600 baud is ~960 bytes/s. `TELEM ALL` responses are ~200 bytes; poll at ≤2.5 Hz, and at ≤2 Hz while `TELEM STREAM` is active.

---

KC1 Serial API v3 - Updated for firmware 0.5.0.0 (KC2: GPS/gyro fusion heading, HDGEXT implemented, TELEM STREAM)
