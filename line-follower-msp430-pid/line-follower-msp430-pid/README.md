# 5-Sensor PID Line Follower Robot using MSP430

An autonomous two-wheeled robot that follows a black line on a white surface using a 5-channel analog IR sensor array, a **PID controller** running on a TI **MSP430F5529**, and an **L298N** motor driver. It calibrates its own sensors, follows curves smoothly, recovers when it loses the line, and stops at a finish marker.

## Features

- 5 analog IR sensors read through the 12-bit ADC, giving a smooth line position instead of a simple left/right decision
- PID steering with anti-windup, in integer arithmetic (no floating point, so the loop is fast on a 16-bit MCU)
- Hardware PWM from Timer_A0, so motor speed control uses no CPU time
- Automatic calibration at start-up (sweep the robot over the line for 4 seconds)
- Line-lost recovery: the robot turns back toward the side where it last saw the line
- Finish detection: stops when all five sensors see the line
- Wheels can reverse for sharp turns
- All tunable settings in one file (`src/config.h`)

## Hardware

| Part | Quantity | Purpose |
|---|---|---|
| MSP430F5529 LaunchPad (MSP-EXP430F5529LP) | 1 | Controller |
| 5-channel IR reflective sensor array (TCRT5000 type, analog output) | 1 | Line detection |
| L298N dual H-bridge motor driver | 1 | Drives the motors |
| Geared DC motors with wheels | 2 | Differential drive |
| Caster wheel and chassis | 1 | Frame |
| 2 x 18650 cells (7.4 V) or similar battery pack | 1 | Motor power |
| USB power bank | 1 | Powers the LaunchPad when running untethered |

### Wiring

**Sensors**

| Sensor (left to right) | MSP430 pin | ADC channel |
|---|---|---|
| S1 (leftmost) | P6.0 | A0 |
| S2 | P6.1 | A1 |
| S3 (centre) | P6.2 | A2 |
| S4 | P6.3 | A3 |
| S5 (rightmost) | P6.4 | A4 |

Power the sensor array from the **3.3 V** pin, not 5 V, so its analog outputs can never exceed the ADC input range.

**Motor driver**

| L298N pin | MSP430 pin | Notes |
|---|---|---|
| IN1 (right motor) | P4.0 | direction |
| IN2 (right motor) | P4.3 | direction |
| IN3 (left motor) | P8.1 | direction |
| IN4 (left motor) | P8.2 | direction |
| ENA (right motor) | P1.2 (TA0.1) | PWM speed |
| ENB (left motor) | P1.3 (TA0.2) | PWM speed |

**User interface (on the LaunchPad)**: button S1 on P2.1, red LED on P1.0, green LED on P4.7.

### Power

- Battery + to the L298N 12 V terminal, battery - to the L298N GND.
- Power the LaunchPad from a USB power bank.
- Join **all grounds** together: battery, L298N, LaunchPad and sensor array.
- Remove the ENA and ENB jumpers from the L298N so the PWM signal is not overridden.
- The L298N drops about 2 V internally, so with a 7.4 V pack the motors see about 5.4 V at full duty.

## How it works

The robot is a closed-loop control system:

```
 5 IR sensors --> ADC --> line position --> PID --> motor mixing --> PWM + direction --> L298N --> motors
      ^                                                                                        |
      +------------------------------ robot moves, sensors read again -------------------------+
```

### 1. Sensing

Each sensor is an IR LED plus a phototransistor. A white surface reflects most of the light, a black line absorbs it, so the analog output changes with the surface. Calibration records the minimum and maximum of each sensor, and every reading is then scaled to 0 to 1000, where 1000 always means "line", regardless of lighting or sensor-to-sensor differences.

### 2. Line position

The five readings are combined into one number, a weighted average:

```
              sum( value_i x i x 1000 )
position  =  --------------------------        i = 0 (leftmost) ... 4 (rightmost)
                   sum( value_i )
```

Position runs from 0 (line under the leftmost sensor) to 4000 (rightmost), and 2000 means the line is under the middle sensor.

Worked example: readings `[0, 200, 900, 300, 0]` give `(200x1000 + 900x2000 + 300x3000) / 1400 = 2071`, so the line is slightly to the right of centre. Because the sensors are analog, the position changes smoothly as the robot drifts, which is what makes PID control possible. Values below `NOISE_FLOOR` are ignored so background reflections do not pull the average.

### 3. PID control

```
error      = position - 2000                      (-2000 ... +2000)
correction = Kp x error  +  Ki x sum(error)  +  Kd x (error - last_error)
```

| Term | What it does |
|---|---|
| **P** (proportional) | Steers harder the further the robot is from the line |
| **I** (integral) | Removes a steady offset (kept small or zero here; clamped to stop windup) |
| **D** (derivative) | Reacts to how fast the error is changing, damping oscillation and overshoot |

Worked example: `error = +500`, `last_error = +400`, `Kp = 0.25`, `Kd = 1.5`: P = 125, D = 150, so `correction = 275`.

### 4. Motor mixing and PWM

```
left  motor = BASE_SPEED + correction
right motor = BASE_SPEED - correction
```

If the line is on the right (error > 0) the left wheel speeds up and the right wheel slows down, so the robot turns right. The result is converted to a Timer_A0 PWM duty cycle (period 1000 counts, about 1.05 kHz) for speed, and to the IN1 to IN4 levels for direction. A negative value makes that wheel reverse.

### 5. Special cases

| Situation | Behaviour |
|---|---|
| Line lost (no sensor above threshold) | Position is forced to the side where the line was last seen, so the robot turns back toward it; red LED on |
| All 5 sensors on the line | Finish marker: motors stop, green LED on |
| Large integral build-up | Clamped by `INTEGRAL_LIMIT` (anti-windup) |

## Firmware

```
src/
├── config.h     all tunable settings (speeds, gains, thresholds, timing)
├── main.c       start-up sequence, calibration, 5 ms PID loop
├── sensors.c/h  ADC reading, calibration, normalising, line position
└── motors.c/h   L298N direction and Timer_A0 PWM
```

Control loop: Timer_A1 sets a flag every `LOOP_MS` (5 ms), so the PID runs at a fixed 200 Hz. A fixed sample time matters because the derivative term depends on it.

## Build and run

1. Install **Code Composer Studio** (CCS) from TI.
2. Create a new CCS project: target **MSP430F5529**, empty project.
3. Copy the six files from `src/` into the project and build (hammer icon).
4. Connect the LaunchPad by USB and click Debug, then Run.
5. Disconnect USB, power the LaunchPad from the power bank and the motors from the battery.

## Operation

1. **Power on.** The red LED blinks slowly.
2. **Press S1.** The red LED stays on for 4 seconds: sweep the robot left and right across the line so every sensor sees both the line and the background.
3. **Red LED off.** Calibration is done. Place the robot on the line and press S1 again to start.
4. At the finish marker the robot stops and the green LED lights. Press S1 to run again.

## Testing and tuning

Test from the bottom up, never everything at once.

1. **Motors.** With the robot lifted, set a fixed speed and check both wheels spin forward. If one spins backward, swap its two IN wires (or the motor leads).
2. **Sensors.** Check that the red LED goes off after calibration and each sensor responds to the line. If the robot steers away from the line, set `LINE_IS_HIGH` to `0`.
3. **Tune the PID** on a track with gentle curves:
   1. Set `BASE_SPEED` low (about 350), `KI = 0`, `KD = 0`.
   2. Raise `KP` from about 10 until the robot follows the line with a slight wobble.
   3. Raise `KD` (start around 5 to 10 times `KP`) until the wobble disappears.
   4. Increase `BASE_SPEED` gradually, retuning `KP` and `KD` as needed.
   5. Add a very small `KI` only if the robot has a constant sideways offset.

| Symptom | Likely cause | Fix |
|---|---|---|
| Fast zig-zag | `KP` or `KD` too high | Lower them |
| Slow, growing swing | `KD` too low | Raise `KD` |
| Slow to correct, cuts corners | `KP` too low | Raise `KP` |
| Leaves the track on sharp turns | Speed too high | Lower `BASE_SPEED` |
| Red LED always on | Calibration not done or poor | Recalibrate, check sensor height (3 to 8 mm) |
| Motors do not turn | ENA/ENB jumpers still fitted, grounds not joined | Remove jumpers, join grounds |

## Simulation

The `simulation/` folder compiles the real firmware on a PC against a model of the robot and track. With the default settings it followed a curved 2 m course with about 4 mm maximum deviation, stopped at the finish bar, and recovered from a sharp 90 degree corner. It is a sanity check; the real robot still needs tuning. See `simulation/README.md`.

## Limitations and future scope

- Speed is constant; slowing down automatically in sharp curves would allow a higher top speed
- No wheel encoders, so speed depends on battery voltage (encoder feedback would fix this)
- An all-black marker is treated as the finish, so crossings and junctions are not handled
- Possible extensions: junction and maze solving, Bluetooth tuning of the gains, a display for live sensor values

## Author

Basavraj Terdale, Electronics and Telecommunication Engineering, KIT's College of Engineering, Kolhapur
