# Host simulation

A PC-side test bench that compiles the **real** firmware files (`sensors.c`, `motors.c` and the PID loop in `main.c`) against a stub `msp430.h`, and drives them with a simple differential-drive robot model on a simulated track. It was used to check the sign conventions, the position calculation and the default PID gains before running on hardware.

Run it (needs only `gcc`):

```bash
gcc -O2 -std=gnu99 -I simulation -I src simulation/sim.c src/sensors.c src/motors.c -lm -o simulation/sim
./simulation/sim
```

Model assumptions: wheelbase 100 mm, top speed 0.5 m/s, motor time constant 50 ms, sensors 12 mm apart and 70 mm ahead of the axle, 20 mm wide line, +/-20 count ADC noise.

Results with the default settings:

| Track | Outcome |
|---|---|
| 2 m course with sine curves and a finish bar | followed the line, stopped at the finish bar, max deviation about 4 mm, line never lost |
| Sharp 90 degree corner | turned the corner, line briefly lost (about 10% of the run) and recovered, max deviation about 58 mm |

The simulation is a sanity check, not a substitute for tuning on the real robot: motors, wheels and surface differ, so expect to adjust `KP`, `KD` and `BASE_SPEED`.
