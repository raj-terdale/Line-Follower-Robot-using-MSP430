/*
 * config.h - all tunable settings of the line follower in one place.
 * Target: TI MSP430F5529 LaunchPad (MSP-EXP430F5529LP), compiled in
 * Code Composer Studio (CCS).
 */
#ifndef CONFIG_H_
#define CONFIG_H_

#include <msp430.h>
#include <stdint.h>

/* ---------------- System clock ---------------- */
/* After reset the F5529 runs MCLK = SMCLK = about 1.048576 MHz (DCO, FLL locked). */
#define CPU_HZ              1048576UL

/* ---------------- Sensor array ---------------- */
#define NUM_SENSORS         5
#define SENSOR_SPACING      1000                         /* position units between two sensors  */
#define CENTER_POSITION     ((NUM_SENSORS - 1) * SENSOR_SPACING / 2)   /* = 2000, middle sensor */

#define LINE_IS_HIGH        1     /* 1: analog output goes UP over the line, 0: goes DOWN       */
#define LINE_SEEN_LEVEL     300   /* normalised value (0..1000) above which a sensor sees line  */
#define NOISE_FLOOR         80    /* values below this are ignored in the position average      */
#define MIN_CAL_RANGE       200   /* raw ADC counts of contrast needed for a valid calibration  */

#define STOP_ON_ALL_BLACK   1     /* 1: stop when all 5 sensors see the line (finish marker)    */

/* ---------------- Calibration ---------------- */
#define CAL_SAMPLES         400   /* 400 samples x 10 ms = 4 seconds of sweeping                */

/* ---------------- Motor / PWM ---------------- */
#define PWM_PERIOD          1000  /* Timer_A0 period in counts -> about 1.05 kHz PWM            */
#define BASE_SPEED          550   /* cruising speed, 0..998                                     */
#define MAX_SPEED           900   /* upper limit for either wheel                               */
#define MAX_REVERSE         300   /* a wheel may run backwards up to this much on sharp turns   */

/* ---------------- PID ---------------- */
#define LOOP_MS             5     /* control loop period                                        */

/* Gains are scaled by 1/100:  KP = 25  ->  Kp = 0.25                                           */
#define KP                  25
#define KI                  0
#define KD                  150
#define INTEGRAL_LIMIT      3000L /* anti-windup clamp on the error sum                         */

#endif /* CONFIG_H_ */
