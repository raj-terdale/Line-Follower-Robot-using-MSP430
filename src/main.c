/*
 * Line Follower Robot - MSP430F5529, 5 IR sensors, PID control, L298N driver.
 *
 * Operation
 *   1. Power on. Red LED blinks slowly = waiting.
 *   2. Press S1 (P2.1): red LED stays ON for 4 s. Sweep the robot left and
 *      right across the line so every sensor sees both line and background.
 *   3. Red LED turns OFF = calibration done. Place the robot on the line
 *      and press S1 again to start.
 *   4. At the end marker (all sensors on black) the robot stops and the green
 *      LED lights. Press S1 to run again.
 *
 * Control loop (every LOOP_MS):
 *      position = weighted average of the 5 sensors   (0 .. 4000)
 *      error    = position - 2000                      (-2000 .. +2000)
 *      correction = Kp*error + Ki*sum(error) + Kd*(error - last_error)
 *      left  motor = BASE_SPEED + correction
 *      right motor = BASE_SPEED - correction
 */
#include "config.h"
#include "motors.h"
#include "sensors.h"

#define LED_RED     BIT0    /* P1.0 */
#define LED_GREEN   BIT7    /* P4.7 */
#define BUTTON      BIT1    /* P2.1 (S1), active low */

#define LOOP_TICKS  (((CPU_HZ / 8UL) * LOOP_MS) / 1000UL)   /* Timer_A1 runs at SMCLK/8 */

static void board_init(void)
{
    WDTCTL = WDTPW | WDTHOLD;           /* stop watchdog */

    P1DIR |= LED_RED;    P1OUT &= ~LED_RED;
    P4DIR |= LED_GREEN;  P4OUT &= ~LED_GREEN;

    P2DIR &= ~BUTTON;                   /* button input with pull-up */
    P2REN |= BUTTON;
    P2OUT |= BUTTON;

    /* Timer_A1: free-running loop timer, CCIFG is set every LOOP_MS */
    TA1CCR0  = (uint16_t)(LOOP_TICKS - 1);
    TA1CCTL0 = 0;
    TA1CTL   = TASSEL_2 | ID_3 | MC_1 | TACLR;
}

static void wait_for_button(void)
{
    while (P2IN & BUTTON) {                 /* wait for press, blink red LED */
        P1OUT ^= LED_RED;
        __delay_cycles(CPU_HZ / 8);         /* 2 x 125 ms = slow blink */
        __delay_cycles(CPU_HZ / 8);
    }
    P1OUT &= ~LED_RED;
    __delay_cycles(CPU_HZ / 50);            /* debounce about 20 ms */
    while (!(P2IN & BUTTON)) { }            /* wait for release */
    __delay_cycles(CPU_HZ / 50);
}

static void calibrate(void)
{
    uint16_t n;
    sensors_calibrate_reset();
    P1OUT |= LED_RED;                       /* red ON = sweep the robot over the line */
    for (n = 0; n < CAL_SAMPLES; n++) {
        sensors_calibrate_sample();
        __delay_cycles(CPU_HZ / 100);       /* about 10 ms */
    }
    P1OUT &= ~LED_RED;
}

static int16_t clamp_speed(int32_t s)
{
    if (s > MAX_SPEED)     s = MAX_SPEED;
    if (s < -MAX_REVERSE)  s = -MAX_REVERSE;
    return (int16_t)s;
}

static void run(void)
{
    int32_t integral   = 0;
    int16_t last_error = 0;
    line_t  line;

    P4OUT &= ~LED_GREEN;
    TA1CTL |= TACLR;
    TA1CCTL0 &= ~CCIFG;

    for (;;) {
        /* wait for the next control tick */
        while (!(TA1CCTL0 & CCIFG)) { }
        TA1CCTL0 &= ~CCIFG;

        sensors_read_line(&line);

#if STOP_ON_ALL_BLACK
        if (line.all_on_line) {             /* finish marker */
            motors_stop();
            P4OUT |= LED_GREEN;
            return;
        }
#endif

        if (line.line_found) {
            P1OUT &= ~LED_RED;
        } else {
            P1OUT |= LED_RED;               /* red LED = line lost */
            integral = 0;
        }

        /* ---- PID ---- */
        {
            int16_t error = line.position - CENTER_POSITION;
            int32_t derivative, correction;

            integral += error;
            if (integral >  INTEGRAL_LIMIT) integral =  INTEGRAL_LIMIT;
            if (integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;

            derivative = (int32_t)error - last_error;
            last_error = error;

            correction = ((int32_t)KP * error
                        + (int32_t)KI * integral
                        + (int32_t)KD * derivative) / 100;

            /* error > 0: line is on the right -> left wheel faster, right wheel slower */
            motors_set(clamp_speed(BASE_SPEED + correction),
                       clamp_speed(BASE_SPEED - correction));
        }
    }
}

int main(void)
{
    board_init();
    motors_init();
    sensors_init();

    wait_for_button();      /* press S1 -> start calibration */
    calibrate();
    P1OUT &= ~LED_RED;

    for (;;) {
        wait_for_button();  /* press S1 -> run */
        run();              /* returns at the finish marker */
    }
}
