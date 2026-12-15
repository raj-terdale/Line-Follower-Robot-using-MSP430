/*
 * motors.c - L298N dual H-bridge driver.
 *
 *   Right motor : IN1 = P4.0, IN2 = P4.3, ENA (PWM) = P1.2 (TA0.1)
 *   Left  motor : IN3 = P8.1, IN4 = P8.2, ENB (PWM) = P1.3 (TA0.2)
 *
 * Direction is set by the IN pins, speed by the PWM duty cycle on the
 * enable pins. Remove the ENA/ENB jumpers on the L298N board so the PWM
 * signal is not overridden.
 */
#include "config.h"
#include "motors.h"

#define R_IN1   BIT0    /* P4.0 */
#define R_IN2   BIT3    /* P4.3 */
#define L_IN3   BIT1    /* P8.1 */
#define L_IN4   BIT2    /* P8.2 */

#define MAX_DUTY   (PWM_PERIOD - 2)   /* CCRn must stay below CCR0 for reset/set mode */

void motors_init(void)
{
    /* Direction pins: outputs, both low = motors stopped */
    P4DIR |= R_IN1 | R_IN2;
    P4OUT &= ~(R_IN1 | R_IN2);
    P8DIR |= L_IN3 | L_IN4;
    P8OUT &= ~(L_IN3 | L_IN4);

    /* PWM pins P1.2 and P1.3 -> Timer_A0 outputs TA0.1 and TA0.2 */
    P1DIR |= BIT2 | BIT3;
    P1SEL |= BIT2 | BIT3;

    TA0CCR0  = PWM_PERIOD - 1;          /* period                        */
    TA0CCR1  = 0;                       /* right duty                    */
    TA0CCR2  = 0;                       /* left duty                     */
    TA0CCTL1 = OUTMOD_7;                /* reset/set -> duty = CCR1/CCR0 */
    TA0CCTL2 = OUTMOD_7;
    TA0CTL   = TASSEL_2 | MC_1 | TACLR; /* SMCLK, up mode                */
}

static uint16_t magnitude(int16_t s)
{
    uint16_t m = (s < 0) ? (uint16_t)(-s) : (uint16_t)s;
    return (m > MAX_DUTY) ? MAX_DUTY : m;
}

static void drive_right(int16_t s)
{
    if (s >= 0) { P4OUT |= R_IN1;  P4OUT &= ~R_IN2; }   /* forward */
    else        { P4OUT &= ~R_IN1; P4OUT |= R_IN2;  }   /* reverse */
    TA0CCR1 = magnitude(s);
}

static void drive_left(int16_t s)
{
    if (s >= 0) { P8OUT |= L_IN3;  P8OUT &= ~L_IN4; }   /* forward */
    else        { P8OUT &= ~L_IN3; P8OUT |= L_IN4;  }   /* reverse */
    TA0CCR2 = magnitude(s);
}

void motors_set(int16_t left, int16_t right)
{
    drive_left(left);
    drive_right(right);
}

void motors_stop(void)
{
    TA0CCR1 = 0;
    TA0CCR2 = 0;
    P4OUT &= ~(R_IN1 | R_IN2);
    P8OUT &= ~(L_IN3 | L_IN4);
}
