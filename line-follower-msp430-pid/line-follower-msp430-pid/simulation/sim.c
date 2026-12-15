#include <stdio.h>
#include <math.h>
#include <setjmp.h>
#include <stdlib.h>
#include "msp430.h"

volatile uint16_t WDTCTL, TA0CCR0, TA0CCR1, TA0CCR2, TA0CCTL1, TA0CCTL2, TA0CTL;
volatile uint16_t TA1CCR0, TA1CTL, ADC12CTL0, ADC12CTL1;
volatile uint8_t  P1DIR, P1OUT, P1SEL, P2DIR, P2REN, P2OUT, P2IN=0xFF, P4DIR, P4OUT, P6SEL, P8DIR, P8OUT;
volatile uint8_t  ADC12MCTL0, ADC12MCTL1, ADC12MCTL2, ADC12MCTL3, ADC12MCTL4;

#define main fw_main
#include "main.c"
#undef main

/* ---------------- simple physical model ---------------- */
static const double DT = 0.005, VMAX = 0.5, WHEELBASE = 0.10, TAU = 0.05;
static const double LS = 0.07, SPACING = 0.012, LINE_W = 0.02;
static double X, Y, TH, VL, VR, T;
static int track;                       /* 1 = sine curves, 2 = 90 degree corner */
#define NP 4000
static double px[NP], py[NP]; static int np;
static double max_err, sum_err; static long steps, lost_steps;
static jmp_buf done; static double T_LIMIT;
static double finish_x = 1e9;

static void build(void){
    np = 0;
    if (track == 1) {
        for (double x = -0.1; x <= 2.2; x += 0.001) {
            double r = (x - 0.3) / 0.4; r = r < 0 ? 0 : r > 1 ? 1 : r;
            px[np] = x; py[np++] = 0.06 * r * sin(2*M_PI*(x-0.3)/0.8);
        }
        finish_x = 2.0;
    } else {
        for (double x = -0.1; x <= 0.6; x += 0.001) { px[np] = x; py[np++] = 0; }
        for (double y = 0; y <= 1.0; y += 0.001)    { px[np] = 0.6; py[np++] = y; }
    }
}
static double dist_line(double sx, double sy){
    double best = 1e9;
    for (int i = 0; i < np; i++) { double d = hypot(sx-px[i], sy-py[i]); if (d < best) best = d; }
    return best;
}
static void sensor_pos(int i, double *sx, double *sy){
    double ly = (2 - i) * SPACING;          /* index 0 = leftmost */
    *sx = X + LS*cos(TH) - ly*sin(TH);
    *sy = Y + LS*sin(TH) + ly*cos(TH);
}
uint16_t sim_adc(int ch){
    double sx, sy; sensor_pos(ch, &sx, &sy);
    double on;
    if (track == 1 && fabs(sx - finish_x) < 0.02) on = 1.0;          /* finish bar */
    else on = 1.0 / (1.0 + exp((dist_line(sx, sy) - LINE_W/2) / 0.0025));
    double raw = 450 + on * (3550 - 450) + ((rand() % 41) - 20);     /* +-20 counts noise */
    return (uint16_t)raw;
}
static double duty_of(int in_a, int in_b, uint16_t ccr){
    double d = ccr / (double)(PWM_PERIOD - 1);
    if (in_a && !in_b) return d;
    if (!in_a && in_b) return -d;
    return 0;
}
static void step(void){
    double dl = duty_of(P8OUT & BIT1, P8OUT & BIT2, TA0CCR2);        /* left  */
    double dr = duty_of(P4OUT & BIT0, P4OUT & BIT3, TA0CCR1);        /* right */
    VL += (dl*VMAX - VL) * DT / TAU;  VR += (dr*VMAX - VR) * DT / TAU;
    double v = (VL+VR)/2, w = (VR-VL)/WHEELBASE;
    X += v*cos(TH)*DT; Y += v*sin(TH)*DT; TH += w*DT; T += DT;
    double e = dist_line(X + 0.0*cos(TH), Y);  /* axle distance to path */
    if (e > max_err) max_err = e; sum_err += e; steps++;
    if (P1OUT & LED_RED) lost_steps++;
    if (T > T_LIMIT) longjmp(done, 1);
}
uint16_t *sim_ta1cctl0(void){
    static uint16_t reg = 0;
    if (!(reg & CCIFG)) { step(); reg |= CCIFG; }
    return &reg;
}

static void run_case(const char *name, double kp, double ki, double kd_unused, double tlim){
    (void)kp; (void)ki; (void)kd_unused;
    X = 0.0; Y = 0.0; TH = 0.0; VL = VR = 0; T = 0; max_err = sum_err = 0; steps = lost_steps = 0;
    T_LIMIT = tlim; P4OUT = 0; P8OUT = 0; TA0CCR1 = TA0CCR2 = 0; P1OUT = 0;
    build();
    /* calibration: sweep the array across the line like a person would */
    sensors_calibrate_reset();
    double sx0 = X, sy0 = Y, th0 = TH;
    for (int k = -60; k <= 60; k++) { Y = sy0 + k*0.001; sensors_calibrate_sample(); }
    for (int k = 60; k >= -60; k--) { Y = sy0 + k*0.001; sensors_calibrate_sample(); }
    X = sx0; Y = sy0; TH = th0;
    int rc = setjmp(done);
    if (!rc) run();
    printf("%-28s finished=%s  t=%.2fs  x=%.2f y=%.2f  max_dev=%.1f mm  mean_dev=%.1f mm  line_lost=%.1f%% of time\n",
           name, rc ? "NO (time limit)" : "YES (stopped at finish bar)", T, X, Y,
           max_err*1000, sum_err/steps*1000, 100.0*lost_steps/steps);
}
int main(void){
    srand(1);
    track = 1; run_case("sine curves, 2 m, default PID", 0,0,0, 20);
    track = 2; run_case("sharp 90 deg corner, 6 s",     0,0,0, 6);
    return 0;
}
