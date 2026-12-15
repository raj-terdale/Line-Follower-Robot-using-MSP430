/*
 * sensors.c - 5-channel analog IR sensor array on ADC12_A.
 *
 *   Sensor 1 (leftmost)  -> P6.0 (A0)
 *   Sensor 2             -> P6.1 (A1)
 *   Sensor 3 (centre)    -> P6.2 (A2)
 *   Sensor 4             -> P6.3 (A3)
 *   Sensor 5 (rightmost) -> P6.4 (A4)
 *
 * Power the sensor modules from 3.3 V so their analog outputs never exceed
 * the ADC input range.
 *
 * Line position is the weighted average of the five readings:
 *
 *        sum(value_i * i * 1000)
 *  pos = -----------------------      i = 0..4   ->   pos = 0 .. 4000
 *            sum(value_i)
 */
#include "config.h"
#include "sensors.h"

static uint16_t cal_min[NUM_SENSORS];
static uint16_t cal_max[NUM_SENSORS];
static int16_t  last_position = CENTER_POSITION;

void sensors_init(void)
{
    P6SEL |= BIT0 | BIT1 | BIT2 | BIT3 | BIT4;     /* analog function */

    /* 16-cycle sample time, one trigger converts the whole sequence */
    ADC12CTL0 = ADC12SHT0_2 | ADC12MSC | ADC12ON;
    ADC12CTL1 = ADC12SHP | ADC12CONSEQ_1;          /* sequence of channels, once */

    ADC12MCTL0 = ADC12INCH_0;
    ADC12MCTL1 = ADC12INCH_1;
    ADC12MCTL2 = ADC12INCH_2;
    ADC12MCTL3 = ADC12INCH_3;
    ADC12MCTL4 = ADC12INCH_4 | ADC12EOS;           /* end of sequence */

    ADC12CTL0 |= ADC12ENC;                         /* enable conversions */
}

static void read_raw(uint16_t raw[NUM_SENSORS])
{
    ADC12CTL0 |= ADC12SC;                          /* start the sequence */
    while (ADC12CTL1 & ADC12BUSY) { }
    raw[0] = ADC12MEM0;
    raw[1] = ADC12MEM1;
    raw[2] = ADC12MEM2;
    raw[3] = ADC12MEM3;
    raw[4] = ADC12MEM4;
}

void sensors_calibrate_reset(void)
{
    uint8_t i;
    for (i = 0; i < NUM_SENSORS; i++) {
        cal_min[i] = 4095;
        cal_max[i] = 0;
    }
}

void sensors_calibrate_sample(void)
{
    uint16_t raw[NUM_SENSORS];
    uint8_t i;
    read_raw(raw);
    for (i = 0; i < NUM_SENSORS; i++) {
        if (raw[i] < cal_min[i]) cal_min[i] = raw[i];
        if (raw[i] > cal_max[i]) cal_max[i] = raw[i];
    }
}

/* Scale a raw ADC reading to 0..1000, where 1000 always means "line". */
static uint16_t normalise(uint8_t i, uint16_t raw)
{
    int32_t v;
    uint16_t lo = cal_min[i];
    uint16_t hi = cal_max[i];

    if (hi < lo + MIN_CAL_RANGE) return 0;         /* sensor never saw contrast */

    v = ((int32_t)raw - lo) * 1000L / (hi - lo);
    if (v < 0)    v = 0;
    if (v > 1000) v = 1000;
    if (!LINE_IS_HIGH) v = 1000 - v;
    return (uint16_t)v;
}

void sensors_read_line(line_t *out)
{
    uint16_t raw[NUM_SENSORS];
    int32_t  weighted = 0;
    uint16_t sum = 0;
    uint8_t  on_count = 0;
    uint8_t  i;

    read_raw(raw);

    for (i = 0; i < NUM_SENSORS; i++) {
        uint16_t v = normalise(i, raw[i]);
        out->value[i] = v;

        if (v > LINE_SEEN_LEVEL) on_count++;
        if (v > NOISE_FLOOR) {
            weighted += (int32_t)v * ((int32_t)i * SENSOR_SPACING);
            sum += v;
        }
    }

    out->line_found  = (on_count > 0);
    out->all_on_line = (on_count == NUM_SENSORS);

    if (out->line_found && sum > 0) {
        last_position = (int16_t)(weighted / sum);
    } else {
        /* Line lost: assume it left on the side where it was last seen */
        last_position = (last_position < CENTER_POSITION) ? 0
                                                          : (NUM_SENSORS - 1) * SENSOR_SPACING;
    }
    out->position = last_position;
}
