#ifndef SENSORS_H_
#define SENSORS_H_

#include <stdint.h>
#include "config.h"

typedef struct {
    uint16_t value[NUM_SENSORS]; /* normalised 0..1000, high = line seen            */
    int16_t  position;           /* 0 .. 4000, 2000 = line under the middle sensor  */
    uint8_t  line_found;         /* at least one sensor sees the line               */
    uint8_t  all_on_line;        /* every sensor sees the line (finish marker)      */
} line_t;

void sensors_init(void);

/* Calibration: call reset once, then sample repeatedly while the robot is swept
 * across the line so every sensor sees both the line and the background. */
void sensors_calibrate_reset(void);
void sensors_calibrate_sample(void);

/* Read all five sensors and compute the line position. */
void sensors_read_line(line_t *out);

#endif /* SENSORS_H_ */
