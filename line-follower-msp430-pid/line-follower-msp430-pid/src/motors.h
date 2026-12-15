#ifndef MOTORS_H_
#define MOTORS_H_

#include <stdint.h>

void motors_init(void);

/* Speed range: -MAX_REVERSE .. +998. Positive = forward, negative = reverse. */
void motors_set(int16_t left, int16_t right);
void motors_stop(void);

#endif /* MOTORS_H_ */
