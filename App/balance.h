#ifndef CAR_BALANCE_H
#define CAR_BALANCE_H
#include <stdint.h>
#include "kalman.h"

typedef struct {
    int16_t ax, ay, az, gx, gy, gz;
} ImuSample;

typedef enum { CALIBRATING, RUNNING, STOPPED } Mode;
typedef struct {
    Kalman roll;
    Mode mode;
    int samples, rejected;
    float gyro_sum, angle_sum;
    int speed, steer, filtered_speed, integral;
    int pwm_l, pwm_r;
} Balance;

/* Zero-initialize before first use. STOPPED latches until reset. */
void Balance_Stop(Balance *c);
void Balance_Step(Balance *c, const ImuSample *s, float dt,
                  int left, int right, uint8_t command, int distance_cm);
#endif
