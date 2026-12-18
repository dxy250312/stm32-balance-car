#ifndef CAR_KALMAN_H
#define CAR_KALMAN_H

/* Symmetric covariance, state = [roll (deg), gyro X bias (deg/s)]. */
typedef struct {
    float angle, bias;
    float p00, p01, p11;
} Kalman;

void Kalman_Init(Kalman *k, float angle, float bias);
/* dt in seconds. When valid == 0, propagate without accelerometer feedback. */
void Kalman_Update(Kalman *k, float gyro_dps, float dt, float accel_deg, int valid);
#endif
