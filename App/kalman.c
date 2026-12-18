#include "kalman.h"
#include "config.h"

static float wrap(float angle)
{
    if (angle >= 180.0f) return angle - 360.0f;
    if (angle < -180.0f) return angle + 360.0f;
    return angle;
}

void Kalman_Init(Kalman *k, float angle, float bias)
{
    k->angle = wrap(angle);
    k->bias = bias;
    k->p00 = R_ANGLE;
    k->p01 = 0.0f;
    k->p11 = 1.0f;
}

void Kalman_Update(Kalman *k, float gyro_dps, float dt, float accel_deg, int valid)
{
    float a, b, d, innovation, gain_angle, gain_bias, keep;
    if (!(dt > 0.0f && dt <= 0.05f)) return;

    /* F = [[1,-dt],[0,1]]. Integrate bias random walk over dt. */
    k->angle = wrap(k->angle + dt * (gyro_dps - k->bias));
    a = k->p00 + dt * (Q_ANGLE - 2.0f * k->p01
        + dt * (k->p11 + dt * Q_BIAS / 3.0f));
    b = k->p01 - dt * (k->p11 + 0.5f * dt * Q_BIAS);
    d = k->p11 + dt * Q_BIAS;
    if (!valid) {
        k->p00 = a;
        k->p01 = b;
        k->p11 = d;
        return;
    }

    /* H = [1,0]. Wrap the residual across the +/-180 degree boundary. */
    innovation = wrap(accel_deg - k->angle);
    gain_angle = a / (a + R_ANGLE);
    gain_bias = b / (a + R_ANGLE);
    k->angle = wrap(k->angle + gain_angle * innovation);
    k->bias += gain_bias * innovation;

    /* Joseph form: (I-KH) P (I-KH)' + K R K'. */
    keep = 1.0f - gain_angle;
    k->p00 = keep * keep * a + gain_angle * gain_angle * R_ANGLE;
    k->p01 = keep * (b - gain_bias * a) + gain_angle * gain_bias * R_ANGLE;
    k->p11 = d - 2.0f * gain_bias * b + gain_bias * gain_bias * (a + R_ANGLE);
}
