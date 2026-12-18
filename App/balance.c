#include "balance.h"
#include "config.h"
#include <math.h>

static int clamp(int value, int limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

void Balance_Stop(Balance *c)
{
    c->mode = STOPPED;
    c->pwm_l = c->pwm_r = 0;
    c->speed = c->steer = c->integral = c->filtered_speed = 0;
}

static void calibrate(Balance *c, float angle, float rate, int stable)
{
    c->roll.angle = angle;
    if (!stable || fabsf(angle - CENTER_DEG) > START_WINDOW_DEG ||
        fabsf(rate) > 5.0f) {
        c->samples = 0;
        c->gyro_sum = c->angle_sum = 0.0f;
        return;
    }
    c->gyro_sum += rate;
    c->angle_sum += angle;
    if (++c->samples == CAL_SAMPLES) {
        Kalman_Init(&c->roll, c->angle_sum / CAL_SAMPLES, c->gyro_sum / CAL_SAMPLES);
        c->mode = RUNNING;
    }
}

static void drive(Balance *c, int left, int right, uint8_t cmd, int distance_cm,
                  float rate, int16_t gz)
{
    int error, upright, turn;
    float target, damping;
    /* With no recent echo, do not command motion on a forward request. */
    if (cmd == 1 && distance_cm > 0)
        c->speed += distance_cm >= 50 ? MOTOR_SIGN : -MOTOR_SIGN;
    else if (cmd == 5) c->speed -= MOTOR_SIGN;
    else c->speed = 0;
    c->speed = clamp(c->speed, MAX_SPEED);
    if (cmd == 3) c->steer += 30 * MOTOR_SIGN;
    else if (cmd == 7) c->steer -= 30 * MOTOR_SIGN;
    else c->steer = 0;
    c->steer = clamp(c->steer, 150);

    /* Speed PI sets the target angle. Preserve encoder counts per 10 ms. */
    error = left + right - c->speed;
    c->filtered_speed = (int)(0.3f * error + 0.7f * c->filtered_speed);
    c->integral = clamp(c->integral + c->filtered_speed, 20000);
    target = CENTER_DEG + (int)(SPEED_KP * (c->filtered_speed + c->integral / 200.0f));

    /* Original derivative gain expects gyro counts, not degrees/second. */
    upright = (int)(UPRIGHT_KP * (c->roll.angle - target)
                    + UPRIGHT_KD * (rate - c->roll.bias) * GYRO_LSB_DPS);
    damping = c->steer ? 0.0f : 0.6f;
    turn = (int)(10.0f * c->steer + damping * gz);
    c->pwm_l = MOTOR_SIGN * clamp(upright - turn, 7200);
    c->pwm_r = MOTOR_SIGN * clamp(upright + turn, 7200);
}

void Balance_Step(Balance *c, const ImuSample *s, float dt,
                  int left, int right, uint8_t command, int distance_cm)
{
    float ax, ay, az, g2, angle, rate;
    int valid;
    if (c->mode == STOPPED) return;
    if (!(dt >= 0.005f && dt <= 0.015f)) {
        Balance_Stop(c);
        return;
    }
    ax = s->ax / ACCEL_LSB_G;
    ay = s->ay / ACCEL_LSB_G;
    az = s->az / ACCEL_LSB_G;
    g2 = ax * ax + ay * ay + az * az;
    valid = g2 >= 0.80f * 0.80f && g2 <= 1.20f * 1.20f &&
            ay * ay + az * az > 0.25f;
    angle = valid ? atan2f(ay, az) * 57.2957795f : 0.0f;
    rate = s->gx / GYRO_LSB_DPS;

    if (c->mode == CALIBRATING) {
        calibrate(c, angle, rate, valid && g2 > 0.90f && g2 < 1.10f &&
                  fabsf(ax) < 0.20f && left == 0 && right == 0);
        return;
    }
    c->rejected = valid ? 0 : c->rejected + 1;
    Kalman_Update(&c->roll, rate, dt, angle, valid);
    if (c->rejected >= 10 || fabsf(c->roll.angle - CENTER_DEG) > FALL_DEG) {
        Balance_Stop(c);
        return;
    }
    drive(c, left, right, command, distance_cm, rate, s->gz);
}
