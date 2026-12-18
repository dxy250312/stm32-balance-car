#include "balance.h"
#include "config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static ImuSample reading(float angle, float rate)
{
    float rad = angle * 0.01745329252f;
    ImuSample s = {0};
    s.ay = (int16_t)lroundf(ACCEL_LSB_G * sinf(rad));
    s.az = (int16_t)lroundf(ACCEL_LSB_G * cosf(rad));
    s.gx = (int16_t)lroundf(GYRO_LSB_DPS * rate);
    return s;
}

static void filter_test(void)
{
    Kalman k;
    float raw_sq = 0, estimate_sq = 0, t = 0;
    Kalman_Init(&k, 0, 0);
    for (int i = 0; i < 6000; ++i) {
        float dt = i % 2 ? 0.009f : 0.011f;
        float prev = 12 * sinf(2 * t);
        t += dt;
        float truth = 12 * sinf(2 * t);
        float noise = 2.0f * sinf(73 * t) + 0.6f * cosf(23 * t);
        float gyro = (truth - prev) / dt + 1.5f + 0.2f * cosf(41 * t);
        Kalman_Update(&k, gyro, dt, truth + noise, 1);
        assert(k.p00 > 0 && k.p11 > 0 && k.p00 * k.p11 >= k.p01 * k.p01);
        if (i >= 1000) {
            raw_sq += noise * noise;
            estimate_sq += (k.angle - truth) * (k.angle - truth);
        }
    }
    printf("angle RMSE: accel %.3f deg, Kalman %.3f deg; bias %.3f deg/s\n",
           sqrt(raw_sq / 5000), sqrt(estimate_sq / 5000), k.bias);
    assert(estimate_sq < 0.02f * raw_sq && fabsf(k.bias - 1.5f) < 0.05f);

    Kalman_Init(&k, 179.9f, 0);
    Kalman_Update(&k, 0, 0.01f, -179.9f, 1);
    assert(fabsf(k.angle) > 179.8f);
    Kalman_Init(&k, 4, 1);
    Kalman_Update(&k, 101, 0.01f, -60, 0);
    assert(fabsf(k.angle - 5) < 0.001f);
    Kalman_Update(&k, 100, 0, -60, 1);
    assert(fabsf(k.angle - 5) < 0.001f);
}

static Balance upright(void)
{
    Balance c = {0};
    ImuSample s = reading(CENTER_DEG, 2.0f);
    ImuSample tilt = reading(30, 0);
    for (int i = 0; i < 2 * CAL_SAMPLES; ++i)
        Balance_Step(&c, &tilt, 0.01f, 0, 0, 0, 1);
    assert(c.mode == CALIBRATING);
    for (int i = 0; i < CAL_SAMPLES; ++i) {
        Balance_Step(&c, &s, 0.01f, 0, 0, 0, 1);
        assert(c.pwm_l == 0 && c.pwm_r == 0);
    }
    assert(c.mode == RUNNING && fabsf(c.roll.bias - 2.0f) < 0.04f);
    for (int i = 0; i < 3000; ++i) Balance_Step(&c, &s, 0.01f, 0, 0, 0, 1);
    assert(fabsf(c.roll.angle - CENTER_DEG) < 0.01f);
    assert(abs(c.pwm_l) <= 1 && abs(c.pwm_r) <= 1);
    return c;
}

static void controller_test(void)
{
    Balance initial = upright(), c = initial;
    ImuSample s = reading(CENTER_DEG, 2);
    Balance_Step(&c, &s, 0.01f, 0, 0, 1, 25);
    assert(c.speed == -MOTOR_SIGN);
    Balance_Step(&c, &s, 0.01f, 0, 0, 1, 0);
    assert(c.speed == 0);
    for (int i = 0; i < 40; ++i) Balance_Step(&c, &s, 0.01f, 0, 0, 1, 100);
    assert(c.speed == MOTOR_SIGN * MAX_SPEED);
    Balance_Step(&c, &s, 0.01f, 0, 0, 0, 1);
    assert(c.speed == 0);
    Balance_Step(&c, &s, 0.01f, 0, 0, 5, 1);
    assert(c.speed == -MOTOR_SIGN);
    Balance_Step(&c, &s, 0.01f, 0, 0, 3, 1);
    assert(c.pwm_l < c.pwm_r);

    c = initial;
    for (int i = 1; i <= 70 && c.mode == RUNNING; ++i) {
        s = reading(CENTER_DEG + i, 102.0f);
        Balance_Step(&c, &s, 0.01f, 0, 0, 0, 1);
        if (i == 1) assert(c.pwm_l > 0 && c.pwm_r > 0);
        if (i == 30) assert(fabsf(c.roll.angle - CENTER_DEG - i) < 0.1f);
        assert(abs(c.pwm_l) <= 7200 && abs(c.pwm_r) <= 7200);
    }
    assert(c.mode == STOPPED && !c.pwm_l && !c.pwm_r);
    s = reading(CENTER_DEG, 0);
    for (int i = 0; i < 200; ++i) Balance_Step(&c, &s, 0.01f, 0, 0, 1, 1);
    assert(c.mode == STOPPED && !c.pwm_l && !c.pwm_r);

    c = initial;
    s.az = 32000;
    for (int i = 0; i < 9; ++i) Balance_Step(&c, &s, 0.01f, 0, 0, 0, 1);
    assert(c.mode == RUNNING);
    Balance_Step(&c, &s, 0.01f, 0, 0, 0, 1);
    assert(c.mode == STOPPED && !c.pwm_l && !c.pwm_r);
    c = initial;
    Balance_Step(&c, &s, 0.03f, 0, 0, 0, 1);
    assert(c.mode == STOPPED && !c.pwm_l && !c.pwm_r);
}

int main(void)
{
    filter_test();
    controller_test();
    printf("MOTOR_MODEL=%d: PASS\n", MOTOR_MODEL);
    return 0;
}
