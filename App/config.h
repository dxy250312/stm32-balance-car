#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

/* Choose one motor profile. Check polarity with wheels off the ground. */
#ifndef MOTOR_MODEL
#define MOTOR_MODEL 520
#endif
#if MOTOR_MODEL == 520
#define MOTOR_SIGN       1
#define UPRIGHT_KP       180.0f
#define UPRIGHT_KD       2.0f
#define SPEED_KP         0.6f
#define MAX_SPEED        30
#elif MOTOR_MODEL == 370
#define MOTOR_SIGN       (-1)
#define UPRIGHT_KP       (-120.0f)
#define UPRIGHT_KD       (-0.75f)
#define SPEED_KP         (-1.1f)
#define MAX_SPEED        12
#else
#error Select MOTOR_MODEL 370 or 520
#endif

/* Change these only when the corresponding motor leads are reversed. */
#define LEFT_POLARITY    1
#define RIGHT_POLARITY   1
#define CENTER_DEG       3.0f
#define START_WINDOW_DEG 8.0f
#define FALL_DEG         60.0f
#define CAL_SAMPLES      100
#define SAMPLE_HZ        100
#define TIMEOUT_MS       30U
#define GYRO_LSB_DPS     16.4f   /* +/-2000 deg/s */
#define ACCEL_LSB_G      16384.0f /* +/-2 g */

/* Continuous process noise densities and per-sample measurement variance. */
#define Q_ANGLE          0.02f   /* deg^2/s */
#define Q_BIAS           0.003f  /* (deg/s)^2/s */
#define R_ANGLE          1.0f    /* deg^2 */
#endif
