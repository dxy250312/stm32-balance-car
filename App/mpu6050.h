#ifndef CAR_MPU6050_H
#define CAR_MPU6050_H
#include "balance.h"

/* Returns nonzero on success. TIM3 must be running at 1 MHz. */
int MPU_Init(void);
int MPU_Read(ImuSample *sample);
#endif
