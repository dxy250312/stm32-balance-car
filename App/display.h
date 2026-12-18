#ifndef CAR_DISPLAY_H
#define CAR_DISPLAY_H
#include "balance.h"
void Display_Init(void);
void Display_Update(Mode mode, float angle, float bias, int left, int right, int cm);
#endif
