#ifndef __SIMPLE_FOC
#define __SIMPLE_FOC

#include "foc.h"
#include "foc_ext.h"

void simple_foc_set_torque(FOC *foc,BLDC_MOTOR *motor);
void update_foc_theta(FOC *foc,BLDC_MOTOR *motor);
void simple_foc_init(FOC *foc,BLDC_MOTOR *motor,TIM_HandleTypeDef *tim);

#endif
