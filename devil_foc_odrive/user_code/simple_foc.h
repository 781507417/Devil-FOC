#ifndef USER_CODE_SIMPLE_FOC_H
#define USER_CODE_SIMPLE_FOC_H

#include "foc.h"

/* Minimal current/torque-mode facade for simple application code. */
bool simple_foc_set_torque(FOC *foc, float torque_current_a);
void simple_foc_stop(FOC *foc);

#endif /* USER_CODE_SIMPLE_FOC_H */
