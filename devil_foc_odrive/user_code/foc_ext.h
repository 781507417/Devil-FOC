#ifndef USER_CODE_FOC_EXT_H
#define USER_CODE_FOC_EXT_H

#include "foc.h"

/* Application-level helpers kept outside the 20 kHz FOC core. */
bool foc_ext_start_torque(FOC *foc, float torque_current_a);
void foc_ext_stop(FOC *foc);
bool foc_ext_recalibrate(FOC *foc);

#endif /* USER_CODE_FOC_EXT_H */
