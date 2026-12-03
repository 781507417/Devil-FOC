#include "foc_ext.h"

bool foc_ext_start_torque(FOC *foc, float torque_current_a)
{
    if (foc == NULL)
    {
        return false;
    }

    foc_set_current_targets(foc, 0.0f, torque_current_a);
    return foc_start(foc);
}

void foc_ext_stop(FOC *foc)
{
    foc_set_current_targets(foc, 0.0f, 0.0f);
    foc_stop(foc);
}

bool foc_ext_recalibrate(FOC *foc)
{
    return foc_start_calibration(foc);
}
