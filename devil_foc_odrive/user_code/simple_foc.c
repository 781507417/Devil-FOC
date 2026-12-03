#include "simple_foc.h"

bool simple_foc_set_torque(FOC *foc, float torque_current_a)
{
    if (foc == NULL)
    {
        return false;
    }

    foc_set_current_targets(foc, 0.0f, torque_current_a);
    if (foc_get_state(foc) == FOC_RUN)
    {
        return true;
    }
    return foc_start(foc);
}

void simple_foc_stop(FOC *foc)
{
    if (foc != NULL)
    {
        foc_set_current_targets(foc, 0.0f, 0.0f);
        foc_stop(foc);
    }
}
