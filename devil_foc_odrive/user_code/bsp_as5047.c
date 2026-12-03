#include "bsp_as5047.h"

extern AS5047_HandleTypeDef g_as5047;

AS5047_STATUS bsp_as5047_read_angle(float *angle_rad)
{
    return as5047_read_angle(&g_as5047, angle_rad);
}
