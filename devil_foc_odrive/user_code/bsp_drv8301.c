#include "bsp_drv8301.h"

extern DRV8301_HandleTypeDef g_drv8301;

HAL_StatusTypeDef bsp_drv8301_refresh_status(void)
{
    return drv8301_refresh_status(&g_drv8301);
}
