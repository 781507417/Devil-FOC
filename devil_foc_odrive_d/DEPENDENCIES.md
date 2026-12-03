# 本地依赖

工程使用的 HAL、CMSIS、FreeRTOS 和 USB 依赖已经复制到当前目录，以相对路径编译，不再依赖某个用户的 STM32Cube 安装路径。

- 来源：STM32Cube_FW_F4_V1.28.0。
- `Drivers/STM32F4xx_HAL_Driver`：所需 HAL 源文件和头文件。
- `Drivers/CMSIS`：Cortex-M 核心头文件与 STM32F405 设备头文件。
- `Middlewares/Third_Party/FreeRTOS`：内核、CMSIS-RTOS v2 包装及 RVDS Cortex-M4F port。
- `Middlewares/ST/STM32_USB_Device_Library`：USB Device Core 与 CDC。

此目录仅包含当前工程所需子集，不是完整 STM32Cube 固件包。迁移到其他 STM32 时，应换用对应系列和型号的 HAL/CMSIS/启动代码。第三方文件保留原有版权及许可证，许可证随各组件保存。可移植 FOC 核心不依赖 CMSIS-DSP Pack。
