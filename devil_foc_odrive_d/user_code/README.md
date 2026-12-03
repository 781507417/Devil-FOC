# 旧代码迁移说明

本目录原有的单轴调试代码已经迁移为：

- [`../../foc_lib`](../../foc_lib/README.md)：可移植的 FOC 控制算法。
- `../Board`：STM32F405/ODrive 板级适配和设备驱动。
- `../App`：双电机应用和 USB 调试命令。

原始文件完整保存在 [`../../backups/devil_foc_odrive_d_before_refactor.zip`](../../backups/devil_foc_odrive_d_before_refactor.zip)，没有参与当前构建。

当前工程用法见 [`../README.md`](../README.md)。
