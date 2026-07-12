# RT-Thread AMP 固件源码

本目录提供便于评审阅读的 RT-Thread AMP 固件源码、板级配置、调试工具和静态测试。可复现构建以根目录 `sdk_overlay/` 为准。

代码入口：

- `applications/rtpa_app.c`：应用启动和控制模块初始化。
- `applications/rtpa_stepper.c`：CAN 闭环步进电机、转盘、高度轴和回零控制。
- `applications/rtpa_gimbal.c`：串口总线二轴云台和状态闭环。
- `applications/rtpa_motion.c`：多轴联动状态机与采集令牌。
- `applications/rtpa_abi.h`：Linux/RT-Thread 共享内存 ABI。
- `applications/rtpa_msh.c`：网页 MSH 控制台命令桥接。
