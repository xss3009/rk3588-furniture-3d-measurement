# RT-Thread AMP 固件源码

该目录是便于评审阅读的 RT-Thread AMP 关键源码视图。可复现构建以根目录 `sdk_overlay/` 为准。

重点文件：

- `applications/rtpa_app.c`：应用启动和各控制模块初始化。
- `applications/rtpa_stepper.c`：CAN 闭环步进电机、转盘/高度轴、回零和低位安全约束。
- `applications/rtpa_gimbal.c`：串口总线二轴云台、ID/状态检测、busy guard 和 ±0.5° 空闲保持。
- `applications/rtpa_abi.h`：Linux/RT-Thread 共享内存 ABI。
- `applications/rtpa_msh.c`：网页 MSH 控制台命令桥接。
