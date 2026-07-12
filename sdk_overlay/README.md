# RK3588 SDK Overlay

本目录按照完整野火/鲁班猫 RK3588 Generic SDK 的相对路径组织，用于将作品相关源码和配置覆盖回官方 SDK。

```bash
cp -a sdk_overlay/. /path/to/Generic_SDK/
```

RT-Thread AMP BSP 覆盖后位于：

```text
rtos/bsp/rockchip/rk3588-64
```

跨 BSP 的必要覆盖文件同样保留原路径，包括 CAN 驱动和 Linux AMP 设备树。该目录不包含完整 SDK、rootfs、工具链、构建产物或固件镜像。
