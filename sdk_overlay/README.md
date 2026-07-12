# SDK Overlay

本目录保持完整 RK3588 Generic SDK 的相对路径结构。

复现构建时，将本目录内容覆盖到 SDK 根目录：

```bash
cp -a sdk_overlay/. /path/to/Generic_SDK/
```

覆盖后，作品 RT-Thread AMP BSP 位于：

```text
rtos/bsp/rockchip/rk3588-64
```

本目录不包含完整 SDK、rootfs、工具链、构建产物或固件镜像。

关键的跨 BSP 覆盖文件也按完整 SDK 相对路径保存，包括：

```text
rtos/bsp/rockchip/common/drivers/drv_canfd.c
kernel-6.1/arch/arm64/boot/dts/rockchip/rk3588-lubancat-5-linux-amp.dts
kernel-6.1/arch/arm64/boot/dts/rockchip/rk3588-lubancat-5io-linux-amp.dts
```
