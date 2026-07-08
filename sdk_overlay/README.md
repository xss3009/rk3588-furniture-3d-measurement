# SDK Overlay

本目录用于覆盖回完整 RK3588 Generic SDK，保留本作品相关的 RT-Thread AMP BSP 源码、配置和构建脚本。

完整 SDK 请按仓库根目录 `REPRODUCE_WITH_OFFICIAL_SDK.md` 从野火/鲁班猫官方 `LubanCat/manifests` 获取。本 overlay 不包含 rootfs、交叉工具链、编译输出、固件镜像或完整系统镜像。

使用方式：

1. 准备完整 RK3588 Generic SDK。
2. 将本目录下的 `rtos/` 覆盖到 SDK 根目录。
3. 进入 `rtos/bsp/rockchip/rk3588-64`。
4. 使用原 SDK 工具链构建 FIT 格式 `amp.img`。

本目录不是完整 SDK，不包含 rootfs、交叉工具链、编译输出、固件镜像或完整系统镜像。
