# 构建、烧录与运行说明

本目录集中保存 RK3588 AMP 固件构建、FIT 镜像生成、AMP 分区烧录、运动边界验收和 MKS CAN 协议核查说明。

- `BUILD_FLASH.md`：完整 SDK + overlay 的构建和烧录流程。
- `MOTION_BOUNDARY_ACCEPTANCE.md`：多轴运动与防撞验收方法。
- `MKS_V109_PROTOCOL_AUDIT.md`：MKS SERVO42&57D CAN v1.0.9 协议核查。

烧录时只写入 FIT 格式 `amp.img` 到 AMP 分区，不覆盖 Linux boot、rootfs 或其他分区。
