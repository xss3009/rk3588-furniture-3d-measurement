# 构建与烧录说明

本仓库不是完整 RK3588 SDK，而是作品关键源码和 SDK overlay。`sdk_overlay/` 不能替代完整 SDK；复现 RT-Thread AMP 固件时，需要先准备同版本完整 RK3588 Generic SDK，然后把本仓库的 `sdk_overlay/` 覆盖到 SDK 根目录。

## 1. 准备 SDK

```bash
cd ~/LubanCat_SDK/Generic_SDK
# 按官方 manifests 获取完整 SDK，本仓库不再分发完整 SDK/rootfs/toolchain。
```

## 2. 覆盖 overlay

```bash
cp -a /path/to/06_github_upload_repo/sdk_overlay/. ~/LubanCat_SDK/Generic_SDK/
```

覆盖后 BSP 路径为：

```text
rtos/bsp/rockchip/rk3588-64
```

## 3. 构建 RT-Thread AMP

```bash
cd ~/LubanCat_SDK/Generic_SDK/rtos/bsp/rockchip/rk3588-64
./build.sh 3
./mkimage.sh Image/amp_linux.its
dumpimage -l Image/amp.img
```

期望输出 FIT 镜像：

```text
Image/amp.img
```

当前工程使用的 AMP FIT load address 为 `0x01800000`。

`dumpimage` 必须只显示一个 `Image 0 (amp3)`，并满足：

```text
Load Address: 0x01800000
Kernel: unavailable
Loadables: amp3
```

## 4. 只烧录 AMP 分区

不要烧写完整 Linux 镜像，不要覆盖 boot/rootfs，也不要把裸 `rtt3.bin`
写入分区。只把 FIT 格式 `amp.img` 写入 AMP 分区。

当前已验证板卡 IP 为 `192.168.3.156`，已验证 `amp.img` SHA256 为
`d069487251e4b31e38d76fb0e6c63f631316b9dd318e7f2f335208c0f5d5b6f7`。
先在主机端校验镜像，再上传并复核板端输入镜像：

```bash
BOARD_IP=192.168.3.156
EXPECTED_AMP_SHA256=d069487251e4b31e38d76fb0e6c63f631316b9dd318e7f2f335208c0f5d5b6f7
test "$(sha256sum Image/amp.img | awk '{print $1}')" = "$EXPECTED_AMP_SHA256"
scp Image/amp.img cat@"$BOARD_IP":/tmp/amp.img
ssh cat@"$BOARD_IP" "test \"\$(sha256sum /tmp/amp.img | awk '{print \$1}')\" = '$EXPECTED_AMP_SHA256' && stat -c '%s' /tmp/amp.img"
```

在板端逐项验证目标。以下示例对应本项目当前板卡布局；如果任一断言失败，
立即停止，不得继续 `dd`：

```bash
target=$(readlink -f /dev/disk/by-partlabel/amp)
test "$target" = /dev/mmcblk0p7
test "$(lsblk -ndo PARTLABEL "$target" | xargs)" = amp
test "$(sudo blockdev --getsize64 "$target")" -eq 4194304
test -z "$(findmnt -n -S "$target" -o TARGET)"
```

完整备份当前 AMP 分区：

```bash
sudo dd if="$target" of=amp-partition-backup.img bs=1M count=4 status=progress
sha256sum amp-partition-backup.img
```

确认备份已转存后，只写 FIT 文件的实际字节数，不清零其余分区空间：

```bash
size=$(stat -c "%s" /tmp/amp.img)
expected=$(sha256sum /tmp/amp.img | awk '{print $1}')
sudo dd if=/tmp/amp.img of="$target" bs=4096 conv=fsync,notrunc status=progress
actual=$(sudo dd if="$target" bs=1 count="$size" status=none | sha256sum | awk '{print $1}')
test "$actual" = "$expected"
sync
sudo reboot
```

## 5. Linux 端运行入口

网页控制中心入口：

```bash
cd linux_dashboard
python3 dashboard_server.py --host 0.0.0.0 --port 8088
```

视觉采集依赖 ASUS Xtion/OpenNI2，点云处理依赖 Python、NumPy/Open3D；RGA/RKNN 在 RK3588 Linux 环境中用于图像预处理和前景识别/分割链路。

## 6. 2026-07-12 现场验证基线

- 相机稳定模式：RGB `640x480@15` + Depth `640x480@30`。
- 相机服务包含 xHCI 自动恢复；采集任务采用子进程隔离，单次采集异常不直接终止主服务。
- `turntable_roi.json`：转盘直径 `250 mm`，标定姿态为高度 `375 mm`、Pan `0`、Tilt `70`。
- 连续三轮四角度采集通过；从高度 `325 mm`、Tilt `50.7` 的任意起始姿态自动预置后，第四轮通过，`ready/done=4/4`。
- 高度轴 `0-399 mm` 全量程通过。

现场验收记录不改变比赛报告，也不能宣传为完全安全。RT 与 Dashboard 已实现 Tilt `>=65°` 时 Pan 限制在中心 `±1°` 的保守互锁，并在 Tilt `69.9°` 实测阻断 Pan `+5°`；完整机械边界仍需操作员现场观察。GPIO 急停软件链已覆盖 CAN 停止和云台保持，但 D7 物理触发与响应时间尚未实测。烧录和运行时仍须保留机械限位、清场、人工观察和可达的独立急停措施。
