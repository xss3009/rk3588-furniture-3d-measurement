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

先设置目标板地址，再在主机端计算本次镜像的 SHA256。上传后必须复核板端输入镜像与主机文件完全一致：

```bash
: "${BOARD_IP:?set BOARD_IP before running}"
EXPECTED_AMP_SHA256=$(sha256sum Image/amp.img | awk '{print $1}')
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

相机自动恢复分两级：首次只重启相机进程；若 OpenNI 持续报告无设备或 RGB/Depth 帧仍停止，最多再执行一次受限 USB 逻辑复位。USB 动作只允许命中固定 VID/PID `1d27:0601`、固定 `3-1` 拓扑且确认端口没有其他 USB 子设备时，禁止对整个 xHCI 控制器执行 unbind/bind。

部署时必须通过 root 所有且内容固定的 helper，或通过受限 udev/systemd 权限，仅授予恢复脚本访问该 Xtion 的 `authorized`、已批准端口的 `disable`、恢复状态文件和有时间戳的 dmesg。Dashboard 只调用固定脚本路径，不应配置任意 root shell、`bash -c` 或可由请求内容拼接的命令。权限不足时恢复应失败并保留明确错误码，不应扩大权限范围。

`authorized=0/1` 和端口 `disable=1/0` 都只是 USB 软件逻辑控制，不证明板载 USB 5 V 已经断开。若本次恢复时间窗内再次出现 descriptor timeout `-110` 且仍无法枚举，状态保持 `VBUS_POWER_CYCLE_REQUIRED`；这表示软件逻辑复位失败。硬件没有可控 VBUS 时，必须物理断开并恢复相机供电。无法可靠取得 dmesg 时间边界时只报告 `DMESG_WINDOW_UNAVAILABLE`，不得引用旧日志断言需要 VBUS 断电。

## 6. 运行与验收约束

- RGB-D 推荐工作模式为 RGB `640x480@15` + Depth `640x480@30`；采集前必须确认两路帧计数持续增长。
- 相机恢复只允许进程级和指定 Xtion 设备/精确端口级操作，禁止 whole-xHCI unbind/bind。单次采集应在子进程中隔离，失败后必须恢复网页图像流。
- 当前 `turntable_roi.json` 对应直径 `250 mm`、高度约 `390 mm`、Pan `-0.5°`、Tilt `62°` 的安装快照；机械装配、相机或转盘位置变化后必须重新标定。
- 高度轴验收覆盖 `0-399 mm`，最终误差不超过 `±0.1 mm`；转盘误差不超过 `±0.3°`；Pan/Tilt 误差不超过 `±0.5°`。
- 四角度采集应连续执行三轮，每轮取得四个新的 `capture_ready` 并逐一回写 `capture_done`。任何一轴未到位、相机离线或令牌超时都必须中止本轮并记录具体状态。
- 高度 `0-20 mm` 时 Tilt 不得进入负角；Tilt 接近 `0°` 时 Pan 限制在 `±30°`。高 Tilt 区域采用更严格的 Pan 约束，实际边界仍须按装配结果标定。

软件互锁不能替代机械限位和独立急停。烧录、回零、边界标定与运动验收期间必须清场、人工观察，并确保急停装置随时可达。
