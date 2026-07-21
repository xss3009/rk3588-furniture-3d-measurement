# 板端运行清单

## 固定布局

| 项目 | 目标值 |
| --- | --- |
| Dashboard | `/home/cat/rtpa_dashboard`，端口 `8088` |
| 视觉目录 | `/home/cat/xtion_demo`，相机流端口 `8080` |
| 采集数据 | `/userdata/xtion_demo/sessions` |
| 兼容链接 | `/home/cat/xtion_demo/sessions -> /userdata/xtion_demo/sessions` |
| Dashboard 服务 | `/etc/systemd/system/rtpa-dashboard.service` |
| Xtion 音频隔离 | `rtpa-xtion-no-audio.service` + udev rule |
| AMP 分区 | `/dev/disk/by-partlabel/amp`；当前板型预期解析为 `/dev/mmcblk0p7` |

## 当前标定

- 转盘直径：`250 mm`
- 高度：`390 mm`
- Pan：`-0.5 deg`
- Tilt：`62 deg`
- 四角：`0/90/180/270 deg`
- 标定文件：`linux_vision_capture/turntable_roi.json`

标定文件中的值是当前机械安装快照，不是所有相机通用默认值。移动转盘、更换相机或支架后必须重标定。

## 上线前核对命令

```bash
findmnt /userdata
test "$(readlink -f /home/cat/xtion_demo/sessions)" = /userdata/xtion_demo/sessions
lsusb
systemctl --no-pager -l status rtpa-dashboard rtpa-xtion-no-audio
curl -fsS http://127.0.0.1:8088/api/status
curl -fsS http://127.0.0.1:8080/status.json
sha256sum \
  /dev/disk/by-partlabel/amp \
  /home/cat/rtpa_dashboard/dashboard_server.py \
  /home/cat/rtpa_dashboard/static/app.js \
  /home/cat/xtion_demo/turntable_scan.py \
  /home/cat/xtion_demo/turntable_roi.json
```

把输出保存到板端验收记录，并与发布提交中的源码和构建产物比较。本仓库当前提交不包含 `amp.img`，因此 AMP 分区哈希只能与本地构建并保留的发布镜像比较。

## 当前在线核对状态

2026-07-21 制作接力包时，`100.96.139.67:2222` SSH 连接超时，因此本次未重新取得板端 SHA256 和 `/api/status`。此前运行记录不能替代本次在线核对。接手者恢复网络后应立即执行上面的只读命令，再决定是否部署或烧录。

## 服务启动顺序

1. `/userdata` 挂载完成。
2. Xtion 音频接口隔离服务完成。
3. Dashboard 启动并等待运动 ABI 就绪。
4. 相机监控检查 8080 和 RGB/Depth 帧计数，必要时启动相机流。
5. 只有 ABI、运动状态、相机和标定均通过时才允许四角采集。

任何运动或采集 busy 时，不进行服务覆盖、AMP 烧录或 USB 恢复测试。
