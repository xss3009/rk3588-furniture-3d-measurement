# Linux Dashboard

网页控制中心包含 Python 标准库 HTTP 后端与静态前端页面，默认运行端口为 `8088`。

入口：

```bash
python3 dashboard_server.py --host 0.0.0.0 --port 8088
```

主要能力：

- 读取 RT-Thread 共享内存 ABI。
- 发送高度、转盘、Pan/Tilt、回零和联动采集命令。
- 展示事件记录、MSH 控制台、相机流、结果时间线和 PLY 点云。
- `/api/results` 与 `/api/results/ply` 用于展示采集/导入结果。
