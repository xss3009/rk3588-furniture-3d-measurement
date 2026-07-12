# 网页上位机

本目录包含网页上位机的 Python HTTP 后端、完整前端页面和接口测试，默认监听端口为 `8088`。

```bash
python3 dashboard_server.py --host 0.0.0.0 --port 8088
```

源码构成：

- `dashboard_server.py`：共享内存 ABI、运动控制、采集编排和结果接口。
- `static/index.html`：上位机主页面结构。
- `static/app.js`：设备状态、控制交互、MSH、采集进度和结果展示逻辑。
- `static/style.css`：桌面端与移动端页面样式。
- `tests/`：接口和页面行为测试。
