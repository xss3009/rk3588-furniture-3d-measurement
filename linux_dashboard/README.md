# RK3588 AMP 展示界面

这是家具关键尺寸检测与双轴点云采集系统的 Web 控制台。

## 运行

```bash
cd ~/rtpa_dashboard
python3 dashboard_server.py --host 0.0.0.0 --port 8088
```

浏览器访问：

```text
http://192.168.137.20:8088
```

## 当前数据源

- 板端系统状态：`/proc`、`/sys/class/thermal`
- 视觉检测结果：`/home/cat/xtion_demo/merged_turntable.ply`
- 点云算法：`~/xtion_demo/measure_aabb.py`
- 电机/云台状态：优先读取 RT-Thread AMP 共享内存 ABI，无法连接时回落到 mock

## 页面结构

- 状态模式：设备状态、视觉结果、尺寸输出
- 控制模式：云台、转盘、高度轴控制，默认草稿发送，实时跟随可选

## 测试

```bash
python3 -m unittest linux_vision.dashboard.tests.test_dashboard_server
python3 linux_vision/dashboard/tests/control_ui_smoke.py
```
