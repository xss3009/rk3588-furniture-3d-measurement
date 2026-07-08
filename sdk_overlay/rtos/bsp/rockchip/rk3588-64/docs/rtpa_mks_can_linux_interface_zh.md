# RK3588 MKS CAN 闭环步进 Linux 调用接口说明

本文面向 Ubuntu 22.04 / Qt / Python / 上位机程序开发。当前架构是：

- Linux 侧只写 RTPA 共享内存命令区，读取状态区。
- RT-Thread 运行在 A55 CPU3，消费共享内存命令。
- RT-Thread 通过 `rk_can1` 控制 MKS CAN 闭环步进电机。
- RT-Thread 调试串口保持 `uart3`，不承载业务协议。

ASCII review anchors: RTPA shared memory; 1M CAN bitrate does not improve positioning precision; calibration is required before precision sign-off.

## Safety semantics review anchors

These ASCII anchors are mandatory for team review and static checks:

- `in_position requires last_result=OK and position error within tolerance`; it is not the same as "not moving".
- `CLEAR_ERROR clears software diagnostics only`; it does not stop motion, disable an axis, or mark an axis in position.
- `Three consecutive MKS READ_POS feedback failures` trip the RT feedback watchdog and send `EMERGENCY_STOP 0xF7`.
- `home_current_ma is limited to 3000 mA`; larger values are rejected instead of being truncated into the CAN payload.
- If `can_error_count` increments, `do not raise bitrate to hide the issue`; inspect CANH/CANL, termination, node ID, motor bitrate, common ground, and captured frames first.
- `stop all result is aggregated as a valid enum`; per-axis result details remain in the motor status fields.
- Hardware acceptance template: `rtpa_mks_can_hardware_acceptance_record_zh.md`.

电机分配：

| 轴 | 电机 | RTPA motor id | MKS CAN node |
| --- | --- | ---: | ---: |
| 转盘 | MKS SERVO42D CAN | 0 | 1 |
| 线轨 | MKS SERVO57D CAN | 1 | 2 |

40pin CAN 引脚：

| 信号 | 鲁班猫 5 40pin | RK3588 复用 |
| --- | --- | --- |
| CAN1 RX | pin 38 | `GPIO4_B2 / CAN1_RX_M1` |
| CAN1 TX | pin 40 | `GPIO4_B3 / CAN1_TX_M1` |
| GND | pin 39 优先 | GND |

## 调用边界

推荐调用顺序是：

```text
Qt / Python / 上位机
  -> Linux 封装层
  -> RTPA 共享内存
  -> RT-Thread stepper task
  -> rk_can1
  -> MKS SERVO42D / SERVO57D CAN
```

Qt 不要直接理解 RT-Thread 内部结构，也不要直接操作 `rk_can1`。Qt 应调用 Linux 封装层，第一版可直接调用 CLI，正式版优先链接 C API 或通过一个 Linux daemon 包装 C API。

## 推荐 daemon 接口

正式上位机推荐使用 `rtpa_motor_daemon`：

```text
Qt / Python / 上位机
  -> /run/rtpa-motor.sock
  -> rtpa_motor_daemon
  -> librtpa_motor
  -> RTPA 共享内存
  -> RT-Thread
  -> rk_can1
  -> MKS 电机
```

这样 `rtpa_motor_daemon` 作为 systemd 服务集中持有 `/dev/mem` 访问权限，Qt UI 不需要 root，也不需要知道共享内存 ABI。daemon 只监听本机 Unix socket，不开放 TCP 端口，也不直接操作 `rk_can1`。

审查锚点：Qt UI 不需要 root；daemon owns `/dev/mem`；RT-Thread owns `rk_can1`。
ASCII review anchors: Qt-UI-no-root; daemon-owns-devmem; RT-Thread-owns-rk_can1.

构建：

```sh
make -C bsp/rockchip/rk3588-64/tools rtpa_motor_daemon
```

安装服务：

```sh
sudo ./install_rtpa_motor_daemon_service.sh --no-start
sudo systemctl start rtpa-motor-daemon.service
sudo systemctl status rtpa-motor-daemon.service
```

配置文件：

```text
/etc/default/rtpa-motor-daemon
```

默认配置：

```text
RTPA_MOTOR_DAEMON_SOCKET="/run/rtpa-motor.sock"
RTPA_MOTOR_DAEMON_CAN_BITRATE="500000"
RTPA_MOTOR_DAEMON_TIMEOUT_MS="30000"
```

调试客户端：

```sh
rtpa_motor_daemon_client status
rtpa_motor_daemon_client clear-error
rtpa_motor_daemon_client enable turntable
rtpa_motor_daemon_client set-zero turntable
rtpa_motor_daemon_client move-rel-turntable 1000 --rpm 60 --timeout-ms 10000
rtpa_motor_daemon_client move-rel-linear 1000 --rpm 60 --timeout-ms 10000
rtpa_motor_daemon_client stop-all
```

socket 文本协议是一行一个命令，返回一行 JSON：

| 命令 | 含义 |
| --- | --- |
| `status` | 读取心跳、两轴位置、错误码、CAN 错误计数 |
| `clear-error` | 清除 RT/MKS 错误 |
| `enable turntable|linear` | 使能单轴 |
| `disable turntable|linear` | 失能单轴 |
| `set-zero turntable|linear` | 将当前点置零 |
| `read-pos turntable|linear` | 刷新 MKS 实际位置 |
| `stop turntable|linear|all` | 停止单轴或全部轴 |
| `stop-all` | 急停全部轴 |
| `move-rel-turntable <mdeg> [rpm] [timeout_ms]` | 转盘相对运动，单位毫度 |
| `move-abs-turntable <mdeg> [rpm] [timeout_ms]` | 转盘绝对运动，单位毫度 |
| `move-rel-linear <um> [rpm] [timeout_ms]` | 线轨相对运动，单位微米 |
| `move-abs-linear <um> [rpm] [timeout_ms]` | 线轨绝对运动，单位微米 |

Qt 侧可以用 `QLocalSocket` 连接 `/run/rtpa-motor.sock`，写入一行命令，然后读取一行 JSON。建议 UI 线程只负责发起请求和显示状态，运动命令放在 worker 中执行，急停按钮直接发送 `stop-all`。

Python 也可以直接用客户端或 Unix socket：

```python
import json
import socket

with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
    s.connect("/run/rtpa-motor.sock")
    s.sendall(b"status\n")
    reply = s.recv(4096)
    print(json.loads(reply.decode("utf-8")))
```

云台控制不走这个 daemon socket。当前云台是 RT-Thread AMP 独占 `UART1` 的共享内存 ABI：

- Linux 直接通过 `rtpa_motor.h` / `rtpa_motor.py` 访问 gimbal block。
- 常用接口包括 `rtpa_gimbal_get_status`、`rtpa_gimbal_move_abs_mdeg`、`rtpa_gimbal_move_rel_mdeg`、`rtpa_gimbal_read_angle`、`rtpa_gimbal_clear_error`。
- Python 对应入口是 `motor.gimbal_status()`、`motor.gimbal_move_abs_mdeg(...)`、`motor.gimbal_move_rel_mdeg(...)`。
- 这里的“云台”就是 pan / tilt 两轴，不复用 CAN，也不复用 `rtpa_motor_daemon`。

安全边界：

- socket 默认权限 `0660`，不要改成 `0666`。
- daemon 输入全部白名单，运动范围和 rpm 有上限。
- Qt 不要直接映射 `/dev/mem`。
- Linux 不要直接操作 `rk_can1`，CAN 控制仍归 RT-Thread。
- `1000000` 只作为低延迟测试，不作为高精度模式。

## CLI 接口

工具：`rtpa_stepper_cli`

运行位置：

```sh
cd linux_tools
sudo ./rtpa_stepper_cli status --json
```

常用命令：

```sh
sudo ./rtpa_stepper_cli status
sudo ./rtpa_stepper_cli status --json

sudo ./rtpa_stepper_cli enable turntable
sudo ./rtpa_stepper_cli set-zero turntable
sudo ./rtpa_stepper_cli move-rel turntable --mdeg 90000 --rpm 120 --timeout-ms 30000
sudo ./rtpa_stepper_cli move-abs turntable --mdeg 0 --rpm 80 --timeout-ms 30000

sudo ./rtpa_stepper_cli enable linear
sudo ./rtpa_stepper_cli set-zero linear
sudo ./rtpa_stepper_cli move-rel linear --um 1000 --rpm 120 --timeout-ms 30000
sudo ./rtpa_stepper_cli move-abs linear --um 0 --rpm 80 --timeout-ms 30000

sudo ./rtpa_stepper_cli read-pos turntable
sudo ./rtpa_stepper_cli read-pos linear
sudo ./rtpa_stepper_cli stop all
sudo ./rtpa_stepper_cli clear-error
```

单位约定：

| 参数 | 轴 | 单位 |
| --- | --- | --- |
| `--mdeg` | 转盘 | 毫度，`1000` 表示 `1.000` 度 |
| `--um` | 线轨 | 微米，`1000` 表示 `1.000` mm |
| `--rpm` | 两轴 | MKS 运动速度，单位 rpm |

## C API

头文件：`rtpa_motor.h`

库文件：

- `librtpa_motor.a`
- `librtpa_motor.so`

最小示例：

```c
#include "rtpa_motor.h"

int main(void)
{
    struct rtpa_motor_context *ctx = NULL;

    if (rtpa_motor_open(&ctx, NULL) != 0) {
        return 1;
    }

    rtpa_motor_set_can_bitrate(ctx, 500000);
    rtpa_motor_clear_error(ctx);
    rtpa_motor_enable(ctx, RTPA_STEPPER_MOTOR_TURNTABLE);
    rtpa_motor_set_zero(ctx, RTPA_STEPPER_MOTOR_TURNTABLE);
    rtpa_motor_move_rel_angle_mdeg(ctx, RTPA_STEPPER_MOTOR_TURNTABLE,
                                   1000, 60, 10000);
    rtpa_motor_stop(ctx, RTPA_STEPPER_MOTOR_TURNTABLE);

    rtpa_motor_close(ctx);
    return 0;
}
```

上位机或 Qt 的 C/C++ 后端建议只依赖这些接口：

| 函数 | 用途 |
| --- | --- |
| `rtpa_motor_open` / `rtpa_motor_close` | 打开/关闭 RTPA 共享内存 |
| `rtpa_motor_set_can_bitrate` | 设置后续命令使用 `500000` 或 `1000000` |
| `rtpa_motor_get_status` | 读取心跳、位置、错误码、`can_error_count` |
| `rtpa_motor_enable` / `rtpa_motor_disable` | 电机使能/失能 |
| `rtpa_motor_move_rel_angle_mdeg` | 转盘相对角度运动 |
| `rtpa_motor_move_abs_angle_mdeg` | 转盘绝对角度运动 |
| `rtpa_motor_move_rel_linear_um` | 线轨相对位移运动 |
| `rtpa_motor_move_abs_linear_um` | 线轨绝对位移运动 |
| `rtpa_motor_home` | 回零 |
| `rtpa_motor_set_zero` | 将当前位置置零 |
| `rtpa_motor_read_pos` | 请求 RT-Thread 刷新 MKS 位置 |
| `rtpa_motor_stop` | 急停单轴或全部轴 |
| `rtpa_motor_clear_error` | 清错误 |
| `rtpa_gimbal_get_status` | 读取 pan / tilt 两轴实际角度、目标角度、错误计数、恢复计数 |
| `rtpa_gimbal_move_abs_mdeg` / `rtpa_gimbal_move_rel_mdeg` | 云台绝对/相对角度运动 |
| `rtpa_gimbal_stop` | 停止单个云台轴 |
| `rtpa_gimbal_read_angle` | 请求 RT-Thread 刷新 FSUS 多圈角度 |
| `rtpa_gimbal_clear_error` | 清除单轴错误并触发恢复 |

## Python 接口

Python 包装：`rtpa_motor.py`

依赖：`rtpa_motor.py` 与 `librtpa_motor.so` 放在同一目录，或显式传入库路径。因为底层会映射 `/dev/mem`，板上运行需要 root 权限。

只读状态：

```python
from rtpa_motor import RtpaMotor

with RtpaMotor(bitrate=500000) as motor:
    print(motor.status())
    print(motor.gimbal_status())
```

小步运动：

```python
from rtpa_motor import LINEAR, TURNTABLE, RtpaMotor

with RtpaMotor(bitrate=500000) as motor:
    motor.clear_error()

    motor.enable(TURNTABLE)
    motor.set_zero(TURNTABLE)
    motor.move_rel_turntable_mdeg(1000, rpm=60, timeout_ms=10000)
    motor.stop(TURNTABLE)

    motor.enable(LINEAR)
    motor.set_zero(LINEAR)
    motor.move_rel_linear_um(1000, rpm=60, timeout_ms=10000)
    motor.stop(LINEAR)

    motor.gimbal_read_angle(0)
    print(motor.gimbal_status())
    motor.gimbal_move_abs_mdeg(0, 90000, velocity_dps=120, timeout_ms=10000)
    motor.gimbal_move_abs_mdeg(1, 15000, velocity_dps=90, timeout_ms=10000)
    motor.gimbal_clear_error(0)
```

完整示例：`rtpa_motor_python_example.py`

默认只读状态；只有显式加 `--move-test` 或 `--gimbal-test` 才会运动：

```sh
sudo python3 ./rtpa_motor_python_example.py
sudo python3 ./rtpa_motor_python_example.py --move-test
sudo python3 ./rtpa_motor_python_example.py --gimbal-test
```

## Qt/C++ 接口

Qt/C++ 后端可以直接链接 `librtpa_motor.a` 或 `librtpa_motor.so`。示例文件：

```text
rtpa_motor_cpp_example.cpp
```

构建：

```sh
make -C bsp/rockchip/rk3588-64/tools rtpa_motor_cpp_example
```

运行：

```sh
sudo ./rtpa_motor_cpp_example
sudo ./rtpa_motor_cpp_example --move-test
```

这个示例把 C API 包成一个很小的 `RtpaMotorClient` 类，适合 Qt 后端或 Linux daemon 复用。Qt UI 线程不要直接执行阻塞运动命令；建议放在线程、worker object 或 daemon 中，再用信号/槽把状态回到 UI。

边界仍然不变：

- Qt/C++ 不直接操作 `rk_can1`。
- Qt/C++ 不直接理解 RT-Thread 内部 ABI。
- Qt/C++ 不把 `1M` 当成高精度模式。
- 正式产品建议由 Linux daemon 持有 root 权限，UI 通过 IPC 调用 daemon，避免 UI 直接获得硬件权限。

## CAN 波特率策略

默认使用：

```text
500000
```

可选低延迟测试：

```text
1000000
```

团队结论：

- `1M` 或 `1000000` 只降低通信延迟和总线占用。
- CAN 波特率不提升定位精度。
- 转盘精度主要由编码器计数、机械减速/传动、回零重复性、反向间隙、刚性和标定决定。
- 线轨精度主要由编码器计数、丝杆导程、导轨间隙、回零重复性、负载和标定决定。
- 首次上板和交付默认保持 `500000`。
- 只有在 `500000` 已稳定、抓包无错误帧、并且实际测得总线负载或响应延迟不够时，才测试 `1000000`。

如果某个电机不响应，不要先升到 `1M`。优先检查：

1. MKS 电机本体波特率是否也是 `500000`。
2. node id 是否是转盘 `1`、线轨 `2`。
3. CANH/CANL 是否接反。
4. 总线两端是否有 120 欧姆终端电阻。
5. 是否有共同 GND。
6. `status --json` 中 `can_error_count` 是否增加。

## 精度预估和标定

当前实现采用 MKS `16384` count/rev 的编码器模型。

| 轴 | 当前映射 | 理论命令分辨率 |
| --- | --- | --- |
| 转盘 | 参考 STM32 `200 pulse/degree` 语义，映射为 `4096 counts/degree` | 约 `0.000244` 度/count |
| 线轨 | 暂按 `10 mm/rev`，`16384 counts/rev` | 约 `0.000610` mm/count |

这些只是理论命令量化，不等于实际机械精度。能不能做到 `0.几度` 或 `0.几 mm`，必须靠实测标定确认。

建议验收目标先按两档写：

| 阶段 | 转盘 | 线轨 |
| --- | --- | --- |
| 首次闭环动作 | 小角度可重复、方向正确、无 CAN 错误 | 小位移可重复、方向正确、无 CAN 错误 |
| 标定后目标 | 优先争取 `0.1` 度级，再根据机械结构推进 | 优先争取 `0.1` mm 级，再根据丝杆/导轨推进 |

如果要进一步推高精度，不是改 CAN 波特率，而是做：

1. 固定可靠的回零传感器和回零方向。
2. 同方向逼近目标，减少反向间隙影响。
3. 记录正反向误差，做 backlash compensation。
4. 用百分表、角度编码器或高精度量具采样。
5. 用 `rtpa_calibration_report.py` 生成标定报告。
6. 标定后再决定是否要加入比例修正或查表补偿。

标定 CSV 格式：

```csv
axis,command,expected,measured
turntable,move_abs_mdeg,1000,0.998
linear,move_abs_um,1000,0.997
```

生成报告：

```sh
./rtpa_calibration_report.py calibration_samples.csv
./rtpa_calibration_report.py --json calibration_samples.csv
```

## 上板验收命令

无运动预检：

```sh
sudo ./rtpa_board_preflight.sh
sudo ./rtpa_board_preflight.sh --skip-daemon
```

默认预检会检查 `rtpa-motor-daemon.service`、`/run/rtpa-motor.sock`，并通过 `rtpa_motor_daemon_client.py status` 读取一次 daemon 状态。只有 daemon 尚未安装、且当前只做底层 RT/CLI bring-up 时，才临时使用 `--skip-daemon`。

团队证据收集：

```sh
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --preflight
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-csv calibration_samples.csv
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-csv calibration_samples.csv --hardware-record hardware_acceptance_record.md
```

带 `--preflight` 时，证据目录会额外生成 `daemon_report.txt`，记录 motor daemon service、socket、client status 检查结果。正式 Qt/上位机联调前，这个文件必须是 PASS 证据之一。
带 `--hardware-record` 时，证据目录会复制填好的 `hardware_acceptance_record.md`，最终验收报告会自动使用 `--require-hardware-record` 检查机器可读签核块。

现场记录模板：

```text
rtpa_mks_can_hardware_acceptance_record_zh.md
```

每次真实上板验收时，复制一份该模板到 evidence 目录或 Obsidian 项目目录，填写 CAN 抓包、`stop all` 急停、`calibration_samples.csv` 和找茬专家签核结果。
最终团队交付时执行：

```sh
./rtpa_mks_can_acceptance_report.py --require-calibration --require-hardware-record evidence/rtpa_mks_can_YYYYMMDD_HHMMSS
```

`--require-hardware-record` 会要求 `MACHINE_READABLE_SIGNOFF` 块中 `MUST_FIX_CLEARED=YES`、`ADVERSARIAL_REVIEWER_SIGNED=YES`、`FINAL_DELIVERY_DECISION=PASS`、急停证据、标定证据和 CAN 错误计数全部通过。

验收通过不能只看命令返回 0，还要看：

- `heartbeat` 增长。
- 两个电机 `node_id` 为 `1/2`。
- `transport` 是 CAN。
- `last_result` 为 0。
- `last_error` 为 0。
- `can_error_count` 为 0。
- CAN 抓包无 error frame。
- 急停帧和急停动作有效。
- 标定报告证明实际精度，而不是只引用理论分辨率。

## 团队找茬结论

必须修：

- 如果 `can_error_count` 增加，停止运动调试，先查接线、终端、电机波特率和 node id。
- 如果 Qt 或其他 Linux 程序直接操作 `rk_can1`，必须改回 RTPA 共享内存接口。
- 如果有人把 `1M` 写成“提高精度”，必须改掉。

建议修：

- Qt 正式接入前，增加一个常驻 daemon，避免 UI 直接以 root 映射 `/dev/mem`。
- 标定后将修正因子固化到配置文件，并记录适用机械状态。

可接受风险：

- 首版保留 CLI / C API / Python wrapper 三种入口并行，Qt 先调用 CLI 或 C API 均可。
- `1000000` 作为调试选项保留，但交付默认仍是 `500000`。

## Calibration JSON runtime anchors

ASCII anchors for implementation review:

- `calibration_report.json` is the machine-readable output of `rtpa_calibration_report.py --json`.
- The JSON must contain `calibration.turntable_scale_ppm` and `calibration.linear_scale_ppm`.
- `scale_ppm` is an integer command multiplier; `1000000` means no correction.
- Linux C API loads it with `rtpa_motor_load_calibration_json(ctx, "calibration_report.json")`.
- Python loads it with `RtpaMotor.load_calibration_json("calibration_report.json")`.
- Daemon loads it with `rtpa_motor_daemon --calibration-json calibration_report.json` or `RTPA_MOTOR_DAEMON_CALIBRATION_JSON`.
- Qt keeps sending normal socket commands; daemon applies ppm correction before RTPA shared memory.
- Calibration improves scale error only; it does not replace homing repeatability, backlash compensation, rigidity, or hardware acceptance evidence.
## Hardware sign-off calibration JSON anchors

Strict hardware sign-off requires these machine-readable fields in `rtpa_mks_can_hardware_acceptance_record_zh.md`:

- `CALIBRATION_JSON_LOADED=PASS`: Linux control actually loaded `calibration_report.json` through CLI, daemon, Python, or C/C++ API.
- `CALIBRATION_RETEST_AFTER_JSON=PASS`: a fresh measurement run was recorded after loading the calibration JSON.

Without both PASS values, `rtpa_mks_can_acceptance_report.py --require-hardware-record` must fail final precision sign-off.
