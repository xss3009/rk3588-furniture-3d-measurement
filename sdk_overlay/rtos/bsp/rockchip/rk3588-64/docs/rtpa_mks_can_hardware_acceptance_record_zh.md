# RK3588 MKS CAN 闭环步进硬件验收记录

ASCII review anchors: LubanCat 5; Ubuntu 22.04; CPU3 CPU_l3; 1M CAN bitrate does not improve positioning precision; Adversarial reviewer; MUST_FIX; Final delivery decision.

Safety semantics review anchors:

- `in_position requires last_result=OK and position error within tolerance`; it is not the same as "not moving".
- `CLEAR_ERROR clears software diagnostics only`; it does not stop motion, disable an axis, or mark an axis in position.
- `Three consecutive MKS READ_POS feedback failures` trip the RT feedback watchdog and send `EMERGENCY_STOP 0xF7`.
- `home_current_ma is limited to 3000 mA`; larger values are rejected instead of being truncated into the CAN payload.
- If `can_error_count` increments, `do not raise bitrate to hide the issue`; inspect wiring, termination, node ID, motor bitrate, ground, and capture evidence.
- `stop all result is aggregated as a valid enum`; per-axis result details remain in the motor status fields.

本文是现场验收记录模板，用于归档真实硬件证据。没有填写实测结果、CAN 抓包、急停记录和标定报告前，不能把项目判定为最终交付完成。

## 1. 基本信息

| 项目 | 记录 |
| --- | --- |
| 板卡 | LubanCat 5 |
| 镜像 | Ubuntu 22.04 RK3588 AMP |
| Kernel | 6.1 |
| RT-Thread 核心 | A55 CPU3 / CPU_l3 |
| RT-Thread load | `0x01800000 / 0x00800000` |
| RTPA 共享内存 | `0x07800000 / 0x00400000` |
| RT 调试串口 | `uart3` |
| 验收日期 |  |
| 操作人 |  |
| 交付包路径 |  |

## 2. 40pin 与 CAN 接线

| 项目 | 期望 | 实测/结论 |
| --- | --- | --- |
| CAN1 RX | pin 38, `GPIO4_B2 / CAN1_RX_M1` |  |
| CAN1 TX | pin 40, `GPIO4_B3 / CAN1_TX_M1` |  |
| GND | pin 39 优先 |  |
| CANH/CANL | 未接反 |  |
| 终端电阻 | 总线两端 120 欧姆 |  |
| 共地 | RK3588、CAN 收发器、MKS 驱动共地 |  |
| Debug UART | `uart3` 仍可输入输出 |  |

## 3. 电机与波特率

| 轴 | 电机 | node id | 波特率 | 结论 |
| --- | --- | ---: | ---: | --- |
| 转盘 | MKS SERVO42D CAN | 1 | 500000 |  |
| 线轨 | MKS SERVO57D CAN | 2 | 500000 |  |

默认验收波特率为 `500000`。`1000000` 只作为可选低延迟测试项，不能作为提高精度的手段。若 `500000` 下 `can_error_count` 增加，不允许切到 `1000000` 掩盖问题。

## 4. 无运动预检

执行：

```sh
sudo ./rtpa_board_preflight.sh
```

| 检查项 | 期望 | 结果 |
| --- | --- | --- |
| heartbeat | 两次 status 间增长 |  |
| node id | `1/2` |  |
| transport | CAN |  |
| can_bitrate | `500000` |  |
| can_error_count | `0` |  |
| last_result | `0` |  |
| last_error | `0` |  |
| preflight result | `PASS` |  |

## 5. 团队证据包

执行：

```sh
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --preflight
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test
sudo ./rtpa_mks_can_collect_evidence.sh --out-dir evidence --move-test --calibration-csv calibration_samples.csv
```

记录：

| 文件 | 路径 | 结论 |
| --- | --- | --- |
| `manifest.txt` |  |  |
| `preflight_report.txt` |  |  |
| `acceptance_report.txt` |  |  |
| `acceptance_report.json` |  |  |
| `calibration_samples.csv` |  |  |
| `calibration_report.txt` |  |  |
| `calibration_report.json` |  |  |

## 6. CAN 抓包

使用外部 USB-CAN 监听，不使用 RT-Thread 拥有的 `rk_can1` 做 Linux 抓包。

```sh
candump can0 -L > can1_mks_bringup.log
./rtpa_can_capture_report.py can1_mks_bringup.log
./rtpa_can_capture_report.py --require-motion can1_mks_bringup.log
./rtpa_can_capture_report.py --json can1_mks_bringup.log
```

| 项目 | 期望 | 结果 |
| --- | --- | --- |
| 节点帧 | node 1 / node 2 都可见 |  |
| READ_POS | 两轴都可解码 |  |
| MOVE_REL | 两轴都有证据 |  |
| MOVE_ABS | 两轴都有证据 |  |
| EMERGENCY_STOP | 有急停帧 |  |
| error frame | 0 |  |
| 报告结果 | `result=PASS` |  |

## 7. 运动与急停

| 项目 | 命令/动作 | 期望 | 结果 |
| --- | --- | --- | --- |
| 转盘小角度 | `move-rel turntable --mdeg 1000` | 方向正确，完成后停止 |  |
| 转盘回零点 | `move-abs turntable --mdeg 0` | 回到零点附近 |  |
| 线轨小位移 | `move-rel linear --um 1000` | 方向正确，完成后停止 |  |
| 线轨回零点 | `move-abs linear --um 0` | 回到零点附近 |  |
| 忙碌拒绝 | 运动中再次下发 move | 返回 busy，不覆盖当前运动 |  |
| 急停 | `stop all` | 两轴停止，状态可恢复 |  |

## 8. 精度与标定

生成标定报告：

```sh
./rtpa_calibration_report.py calibration_samples.csv
./rtpa_calibration_report.py --json calibration_samples.csv
```

| 轴 | 理论分辨率 | 实测最大误差 | 实测平均误差 | 重复性 | 结论 |
| --- | --- | --- | --- | --- | --- |
| 转盘 SERVO42D | `0.000244` degree/count |  |  |  |  |
| 线轨 SERVO57D | `0.000610` mm/count |  |  |  |  |

精度签核必须基于 `calibration_samples.csv` 和 `rtpa_calibration_report.py` 输出，不允许只引用理论分辨率。


Calibration JSON loaded evidence:

| Item | Required evidence | Result |
| --- | --- | --- |
| `calibration_report.json` generated | `./rtpa_calibration_report.py --json calibration_samples.csv > calibration_report.json` |  |
| Linux control loaded JSON | `rtpa_stepper_cli --calibration-json calibration_report.json ...`, `rtpa_motor_daemon --calibration-json calibration_report.json`, or `RTPA_MOTOR_DAEMON_CALIBRATION_JSON` log |  |
| Retest after JSON load | Fresh measurement CSV/report after calibration JSON was loaded |  |

`CALIBRATION_JSON_LOADED` and `CALIBRATION_RETEST_AFTER_JSON` must be PASS for final precision sign-off.
## 9. 找茬专家记录

| 编号 | 类型 | 问题 | 处理结论 | 复测证据 |
| --- | --- | --- | --- | --- |
| 1 | MUST_FIX |  |  |  |
| 2 | SHOULD_FIX |  |  |  |
| 3 | ACCEPTED_RISK |  |  |  |

Adversarial reviewer 签核：

| 项目 | 结论 |
| --- | --- |
| MUST_FIX 是否清零 |  |
| 1M 是否未被描述为提高精度 |  |
| 急停是否实测有效 |  |
| CAN 错误帧是否为 0 |  |
| 标定证据是否齐全 |  |

## 10. 交付结论

Final delivery decision:

| 角色 | 姓名 | 日期 | Pass/Fail | 备注 |
| --- | --- | --- | --- | --- |
| 集成负责人 |  |  |  |  |
| RT-Thread 工程师 |  |  |  |  |
| Linux/Qt 工程师 |  |  |  |  |
| 运动控制工程师 |  |  |  |  |
| 测试工程师 |  |  |  |  |
| Adversarial reviewer |  |  |  |  |

最终结论：

```text
PASS / FAIL:
原因:
允许交付范围:
禁止交付范围:
```

## 11. 机器可读签核块

真实验收完成后，把下面的值改成实测结论。`rtpa_mks_can_acceptance_report.py --require-hardware-record` 会检查这个块；任何 `NO`、`FAIL`、非 0 错误计数都会导致最终验收失败。

```text
MACHINE_READABLE_SIGNOFF_BEGIN
MUST_FIX_CLEARED=NO
ADVERSARIAL_REVIEWER_SIGNED=NO
FINAL_DELIVERY_DECISION=FAIL
STOP_ALL_EVIDENCE=FAIL
CALIBRATION_EVIDENCE=FAIL
CALIBRATION_JSON_LOADED=FAIL
CALIBRATION_RETEST_AFTER_JSON=FAIL
CAN_ERROR_FRAMES=-1
CAN_ERROR_COUNT=-1
MACHINE_READABLE_SIGNOFF_END
```

交付通过时的目标值必须是：

```text
MUST_FIX_CLEARED=YES
ADVERSARIAL_REVIEWER_SIGNED=YES
FINAL_DELIVERY_DECISION=PASS
STOP_ALL_EVIDENCE=PASS
CALIBRATION_EVIDENCE=PASS
CALIBRATION_JSON_LOADED=PASS
CALIBRATION_RETEST_AFTER_JSON=PASS
CAN_ERROR_FRAMES=0
CAN_ERROR_COUNT=0
```
