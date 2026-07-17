# RK3588 MKS CAN AMP 团队交接状态

更新时间：2026-06-16

## 当前状态

本交付包已经完成包级修复和包级验证。重点修复是 MKS CAN 闭环步进标定链路的伪闭环风险：只有生成 `calibration_report.json` 不再等同于完成标定复测。

自动验收现在要求：

- `rtpa_mks_can_collect_evidence.sh --calibration-json calibration_report.json`
- `rtpa_mks_can_smoke_test.sh` 将同一个 JSON 传给 `rtpa_stepper_cli`
- `manifest.txt` 记录 `calibration_json_loaded=1`
- evidence 目录归档 `calibration_loaded.json`
- `rtpa_mks_can_acceptance_report.py --require-calibration` 必须看到上述证据，否则失败

## 已验证项目

- `verify_package.ps1` 通过
- `rtpa_acceptance_report_static_tests.ps1` 通过
- `rtpa_bringup_collect_static_tests.ps1` 通过
- `rtpa_stepper_cli_static_tests.ps1` 通过
- `SHA256SUMS.txt` 已按当前交付包刷新

## 当前阻塞

WSL SDK source tree is not currently visible。

当前工具环境中：

- `wsl.exe -l -v` 未看到可用 Ubuntu 发行版
- `\\wsl.localhost` 不可访问
- `\\wsl.localhost\Ubuntu-20.04\home\xss\RK\YeHuo\Generic_SDK\rtos` 不可访问

因此，本轮修改已经落入交付包和 Obsidian 文档，但还没有直接写回 WSL SDK 源树。

## WSL 恢复后的回灌步骤

推荐顺序：

1. 先跑包级一键检查，确认交付包没有损坏。
2. 再执行 SDK 回灌脚本。
3. 最后在 SDK 树和实板上补齐硬件证据。

在交付包目录先执行：

```powershell
cd H:\Linux\RK3588\rk3588_lubancat5_mks_can_amp_tools_20260616_034410
powershell -ExecutionPolicy Bypass -File .\run_package_checks.ps1
```

通过后再执行：

```powershell
powershell -ExecutionPolicy Bypass -File .\sync_back_to_sdk.ps1
```

默认 SDK 目标路径：

```text
\\wsl.localhost\Ubuntu-20.04\home\xss\RK\YeHuo\Generic_SDK\rtos
```

如果 SDK 挂载在其他位置：

```powershell
powershell -ExecutionPolicy Bypass -File .\sync_back_to_sdk.ps1 -SdkRtosRoot <你的SDK rtos路径>
```

该脚本会同步：

- `rtpa_mks_can_collect_evidence.sh`
- `rtpa_mks_can_smoke_test.sh`
- `rtpa_mks_can_acceptance_report.py`
- `rtpa_mks_can_motor_api.md`
- `rtpa_mks_can_bringup_checklist.md`
- `rtpa_acceptance_report_static_tests.ps1`
- `rtpa_bringup_collect_static_tests.ps1`
- `rtpa_stepper_cli_static_tests.ps1`

默认会在 SDK 树中运行上述三条静态测试。若只想复制，使用 `-NoTests`。

## 团队风险清单

### 必须继续验证

- MKS SERVO42D/SERVO57D hardware evidence is still required
- 两个电机的真实 CAN 抓包仍需记录
- `stop all` 和 `EMERGENCY_STOP 0xF7` 的实物证据仍需记录
- 加载 `calibration_loaded.json` 后的复测数据仍需记录
- 找茬专家必须确认 must-fix 项清零

### 已固定策略

- 500 kbit/s remains the default CAN bitrate
- 1 Mbit/s 只降低通信延迟和总线占用，不提高角度或位移精度
- RT-Thread 继续拥有 `rk_can1`
- Linux/Qt 通过 RTPA/daemon 控制，不直接占用 RT CAN 控制器
- Debug UART 保持 `uart3`
- LubanCat 5 CAN 40pin：pin 38 `CAN1_RX_M1`，pin 40 `CAN1_TX_M1`，pin 39 GND

## 找茬专家结论

本轮已修复“只生成 calibration_report.json 但未回灌到运动命令仍能通过自动验收”的伪问题。

后续不得把以下证据当成最终完成：

- 只有 `calibration_report.json`
- 只有理论精度计算
- 只有 dry-run fixture
- 只有包级静态测试

最终交付必须以真实硬件 evidence 目录和硬件验收记录为准。

## GitHub 同步门禁（2026-07-12）

当前 GitHub 远端保持冻结，不在功能开发和实物调试过程中提交或推送。

只有以下项目全部通过后，才允许执行最终同步：

- 高度轴真实撞边回零、重复回零以及 `0-399 mm` 运动验收通过。
- 转盘、Pan、Tilt 的位置闭环、运动范围和防碰撞联动验收通过。
- 连续三轮四角度采集均完成四次 `capture_ready/capture_done` 握手。
- 点云四视角坐标统一、立正、前景分割、尺寸和翘曲度结果通过板端验收。
- 历史结果重新测量、删除、刷新和不可用状态显示通过网页验收。
- 最终 AMP FIT 只烧录 AMP 分区，并完成版本、SHA256 和回滚包记录。

最终 GitHub 同步必须一次性包含：

- 经实物验收的 RT-Thread、Linux 上位机、视觉处理、测试和 overlay 源码。
- 用户刚确认的说明文档；该文档内容不再修改，仅在最终同步步骤随代码上传。
- 最终构建/烧录/验收说明和必要的源文件清单。

不得上传固件镜像、日志、PLY、采集大数据、缓存或渲染中间目录。
