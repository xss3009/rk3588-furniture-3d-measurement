# RK3588 AMP 控制转接 PCB 方案说明

本文档用于记录当前比赛作品的控制转接 PCB 作用、接口、芯片选型和原理图连接建议。目标是让 PCB 只负责可靠供电、总线转接和安全信号采集，不把闭环步进电机驱动器做到板上。

## 1. PCB 的定位

这块 PCB 是系统的配电与总线转接板，配合鲁班猫 5 V2 / RK3588 AMP 系统使用。

主要作用：

- 接入一组 24V 开关电源。
- 将 24V 分配给转盘和线轨的 24V 闭环步进电机。
- 从 24V 降压得到一路 12V/5A，给鲁班猫 5 V2 的 DC 电源口供电。
- 从 24V 降压得到一路 7.4V 左右电源，给二轴云台的串口总线舵机供电。
- 将 RK3588 的 CAN1 引脚转换为 CANH/CANL，总线连接 MKS 闭环步进电机。
- 将 RK3588 的 UART1 转换为单线半双工 TTL 总线，控制创乐博串口总线舵机。
- 接入两组常闭急停触点：一组切断电机 24V，另一组给 RK3588/RT-Thread 检测急停状态。

不负责的功能：

- 不做闭环步进电机驱动。现有电机自带驱动器，只需要 24V、GND、CANH、CANL。
- 不做限位接口。限位如果需要，优先接到闭环电机本体或后续独立扩展。
- 不让 Linux 直接控制 UART1 舵机。舵机控制由 RT-Thread AMP 端完成，Linux 通过共享内存 ABI 下发目标。
- 不做视觉识别计算。视觉、Open3D、点云处理仍在 Linux 端完成。

## 2. 系统连接关系

```mermaid
flowchart LR
    PSU["24V 开关电源"] --> PCB["控制转接 PCB"]
    PCB --> RK["鲁班猫 5 V2 / RK3588"]
    PCB --> M0["转盘闭环步进电机"]
    PCB --> M1["线轨闭环步进电机"]
    PCB --> GIM["二轴串口总线舵机"]
    ESTOP["双常闭急停开关"] --> PCB

    RK -->|"RT-Thread AMP: CAN1"| PCB
    RK -->|"RT-Thread AMP: UART1 + DIR GPIO"| PCB
    RK -->|"Linux: 共享内存 ABI"| RT["RT-Thread 电机/云台控制"]
```

控制分工：

- Linux 端：视觉采集、点云拼接、Open3D 去噪、AABB 尺寸计算、上位显示界面、通过共享内存 ABI 下发动作。
- RT-Thread AMP 端：CAN1 控制转盘/线轨闭环步进电机，UART1 控制二轴总线舵机，处理急停状态。
- PCB：只做电源、保护、总线电平转换、连接器和安全输入。

## 3. RK3588 引脚分配

| 功能 | RK3588 信号 | 说明 |
| --- | --- | --- |
| CAN1 RX | GPIO4_B2 / CAN1_RX_M1 | 40pin pin38，接 CAN 收发器 RXD |
| CAN1 TX | GPIO4_B3 / CAN1_TX_M1 | 40pin pin40，接 CAN 收发器 TXD |
| UART1 RX | GPIO1_B7 / UART1_RX_M1 | 接总线舵机接收缓冲输出 |
| UART1 TX | GPIO1_B6 / UART1_TX_M1 | 接总线舵机发送缓冲输入 |
| 舵机方向控制 | GPIO1_D6 / UART1_RTSN_M1 | 普通 GPIO 使用，高电平发送，低电平接收 |
| 急停检测输入 | GPIO1_D7 / UART1_CTSN_M1 | 普通 GPIO 使用，常闭触点断开表示急停 |
| 逻辑电源参考 | 3V3 + GND | 仅作为逻辑参考，不从 3V3 给大负载供电 |

注意：

- RT-Thread console 继续使用 uart3，不切到 uart1。
- Linux AMP DTS 中 uart1 保持 disabled，避免 Linux 占用 UART1。
- CAN1 已占用 GPIO4_B2/GPIO4_B3，不要再给 I2S1 或其他功能复用。

## 4. 电源方案

### 4.1 24V 输入与分配

建议接口：

| 编号 | 名称 | 建议器件 | 说明 |
| --- | --- | --- | --- |
| J1 | 24V_IN | KF301-2P 5.08mm 或 XT30 | 输入 24V/GND，额定不低于 10A |
| F1 | 主保险 | 汽车片式保险座 10A 到 15A | 保护整机输入 |
| TVS1 | 24V TVS | SMBJ33A 或 SMBJ36A | 抑制电源尖峰 |
| C1/C2 | 输入电解 | 220uF/50V 低 ESR | 靠近 24V 输入 |
| C3/C4 | 输入陶瓷 | 10uF/50V，1206 | 靠近 DC/DC 芯片 |

24V 分成两路：

- 逻辑/降压支路：直接给 12V、7.4V、5V_LOGIC 降压电路供电，急停按下时仍保持 RK3588 和控制逻辑在线。
- 电机 24V 支路：经过急停常闭触点后输出到转盘和线轨电机，急停按下时物理切断电机 24V。

### 4.2 12V/5A 输出给 RK3588

推荐输出：

- 电压：12V。
- 电流：5A。
- 接口：DC-005 / 5.5x2.1mm 圆孔线，中心正极，或 2P 端子转 DC 线。

正式落板推荐方案：

| 器件 | 推荐型号 | 备注 |
| --- | --- | --- |
| U1 | LM76005RNPR | TI 60V/5A 同步 Buck，24V 转 12V/5A |
| L1 | 15uH，Isat >= 8A，Irms >= 6A | 屏蔽功率电感，优先选低 DCR 型号 |
| CIN | 10uF/100V 1210 x2 + 220uF/50V 低 ESR | 靠近 VIN 和 PGND |
| CBOOT | 100nF/25V，0603 | BOOT-SW 自举电容 |
| CVCC | 2.2uF/10V，0603 | VCC 去耦，靠近芯片 |
| COUT | 47uF/25V 1210 x2 + 220uF/25V 低 ESR | 输出滤波，靠近电感输出端 |
| RFB_TOP | 100k 1%，0603 | 反馈上拉，Vout 约 12V |
| RFB_BOT | 9.09k 1%，0603 | 反馈下拉，FB 基准约 1V |
| RRT | 97.6k 1%，0603 | 开关频率约 400kHz，可按 TI 设计工具微调 |
| RBIAS | 0R，0603 | BIAS 接 12V 输出，提高效率 |

LM76005 是最初定下来的正式方案，不再按 XL4016E1 画 12V/5A。XL4016E1 只适合临时模块验证，效率、纹波、EMI 和正式 PCB 的可控性都不如 LM76005。

### 4.3 7.4V 舵机电源

二轴云台舵机要求 6.0V 到 8.4V，建议默认输出 7.4V，兼容 2S 电池电压。

| 器件 | 推荐型号 | 备注 |
| --- | --- | --- |
| U2 | LM76005RNPR | 24V 转 7.4V，给舵机供电 |
| L2 | 10uH 到 15uH，Isat >= 8A，Irms >= 6A | 屏蔽功率电感，优先选低 DCR 型号 |
| CIN | 10uF/100V 1210 x2 + 220uF/50V 低 ESR | 靠近 VIN 和 PGND |
| CBOOT | 100nF/25V，0603 | BOOT-SW 自举电容 |
| CVCC | 2.2uF/10V，0603 | VCC 去耦，靠近芯片 |
| RFB_TOP | 64.9k 1%，0603 | 反馈上拉，Vout 约 7.5V |
| RFB_BOT | 10k 1%，0603 | 反馈下拉 |
| RRT | 97.6k 1%，0603 | 开关频率约 400kHz，可按 TI 设计工具微调 |
| RBIAS | 0R，0603 | BIAS 接 7.4V 输出，提高效率 |
| COUT | 47uF/16V 1210 x2 + 470uF/16V 低 ESR | 舵机瞬时电流缓冲 |

舵机电源建议给每个舵机单独接一组 V_SERVO/GND/SIGNAL，或者使用一路总线接口后在云台附近分线。

### 4.4 5V_LOGIC

5V_LOGIC 只用于舵机 TTL 总线电平转换，不给舵机供电。

| 器件 | 推荐型号 | 备注 |
| --- | --- | --- |
| U3 | AMS1117-5.0 或 78M05 | 从 12V 转 5V_LOGIC，小电流即可 |
| CIN | 10uF/25V | LDO 输入 |
| COUT | 10uF/10V + 100nF/50V | LDO 输出 |

如果希望降低发热，可用小型 Buck 替代 LDO。

## 5. CAN1 总线电路

推荐 CAN 收发器：

| 器件 | 推荐型号 | 供电 | 说明 |
| --- | --- | --- | --- |
| U_CAN | SN65HVD230DR 或 TCAN332GDR | 3.3V | 适配 RK3588 3.3V 逻辑，支持 1Mbps |

连接：

| U_CAN 引脚 | 连接 |
| --- | --- |
| TXD | RK3588 CAN1_TX_M1 / GPIO4_B3 |
| RXD | RK3588 CAN1_RX_M1 / GPIO4_B2 |
| CANH | 电机 CANH 总线 |
| CANL | 电机 CANL 总线 |
| VCC | 3V3 |
| GND | GND |

外围建议：

| 器件 | 数值/型号 | 说明 |
| --- | --- | --- |
| C_CAN | 100nF，0603 | 靠近 CAN 收发器 VCC |
| R_TERM | 120R，0603 或 0805 | CANH-CANL 终端电阻，串跳帽 JP_CAN_TERM |
| TVS_CAN | PESD1CAN / SM24CANB | CANH/CANL ESD 保护 |
| CMC_CAN | ACT45B 类共模电感 | 可选，线长较长或干扰大时使用 |

电机接口建议：

| 编号 | 名称 | 引脚 |
| --- | --- | --- |
| J_MKS0 | 转盘电机 | 24V_MOTOR_ESTOP、GND、CANH、CANL |
| J_MKS1 | 线轨电机 | 24V_MOTOR_ESTOP、GND、CANH、CANL |

两个电机共用同一条 CAN 总线，节点 ID 由电机自身设置区分。

## 6. UART1 单线总线舵机电路

二轴云台使用创乐博串口总线舵机，RT-Thread 通过 UART1 控制，PCB 负责把 UART1 TX/RX 转成一根半双工 TTL 总线。

推荐默认参数：

- UART：115200，8N1。
- 协议：先按 LX-16A / Feetech 兼容协议实现。
- 舵机 ID：pan=1，tilt=2。
- 方向控制：GPIO1_D6，高电平发送，低电平接收。

推荐电路：

| 功能 | 推荐器件 | 说明 |
| --- | --- | --- |
| TX 电平转换/三态发送 | SN74AHCT1G126 | 3.3V UART TX 输入，5V TTL 输出，OE 高有效 |
| RX 缓冲 | SN74LVC1G17 | 5V 容忍输入，3.3V 输出到 UART RX |
| 总线串阻 | 100R，0603 | 串在单线 BUS 上 |
| BUS 上拉 | 10k，0603 到 5V_LOGIC | 保持空闲高电平 |
| ESD | PESD5V / ESD9M5V | 保护舵机信号线 |

连接关系：

| 信号 | 连接 |
| --- | --- |
| UART1_TX_M1 / GPIO1_B6 | SN74AHCT1G126 输入 |
| SERVO_DIR / GPIO1_D6 | SN74AHCT1G126 OE，高电平使能发送 |
| SN74AHCT1G126 输出 | 通过 100R 接 SERVO_BUS |
| SERVO_BUS | 接 SN74LVC1G17 输入 |
| SN74LVC1G17 输出 | UART1_RX_M1 / GPIO1_B7 |
| SERVO_BUS | 接舵机 SIGNAL |
| V_SERVO | 接舵机电源正极，默认 7.4V |
| GND | 舵机地、PCB 地、RK3588 地共地 |

舵机接口建议：

| 编号 | 名称 | 引脚 |
| --- | --- | --- |
| J_SERVO0 | 云台 pan 舵机 | V_SERVO、GND、SERVO_BUS |
| J_SERVO1 | 云台 tilt 舵机 | V_SERVO、GND、SERVO_BUS |

接口建议用 JST-VH 3.96mm 或同等级大电流 3P 端子，不建议用普通杜邦线承载舵机电源电流。

## 7. 急停设计

急停开关使用两组常闭触点。

### 7.1 电机电源急停触点

连接方式：

```text
24V_IN -> F_MOTOR -> ESTOP_NC_POWER -> 24V_MOTOR_ESTOP -> 两个闭环步进电机
```

作用：

- 正常状态：常闭触点闭合，电机获得 24V。
- 急停按下：触点断开，转盘和线轨电机 24V 被物理切断。
- RK3588、RT-Thread、Linux 仍由 12V 支路供电，不会因为急停丢系统。

### 7.2 急停状态检测触点

推荐输入电路：

```text
3V3 -- 10k pull-up -- ESTOP_IN -- 1k -- RK3588 GPIO1_D7
ESTOP_IN -- 100nF -- GND
ESTOP_NC_SIGNAL: ESTOP_IN <-> GND
```

逻辑：

- 正常状态：常闭触点闭合，ESTOP_IN 被拉到低电平。
- 急停或线断：触点断开，ESTOP_IN 被 10k 拉高。
- RT-Thread 检测高电平后进入急停状态，只禁止/停止相关运动命令，不让 Linux 误以为系统掉电。

## 8. 推荐连接器清单

| 编号 | 名称 | 建议规格 | 引脚 |
| --- | --- | --- | --- |
| J1 | 24V_IN | KF301-2P 5.08mm 或 XT30 | 24V、GND |
| J2 | ESTOP_POWER | KF301-2P 5.08mm | 电机 24V 急停常闭触点 |
| J3 | ESTOP_SIGNAL | KF301-2P 3.5mm | 急停状态常闭触点 |
| J4 | RK_40PIN_SIGNAL | 2.54mm 排针/排母 | CAN1、UART1、GPIO、3V3、GND |
| J5 | RK_12V_OUT | DC-005 或 2P 端子 | 12V、GND |
| J6 | MKS_TURNTABLE | KF301-4P 5.08mm | 24V_MOTOR、GND、CANH、CANL |
| J7 | MKS_LINEAR | KF301-4P 5.08mm | 24V_MOTOR、GND、CANH、CANL |
| J8 | SERVO_PAN | JST-VH-3P | V_SERVO、GND、SERVO_BUS |
| J9 | SERVO_TILT | JST-VH-3P | V_SERVO、GND、SERVO_BUS |
| JP1 | CAN_TERM | 2P 跳帽 | 接入/断开 120R 终端 |

## 9. PCB 尺寸与布局建议

推荐 PCB：

- 尺寸：100mm x 70mm 左右。
- 层数：2 层可用，推荐 2oz 铜厚；如果预算允许，4 层会更利于电源完整性和抗干扰。
- 板厚：1.6mm。
- 阻容：信号阻容尽量使用 0603；电源输入/输出电容、电感、二极管、保险、端子按电流选大封装。
- 安装孔：4 个 M3 孔，孔径 3.2mm，四角留 5mm 以上铜皮避让。

布局重点：

- 24V 输入、急停电源回路、电机 24V 输出走大电流铜皮，尽量短且宽。
- 12V/5A 和 7.4V 舵机电源两路 DC/DC 分开放置，避免热量集中。
- CAN 收发器靠近 RK 信号入口或 CAN 出线端，CANH/CANL 差分走线，尽量等长并远离 DC/DC 电感。
- UART 舵机 BUS 走线远离 DC/DC 开关节点，舵机接口旁放 ESD。
- 大电流 GND 和逻辑 GND 单点汇接或用完整地平面，避免舵机电流从 UART/CAN 参考地绕行。
- LM76005 的 VIN、PGND、SW、电感、输入输出电容按数据手册推荐布局形成最小电流环路，芯片下方铺铜并打散热过孔。

## 10. 建议开关电源容量

建议使用 24V 开关电源：

- 最低：24V / 10A，适合轻载调试。
- 推荐：24V / 15A，比赛展示更稳。
- 如果线轨、转盘、舵机频繁同时动作，建议预留到 24V / 20A。

估算：

- 两个闭环步进电机瞬时电流需要较大余量。
- 12V/5A 给 RK3588 预留约 60W。
- 7.4V 舵机支路预留 3A 到 5A 峰值。
- DC/DC 转换效率和启动浪涌也需要留余量。

## 11. 固件与 ABI 配合

RT-Thread AMP 端：

- CAN1 控制转盘和线轨闭环步进电机。
- UART1 控制二轴串口总线舵机。
- GPIO1_D6 控制舵机半双工方向。
- GPIO1_D7 读取急停状态。
- 对 Linux 暴露共享内存 ABI，Linux 不直接操作 CAN1 或 UART1。

Linux 端：

- 视觉识别、点云处理和 UI 显示运行在 Linux。
- 通过共享内存 ABI 读取线轨、转盘、云台状态。
- 通过共享内存 ABI 下发线轨/转盘/云台目标，不直接访问 UART1。

这样做的好处：

- RT-Thread 负责实时运动控制，响应更确定。
- Linux 负责算力任务和界面，不被串口/CAN 时序卡住。
- PCB 只做硬件转接和保护，后续调试边界清晰。

## 12. 下单前检查清单

- 确认鲁班猫 5 V2 40pin 上 UART1_M1、CAN1_M1、GPIO1_D6、GPIO1_D7 的物理脚位与原理图一致。
- 确认 24V 电源输入端子、电机端子、电源铜皮电流能力满足 10A 以上。
- 确认 12V 输出 DC 口极性为中心正极。
- 确认 7.4V 舵机输出不会误接到 RK3588。
- 确认急停电源触点只切电机 24V，不切 RK3588 供电。
- 确认 CAN 终端电阻可以通过跳帽选择是否接入。
- 确认 UART 舵机 BUS 只有一根信号线，所有舵机共地。
- 确认大电流端子丝印清楚标注 `24V`、`GND`、`CANH`、`CANL`、`V_SERVO`、`SIGNAL`。
- 首次上电前不要接 RK3588 和电机，先空载测 12V、7.4V、5V_LOGIC。
