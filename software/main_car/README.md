# ESP32 蓝牙指令解析 + 任务状态机（P0 验收版）

对应赛题《控制类 · 自主巡线与指令定位小车》，主控 ESP32-D0WD DevKit（CH340 / Type-C / 4 MB Flash）。
本版本在 P0 蓝牙验收基础上增加 **W1 驱动层**与 **W2 循线/速度控制算法**：电机 PWM/方向、编码器、5 路灰度、MPU6050、电池采样、循线转向 PID、左右轮速度 PID、黑边线与丢线保护。默认 `HARDWARE_ENABLED=0`，只运行蓝牙协议验收，不初始化外设；到货并核对 `docs/interface.md` 后才改为 1。当前蓝牙任务动作仍为模拟，完整路径任务将在 W3–W4 接入。

## 文件结构

```
esp32_devkit/
├── platformio.ini          # 板型 esp32dev / 框架 arduino / 115200
├── include/
│   ├── config.h            # 安全开关、蓝牙名、时限、角度约定
│   ├── pinout.h            # 唯一 GPIO 分配真相源（与 docs/interface.md 同步）
│   ├── hardware.h          # 电机/编码器/灰度/IMU/电池接口
│   ├── io.h                # 蓝牙+串口收发接口
│   ├── command.h           # 指令类型 + 非阻塞行解析器声明
│   ├── control.h           # 纯算法：PID、循线转向、左右轮速度闭环
│   ├── graycalib.h         # W2 三色标定纯算法（白/红/黑+重心偏差+黑边线）
│   ├── chassis.h           # 灰度/编码器到 PWM 的实物封装
│   ├── taskstate.h         # W3 任务状态机 v1（阶段序列+超时/脱轨保护+回执时序）
│   ├── odometry.h          # W3 差速里程计 + yaw 原地定向闭环
│   ├── pathplan.h          # W3 田字格/外环路径规划（GOTO/继续/巡逻）
│   └── robot.h             # 任务状态机声明
└── src/
    ├── main.cpp            # setup/loop：喂解析 → 回执 → 推进状态机
    ├── io.cpp              # BluetoothSerial 收发实现
    ├── command.cpp         # 逐字节解析 GOTO/NEXT/PATROL
    ├── control.cpp         # W2 纯控制算法，不依赖 Arduino
    ├── graycalib.cpp       # W2 三色标定实现，不依赖 Arduino
    ├── chassis.cpp         # W2 实物采样、控制周期与电机输出
    ├── hardware.cpp        # W1 驱动层 + W2 标定/IMU校零 + 10Hz 快照
    ├── taskstate.cpp       # W3 状态机实现，不依赖 Arduino
    ├── odometry.cpp        # W3 里程计/yaw 定向实现，不依赖 Arduino
    ├── pathplan.cpp        # W3 路径规划实现，不依赖 Arduino
    └── robot.cpp           # 状态机 + 动作占位
```

> W3 三个模块 `taskstate.*` / `odometry.*` / `pathplan.*` 目前是**纯算法层，尚未接入 `robot.cpp` 主流程**：`robot.cpp` 仍用安全版定时占位，等 W3 实物联调时再按"硬件到货后怎么接真实动作"一节接入。这样新增模块不会改变当前可烧录版本的行为。

## 烧录

1. VS Code 打开本文件夹（PlatformIO 插件会自动识别 `platformio.ini`）。
2. 装 CH340 驱动（沁恒官网 CH341SER.EXE），用**可传数据的** Type-C 线连接。
3. 底部状态栏选端口 `COMx`，点 **→ Upload**；卡在 `Connecting.......` 就按住板子 **BOOT** 键再传。
4. 打开串口监视器，波特率 **115200**。

## 验证（手机蓝牙串口助手，如 "Serial Bluetooth Terminal"）

| 步骤 | 手机发送（ASCII + 换行） | 应收到 | 串口镜像 |
|:--|:--|:--|:--|
| 1 | 上电 | `READY` | 启动横幅 + `[BT->] READY` |
| 2 | `GOTO 2 135` | `OK` → 约 2.5 s 后 `DONE` → 0.5 s 后 `READY` | `[ACT] GOTO Q2 yaw=135.0 deg` |
| 3 | `NEXT` | `OK` → `DONE` → `READY` | `[ACT] NEXT (pass J)` |
| 4 | `PATROL 1` | `OK` → `DONE` → `READY` | `[ACT] PATROL Q1` |
| 5 | `GOTO 9 90`（非法） | `ERR` | — |
| 6 | 动作中再发指令 | `BUSY` | — |

> 自定义回执 `ERR` / `BUSY` 仅用于调试，赛题只认 `OK` / `DONE` / `READY`。现场测评前如需完全贴合，可在 `main.cpp` 里把它们改为静默忽略。

LED：待命慢闪（1 s）→ 执行快闪（0.2 s）→ 完成常亮（0.5 s）。

### 回执时延排查

- `sendAck()` 将回执内容与换行合并为一次蓝牙写入并刷新，再镜像到 USB 串口。
- 收到合法指令后，串口会打印 `[LAT] cmd_us=... ack_us=...`：前者是首个字节到完整指令的解析耗时，后者是完整指令到蓝牙回执发出的板内处理耗时。
- 手机 App 的 `TX → RX` 时间包含蓝牙链路与 App 调度耗时，不等于板内耗时。若板内仅数毫秒而手机端超过 1 s，应优先复测发送格式、蓝牙连接质量与 App 行为，不能把外部链路时延直接归因于解析器。
- ASCII / HEX 均可使用：ASCII 发送可读指令，HEX 发送时必须在末尾带 `0A`；两者都必须确保帧完整。

## 协议要点（赛题 2.3）

- ASCII 文本 + `\n` 结尾，波特率 115200（兼容 `\r\n`）。
- 指令：`GOTO <1-4> <角度>` / `NEXT` / `PATROL <1-4>`；大小写不敏感。
- 角度以 **+y 为 0°，顺时针为正**。
- 收到合法指令 **1 s 内回 `OK`** → 完成回 `DONE` → 回待命回 `READY`。
- 严禁蓝牙遥控：只接受上述三条离散指令，不读连续遥控量。
- 全链路**非阻塞**：解析逐字节喂入，状态机用 `millis()`，无 `delay()`，避免阻塞导致超时。

## W2 循线与速度控制

- `control.*`：纯算法层。转向 PID 将灰度偏差映射为左右轮速差；左右速度 PID 根据编码器计数/秒独立校正 PWM。
- `chassis.*`：每 20 ms 读取一次灰度与编码器增量，调用控制算法并输出左右 PWM；黑边线立即停车，丢线超过 300 ms 停车。
- `Robot::startLineFollowing()`：W2 独立循线调试入口，当前仅 `HARDWARE_ENABLED=1` 时允许启动；蓝牙三条指令仍保持原协议，不会自动进入循线。
- **三色标定**（W2）：`graycalib.*` 用白/红/黑各 ≥24 帧求参考值与双阈值，替代临时 `raw<700`。现场流程（需 `HARDWARE_ENABLED=1`）：把白/红/黑胶带依次置于传感器下，调用 `grayCalBegin()` → 每色连续 `grayCalAdd(0/1/2)` ≥24 帧 → `grayCalFinish()`；未标定时用占位参考，不足以判为已标定。
- **编码器计数约定**（W2 修正）：ISR 为 x2 解码，`config.h` 的 `ENCODER_COUNTS_PER_REV` 已由占位 330 改为 `PPR×减速比×2=660`。减速比 30:1 与编码器安装位置必须实测，若不符只改 `config.h` 的 `ENCODER_PPR`/`ENCODER_GEAR_RATIO`/`ENCODER_DECODE_X`。
- **IMU 校零**（W2）：`hardwareInit()` 上电调用 `imuCalibrateZero()`（车身静止约 500 ms），`imuYawDeg()` 积分 yaw；10 Hz 快照含 `yaw`/`line`/`edge` 字段。
- 初始参数集中在 `config.h` 的 W2 配置区。轮距、减速比、每转脉冲、开环 PWM 和 PID 参数均为待实测整定值，不能直接视为最终参数。

电脑端行为仿真：

```bash
python3 software/test_scripts/test_control_sim.py
python3 software/test_scripts/test_w2_functions_sim.py
python3 software/test_scripts/test_w3_flow_sim.py
```

前者覆盖直道对称、左右纠偏方向、速度反馈、黑边线停车、丢线超时和 PID 限幅；W2 脚本基于实物型号验证三色标定、偏差符号、黑边线、编码器 x2 一致性、IMU 校零与 2 m 循迹（4/4 通过）；W3 脚本验证状态机时序、超时/脱轨保护、yaw 旋转误差表、里程计与三条路径规划（22/22 通过）。详细结果见 `docs/software/W2控制算法设计与仿真记录.md`、`docs/software/W2功能仿真与参数补全记录.md` 与 `docs/software/W3状态机与路径规划仿真记录.md`。

## 硬件到货后怎么接真实动作

1. 先按 `docs/interface.md` 逐脚核对接线、急停和电平；全部通过后，把 `config.h` 的 `HARDWARE_ENABLED` 从 0 改为 1。引脚只在 `pinout.h` 修改。
2. 在 `robot.cpp` 的 `runAction_()` 里填入真实逻辑（循线 PID / 里程计 + IMU yaw 闭环 / 电机 PWM）。
3. 把 `update()` 里 `T_SIM_ACTION_MS` 的定时完成条件，改成"动作真正到位"的标志（如到达节点 + yaw 达标 + 停靠完成）。
4. 阶段限时 `T_GOTO_LIMIT_MS` / `T_NEXT_LIMIT_MS` / `T_PATROL_LIMIT_MS` 已按赛题 30/40/90 s 预留，超时会强制 `DONE` 防止卡死。

## 已验证

指令解析逻辑经等价测试 **10/10 通过**：大小写、`\r\n`、前后空格、节点越界（1–4）、未知指令、换行前不产出（非阻塞）。测试脚本与完整记录见 `docs/software/指令解析测试记录.md`（脚本在 `software/test_scripts/`）；板子到货后按上方验证表在实体板复测。
