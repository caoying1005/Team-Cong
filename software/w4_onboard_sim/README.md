# W4 板载算法仿真自检工程（ESP-IDF v6.1）

把 `software/main_car` 的纯算法 C++ 模块（taskstate / odometry / pathplan / control / graycalib）
在真实 ESP32-WROOM-32 上原生编译、烧录并运行板上自检，验证语法与行为。

- 安全：`HARDWARE_ENABLED=0`，不初始化任何电机/外设 PWM，仅板载 LED（GPIO2）慢闪，可安全烧录到已接线车辆。
- 参数：全部取自采购清单与冻结引脚表（轮径 0.085 m、轮距 0.140 m、660 counts/rev、MPU6050 65.5 LSB/dps、5 路灰度 3080/1550/390、目标 0.20 m/s）。
- 结果：板上自检 22/22 PASS，详见 `docs/software/W4板载编译与烧录自检记录.md` 与 `software/test_scripts/W4_onboard_serial_output_pass.txt`。

## 编译与烧录

```bash
# 建议放在纯英文路径下编译（ESP-IDF 在中文路径下 picolibc.specs 会截断）
idf.py set-target esp32
idf.py build
idf.py -p COM3 flash monitor        # 波特率 115200
```

或用 esptool 分步烧录：

```bash
esptool --chip esp32 --port COM3 --baud 460800 --before default-reset --after hard-reset write_flash -z \
  0x1000 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0x10000 build/w4_onboard_sim.bin
```

> 本工程是算法层板载自检，不等同于实车联调；接入 `robot.cpp` 主流程与实物标定见下周计划。
