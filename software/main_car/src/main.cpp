/*
 * ESP32 DevKit —— 蓝牙指令解析 + 任务状态机（P0 验收版）
 * 赛题：控制类 · 自主巡线与指令定位小车
 *
 * 协议（赛题 2.3）：
 *   裁判发送 ASCII + \n 结尾：GOTO <1-4> <角度> / NEXT / PATROL <1-4>
 *   收到合法指令后 1 s 内回 OK；动作完成回 DONE；回到待命回 READY
 *   严禁蓝牙遥控——本程序只接受三条指令，不读连续控制量
 *
 * 关键：全链路非阻塞（解析/状态机均基于 millis 与逐字节喂入，无 delay）
 * W1：驱动层在 hardware.cpp；HARDWARE_ENABLED=0 时保持纯协议验收模式。
 * 接线核对完成后改为 1，串口每 100ms 输出灰度/编码器/电池/IMU 数据。
 */
#include <Arduino.h>
#include <esp_timer.h>
#include "config.h"
#include "io.h"
#include "command.h"
#include "robot.h"
#include "hardware.h"

CommandParser parser;
Robot robot;

void setup() {
  ioInit();
  parser.reset();
  robot.begin();
  hardwareInit();

  Serial.println("========================================");
  Serial.println(" Team-Cong ESP32 Car | BT: " BT_NAME);
  Serial.print(" baud=");
  Serial.print(BAUD_SERIAL);
  Serial.println(" | ready");
  Serial.println(" GOTO <1-4> <angle> / NEXT / PATROL <1-4>");
  Serial.println("========================================");
  sendAck("READY");             // 上电先回报待命
}

void loop() {
  // 1) 蓝牙逐字节喂给解析器，全程非阻塞
  int64_t rx_first_us = 0;
  while (ioAvailable()) {
    if (rx_first_us == 0) rx_first_us = esp_timer_get_time();
    char c = (char)ioRead();
    Command cmd;
    if (parser.feed(c, cmd)) {
      const int64_t cmd_us = esp_timer_get_time();
      if (cmd.type == CMD_ERR) {
        sendAck("ERR");         // 非法格式：自定义调试回执，便于发现解析问题
        continue;
      }
      // 严格按赛题：先回执（1 s 内），再启动动作 —— 顺序不可颠倒
      if (robot.canAccept()) {
        sendAck("OK");          // ① 先回 OK
        robot.start(cmd);       // ② 后启动动作
      } else {
        sendAck("BUSY");        // 忙时收到新指令：自定义调试回执
      }
      // 仅 USB 调试输出：用于区分板内处理耗时与手机/蓝牙链路耗时。
      const int64_t ack_us = esp_timer_get_time();
      Serial.print("[LAT] cmd_us=");
      Serial.print((uint32_t)(cmd_us - rx_first_us));
      Serial.print(" ack_us=");
      Serial.println((uint32_t)(ack_us - cmd_us));
      rx_first_us = 0;
    }
  }

  // 2) 非阻塞推进状态机（DONE -> READY 等）
  robot.update();
  hardwareUpdate();
}
