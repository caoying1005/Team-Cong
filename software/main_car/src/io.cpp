#include "io.h"
#include "config.h"
#include <BluetoothSerial.h>
#include <string.h>

BluetoothSerial SerialBT;

void ioInit() {
  Serial.begin(BAUD_SERIAL);
  SerialBT.begin(BT_NAME);   // 广播蓝牙 SPP 服务，名字 BT_NAME
}

void sendAck(const char *msg) {
  // 单次写入完整帧，减少两次 print 在蓝牙协议栈中的排队开销。
  // 回执必须先于 USB 调试镜像发出，确保调试串口不抢占关键路径。
  char frame[24];
  size_t n = strlen(msg);
  if (n > sizeof(frame) - 2) n = sizeof(frame) - 2;
  memcpy(frame, msg, n);
  frame[n++] = '\n';
  SerialBT.write((const uint8_t *)frame, n);
  SerialBT.flush();
  Serial.print("[BT->] ");
  Serial.println(msg);       // 镜像到 USB 串口，方便电脑侧调试
}

bool ioAvailable() {
  return SerialBT.available() > 0;
}

int ioRead() {
  return SerialBT.read();
}
