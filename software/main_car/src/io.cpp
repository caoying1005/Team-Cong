#include "io.h"
#include "config.h"
#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

void ioInit() {
  Serial.begin(BAUD_SERIAL);
  SerialBT.begin(BT_NAME);   // 广播蓝牙 SPP 服务，名字 BT_NAME
}

void sendAck(const char *msg) {
  SerialBT.print(msg);
  SerialBT.print('\n');      // 赛题：ASCII + \n 结尾
  Serial.print("[BT->] ");
  Serial.println(msg);       // 镜像到 USB 串口，方便电脑侧调试
}

bool ioAvailable() {
  return SerialBT.available() > 0;
}

int ioRead() {
  return SerialBT.read();
}
