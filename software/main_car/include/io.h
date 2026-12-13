#pragma once
#include <Arduino.h>

// 收发统一出口：蓝牙 SPP + USB 串口双发，回执一律以 \n 结尾（赛题要求 ASCII + \n）
void ioInit();                       // 初始化 Serial 与 SerialBT
void sendAck(const char *msg);       // 发一行回执到蓝牙，同时镜像到串口便于调试
bool ioAvailable();                  // 蓝牙是否有可读字节
int  ioRead();                       // 读一个字节
