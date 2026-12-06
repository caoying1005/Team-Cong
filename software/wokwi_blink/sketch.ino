// LED 连接到 GPIO2
#define LED 2

// LED 每次点亮的时间，单位：毫秒（500 = 0.5 秒）
#define ON_TIME 500

// LED 每次熄灭的时间，单位：毫秒
#define OFF_TIME 500

// 每一轮闪烁的次数
#define BLINK_COUNT 3

// 初始化函数，开发板启动时执行一次
void setup() {
  // 将 LED 引脚设置为输出模式
  pinMode(LED, OUTPUT);

  // 启动串口通信，波特率为 115200
  Serial.begin(115200);

  // 串口输出提示信息，方便确认程序正在运行
  Serial.println("Hello, ESP32!");
}

// 循环函数，setup() 执行完后不断重复执行
void loop() {
  // 执行 BLINK_COUNT 次闪烁
  for (int i = 0; i < BLINK_COUNT; i++) {
    // 输出高电平，LED 点亮
    digitalWrite(LED, HIGH);

    // 保持点亮 ON_TIME 毫秒
    delay(ON_TIME);

    // 输出低电平，LED 熄灭
    digitalWrite(LED, LOW);

    // 保持熄灭 OFF_TIME 毫秒
    delay(OFF_TIME);
  }

  // 一轮闪烁结束后暂停 1000 毫秒，再开始下一轮
  delay(1000);
}
