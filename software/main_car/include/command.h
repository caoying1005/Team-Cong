#pragma once
#include <stdint.h>
#include <stddef.h>

// 指令类型
enum CmdType {
  CMD_NONE = 0,
  CMD_GOTO,
  CMD_NEXT,
  CMD_PATROL,
  CMD_ERR      // 格式非法
};

#define CMD_ANGLE_MIN  (-360.0f)
#define CMD_ANGLE_MAX  (360.0f)

// 一条解析好的指令
struct Command {
  CmdType type;
  uint8_t node;    // 目标节点 1..4
  float angle;     // 角度，+y=0 顺时针为正
  Command() : type(CMD_NONE), node(0), angle(0.0f) {}
};

// 非阻塞逐字节行解析器：不 delay，凑满一行(\n)才产出一条完整指令
class CommandParser {
 public:
  void reset();
  bool feed(char c, Command &out);   // 返回 true 表示凑齐一条完整指令
 private:
  char buf_[80];
  size_t len_;
  bool parse_(Command &out);
};
