#include "command.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>

void CommandParser::reset() {
  len_ = 0;
  buf_[0] = '\0';
}

// 逐字节喂入；只在收到 \n 时提交一条完整指令（非阻塞，不 delay）
bool CommandParser::feed(char c, Command &out) {
  out = Command();

  // 兼容 \r\n：忽略回车
  if (c == '\r') return false;

  if (c == '\n') {
    if (len_ == 0) return false;             // 空行忽略
    buf_[len_] = '\0';
    size_t n = len_;
    len_ = 0;
    (void)n;
    return parse_(out);
  }

  // 大小写不敏感：统一转大写存
  if (len_ < sizeof(buf_) - 1) {
    buf_[len_++] = (char)toupper((unsigned char)c);
  } else {
    reset();                                  // 超长行：丢弃，防止缓冲区溢出
  }
  return false;
}

bool CommandParser::parse_(Command &out) {
  // 去掉首尾空白
  char *s = buf_;
  while (*s && isspace((unsigned char)*s)) ++s;
  char *e = s + strlen(s);
  while (e > s && isspace((unsigned char)*(e - 1))) --e;
  *e = '\0';
  if (*s == '\0') return false;

  int node = 0;
  float angle = 0.0f;

  if (strncmp(s, "GOTO", 4) == 0 && isspace((unsigned char)s[4])) {
    // GOTO <1-4> <角度>
    if (sscanf(s + 4, "%d %f", &node, &angle) == 2 &&
        node >= 1 && node <= 4 &&
        angle >= CMD_ANGLE_MIN && angle <= CMD_ANGLE_MAX) {
      out.type = CMD_GOTO;
      out.node = (uint8_t)node;
      out.angle = angle;
      return true;
    }
    out.type = CMD_ERR;
    return true;
  }

  if (strcmp(s, "NEXT") == 0) {
    out.type = CMD_NEXT;
    return true;
  }

  if (strncmp(s, "PATROL", 6) == 0 && isspace((unsigned char)s[6])) {
    // PATROL <1-4>
    if (sscanf(s + 6, "%d", &node) == 1 && node >= 1 && node <= 4) {
      out.type = CMD_PATROL;
      out.node = (uint8_t)node;
      return true;
    }
    out.type = CMD_ERR;
    return true;
  }

  out.type = CMD_ERR;
  return true;
}
