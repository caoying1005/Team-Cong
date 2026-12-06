# -*- coding: utf-8 -*-
"""
指令解析器等价测试（参考实现验证）
对应 software/esp32_devkit/src/command.cpp 的 CommandParser::feed()/parse_() 逐行逻辑。
因本机无 C++ 编译器，用与本实现逻辑等价的 Python 参考实现逐用例验证；
板子到货后将在实体板上按 README 验证表复测。

运行：python test_command_parser.py
"""
import sys

CMD_NONE, CMD_GOTO, CMD_NEXT, CMD_PATROL, CMD_ERR = range(5)
TYPE_NAME = {CMD_NONE: "NONE", CMD_GOTO: "GOTO", CMD_NEXT: "NEXT",
             CMD_PATROL: "PATROL", CMD_ERR: "ERR"}
ANGLE_MIN, ANGLE_MAX = -360.0, 360.0
BUF_MAX = 79  # C++ buf_[80]，最多存 79 字符


class Command:
    def __init__(self):
        self.type = CMD_NONE
        self.node = 0
        self.angle = 0.0


class CommandParser:
    """与 command.cpp 逐行对应的等价实现。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.buf = ""          # 对应 buf_ / len_ = 0

    def feed(self, c, out):
        # 对应 command.cpp feed()
        if c == '\r':                      # 兼容 \r\n：忽略回车
            return False
        if c == '\n':                      # 凑满一行才提交
            if len(self.buf) == 0:         # 空行忽略
                return False
            line = self.buf
            self.buf = ""
            return self._parse(line, out)
        if len(self.buf) < BUF_MAX:        # 大小写不敏感：统一转大写
            self.buf += c.upper()
        else:                              # 超长行：丢弃防溢出
            self.reset()
        return False

    def _parse(self, line, out):
        # 对应 command.cpp parse_()：去首尾空白
        s = line.strip()
        if not s:
            return False
        parts = s.split()                  # 对应 strncmp+isspace 的首 token 语义
        head = parts[0]

        if head == "GOTO" and len(s) > 4 and s[4].isspace():
            # GOTO <1-4> <角度>；对应 sscanf(s+4, "%d %f")==2 + 范围校验
            try:
                toks = s[5:].split()
                node = int(toks[0])
                angle = float(toks[1])
            except (ValueError, IndexError):
                out.type = CMD_ERR
                return True
            if 1 <= node <= 4 and ANGLE_MIN <= angle <= ANGLE_MAX:
                out.type = CMD_GOTO
                out.node = node
                out.angle = angle
                return True
            out.type = CMD_ERR
            return True

        if s == "NEXT":                    # 对应 strcmp(s,"NEXT")==0（整行精确匹配）
            out.type = CMD_NEXT
            return True

        if head == "PATROL" and len(s) > 6 and s[6].isspace():
            # PATROL <1-4>；对应 sscanf(s+6, "%d")==1 + 范围校验
            try:
                node = int(s[7:].split()[0])
            except (ValueError, IndexError):
                out.type = CMD_ERR
                return True
            if 1 <= node <= 4:
                out.type = CMD_PATROL
                out.node = node
                return True
            out.type = CMD_ERR
            return True

        out.type = CMD_ERR                 # 未知指令
        return True


# ------------------------------------------------------------
# 10 个用例：覆盖 README 所列（大小写、\r\n、前后空格、节点越界 1–4、
# 未知指令、换行前不产出/非阻塞）
# ------------------------------------------------------------
def feed_line(parser, text):
    """逐字节喂入一行（含结尾），返回产出的 Command 列表。"""
    outs = []
    for ch in text:
        out = Command()
        if parser.feed(ch, out):
            outs.append(out)
    return outs


CASES = [
    ("GOTO 合法指令",            "GOTO 2 135\n",      [(CMD_GOTO, 2, 135.0)]),
    ("小写不敏感",               "goto 3 90\n",        [(CMD_GOTO, 3, 90.0)]),
    ("\\r\\n 兼容",              "NEXT\r\n",           [(CMD_NEXT, 0, 0.0)]),
    ("前后空格 trim",            "  PATROL 4  \n",     [(CMD_PATROL, 4, 0.0)]),
    ("GOTO 节点越界(>4)",        "GOTO 9 90\n",        [(CMD_ERR, 0, 0.0)]),
    ("GOTO 缺角度",              "GOTO 2\n",           [(CMD_ERR, 0, 0.0)]),
    ("未知指令",                 "HELLO\n",            [(CMD_ERR, 0, 0.0)]),
    ("换行前不产出(非阻塞)",     "GOTO 2 135",         []),
    ("PATROL 节点越界",          "PATROL 5\n",         [(CMD_ERR, 0, 0.0)]),
    ("空行忽略",                 "\n",                 []),
]


def main():
    passed = 0
    print(f"{'#':<3} {'用例':<22} {'输入':<18} {'期望':<18} {'实际':<18} 结果")
    for i, (name, text, expect) in enumerate(CASES, 1):
        parser = CommandParser()
        outs = feed_line(parser, text)
        actual = [(o.type, o.node, o.angle) for o in outs]
        ok = actual == expect
        extra = ""
        # 用例 8 附加断言：换行前无产出后，补 \n 应立刻产出 GOTO 2 135（非阻塞语义）
        if name == "换行前不产出(非阻塞)" and ok:
            out = Command()
            if parser.feed('\n', out) and out.type == CMD_GOTO \
                    and out.node == 2 and out.angle == 135.0:
                extra = "；补 \\n 后正确产出 GOTO 2 135"
            else:
                ok = False
        exp_s = str([(TYPE_NAME[t], n, a) for t, n, a in expect])
        act_s = str([(TYPE_NAME[t], n, a) for t, n, a in actual])
        mark = "PASS" if ok else "FAIL"
        print(f"{i:<3} {name:<22} {text.replace(chr(13), chr(92)+'r').replace(chr(10), chr(92)+'n'):<18} "
              f"{exp_s:<18} {act_s:<18} {mark}" + extra)
        passed += ok

    total = len(CASES)
    print(f"\n汇总：{passed}/{total} 通过")
    return 0 if passed == total else 1


if __name__ == "__main__":
    sys.exit(main())
