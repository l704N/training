#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""调参 & 问题记录小工具

用法：
  1) 交互模式（推荐，边走边记）：
       python3 param_log.py

  2) 快速记录（一行搞定）：
       python3 param_log.py 参数 "kp 从 0.5 改成 1.0，因为轮速震荡"
       python3 param_log.py 问题 "车一开始就倒，pitch 到 -80 度"

  3) 查看所有记录：
       python3 param_log.py show

日志会追加写入同目录下的 param_log.md（Markdown 格式，带时间戳）。
"""
import os
import sys
import datetime

LOG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'param_log.md')

# 命令行第一个参数 -> 记录类型
TYPE_MAP = {
    '参数': '参数修改',
    'param': '参数修改',
    '1': '参数修改',
    '问题': '遇到的问题',
    'issue': '遇到的问题',
    '2': '遇到的问题',
}


def append(entry_type, content):
    ts = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    with open(LOG_FILE, 'a', encoding='utf-8') as f:
        f.write(f"\n## {ts}  [{entry_type}]\n\n{content}\n")
    print(f"✅ 已记录 -> {LOG_FILE}")


def show():
    print("=" * 70)
    print(f"日志文件: {LOG_FILE}")
    print("=" * 70)
    if os.path.exists(LOG_FILE):
        print(open(LOG_FILE, encoding='utf-8').read())
    else:
        print("（还没有任何记录）")


def interactive():
    print("=== 调参 & 问题记录工具 ===")
    print("  1 : 记录参数修改")
    print("  2 : 记录遇到的问题")
    print("  3 : 查看全部记录")
    print("  q : 退出")
    while True:
        try:
            c = input("\n选择 [1/2/3/q] > ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if c == 'q':
            print("再见。")
            break
        elif c == '1':
            s = input("参数修改内容（例：kp 0.5→1.0，因为震荡）> ").strip()
            if s:
                append('参数修改', s)
        elif c == '2':
            s = input("问题描述（例：车一开始就倒，pitch 到 -80°）> ").strip()
            if s:
                append('遇到的问题', s)
        elif c == '3':
            show()
        else:
            print("无效输入，请输入 1 / 2 / 3 / q")


def main():
    if len(sys.argv) >= 3:
        entry_type = TYPE_MAP.get(sys.argv[1], '参数修改')
        content = ' '.join(sys.argv[2:])
        append(entry_type, content)
    elif len(sys.argv) == 2 and sys.argv[1].lower() in ('show', 'list', '3'):
        show()
    else:
        interactive()


if __name__ == '__main__':
    main()
