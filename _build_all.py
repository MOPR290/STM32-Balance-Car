# -*- coding: utf-8 -*-
"""编译工作区里所有带 Project.uvprojx 的项目，汇总 Code/RO/RW/ZI 与错误数。
   用法：python _build_all.py            # 全部增量编译并汇总
         python _build_all.py -r         # 全部全量重编（尺寸一定刷新）
         python _build_all.py --md       # 额外输出 markdown 表格
   每个项目的完整日志写在各自的 _build_cli.log。
"""
import os, re, subprocess, sys

sys.stdout.reconfigure(encoding='utf-8')
ROOT = os.path.dirname(os.path.abspath(__file__))
UV4 = r'C:/Keil_v5/UV4/UV4.exe'
MODE = '-r' if ('-r' in sys.argv or '--rebuild' in sys.argv) else '-b'

def projects():
    out = []
    for name in sorted(os.listdir(ROOT)):
        d = os.path.join(ROOT, name)
        if os.path.isdir(d) and os.path.isfile(os.path.join(d, 'Project.uvprojx')):
            out.append((name, d))
    return out

def build(name, d):
    log = os.path.join(d, '_build_cli.log')
    r = subprocess.run([UV4, MODE, 'Project.uvprojx', '-j0', '-o', log],
                       cwd=d, capture_output=True)
    try:
        txt = open(log, encoding='utf-8', errors='replace').read()
    except FileNotFoundError:
        return name, None, None, None, 'no-log', r.returncode
    size = re.search(r'Program Size: Code=(\d+)\s+RO-data=(\d+)\s+RW-data=(\d+)\s+ZI-data=(\d+)', txt)
    res = re.search(r'(\d+) Error\(s\), (\d+) Warning\(s\)', txt)
    code = size.groups() if size else None
    err = (int(res.group(1)), int(res.group(2))) if res else None
    if code is None and err is not None and err[0] == 0:
        # 增量编译时若没有任何文件改动，Keil 不打印尺寸，这属于“已是最新”而非失败
        return name, ('-', '-', '-', '-'), err, txt, 'up-to-date', r.returncode
    return name, code, err, txt, 'ok', r.returncode

def main():
    md = '--md' in sys.argv
    rows = []
    for name, d in projects():
        name, code, err, txt, st, rc = build(name, d)
        rows.append((name, code, err, st))
        if code and err:
            print('%-24s Code=%6s RO=%s RW=%s ZI=%s  %d Error %d Warning'
                  % (name, code[0], code[1], code[2], code[3], err[0], err[1]))
        else:
            print('%-24s 构建状态异常：%s rc=%s' % (name, st, rc))
    if md:
        print()
        print('| 项目 | Code | RO | RW | ZI | Error | Warning |')
        print('|---|---|---|---|---|---|---|')
        for name, code, err, st in rows:
            if code and err:
                print('| %s | %s | %s | %s | %s | %d | %d |' % (name, code[0], code[1], code[2], code[3], err[0], err[1]))
    bad = [r for r in rows if not r[1] or not r[2] or r[2][0] or r[2][1]]
    print('=== %d 个项目，%d 个有问题 ===' % (len(rows), len(bad)))

main()
