# -*- coding: utf-8 -*-
"""只把两轮电枢电阻改成 2.19Ω / 2.64Ω（Ce 不动），10 个反电动势测速项目一起改。
   左 2.19Ω → 2190 mΩ，右 2.64Ω → 2640 mΩ。可重复运行（已改过的跳过）。"""
import os, re, sys

sys.stdout.reconfigure(encoding='utf-8')
ROOT = os.path.dirname(os.path.abspath(__file__))
RA_L, RA_R = 2190, 2640

def read(p):
    t = open(p, 'rb').read().decode('utf-8')
    nl = '\r\n' if '\r\n' in t else '\n'
    return t.replace('\r\n', '\n'), nl

def write(p, t, nl):
    open(p, 'wb').write(t.replace('\n', nl).encode('utf-8'))

n_h = n_c = n_md = 0
for name in sorted(os.listdir(ROOT)):
    d = os.path.join(ROOT, name)
    h = os.path.join(d, 'Hardware', 'Motor.h')
    c = os.path.join(d, 'Hardware', 'Motor.c')
    if not (os.path.isfile(h) and os.path.isfile(c)):
        continue
    ct = open(c, 'rb').read().decode('utf-8', 'replace')
    if 'GetSpeed_FromEMF' not in ct:
        continue

    # --- Motor.h：两个 Ra 值 + 注释，以及“差多少”的说明 ---
    t, nl = read(h)
    t2, k1 = re.subn(r'#define EMF_RA_MOHM_L([ \t]+)\d+([ \t]+)/\*左轮电枢电阻 [\d.]+Ω\*/',
                     '#define EMF_RA_MOHM_L\\g<1>%d\\g<2>/*左轮电枢电阻 2.19Ω*/' % RA_L, t)
    t2, k2 = re.subn(r'#define EMF_RA_MOHM_R([ \t]+)\d+([ \t]+)/\*右轮电枢电阻 [\d.]+Ω\*/',
                     '#define EMF_RA_MOHM_R\\g<1>%d\\g<2>/*右轮电枢电阻 2.64Ω*/' % RA_R, t2)
    if k1 == 1 and k2 == 1:
        t2 = t2.replace('实测差：Ra 10%、Ce 3%', '实测差：Ra 21%、Ce 3%')
        write(h, t2, nl)
        n_h += 1

    # --- Motor.c：注释里的“Ra 差 10%” ---
    t, nl = read(c)
    if '实测 Ra 差 10%、Ce 差 3%' in t:
        write(c, t.replace('实测 Ra 差 10%、Ce 差 3%', '实测 Ra 差 21%、Ce 差 3%'), nl)
        n_c += 1

# --- 02C 的 README ---
md = os.path.join(ROOT, '02C-反电动势测速速度环', 'README.md')
if os.path.isfile(md):
    t, nl = read(md)
    if '| 2280 / 2510 |' in t:
        t = t.replace('| `EMF_RA_MOHM_L` / `_R` | 2280 / 2510 | 左/右轮电枢电阻 2.28Ω / 2.51Ω |',
                      '| `EMF_RA_MOHM_L` / `_R` | 2190 / 2640 | 左/右轮电枢电阻 2.19Ω / 2.64Ω |')
        t = t.replace('左右 Ra 差 10%、Ce 差 3%', '左右 Ra 差 21%、Ce 差 3%')
        write(md, t, nl)
        n_md += 1

print('Motor.h 改 %d 份，Motor.c 注释改 %d 份，README 改 %d 份' % (n_h, n_c, n_md))
