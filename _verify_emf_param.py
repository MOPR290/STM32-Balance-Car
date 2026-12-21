# -*- coding: utf-8 -*-
"""反电动势测速参数更新的校验（只读）：
   A. 一致性：12 个项目（Motor.c 里有 GetSpeed_FromEMF 的）Motor.h 必须逐字节相同，宏值正确
   B. 源码层：Motor.c 按 _L/_R 选参数，没有残留旧宏；01 只允许多出那一处电机极性差异
   C. 数值层：按 C 的整数运算复刻 GetSpeed_FromEMF，比较改前/改后的估速
   D. 构建层：读每个项目的 _build_cli.log，确认 0 Error（07C 的 Omega01 警告是历史遗留）
"""
import os, re, sys

sys.stdout.reconfigure(encoding='utf-8')
ROOT = os.path.dirname(os.path.abspath(__file__))

ok = bad = 0
def chk(c, msg):
    global ok, bad
    if c: ok += 1; print('PASS', msg)
    else: bad += 1; print('FAIL', msg)

# ---------- 找到所有用到反电动势测速的项目 ----------
projs = []
for name in sorted(os.listdir(ROOT)):
    d = os.path.join(ROOT, name)
    c = os.path.join(d, 'Hardware', 'Motor.c')
    h = os.path.join(d, 'Hardware', 'Motor.h')
    if os.path.isfile(c) and os.path.isfile(h):
        src = open(c, 'rb').read().decode('utf-8', 'replace')
        if 'GetSpeed_FromEMF' in src:
            projs.append((name, d, c, h, src))
chk(len(projs) == 12, '找到 %d 个用到反电动势测速的项目' % len(projs))

# ---------- A. 一致性 ----------
hs = {}
for name, d, c, h, src in projs:
    hs[name] = open(h, 'rb').read()
vals = set(hs.values())
chk(len(vals) == 1, '12 份 Motor.h 逐字节相同（%d 种）' % len(vals))
mh = list(vals)[0].decode('utf-8', 'replace')
for mac, want in (('EMF_RA_MOHM_L', 2650), ('EMF_RA_MOHM_R', 2820),
                  ('EMF_CE_UV_PER_RPM_L', 9648), ('EMF_CE_UV_PER_RPM_R', 9926),
                  ('EMF_TE_US_L', 820), ('EMF_TE_US_R', 803),
                  ('EMF_L_UH_L', 2173), ('EMF_L_UH_R', 2264),
                  ('EMF_VBUS_MV', 12600)):
    m = re.search(r'#define\s+%s\s+(\d+)' % mac, mh)
    chk(m is not None and int(m.group(1)) == want,
        '%s = %s（应为 %d）' % (mac, m.group(1) if m else '缺失', want))
chk('EMF_RA_MOHM\t' not in mh and 'EMF_CE_UV_PER_RPM\t' not in mh, 'Motor.h 已无旧的单组宏')

# 10 份 Motor.c 只允许 01 的右电机极性行不同
bodies = {}
for name, d, c, h, src in projs:
    b = open(c, 'rb').read()
    bodies[name] = b
uniq = set(bodies.values())
chk(len(uniq) == 2, '12 份 Motor.c 只有 2 种（%d 种）：01 的右电机极性，其余一致' % len(uniq))
rest = [n for n in bodies if n != '01-基础驱动代码']
chk(len(set(bodies[n] for n in rest)) == 1, '除 01 外其余 11 份 Motor.c 逐字节相同')

# ---------- B. 源码层 ----------
for name, d, c, h, src in projs:
    body = open(c, 'rb').read().decode('utf-8', 'replace')
    good = ('EMF_RA_MOHM_L;  CeUv = EMF_CE_UV_PER_RPM_L;' in body
            and 'EMF_RA_MOHM_R;  CeUv = EMF_CE_UV_PER_RPM_R;' in body
            and 'Current_mA * RaMohm / 1000' in body
            and '* 1000 / CeUv;' in body)
    chk(good, '%s：按 n 选 _L/_R 两组参数，公式用 RaMohm/CeUv' % name)
chk(all('EMF_RA_MOHM / 1000' not in s for _, _, _, _, s in projs), '没有项目还在用旧的单组 Ra')

# 02C 的 SpeedLoop 说明同步
sl = os.path.join(ROOT, '02C-反电动势测速速度环', 'Hardware', 'SpeedLoop.c')
if os.path.isfile(sl):
    t = open(sl, 'rb').read().decode('utf-8', 'replace')
    chk('EMF_RA_MOHM_L/R 与 EMF_CE_UV_PER_RPM_L/R' in t, '02C SpeedLoop.c 的说明已指向 _L/_R')

# ---------- C. 数值层 ----------
def est(duty, i_ma, ra_mohm, ce_uv):
    """复刻 GetSpeed_FromEMF 的整数运算"""
    u = (duty * 12600) // 3600              # mV
    drop = (i_ma * ra_mohm) // 1000         # mV
    return (u - drop) * 1000 // ce_uv       # 输出轴 rpm

OLD_RA, OLD_CE = 2330, 9740
NEW = {'左': (2650, 9648), '右': (2820, 9926)}
print('--- 估速对比（输出轴 rpm）---')
print('%-18s %8s %8s %8s %8s' % ('工况', '改前', '新-左', '新-右', '右/左'))
for duty, ima in ((900, 800), (1800, 500), (3600, 0), (3600, 1000), (720, 1000)):
    n_old = est(duty, ima, OLD_RA, OLD_CE)
    nl = est(duty, ima, *NEW['左'])
    nr = est(duty, ima, *NEW['右'])
    print('%-18s %8d %8d %8d %8.3f' % ('U=%4dmV I=%4dmA' % (duty * 12600 // 3600, ima),
                                       n_old, nl, nr, nr / nl if nl else 0))
chk(est(3600, 0, *NEW['左']) == 12600 * 1000 // 9648, '空载满压：左 %d rpm（12.6V/Ce）'
    % est(3600, 0, *NEW['左']))
chk(abs(est(3600, 0, *NEW['左']) / (12600 * 1000 / 9740) - 1.0095) < 0.01,
    '同一工况下新估速约为改前的 1.0095 倍（Ce 由 9740 降到 9648）')
d = est(1800, 500, *NEW['右']) - est(1800, 500, *NEW['左'])
chk(d != 0, '两轮在同一(电压,电流)下已经不再给出同一个转速（差 %d rpm）' % d)

# ---------- D. 构建层 ----------
for name, d, c, h, src in projs:
    log = os.path.join(d, '_build_cli.log')
    if not os.path.isfile(log):
        chk(False, '%s 没有 _build_cli.log' % name); continue
    t = open(log, encoding='utf-8', errors='replace').read()
    m = re.search(r'(\d+) Error\(s\), (\d+) Warning\(s\)', t)
    size = re.search(r'Program Size: Code=(\d+)\s+RO-data=(\d+)\s+RW-data=(\d+)\s+ZI-data=(\d+)', t)
    # 唯一的既有告警：Attitude.c 的 Omega01（05/06/07/07B/07C 各自一份，全量重编才会出现）
    other = [ln for ln in t.splitlines() if 'warning:' in ln.lower() and 'Omega01' not in ln]
    chk(m is not None and m.group(1) == '0' and not other,
        '%s 编译：%s Error %s Warning（仅既有 Omega01），Code=%s' % (name, m.group(1) if m else '?',
                                                   m.group(2) if m else '?',
                                                   size.group(1) if size else '?'))

print('=== %d PASS / %d FAIL ===' % (ok, bad))
