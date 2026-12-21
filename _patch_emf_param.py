# -*- coding: utf-8 -*-
"""把所有“用到反电动势测速”的项目（Hardware/Motor.c 里有 GetSpeed_FromEMF）
   的 Ra/Ce 换成本次实测值，并改成两轮各一组。

实测（2026-12-12，01 的 Ra/Ce Test）：
    左轮 Ra=2.28Ω  Ce=0.00092 V/转子rpm
    右轮 Ra=2.51Ω  Ce=0.00095 V/转子rpm
Motor.h 里的 Ce 按现有约定存 µV/输出轴rpm：Ce × 减速比 9.27666 × 1e6
    左 0.00092×9.27666 = 0.0085345 V/rpm → 8535
    右 0.00095×9.27666 = 0.0088128 V/rpm → 8813

可重复运行：已经改过的文件（含 EMF_RA_MOHM_L）会跳过。
"""
import os, re, sys

sys.stdout.reconfigure(encoding='utf-8')
ROOT = os.path.dirname(os.path.abspath(__file__))

RA_L, RA_R = 2280, 2510
CE_L, CE_R = 8535, 8813

H_NEW = '''/*两轮参数分开给：2026-12-12 用 01 的 Ra/Ce Test 实测，左右差 10% 以上，共用一个值会一路偏快一路偏慢*/
#define EMF_RA_MOHM_L\t\t{ra_l}\t\t/*左轮电枢电阻 2.28Ω*/
#define EMF_RA_MOHM_R\t\t{ra_r}\t\t/*右轮电枢电阻 2.51Ω*/
#define EMF_CE_UV_PER_RPM_L\t{ce_l}\t\t/*左轮 0.00092V/转子rpm = 0.008535V/输出轴rpm*/
#define EMF_CE_UV_PER_RPM_R\t{ce_r}\t\t/*右轮 0.00095V/转子rpm = 0.008813V/输出轴rpm*/
'''.format(ra_l=RA_L, ra_r=RA_R, ce_l=CE_L, ce_r=CE_R)

H_CMT_OLD = '  Ra、Ce 用下面的宏，U 由该路当前 CCR 按母线电压换算。'
H_CMT_NEW = '  Ra、Ce 用下面两轮各自的宏，U 由该路当前 CCR 按母线电压换算。'

C_DOC_OLD = '余下的就是反电动势。低速时电阻压降占比大，Ra 的误差直接进结果。'
C_DOC_NEW = ('余下的就是反电动势。低速时电阻压降占比大，Ra 的误差直接进结果。\n'
             '  *           Ra、Ce 两轮各取各的（Motor.h 里 _L/_R 两组），左右实测差 10% 以上，\n'
             '  *           共用一组会让一路估快、一路估慢。')

C_DECL_OLD = '\tint32_t Duty, UMv, DropMv, Rpm;'
C_DECL_NEW = '\tint32_t Duty, UMv, DropMv, Rpm, RaMohm, CeUv;'

C_SEL_OLD = '\tDuty   = (n == 1) ? (int32_t)CurDutyL : (int32_t)CurDutyR;'
C_SEL_NEW = ('\t/*左右电机分开取参数：实测 Ra 差 10%、Ce 差 3%，共用一个值会让两路估速各偏一头*/\n'
             '\tif (n == 1)\t{Duty = (int32_t)CurDutyL;  RaMohm = EMF_RA_MOHM_L;  CeUv = EMF_CE_UV_PER_RPM_L;}\n'
             '\telse\t\t{Duty = (int32_t)CurDutyR;  RaMohm = EMF_RA_MOHM_R;  CeUv = EMF_CE_UV_PER_RPM_R;}')

C_DROP_OLD = 'Current_mA * EMF_RA_MOHM / 1000'
C_DROP_NEW = 'Current_mA * RaMohm / 1000'

C_CE_OLD = '* 1000 / EMF_CE_UV_PER_RPM;'
C_CE_NEW = '* 1000 / CeUv;'

SL_OLD = 'Ra、Ce 取自 Motor.h 的 EMF_RA_MOHM / EMF_CE_UV_PER_RPM。'
SL_NEW = 'Ra、Ce 取自 Motor.h 的 EMF_RA_MOHM_L/R 与 EMF_CE_UV_PER_RPM_L/R（两轮各一组）。'

def read(p):
    b = open(p, 'rb').read()
    t = b.decode('utf-8')
    nl = '\r\n' if '\r\n' in t else '\n'
    return t.replace('\r\n', '\n'), nl

def write(p, t, nl):
    open(p, 'wb').write(t.replace('\n', nl).encode('utf-8'))

def sub1(t, old, new, what):
    n = t.count(old)
    assert n == 1, '%s 出现 %d 次（应为1次）' % (what, n)
    return t.replace(old, new)

done, skipped = [], []
for name in sorted(os.listdir(ROOT)):
    d = os.path.join(ROOT, name)
    h = os.path.join(d, 'Hardware', 'Motor.h')
    c = os.path.join(d, 'Hardware', 'Motor.c')
    if not os.path.isfile(c):
        continue
    ct, cnl = read(c)
    if 'GetSpeed_FromEMF' not in ct:
        continue
    ht, hnl = read(h)
    if 'EMF_RA_MOHM_L' in ht:
        skipped.append(name)
        continue

    # --- Motor.h ---
    ht = sub1(ht, H_CMT_OLD, H_CMT_NEW, '%s Motor.h 注释' % name)
    ht, k = re.subn(r'#define EMF_RA_MOHM[ \t]+2150[^\n]*\n'
                    r'#define EMF_CE_UV_PER_RPM[ \t]+10914[^\n]*\n',
                    H_NEW, ht)
    assert k == 1, '%s Motor.h 宏块替换 %d 次' % (name, k)
    write(h, ht, hnl)

    # --- Motor.c ---
    ct = sub1(ct, C_DOC_OLD, C_DOC_NEW, '%s Motor.c 注释' % name)
    ct = sub1(ct, C_DECL_OLD, C_DECL_NEW, '%s Motor.c 声明' % name)
    ct = sub1(ct, C_SEL_OLD, C_SEL_NEW, '%s Motor.c 选路' % name)
    ct = sub1(ct, C_DROP_OLD, C_DROP_NEW, '%s Motor.c 电阻压降' % name)
    ct = sub1(ct, C_CE_OLD, C_CE_NEW, '%s Motor.c 换算' % name)
    assert 'EMF_RA_MOHM\t' not in ct and 'EMF_CE_UV_PER_RPM;' not in ct, '%s 仍有旧宏引用' % name
    write(c, ct, cnl)

    # --- 02C 的 SpeedLoop.c 说明 ---
    sl = os.path.join(d, 'Hardware', 'SpeedLoop.c')
    if os.path.isfile(sl):
        st, snl = read(sl)
        if SL_OLD in st:
            st = sub1(st, SL_OLD, SL_NEW, '%s SpeedLoop.c 说明' % name)
            write(sl, st, snl)

    done.append(name)

print('已更新 %d 个：%s' % (len(done), ', '.join(done)))
if skipped:
    print('已是最新，跳过 %d 个：%s' % (len(skipped), ', '.join(skipped)))
