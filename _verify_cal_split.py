# -*- coding: utf-8 -*-
"""核对「零偏校准拆成陀螺 / 加速度计两步」在 06 及以后六个项目里是否落实。

用法：python _verify_cal_split.py
检查项：A 头文件接口 / B 解算模块分支 / C 主界面按键与提示 / D 构建日志 / E 显示宽度。
"""
import os, re, sys

sys.stdout.reconfigure(encoding='utf-8')
ROOT = os.path.dirname(os.path.abspath(__file__))
PROJECTS = ['06-位置环防位置漂移', '07-角速度环输出超前校正', '07B-反电动势测速',
            '07C-互补滤波测速', '07D-陀螺仪转向环', '7E-无感测速']

PASS = FAIL = 0


def chk(cond, msg):
    global PASS, FAIL
    if cond:
        PASS += 1
        print('PASS ' + msg)
    else:
        FAIL += 1
        print('FAIL ' + msg)


def rd(p):
    with open(p, encoding='utf-8', newline='') as f:
        return f.read()


print('===== A. Attitude.h 接口 =====')
for d in PROJECTS:
    h = rd(os.path.join(ROOT, d, 'Hardware', 'Attitude.h'))
    tag = d[:12]
    chk('#define ATT_CAL_NONE\t0' in h, tag + ' 定义了 ATT_CAL_NONE=0')
    chk('#define ATT_CAL_GYRO\t1' in h, tag + ' 定义了 ATT_CAL_GYRO=1')
    chk('#define ATT_CAL_ACC\t\t2' in h, tag + ' 定义了 ATT_CAL_ACC=2')
    chk('extern volatile uint8_t Att_CalibKind;' in h, tag + ' 导出 Att_CalibKind')
    chk('void Att_StartCalib(uint8_t Kind);' in h, tag + ' 原型带 Kind 形参')
    chk('void Att_StartCalib(void);' not in h, tag + ' 旧的无参原型已删')

print('===== B. Attitude.c 分支 =====')
for d in PROJECTS:
    c = rd(os.path.join(ROOT, d, 'Hardware', 'Attitude.c'))
    tag = d[:12]
    yaw = 'Att_CalSumYaw' in c
    old = 'ATT_ACC_FWD_AT_CTR' not in c
    chk('volatile uint8_t Att_CalibKind;' in c, tag + ' 定义了 Att_CalibKind')
    chk('\tAtt_CalibKind = ATT_CAL_NONE;\n\tAtt_CalibCnt = 0;' in c, tag + ' Att_Init 里清 Att_CalibKind')
    chk(c.count('if (Att_CalibKind == ATT_CAL_GYRO)') >= 2, tag + ' 累加与结算各判一次陀螺分支')
    chk('if (Kind != ATT_CAL_GYRO && Kind != ATT_CAL_ACC)\t{return;}' in c, tag + ' 非法 Kind 直接返回')

    # 陀螺分支（累加）里不能出现加速度计零偏；加速度计分支里不能出现陀螺
    i_gyro = c.index('if (Att_CalibKind == ATT_CAL_GYRO)')
    i_gyro_end = c.index('\t\telse', i_gyro)
    gyro_acc = c[i_gyro:i_gyro_end]
    chk('Att_CalSum[0]' not in gyro_acc and 'Att_CalSum[1]' not in gyro_acc,
        tag + ' 陀螺步不累加加速度计')
    i_acc = i_gyro_end
    i_acc_end = c.index('\t\tAtt_CalCnt ++;', i_acc)
    acc_part = c[i_acc:i_acc_end]
    chk('Att_CalSum[2]' not in acc_part and 'Att_CalSumYaw' not in acc_part,
        tag + ' 加速度计步不累加陀螺')

    # 结算段：陀螺只写 Offset[2]（+Yaw），加速度计只写 Offset[0]/[1]
    i_settle = c.index('if (Att_CalCnt >= ATT_CAL_SAMPLES)')
    settle = c[i_settle:]
    gyro_store = settle[settle.index('if (Att_CalibKind == ATT_CAL_GYRO)'):settle.index('\t\t\telse')]
    chk('Att_Offset[2]' in gyro_store and 'Att_Offset[0]' not in gyro_store
        and 'Att_Offset[1]' not in gyro_store, tag + ' 陀螺步只写 Att_Offset[2]')
    chk(('Att_OffsetYaw' in gyro_store) == yaw, tag + (' 陀螺步含偏航零偏' if yaw else ' 陀螺步无偏航零偏'))
    acc_store = settle[settle.index('\t\t\telse'):settle.index('\t\t\tAtt_CalSum[0] = 0;')]
    chk('Att_Offset[0]' in acc_store and 'Att_Offset[1]' in acc_store
        and 'Att_Offset[2]' not in acc_store and 'Att_OffsetYaw' not in acc_store,
        tag + ' 加速度计步只写 Att_Offset[0]/[1]')
    chk('Att_CalibKind = ATT_CAL_NONE;' in settle, tag + ' 结算完清 Kind')
    if old:
        chk('ATT_ACC_1G_LSB' in acc_part, tag + ' 加速度计步仍是旧公式（归一到 1g）')
    else:
        chk('ATT_ACC_FWD_AT_CTR' in acc_part and 'ATT_ACC_UP_AT_CTR' in acc_part,
            tag + ' 加速度计步扣机械中值投影')

print('===== C. main.c 按键与提示 =====')
for d in PROJECTS:
    m = rd(os.path.join(ROOT, d, 'User', 'main.c'))
    tag = d[:12]
    chk('uint8_t AttCalStep = 0;' in m, tag + ' 定义 AttCalStep')
    chk('if (State == MENU_ATT)\n\t{\n\t\tAttCalStep = 0;\n\t}' in m, tag + ' 进姿态页重置进度')
    chk('Att_StartCalib(ATT_CAL_GYRO);' in m and 'Att_StartCalib(ATT_CAL_ACC);' in m,
        tag + ' K1 两段各调一次')
    chk('if (KeyNum == 1 && !Att_CalibFlag)' in m, tag + ' 校准中不接受 K1')
    chk(m.index('Att_StartCalib(ATT_CAL_GYRO);') < m.index('Att_StartCalib(ATT_CAL_ACC);'),
        tag + ' 顺序为先陀螺后加速度计')
    chk('AttCalStep = 1;' in m and 'AttCalStep = 0;\t\t\t\t' in m, tag + ' 两段之间切换进度')
    chk('Att_CalibKind = ATT_CAL_NONE;' in m, tag + ' Menu_Quit 清 Kind')
    chk('"CAL-G%4d/1000"' in m and '"CAL-A%4d/1000"' in m, tag + ' 进度显示区分 G/A')
    chk('"K1:CAL-G K2:Ang"' in m and '"K1:CAL-A K2:Ang"' in m, tag + ' 角度页提示区分 G/A')
    chk('"K1:CAL-G K2:Raw"' in m and '"K1:CAL-A K2:Raw"' in m, tag + ' 原始页提示区分 G/A')
    chk('"K1:CAL K2:Ang"' not in m, tag + ' 旧的不分段提示已删')

print('===== D. 构建日志 =====')
for d in PROJECTS:
    p = os.path.join(ROOT, d, '_build_cli.log')
    tag = d[:12]
    if not os.path.isfile(p):
        chk(False, tag + ' 有构建日志')
        continue
    log = rd(p)
    m = re.search(r'(\d+) Error\(s\), (\d+) Warning\(s\)', log)
    chk(m is not None and m.group(1) == '0', tag + ' 0 Error')
    chk(m is not None and m.group(2) == '1' and 'Omega01' in log,
        tag + ' 唯一告警是历史 Omega01')
    chk(re.search(r'Program Size: Code=(\d+)', log) is not None, tag + ' 日志有尺寸')

print('===== E. 第 56 行提示宽度 =====')
for s in ['K1:CAL-G K2:Ang', 'K1:CAL-A K2:Ang', 'K1:CAL-G K2:Raw', 'K1:CAL-A K2:Raw',
          'CAL-G1000/1000', 'CAL-A1000/1000']:
    chk(len(s) <= 21, '“%s” %d 字符 ≤ 21（6x8 一屏 128px）' % (s, len(s)))

print('===== 结果：%d PASS / %d FAIL =====' % (PASS, FAIL))
sys.exit(1 if FAIL else 0)
