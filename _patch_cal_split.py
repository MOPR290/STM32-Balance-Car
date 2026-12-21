# -*- coding: utf-8 -*-
"""把姿态页的「零偏校准」拆成两个任务：先陀螺、再加速度计。

用法：python _patch_cal_split.py            # 对 06/07/07B/07C/07D/7E 六个项目打补丁
      python _patch_cal_split.py --check    # 只检查是否已打上，不改文件

补丁内容：
  1. Attitude.h：新增 ATT_CAL_NONE / ATT_CAL_GYRO / ATT_CAL_ACC，
     新增 extern Att_CalibKind，Att_StartCalib 改为带 Kind 形参。
  2. Attitude.c：新增 Att_CalibKind，校准累加按 Kind 分支，
     陀螺步只写 Att_Offset[2]（07D/7E 连 Att_OffsetYaw），加速度计步只写 Att_Offset[0]/[1]。
  3. main.c：姿态页 K1 第一次按校陀螺、第二次按校加速度计（AttCalStep 记进度），
     第 56 行提示改成 K1:CAL-G / K1:CAL-A，校准中显示 CAL-G / CAL-A 进度。
可重复运行：已打过补丁的文件会跳过。
"""
import os, re, sys

sys.stdout.reconfigure(encoding='utf-8')
ROOT = os.path.dirname(os.path.abspath(__file__))
CHECK = '--check' in sys.argv
DRY = '--dry' in sys.argv

PROJECTS = ['06-位置环防位置漂移',
            '07-角速度环输出超前校正',
            '07B-反电动势测速',
            '07C-互补滤波测速',
            '07D-陀螺仪转向环',
            '7E-无感测速']

# ---------------------------------------------------------------- 新代码文本
H_MACROS = '''/* 零偏校准采样点数：1kHz 下 1000 点 = 1 秒。两步各自采满这么多点 */
#define ATT_CAL_SAMPLES\t\t1000

/*---------------- 零偏校准分两步：陀螺 / 加速度计 ----------------
   为什么拆开：
     · 陀螺零偏与车体姿态无关，静止（不转动）随时能测；
     · 加速度计零偏要求车体摆在"物理直立"（与机械中值一致），
       摆错姿态等于把那个姿态当成中值，立起来后角度整体偏 θc 的差额。
   拆成两个任务后，可以先原地校陀螺，再把车摆好校加速度计：
   不必为了校陀螺先把车摆正，摆车时的手抖也污染不到陀螺的采样。
   两步各写各的分量，互不清零：
     ATT_CAL_GYRO 只写 Att_Offset[2]（07D/7E 连 Att_OffsetYaw 一起）；
     ATT_CAL_ACC  只写 Att_Offset[0] / Att_Offset[1]。
   所以可以单独重做其中一步（比如只改了 IMU 安装角，就只校加速度计） */
#define ATT_CAL_NONE\t0\t\t/* 没在校准 */
#define ATT_CAL_GYRO\t1\t\t/* 只校陀螺零偏（07D/7E 连偏航陀螺一起） */
#define ATT_CAL_ACC\t\t2\t\t/* 只校加速度计零偏（前向、竖直两轴） */
'''

H_EXTERN = 'extern volatile uint8_t Att_CalibKind;\t\t/* 正在校哪一步：ATT_CAL_GYRO / ATT_CAL_ACC / ATT_CAL_NONE */\n'

H_PROTO = '''/* 启动零偏校准，Kind 决定校哪一路（两步互不影响，可单独重做）：
     ATT_CAL_GYRO  只校陀螺，静止约 1 秒，车体姿态随意；
     ATT_CAL_ACC   只校加速度计，须摆成物理直立后静止约 1 秒。
   非法 Kind 直接返回，不改动现场 */
void Att_StartCalib(uint8_t Kind);
'''


def c_global(yaw):
    s = 'volatile uint8_t Att_CalibKind;\t\t/* 正在校哪一步：0=没校 / ATT_CAL_GYRO / ATT_CAL_ACC */\n'
    return s


def c_start_calib(yaw):
    yaw_line = '\tAtt_CalSumYaw = 0;\n' if yaw else ''
    yaw_doc = '  *           （07D/7E 还同时校偏航陀螺 GZ，所以车身也不能有绕竖直轴的转动）\n' if yaw else ''
    return '''/**
  * 函    数：启动零偏校准（分两步：陀螺 / 加速度计）
  * 参    数：Kind  ATT_CAL_GYRO=只校陀螺；ATT_CAL_ACC=只校加速度计
  * 返 回 值：无
  * 说    明：调用后保持车体静止约 1 秒（ATT_CAL_SAMPLES / 1kHz）。
  *           陀螺一步与姿态无关，静止不转即可（校准期间继续解算，界面能看到实时角）；
  *           加速度计一步必须把车摆成"物理直立、与机械中值一致"的姿态，
  *           装进 Att_Offset[] 的是传感器自身零偏，机械中值的投影留在读数里。
''' + yaw_doc + '''  *           两步各写各的分量、互不清零，可以单独重做其中一步。
  */
void Att_StartCalib(uint8_t Kind)
{
\tif (Kind != ATT_CAL_GYRO && Kind != ATT_CAL_ACC)\t{return;}\t/*非法参数：保持现场不动*/

\tAtt_CalSum[0] = 0;
\tAtt_CalSum[1] = 0;
\tAtt_CalSum[2] = 0;
''' + yaw_line + '''\tAtt_CalCnt = 0;
\tAtt_CalibCnt = 0;
\tAtt_CalibKind = Kind;
\tAtt_CalibFlag = 1;
}

'''


def c_calib_block(kind):
    """kind: 'old'（06/07B 旧公式）、'ctr'（07/07C 机械中值投影）、'yaw'（07D/7E + GZ）"""
    if kind == 'old':
        acc_body = '''\t\t\t/*第二步：加速度计零偏。须把车摆成物理直立（与机械中值一致）后静止*/
\t\t\tAtt_CalSum[0] += Acc[ATT_ACC_FWD_AXIS];
\t\t\tAtt_CalSum[1] += (int32_t)Acc[ATT_ACC_UP_AXIS] - ATT_ACC_1G_LSB;
'''
    else:
        acc_body = '''\t\t\t/*第二步：加速度计零偏。只累加"实测 − 该姿态理论值"，得到传感器自身的零偏；
\t\t\t  机械中值的投影（AY=1g·sinθc、AZ=1g·cosθc）留在读数里，由控制层减掉*/
\t\t\tAtt_CalSum[0] += (int32_t)Acc[ATT_ACC_FWD_AXIS] - ATT_ACC_FWD_AT_CTR;
\t\t\tAtt_CalSum[1] += (int32_t)Acc[ATT_ACC_UP_AXIS]  - ATT_ACC_UP_AT_CTR;
'''
    yaw_acc = '\t\t\tAtt_CalSumYaw  += Gyro[ATT_GYRO_YAW_AXIS];\t\t//偏航陀螺零偏，要求车体静止不转\n' if kind == 'yaw' else ''
    yaw_store = '\t\t\t\tAtt_OffsetYaw = (int16_t)(Att_CalSumYaw  / ATT_CAL_SAMPLES);\n' if kind == 'yaw' else ''
    yaw_clear = '\t\t\tAtt_CalSumYaw = 0;\n' if kind == 'yaw' else ''
    return '''\t/*---------------- ① 零偏校准累加（分两步：陀螺 / 加速度计） ----------------*/
\t/*校准期间仍继续解算（界面能看到实时角），只是零偏还没更新；
\t  校准完成后 Att_GyroInited 清零，下一拍用加速度计角重新锚定，
\t  避免用旧零偏积分出来的角度残留。
\t  两步只累加、只写自己那一路偏移，互不影响*/
\tif (Att_CalibFlag)
\t{
\t\tif (Att_CalibKind == ATT_CAL_GYRO)
\t\t{
\t\t\t/*第一步：陀螺零偏。静止不转即可，与车体姿态无关*/
\t\t\tAtt_CalSum[2] += Gyro[ATT_GYRO_AXIS];
''' + yaw_acc + '''\t\t}
\t\telse
\t\t{
''' + acc_body + '''\t\t}
\t\tAtt_CalCnt ++;
\t\tAtt_CalibCnt = Att_CalCnt;

\t\tif (Att_CalCnt >= ATT_CAL_SAMPLES)
\t\t{
\t\t\tif (Att_CalibKind == ATT_CAL_GYRO)
\t\t\t{
\t\t\t\tAtt_Offset[2] = (int16_t)(Att_CalSum[2] / ATT_CAL_SAMPLES);
''' + yaw_store + '''\t\t\t}
\t\t\telse
\t\t\t{
\t\t\t\tAtt_Offset[0] = (int16_t)(Att_CalSum[0] / ATT_CAL_SAMPLES);
\t\t\t\tAtt_Offset[1] = (int16_t)(Att_CalSum[1] / ATT_CAL_SAMPLES);
\t\t\t}

\t\t\tAtt_CalSum[0] = 0;
\t\t\tAtt_CalSum[1] = 0;
\t\t\tAtt_CalSum[2] = 0;
''' + yaw_clear + '''\t\t\tAtt_CalCnt = 0;
\t\t\tAtt_CalibCnt = 0;
\t\t\tAtt_CalibFlag = 0;
\t\t\tAtt_CalibKind = ATT_CAL_NONE;
\t\t\tAtt_GyroInited = 0;
\t\t}
\t}
'''

MAIN_STEP_DEF = 'uint8_t AttCalStep = 0;\t\t\t\t\t\t//姿态页校准进度：0=下一次按K1校陀螺，1=下一次按K1校加速度计\n'

MAIN_K1 = '''\t\t\t\t/*两段校准：第一次按 K1 只校陀螺（与姿态无关，静止不转即可），
\t\t\t\t  第二次按 K1 只校加速度计（须把车摆成物理直立）。
\t\t\t\t  校准进行中不接受 K1，避免半路把采样重来；要中止按 K4 返回主界面*/
\t\t\t\tif (KeyNum == 1 && !Att_CalibFlag)
\t\t\t\t{
\t\t\t\t\tif (AttCalStep == 0)
\t\t\t\t\t{
\t\t\t\t\t\tAtt_StartCalib(ATT_CAL_GYRO);
\t\t\t\t\t\tAttCalStep = 1;\t\t\t\t//下一次 K1 做加速度计
\t\t\t\t\t}
\t\t\t\t\telse
\t\t\t\t\t{
\t\t\t\t\t\tAtt_StartCalib(ATT_CAL_ACC);
\t\t\t\t\t\tAttCalStep = 0;\t\t\t\t//两步都做完了，下次重新从陀螺开始
\t\t\t\t\t}
\t\t\t\t}
'''

MAIN_DISPLAY = '''\t\t\tif (Att_CalibFlag && Att_CalibKind == ATT_CAL_GYRO)
\t\t\t{
\t\t\t\tOLED_Printf(0, 56, OLED_6X8, "CAL-G%4d/1000", Att_CalibCnt);
\t\t\t}
\t\t\telse if (Att_CalibFlag)
\t\t\t{
\t\t\t\tOLED_Printf(0, 56, OLED_6X8, "CAL-A%4d/1000", Att_CalibCnt);
\t\t\t}
\t\t\telse if (AttRawView)
\t\t\t{
\t\t\t\tOLED_Printf(0, 56, OLED_6X8, (AttCalStep == 0) ? "K1:CAL-G K2:Ang" : "K1:CAL-A K2:Ang");
\t\t\t}
\t\t\telse
\t\t\t{
\t\t\t\tOLED_Printf(0, 56, OLED_6X8, (AttCalStep == 0) ? "K1:CAL-G K2:Raw" : "K1:CAL-A K2:Raw");
\t\t\t}
'''

MAIN_ENTER = '''\t/*姿态界面：两段校准的进度从"先陀螺"重新开始，避免上次退出时停在第二段*/
\tif (State == MENU_ATT)
\t{
\t\tAttCalStep = 0;
\t}

'''

MAIN_QUIT = '\tAtt_CalibKind = ATT_CAL_NONE;\t\t//中止时把"正在校哪一步"一起清掉\n'


def rd(path):
    with open(path, encoding='utf-8', newline='') as f:
        return f.read()


def wr(path, text):
    if DRY:
        print('    (dry) %s -> %d 字符' % (os.path.basename(path), len(text)))
        return
    with open(path, 'w', encoding='utf-8', newline='') as f:
        f.write(text)


def sub1(text, pattern, repl, what, path, flags=0):
    new, n = re.subn(pattern, repl, text, count=1, flags=flags)
    if n != 1:
        raise SystemExit('FAIL %s: %s 没匹配到（n=%d）' % (path, what, n))
    return new


def patch_attitude_h(path):
    c = rd(path)
    if 'ATT_CAL_GYRO' in c:
        return 'skip(h)'
    c = sub1(c, r'/\* 零偏校准采样点数：[^\n]*\n#define ATT_CAL_SAMPLES\t\t1000\n',
             H_MACROS, 'ATT_CAL_SAMPLES 段', path)
    c = sub1(c, r'extern volatile uint8_t Att_CalibFlag;[^\n]*\n',
             lambda m: m.group(0) + H_EXTERN, 'CalibFlag extern', path)
    c = sub1(c, r'/\* 启动零偏校准：[^\n]*\n(?:\s{3}[^\n]*\n)*?void Att_StartCalib\(void\);\n',
             H_PROTO, 'Att_StartCalib 原型', path)
    wr(path, c)
    return 'attitude.h'


def patch_attitude_c(path):
    c = rd(path)
    if 'ATT_CAL_GYRO' in c:
        return 'skip(c)'
    if 'Att_CalSumYaw' in c:
        kind = 'yaw'
    elif 'ATT_ACC_FWD_AT_CTR' in c:
        kind = 'ctr'
    else:
        kind = 'old'

    c = sub1(c, r'volatile uint16_t Att_CalibCnt;[^\n]*\n',
             lambda m: m.group(0) + c_global(kind == 'yaw'), 'CalibCnt 定义', path)
    c = sub1(c, r'\tAtt_CalibFlag = 0;\n\tAtt_CalibCnt = 0;\n',
             '\tAtt_CalibFlag = 0;\n\tAtt_CalibKind = ATT_CAL_NONE;\n\tAtt_CalibCnt = 0;\n',
             'Att_Init 清零', path)

    # 整段 Att_StartCalib（含文档注释）换掉：从注释头到 Att_Update 的注释头之间
    m = re.search(r'/\*\*\n[^\n]*启动零偏校准', c)
    if m is None:
        raise SystemExit('FAIL %s: 找不到 Att_StartCalib 段' % path)
    i = m.start()
    m2 = c.find('void Att_Update(', i)
    if m2 < 0:
        raise SystemExit('FAIL %s: 找不到 Att_Update 段' % path)
    j = c.rfind('/**', i, m2)
    if j < 0:
        raise SystemExit('FAIL %s: 找不到 Att_Update 注释' % path)
    c = c[:i] + c_start_calib(kind == 'yaw') + c[j:]

    # ① 零偏校准累加整段
    m1 = '\t/*---------------- ① 零偏校准累加 ----------------*/'
    m2 = '\t/*---------------- ② 减零偏、乘符号 ----------------*/'
    i = c.find(m1)
    j = c.find(m2)
    if i < 0 or j < 0 or j < i:
        raise SystemExit('FAIL %s: 找不到校准累加段' % path)
    c = c[:i] + c_calib_block(kind) + '\n' + c[j:]
    wr(path, c)
    return 'attitude.c(%s)' % kind


def patch_main_c(path):
    c = rd(path)
    if 'AttCalStep' in c:
        return 'skip(main)'
    c = sub1(c, r'uint8_t AttRawView = 1;[^\n]*\n',
             lambda m: MAIN_STEP_DEF + m.group(0), 'AttRawView 定义', path)
    # Menu_Enter：插在「直立界面」注释之前
    c = sub1(c, r'(\t/\*直立界面：进页面先停机)', MAIN_ENTER + r'\1', 'Menu_Enter 锚点', path)
    c = sub1(c, r'\tAtt_CalibFlag = 0;[^\n]*\n',
             lambda m: m.group(0) + MAIN_QUIT, 'Menu_Quit 中止', path)
    c = sub1(c, r'\t{4}if \(KeyNum == 1\)\t\t//K1：[^\n]*\n\t{4}\{\n\t{5}Att_StartCalib\(\);\n\t{4}\}\n',
             MAIN_K1, 'MENU_ATT K1 分支', path)
    disp = ('\t\t\tif (Att_CalibFlag)\n\t\t\t{\n'
            '\t\t\t\tOLED_Printf(0, 56, OLED_6X8, "CAL %4d/1000", Att_CalibCnt);\n\t\t\t}\n'
            '\t\t\telse if (AttRawView)\n\t\t\t{\n'
            '\t\t\t\tOLED_Printf(0, 56, OLED_6X8, "K1:CAL K2:Ang");\n\t\t\t}\n'
            '\t\t\telse\n\t\t\t{\n'
            '\t\t\t\tOLED_Printf(0, 56, OLED_6X8, "K1:CAL K2:Raw");\n\t\t\t}\n')
    c = sub1(c, re.escape(disp), MAIN_DISPLAY, '第56行提示', path)
    wr(path, c)
    return 'main.c'


def main():
    bad = 0
    for p in PROJECTS:
        d = os.path.join(ROOT, p)
        if not os.path.isdir(d):
            print('MISS %s' % p); bad += 1; continue
        hp = os.path.join(d, 'Hardware', 'Attitude.h')
        cp = os.path.join(d, 'Hardware', 'Attitude.c')
        mp = os.path.join(d, 'User', 'main.c')
        r = []
        if CHECK:
            ok = all('ATT_CAL_GYRO' in rd(x) for x in (hp, cp))
            ok = ok and 'AttCalStep' in rd(mp)
            r.append('OK' if ok else 'NOT PATCHED')
        else:
            r.append(patch_attitude_h(hp))
            r.append(patch_attitude_c(cp))
            r.append(patch_main_c(mp))
        print('%-24s %s' % (p, ', '.join(r)))
    print('=== %d 个项目，%d 个缺失 ===' % (len(PROJECTS), bad))


main()
