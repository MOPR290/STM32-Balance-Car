#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>

/*串口配置：USART1（PA9/PA10），8N1，9600
  ★ 本工程（08-扫频法测角速度环相位裕度）沿用车上 HC-04BLE 蓝牙透传的 9600：
    模块 UART 波特率固定改不了，960B/s 上限下只能降回传速率：
    50Hz × 6 字节帧 = 300B/s（31%），每 10 帧 60B 突发（BLE 约 15 通知/s）。
    串口只留扫频协议、回执与二进制数据流；示波文本帧/摇杆/调参/裸数字指令全部删除。*/
#define SER_BAUD		9600
#define SER_RX_PKT_LEN	40			//一个方括号包的缓冲，最长一包约 34 字符

/*收到的方括号包内容（已去掉方括号，含逗号），以及"有一包待处理"的标志*/
extern char Serial_RxPacket[];
extern volatile uint8_t Serial_RxFlag;

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendString(char *String);
void Serial_Printf(char *format, ...);

/*发送二进制数据（扫频数据流用）：把 Data[0..Len-1] 拷进 1024 字节发送环后
  打开 TXE 中断，由 USART1 中断逐字节搬出，非阻塞；环空位不足返回 0，
  调用方（Sweep.c 1ms 中断）丢帧并计数。文本发送前 Serial_SendByte 会先等环清空*/
uint8_t Serial_SendBinary(const uint8_t *Data, uint8_t Len);

/*解析扫频指令包（只认 sweep 标签）：
    [sweep,F_mHz,AMP_x10,SETTLE_ms,CAP_ms]   Mode=0，四个参数已取出
    [sweep,stop]                             Mode=1（结束扫频，平滑回空闲 0°，保持控制）
    [sweep,off]                              Mode=3（紧急停机：撤电流、关电流环、短路制动）
    格式非法                                 Mode=2（包已消费）
  返回 1=消费了一个 sweep 包，0=不是 sweep 包*/
uint8_t Serial_GetSweepCmd(int32_t *FreqMHz, int32_t *AmpX10,
                           int32_t *SettleMs, int32_t *CapMs, uint8_t *Mode);

#endif
