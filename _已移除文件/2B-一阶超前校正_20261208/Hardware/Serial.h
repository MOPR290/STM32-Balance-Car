#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>

/*串口配置：蓝牙模块（USART1，PA9/PA10），8N1，9600
  9600/10 = 960字节/s。上行一帧"[plot,-900,-1200]\r\n"最长19字节，线上约19.8ms，
  所以发送节拍取30ms（33Hz，占用约66%），留10ms余量*/
#define SER_BAUD		9600
#define SER_TX_LEN		64			//单帧文本缓冲，最长一帧约20字节，留足余量
#define SER_RX_PKT_LEN	40			//一包的缓冲，"joystick,-100,-100,100,100"共28字符
#define JOY_DEADZONE	5			//摇杆回中死区（±5%），松手不爬行；想完全照搬参考工程就改成0

/*收到的数据包（已去掉方括号），以及"有一包待处理"的标志，与BlueSerial一致
  包格式：[标签,数据1,数据2,...]  例如 [joystick,0,-100,0,0]、[key,UP,PRESS]*/
extern char Serial_RxPacket[];
extern volatile uint8_t Serial_RxFlag;

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);

/*上行示波帧：效仿倒立摆/BlueSerial的格式，方括号包起来、逗号分隔、标签打头
  形如 "[plot,300,-800]\r\n"，两列都是int16定点数：速度(rpm)、电流(mA)
  9600下不放大数：%f六位小数会撑到40多字节，这里用%d整数最省带宽
  由TXE中断逐字节发送（不用DMA，DMA1整块留给ADC电流采样），
  上一帧没发完就丢本帧，不阻塞中断
  返回1=本帧已启动发送，0=上一帧还没发完、本帧被丢弃
  参数顺序按用户要求：先速度、后电流*/
uint8_t Serial_SendScope(int16_t Speed, int16_t Current);

/*解析摇杆包 [joystick,LH,LV,RH,RV]，只取LV（前后）映射成目标转速
  摇杆值±100线性映射到±MAX_SPEED_RPM，返回1表示收到并已写入*SpdRef
  其它标签（key/slider等）一律忽略，返回0*/
uint8_t Serial_GetJoystick(int16_t *SpdRef);

uint8_t Serial_GetRxFlag(void);
uint8_t Serial_GetRxData(void);

#endif
