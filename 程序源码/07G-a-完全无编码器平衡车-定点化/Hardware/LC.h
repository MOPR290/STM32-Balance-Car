#ifndef __LC_H
#define __LC_H

#include <stdint.h>

/*LC 二进制协议：雷达侧 ESP32（A 板）UART2 → STM32 USART1（PA9/PA10），9600 8N1
  帧长 12 字节：
    [0..1]   'L' 'C'
    [2]      kind：1=CMD(速度/转向指令) 2=FORWARDED 3=STM_REPLY 4=TIMEOUT 5=ODOM
    [3..6]   seq，小端 uint32
    [7]      speed，int8，±100
    [8]      turn， int8，±100（右转为正）
    [9]      0
    [10..11] CRC-16/CCITT-FALSE（init 0xFFFF，poly 0x1021），覆盖前 10 字节，小端
  STM32 只消费 kind=1（CMD）和 kind=4（TIMEOUT），并回 kind=3（STM_REPLY）原样回执
  协议定义与上位机/ESP32 固件的 link.h 完全一致，改一处必须三处同改*/
#define LC_FRAME_LEN		12
#define LC_KIND_CMD			1
#define LC_KIND_REPLY		3
#define LC_KIND_TIMEOUT		4

/*满量程映射：与上位机 duplex.py 的 MAX_V=0.130m/s、MAX_W=1.0rad/s 一致
  速度：±100 → ±0.13m/s；轮径 65mm，1rpm = π×65/60 ≈ 3.403mm/s
        → 0.13/0.003403 ≈ 38rpm
  转向：±100 → ±1.0rad/s = ±57.3°/s，单位 0.1°/s → 573*/
#define LC_SPD_FULL_RPM		38
#define LC_YAW_FULL_DEG10	573

/*无有效 CMD 超过该时间（ms）判定链路失效，主循环把目标回零*/
#define LC_ACTIVE_MS		500

void LC_Init(void);

/*USART1 接收中断里逐字节调用；返回 1=该字节已被 LC 状态机消费，
  0=不是 LC 帧，交回原 ASCII 状态机*/
uint8_t LC_FeedByte(uint8_t ch);

/*主循环查询是否有新的有效 CMD；返回 1=取到并已清标志*/
uint8_t LC_TakeCmd(int8_t *Speed, int8_t *Turn, uint32_t *Seq);

/*登记一帧类型 3 回执（原样回 seq/speed/turn），由 LC_Service 负责发出*/
void LC_SendReply(uint32_t Seq, int8_t Speed, int8_t Turn);

/*主循环每圈调用：把待发回执拼帧交给串口，上一帧没发完就下一圈再试*/
void LC_Service(void);

/*1=最近 LC_ACTIVE_MS 内收到过有效 CMD（示波帧让路用）*/
uint8_t LC_IsActive(void);

/*1ms 节拍：活跃计时递减，在 TIM1 中断里调用*/
void LC_Tick(void);

#endif
