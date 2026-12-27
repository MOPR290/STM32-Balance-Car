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
  kind=6（TELEM）是 STM32→上位机的实测遥测帧，12 字节与上面同长但载荷不同：
    [2]      6
    [3..4]   int16 实测车速，单位 0.1rpm，小端（含 IMU 切向修正，右轮平均值）
    [5..6]   int16 实测偏航角速度，单位 0.1°/s，小端（右转为正）
    [7..8]   int16 实测俯仰角，单位 0.01°，小端（前倾为正）
    [9]      flags：bit0=BalEn 使能，bit1=BalFall 倒地停机
    [10..11] CRC-16/CCITT-FALSE（覆盖前 10 字节），小端
  协议定义与上位机/ESP32 固件的 link.h 完全一致，改一处必须三处同改*/
#define LC_FRAME_LEN		12
#define LC_KIND_CMD			1
#define LC_KIND_REPLY		3
#define LC_KIND_TIMEOUT		4
#define LC_KIND_TELEM		6
#define LC_TELEM_MS			100	/*遥测帧周期，10Hz；9600 下 12 字节占 12.5ms，与回执共享串口*/

/*满量程映射：与上位机 duplex.py 的 MAX_V=1.3614m/s（400rpm）、MAX_W=1.0rad/s 一致
  速度：±100 → ±400rpm；轮径 65mm，1rpm = π×65/60 ≈ 3.403mm/s
        → 400 × 0.003403 ≈ 1.361m/s（上位机点动前进/后退发轴值 ±25 → ±100rpm）
  转向：±100 → ±1.0rad/s = ±57.3°/s，单位 0.1°/s → 573*/
#define LC_SPD_FULL_RPM		400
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

/*主循环每圈调用（仅在直立页使能且 LC 活跃时）：按 LC_TELEM_MS 节流发送 kind=6 遥测帧
  参数：实测车速 0.1rpm、偏航 0.1°/s、俯仰 0.01°、flags（bit0=BalEn，bit1=BalFall）*/
void LC_SendTelemetry(int16_t SpdX10, int16_t YawX10, int16_t PitchX10, uint8_t Flags);

/*链路计数（OLED 显示用）：收到的有效 CMD 帧数 / 已发出的类型 3 回执数*/
uint16_t LC_GetRxCount(void);
uint16_t LC_GetTxCount(void);

/*1ms 节拍：活跃计时递减，在 TIM1 中断里调用*/
void LC_Tick(void);

#endif
