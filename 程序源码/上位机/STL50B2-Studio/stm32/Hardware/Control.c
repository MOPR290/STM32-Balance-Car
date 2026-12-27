#include "stm32f10x.h"
#include "Control.h"
#include "inv_mpu.h"
#include "mpu6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "MotionUART.h"
#include <math.h>

/* Starting values only: verify polarity and retune for the actual chassis. */
float Med_Angle = 0.0f;
#define TRIAL_START_TOLERANCE 15.0f
#define TRIAL_CUTOFF_DEG 60.0f
#define IMU_MEAN_SAMPLES 3U
#define TRIAL_CONTROL_MS 10U
float Vertical_Kp = 540.0f, Vertical_Kd = 1.8f;
float Pitch, Roll, Yaw;
short gyrox, gyroy, gyroz;
int Encoder_Left, Encoder_Right;
volatile uint32_t encoder_left_total, encoder_right_total;
int PWM_MAX = 3600, PWM_MIN = -3600;
int MOTO1, MOTO2;
volatile uint32_t imu_samples;
volatile uint32_t imu_poll_ticks, imu_read_errors, imu_not_ready;
volatile uint8_t imu_raw_mode;
static float raw_pitch, raw_roll, raw_yaw;
static uint16_t last_fusion_us;
static uint16_t last_read_us;
volatile uint32_t imu_window_resets, imu_poll_overruns;
static uint8_t raw_imu_ready;
static int16_t imu_window[IMU_MEAN_SAMPLES][6];
static uint8_t imu_slot, imu_count;
static uint32_t imu_last_sample_ms, trial_control_ms;
static float yaw_bias;
/* Bench test: forward wheel rotation must produce positive counts. */
#define LEFT_ENCODER_SIGN (-1)
#define RIGHT_ENCODER_SIGN 1

static uint8_t RawAttitude(float *pitch, float *roll, float *yaw)
{
    uint8_t data[15];
    if (MPU_Read_Len(MPU_ADDR, MPU_INT_STA_REG, sizeof(data), data)) return 1;
    if (!(data[0] & 1U)) return 2;
    int16_t ax = (int16_t)((data[1] << 8) | data[2]);
    int16_t ay = (int16_t)((data[3] << 8) | data[4]);
    int16_t az = (int16_t)((data[5] << 8) | data[6]);
    gyrox = (int16_t)((data[9] << 8) | data[10]);
    gyroy = (int16_t)((data[11] << 8) | data[12]);
    gyroz = (int16_t)((data[13] << 8) | data[14]);

    /* A floating bus can return all ones including the data-ready bit. */
    if ((ax == 0 && ay == 0 && az == 0) || (ax == -1 && ay == -1 && az == -1)) return 1;
    uint32_t now = MotionUART_Millis();
    uint16_t tick_us = (uint16_t)TIM4->CNT;
    uint16_t gap_us = (uint16_t)(tick_us - last_read_us);
    last_read_us = tick_us;
    if (imu_count && (now - imu_last_sample_ms > 2U || gap_us > 1500U || gap_us < 500U)) {
        ++imu_window_resets;
        imu_count = imu_slot = 0;
    }
    imu_last_sample_ms = now;
    const int16_t sample[6] = {ax, ay, az, gyrox, gyroy, gyroz};
    for (uint8_t axis = 0; axis < 6U; ++axis) imu_window[imu_slot][axis] = sample[axis];
    imu_slot = (imu_slot + 1U) % IMU_MEAN_SAMPLES;
    if (imu_count < IMU_MEAN_SAMPLES) ++imu_count;
    if (imu_count < IMU_MEAN_SAMPLES) return 2;

    float mean[6];
    for (uint8_t axis = 0; axis < 6U; ++axis) {
        int32_t sum = 0;
        for (uint8_t slot = 0; slot < IMU_MEAN_SAMPLES; ++slot) sum += imu_window[slot][axis];
        mean[axis] = (float)sum / IMU_MEAN_SAMPLES;
    }
    float accel_x = mean[0], accel_y = mean[1], accel_z = mean[2];
    float gyro_x = mean[3], gyro_y = mean[4], gyro_z = mean[5];
    gyrox = (int16_t)gyro_x;
    gyroy = (int16_t)gyro_y;
    gyroz = (int16_t)gyro_z;
    /* TIM4 counts microseconds. Unsigned subtraction also covers its 16-bit wrap. */
    uint16_t elapsed_us = (uint16_t)(tick_us - last_fusion_us);
    last_fusion_us = tick_us;
    float dt = raw_imu_ready ? elapsed_us * 0.000001f : 0.0f;
    if (dt > 0.040f) {
        dt = 0.0f;
        raw_imu_ready = 0;
    }

    float accel_roll = atan2f(accel_y, accel_z) * 57.29578f;
    float accel_pitch = atan2f(-accel_x,
        sqrtf(accel_y * accel_y + accel_z * accel_z)) * 57.29578f;
    if (!raw_imu_ready) {
        raw_roll = accel_roll;
        raw_pitch = accel_pitch;
        raw_yaw = 0.0f;
        raw_imu_ready = 1;
    }

    /* At 1 kHz this gives the original 0.98 gyro weight. Wrap the roll
       innovation so alternating +179/-179 degree readings stay inverted. */
    float gain = dt / (0.049f + dt);
    float predicted_roll = raw_roll + gyro_x / 16.4f * dt;
    float roll_error = accel_roll - predicted_roll;
    if (roll_error > 180.0f) roll_error -= 360.0f;
    if (roll_error < -180.0f) roll_error += 360.0f;
    raw_roll = predicted_roll + gain * roll_error;
    if (raw_roll > 180.0f) raw_roll -= 360.0f;
    if (raw_roll < -180.0f) raw_roll += 360.0f;
    raw_pitch += gyro_y / 16.4f * dt;
    raw_pitch += gain * (accel_pitch - raw_pitch);
    gyro_z -= yaw_bias;
    raw_yaw += gyro_z / 16.4f * dt;
    *pitch = raw_pitch;
    *roll = raw_roll;
    *yaw = raw_yaw;
    return 0;
}

/* One balancing run per power cycle after a sustained upright interval. */

volatile uint32_t upright_trial_result;
typedef struct {
    uint16_t elapsed_ms;
    int16_t pitch_error_cdeg, gyro_dps, pwm, left_delta, right_delta;
} TrialFrame;
static struct {
    uint32_t magic, count, result;
    TrialFrame frames[82];
} trial_log;
#define TRIAL_LOG_ADDRESS 0x0800F800U
#define TRIAL_LOG_MAGIC 0x554C4F47U
_Static_assert(sizeof(trial_log) <= 1024, "Trial log exceeds its flash page");
static uint8_t trial_log_attempted;

volatile uint32_t upright_trial_log_status;

volatile uint32_t upright_trial_samples;
volatile int32_t upright_trial_peak_pwm;
volatile float upright_trial_peak_error;
static volatile uint32_t trial_started_at, trial_sample_at;
static void UprightTrialStop(uint32_t result);
#define TILT_LOCK_MAGIC 0xB17EU
#define TRIAL_HOLD_MS 3000U
#include "LC.h"
#define LC_SPEED_MM_S 130.0f
#define LC_TURN_DPS 57.29578f

/* Bench defaults. Measure at the wheel, including gear ratio and quadrature. */
#define WHEEL_DIAMETER_MM 65.0f
#define COUNTS_PER_REV 1560.0f
#define MM_PER_COUNT (3.14159265f * WHEEL_DIAMETER_MM / COUNTS_PER_REV)
static uint8_t stable_pending, tilt_pending;
static uint32_t stable_since, tilt_since, last_attitude_at;
static LCTarget target;
static volatile LCFrame queued, reply;
static volatile uint8_t has_input, has_reply, link_error;
static volatile uint32_t input_time;
static volatile LCFrame tx;
static volatile LCFrame odom;
static volatile uint8_t has_odom;
static volatile uint8_t cursor=12;

static float yaw_bias_sum;
static uint32_t yaw_samples;

void TrialPowerInit(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    PWR->CR |= PWR_CR_DBP;
    if (RCC->CSR & RCC_CSR_PORRSTF) BKP->DR10 = 0;
    RCC->CSR |= RCC_CSR_RMVF;
    if (BKP->DR10 == TILT_LOCK_MAGIC) {
        upright_trial_result = 4;
        trial_log_attempted = 1; /* Keep the previous run's log after reset. */
    }
}

/* UART2 is now dedicated to LC frames from ESP32 A. */
void USART2_IRQHandler(void)
{
    static LCParser parser;
    static uint32_t last;
    uint32_t sr=USART2->SR;
    if ((sr & USART_SR_TXE) && (USART2->CR1 & USART_CR1_TXEIE)) {
        if (cursor<12) USART2->DR=tx.bytes[cursor++];
        if (cursor==12) USART2->CR1 &= ~USART_CR1_TXEIE;
    }
    if (!(sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))) return;
    uint8_t b=(uint8_t)USART2->DR;
    uint32_t now=MotionUART_Millis();
    if (now-last>20u) parser.used=0;
    last=now;
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        parser.used=0; link_error=1; has_input=0;
        return;
    }
    LCFrame f;
    if (LC_Feed(&parser,b,&f)) {
        /* Do not overwrite a stop with queued movement. */
        if (!has_input || (!f.bytes[7] && !f.bytes[8])) {
            queued=f; input_time=now; has_input=1;
        }
    }
}

static void ProcessRequest(void)
{
    LCFrame f;
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    uint8_t pending=has_input, fault=link_error;
    uint32_t received=input_time;
    f=queued; has_input=link_error=0;
    __set_PRIMASK(mask);
    uint32_t now=MotionUART_Millis();
    int ready=upright_trial_result==1 && !tilt_pending && !fault;
    int clear=TrialDistanceClear();
    LC_Guard(&target,now,ready,clear);
    if (pending && LC_Accept(&target,&f,now,received,ready,clear)) {
        static uint32_t prev_ms,prev_l,prev_r;
        uint32_t dt=now-prev_ms, l=encoder_left_total, r=encoder_right_total;
        has_odom=0;
        if (prev_ms && dt>=30 && dt<=220) {
            float dist=0.5f*((int32_t)(l-prev_l)+(int32_t)(r-prev_r))*MM_PER_COUNT;
            odom=LC_Odom(f,dist*1000.0f/dt,(gyroz-yaw_bias)/16.4f/LC_TURN_DPS,Pitch-Med_Angle);
            has_odom=1;
        }
        prev_l=l; prev_r=r; prev_ms=now;
        reply=f; has_reply=1;
    }
}

static void UpdateAttitudeGate(uint32_t now, float pitch, float roll)
{
    float tilt = fmaxf(fabsf(pitch), fabsf(roll));
    if (upright_trial_result == 0) {
        if (now - last_attitude_at > 5U || tilt > TRIAL_START_TOLERANCE) {
            stable_pending = 0;
            yaw_bias_sum = 0;
            yaw_samples = 0;
        }
        last_attitude_at = now;
        if (tilt > TRIAL_START_TOLERANCE || !imu_raw_mode) return;
        if (!stable_pending) {
            stable_pending = 1;
            stable_since = now;
        }
        yaw_bias_sum += gyroz;
        ++yaw_samples;
        if (now - stable_since >= TRIAL_HOLD_MS) {
            /* Sustained rotation is not a gyro offset. */
            float bias = yaw_bias_sum / yaw_samples;
            yaw_bias = fabsf(bias) <= 5.0f * 16.4f ? bias : 0.0f;
            trial_started_at = trial_sample_at = now;
            upright_trial_result = 1;
        }
    } else if (upright_trial_result == 1) {
        if (tilt <= TRIAL_CUTOFF_DEG) {
            tilt_pending = 0;
        } else if (!tilt_pending) {
            Load(0, 0);
            MOTO1 = MOTO2 = 0;
            tilt_since = now;
            tilt_pending = 1;
            LC_Stop(&target);
        } else if (now - tilt_since > TRIAL_HOLD_MS) {
            UprightTrialStop(4);
        }
    }
}

static float ClampMagnitude(float value, float limit)
{
    return fmaxf(-limit, fminf(limit, value));
}

/* Positive pitch means forward lean. Positive Z yaw is a left turn. */
static void MotionCorrection(uint32_t now, uint32_t interval_ms, float *lean, int *turn)
{
    LC_Guard(&target,now,upright_trial_result==1 && !tilt_pending,TrialDistanceClear());
    if (!target.synced || (!target.speed && !target.turn)) return;
    const float speed=0.5f*(Encoder_Left+Encoder_Right)*MM_PER_COUNT*(1000.0f/interval_ms);
    const float yaw_rate=(gyroz-yaw_bias)/16.4f;
    const float v=target.speed*(LC_SPEED_MM_S/100.0f);
    const float w=-target.turn*(LC_TURN_DPS/100.0f);
    *lean=ClampMagnitude(0.018f*(v-speed),3.0f);
    *turn=(int)ClampMagnitude(5.0f*(w-yaw_rate),1250.0f);
}

static void UprightTrialStop(uint32_t result)
{
    Motor_Disable();
    upright_trial_result = result;
    if (result == 4) BKP->DR10 = TILT_LOCK_MAGIC;
    MOTO1 = MOTO2 = 0;

    LC_Stop(&target);
}

/* Erase and program after STBY is off. Write the marker last. */
void UprightTrialSave(void)
{
    uint32_t result = upright_trial_result;
    if (result < 2 || trial_log_attempted) return;
    trial_log_attempted = 1;
    const uint32_t capacity = sizeof(trial_log.frames) / sizeof(TrialFrame);
    uint32_t captured = upright_trial_samples;
    trial_log.count = captured < capacity ? captured : capacity;
    if (captured > capacity) {
        TrialFrame sorted[sizeof(trial_log.frames) / sizeof(TrialFrame)];
        for (uint32_t i = 0; i < capacity; ++i)
            sorted[i] = trial_log.frames[(captured + i) % capacity];
        __builtin_memcpy(trial_log.frames, sorted, sizeof(sorted));
    }
    trial_log.result = result;
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    FLASH_Status status = FLASH_ErasePage(TRIAL_LOG_ADDRESS);
    uint16_t *payload = (uint16_t *)(void *)&trial_log;
    uint32_t bytes = 12U + trial_log.count * sizeof(TrialFrame);
    for (uint32_t offset = 4; status == FLASH_COMPLETE && offset < bytes; offset += 2) {
        uint16_t value;
        __builtin_memcpy(&value, (uint8_t *)payload + offset, sizeof(value));
        status = FLASH_ProgramHalfWord(TRIAL_LOG_ADDRESS + offset, value);
    }
    if (status == FLASH_COMPLETE)
        status = FLASH_ProgramWord(TRIAL_LOG_ADDRESS, TRIAL_LOG_MAGIC);
    FLASH_Lock();
    upright_trial_log_status = status;
}

/* Send one byte per available slot. Never block the balance interrupt. */
void UprightTrialExportPoll(void)
{
    if (cursor==12 && (has_reply || has_odom)) {
        uint32_t mask=__get_PRIMASK();
        __disable_irq();
        if (has_reply) { tx=reply; has_reply=0; }
        else { tx=odom; has_odom=0; }
        cursor=0;
        USART2->CR1 |= USART_CR1_TXEIE;
        __set_PRIMASK(mask);
    }
}

void UprightTrialTick(uint32_t now)
{
    if (upright_trial_result != 1) return;

    if (now - trial_sample_at >= 40U) UprightTrialStop(3);
}

static void UprightTrialSample(uint32_t now, uint32_t interval_ms)
{
    if (upright_trial_result != 1) return;
    float error = Pitch - Med_Angle;
    float lean = 0;
    int turn = 0;
    if (!tilt_pending) MotionCorrection(now, interval_ms, &lean, &turn);
    int balance = tilt_pending ? 0 : Vertical(Med_Angle + lean, Pitch, gyroy);
    /* Reserve torque for balance first. Turning must not shift the common PWM. */
    if (balance > PWM_MAX) balance = PWM_MAX;
    if (balance < PWM_MIN) balance = PWM_MIN;
    int headroom = PWM_MAX - (balance < 0 ? -balance : balance);
    if (turn > headroom) turn = headroom;
    if (turn < -headroom) turn = -headroom;
    int left = balance - turn;
    int right = balance + turn;
    Limit(&left, &right);

    /* Leave the PWM, encoder and UART interrupts live during floating point work. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (upright_trial_result != 1) {
        __set_PRIMASK(mask);
        return;
    }
    trial_sample_at = now;
    MOTO1 = left;
    MOTO2 = right;
    Load(left, right);
    Motor_Enable();
    __set_PRIMASK(mask);

    int magnitude = (balance < 0 ? -balance : balance) + (turn < 0 ? -turn : turn);
    if (magnitude > upright_trial_peak_pwm) upright_trial_peak_pwm = magnitude;
    if (fabsf(error) > upright_trial_peak_error) upright_trial_peak_error = fabsf(error);
    const uint32_t capacity = sizeof(trial_log.frames) / sizeof(TrialFrame);
    TrialFrame *frame = &trial_log.frames[upright_trial_samples++ % capacity];
    frame->elapsed_ms = (uint16_t)(now - trial_started_at);
    frame->pitch_error_cdeg = (int16_t)(100.0f * error);
    frame->gyro_dps = (int16_t)(gyroy / 16.4f);
    frame->pwm = (int16_t)left;
    frame->left_delta = (int16_t)Encoder_Left;
    frame->right_delta = (int16_t)Encoder_Right;
}

static void Control_Sample(void)
{
    uint8_t status = RawAttitude(&Pitch, &Roll, &Yaw);
    if (status == 2) {
        ++imu_not_ready;
        return;
    }
    if (status != 0 || !isfinite(Pitch) || !isfinite(Roll) || !isfinite(Yaw)) {
        ++imu_read_errors;
        imu_slot = imu_count = raw_imu_ready = 0;
        stable_pending = 0;
        yaw_samples = 0;
        yaw_bias_sum = 0;
        if (upright_trial_result == 1) UprightTrialStop(3);
        Motor_Disable();
        return;
    }
    ++imu_samples;
    uint32_t now = MotionUART_Millis();
    UpdateAttitudeGate(now, Pitch - Med_Angle, Roll);
    uint32_t interval_ms = now - trial_control_ms;
    if (interval_ms < TRIAL_CONTROL_MS) return;
    trial_control_ms = now;
    Encoder_Left = LEFT_ENCODER_SIGN * Read_Speed(3);
    Encoder_Right = RIGHT_ENCODER_SIGN * Read_Speed(2);
    encoder_left_total += Encoder_Left;
    encoder_right_total += Encoder_Right;
    ProcessRequest();
    /* A USART interrupt may have timestamped the request after the IMU sample. */
    UprightTrialSample(MotionUART_Millis(), interval_ms);
}

void EXTI1_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line1) == RESET) return;
    EXTI_ClearITPendingBit(EXTI_Line1);
    Control_Sample();
}

void TIM3_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) == RESET) return;
    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    ++imu_poll_ticks;
    Control_Sample();
    if (TIM3->SR & TIM_SR_UIF) ++imu_poll_overruns;
}

void Control_StartPolling(void)
{
    SysTick->LOAD = 0xFFFFFFU;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    TIM_TimeBaseInitTypeDef timer;
    NVIC_InitTypeDef irq;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = 7199;
    timer.TIM_Period = 9; /* 1 kHz MPU polling at 72 MHz. */
    TIM_TimeBaseInit(TIM3, &timer);
    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
    irq.NVIC_IRQChannel = TIM3_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 2;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
    TIM_Cmd(TIM3, ENABLE);
}

int Vertical(float med, float angle, float gyro)
{
    return (int)(Vertical_Kp * (angle - med) + Vertical_Kd * gyro);
}
