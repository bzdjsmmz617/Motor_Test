/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "car_oled.h"
#include "car_arm.h"
#define ARM_BENCH_MODE 1 /* 1: arm only; 0: original car mode */
#include <stdio.h>
#include "tim.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAR_PWM_MAX 65
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint8_t encoder_total_raw[16] = {0};
volatile uint8_t encoder_total_ok = 0;
volatile uint8_t encoder_total_error = 0;

volatile uint8_t motor_comm_ok = 0;
volatile uint8_t motor_test_step = 0;
volatile HAL_StatusTypeDef motor_i2c_status;
volatile int32_t encoder_total[4] = {0};
volatile uint8_t encoder_read_ok = 0;
volatile uint8_t four_motor_step = 0;
volatile uint8_t four_motor_ok = 0;

volatile int32_t four_encoder_before[4] = {0};
volatile int32_t four_encoder_after[4] = {0};
volatile int32_t four_encoder_change[4] = {0};
volatile int32_t m2_encoder_change[4] = {0};
volatile uint8_t m2_test_ok = 0;
// 测试进度：0=未开始，1~4=正在测试对应电机，5=完成
volatile uint8_t motor_test_stage = 0;

// 每个电机的测试结果
// 0=未测试，1=成功，2=读取前失败
// 3=启动指令失败，4=停止指令失败，5=读取后失败
volatile uint8_t motor_test_status[4] = {0};

// 测试第 m 个电机时，四路编码器分别变化多少
volatile int32_t encoder_delta[4][4] = {0};
volatile uint32_t motor_i2c_error = 0;
// 每个电机测试结束时的四路编码器累计值
volatile int32_t encoder_snapshot[4][4] = {0};

// 1=读取成功，2=读取失败，0=未测试
volatile uint8_t encoder_snapshot_status[4] = {0};
// 最近一次读取到的16字节原始数据
volatile uint8_t encoder_last_raw[16] = {0};

// 保存每个电机测试结束后的原始数据
// 第一维：M1~M4
// 第二维：16个原始字节
volatile uint8_t encoder_raw_snapshot[4][16] = {0};
// M3测试，仍然保留四路编码器结构
volatile int32_t m3_before[4] = {0};
volatile int32_t m3_after[4] = {0};
volatile int32_t m3_delta[4] = {0};

// 记录原始16字节
volatile uint8_t m3_raw_before[16] = {0};
volatile uint8_t m3_raw_after[16] = {0};

// 1=成功，0=失败
volatile uint8_t m3_read_before_ok = 0;
volatile uint8_t m3_read_after_ok = 0;
volatile uint8_t m3_start_ok = 0;
volatile uint8_t m3_stop_ok = 0;
volatile uint8_t m3_test_done = 0;
/* 四路接口始终保留，下标0～3对应M1～M4 */
volatile int8_t speed_cmd[4] = {0, 0, 0, 0};
volatile int32_t encoder_now[4] = {0, 0, 0, 0};
volatile int32_t encoder_inc[4] = {0, 0, 0, 0};

volatile uint32_t sample_dt_ms = 0;

/* 在调试窗口修改 */
volatile uint8_t test_motor = 1;   // 1=M1，2=M2，3=M3，4=M4
volatile int8_t test_speed = 10;   // 初次只用+10或-10
volatile uint8_t test_run = 0;     // 改为1，触发一次测试

/* 状态：0=未就绪，1=等待，2=运行，3=完成，9=故障 */
volatile uint8_t test_state = 0;
volatile uint8_t test_fault = 0;
/* 软件I2C测试：四路接口全部保留 */
volatile int16_t soft_encoder[4] = {0};
volatile uint8_t soft_raw[8] = {0};

/* 0=成功；其他数值表示某一步未应答 */
volatile uint8_t soft_error = 0;
volatile uint8_t soft_stop_ok = 0;
volatile uint8_t soft_read_ok = 0;
volatile uint32_t soft_read_count = 0;
/* 保存10次采样，每次保留M1～M4 */
volatile int16_t move_samples[10][4] = {0};
volatile uint8_t move_sample_ok[10] = {0};

/* 1=启动发送成功；1=停车发送成功 */
volatile uint8_t move_start_ok = 0;
volatile uint8_t move_stop_ok = 0;

/* 0=未完成，1=已完成 */
volatile uint8_t move_done = 0;
volatile uint8_t soft_type_ok = 0;
volatile uint8_t soft_polarity_ok = 0;
/* 超声波状态：
   0=空闲，1=等待上升沿，2=等待下降沿，3=收到完整脉冲 */
static volatile uint8_t us_state = 0;
static volatile uint16_t us_rise = 0;
static volatile uint16_t us_width = 0;

static uint32_t us_start_ms = 0;
static uint32_t us_last_trigger_ms = 0;

/* 可以在调试器中查看 */
volatile uint32_t us_echo_us = 0;
volatile uint32_t us_distance_mm = 0;
volatile uint8_t us_valid = 0;
volatile uint8_t encoder_read_error = 0;
volatile uint32_t encoder_read_success = 0;
volatile uint32_t encoder_read_fail = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define MOTOR_ADDR (0x51 << 1)

// 向驱动板寄存器写入数据
HAL_StatusTypeDef Motor_Write(uint8_t reg,
                              uint8_t *data,
                              uint16_t len)
{
    return HAL_I2C_Mem_Write(
        &hi2c1,
        MOTOR_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        len,
        100
    );
}

// 设置520电机类型
HAL_StatusTypeDef Motor_SetType520(void)
{
    uint8_t type = 0;
    return Motor_Write(0x03, &type, 1);
}

// 设置编码器极性
HAL_StatusTypeDef Motor_SetPolarity(void)
{
    uint8_t polarity = 0;
    return Motor_Write(0x04, &polarity, 1);
}

// 四路速度控制
HAL_StatusTypeDef Motor_SetSpeed4(int8_t A,
                                  int8_t B,
                                  int8_t C,
                                  int8_t D)
{
    uint8_t speed[4] = {
        (uint8_t)A,
        (uint8_t)B,
        (uint8_t)C,
        (uint8_t)D
    };

    return Motor_Write(0x06, speed, 4);
}
/* 四路编码器累计值读取：分步发送、等待、接收 */
HAL_StatusTypeDef Motor_ReadEncoderTotal(int32_t enc[4])
{
    uint8_t reg = 0x01;
    uint8_t buf[16] = {0};
    HAL_StatusTypeDef status;

    /* 1. 告诉驱动板：准备累计编码器数据 */
    status = HAL_I2C_Master_Transmit(
        &hi2c1,
        MOTOR_ADDR,
        &reg,
        1,
        100
    );

    if (status != HAL_OK)
    {
        motor_i2c_error = HAL_I2C_GetError(&hi2c1);
        return status;
    }

    /* 2. 给驱动板准备数据的时间 */
    HAL_Delay(2);

    /* 3. 一次接收四路，共16字节 */
    status = HAL_I2C_Master_Receive(
        &hi2c1,
        MOTOR_ADDR,
        buf,
        16,
        100
    );

    if (status != HAL_OK)
    {
        motor_i2c_error = HAL_I2C_GetError(&hi2c1);
        return status;
    }

    motor_i2c_error = 0;

    /* 4. 接收成功之后，才保存原始数据 */
    for (int i = 0; i < 16; i++)
    {
        encoder_last_raw[i] = buf[i];
    }

    /* 5. 每4字节对应一个通道，高位在前 */
    for (int i = 0; i < 4; i++)
    {
        uint32_t value =
            ((uint32_t)buf[i * 4]     << 24) |
            ((uint32_t)buf[i * 4 + 1] << 16) |
            ((uint32_t)buf[i * 4 + 2] << 8)  |
            ((uint32_t)buf[i * 4 + 3]);

        enc[i] = (int32_t)value;
    }

    return HAL_OK;
}
#define SW_SCL GPIO_PIN_6
#define SW_SDA GPIO_PIN_7

static void sw_delay(void)
{
    uint32_t begin = DWT->CYCCNT;
    uint32_t ticks = SystemCoreClock / 200000U; /* 约5us */

    while ((uint32_t)(DWT->CYCCNT - begin) < ticks)
    {
    }
}

static void sw_sda(uint8_t high)
{
    HAL_GPIO_WritePin(GPIOB, SW_SDA,
                      high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sw_scl_low(void)
{
    HAL_GPIO_WritePin(GPIOB, SW_SCL, GPIO_PIN_RESET);
}

/* 释放SCL并等待实际变高，支持有限时间的时钟拉伸 */
static uint8_t sw_scl_high(void)
{
    uint32_t begin = HAL_GetTick();

    HAL_GPIO_WritePin(GPIOB, SW_SCL, GPIO_PIN_SET);

    while (HAL_GPIO_ReadPin(GPIOB, SW_SCL) == GPIO_PIN_RESET)
    {
        if ((uint32_t)(HAL_GetTick() - begin) >= 5U)
            return 0;
    }

    return 1;
}

static void sw_stop(void)
{
    sw_scl_low();
    sw_sda(0);
    sw_delay();
    (void)sw_scl_high();
    sw_delay();
    sw_sda(1);
    sw_delay();
}

static uint8_t sw_start(void)
{
    sw_scl_low();
    sw_sda(1);
    sw_delay();

    if (!sw_scl_high())
        return 0;

    sw_delay();

    if (HAL_GPIO_ReadPin(GPIOB, SW_SDA) == GPIO_PIN_RESET)
        return 0;

    sw_sda(0);
    sw_delay();
    sw_scl_low();
    return 1;
}

/* 发送一个字节，并检查从机ACK */
static uint8_t sw_write(uint8_t value)
{
    for (int i = 0; i < 8; i++)
    {
        sw_scl_low();
        sw_sda((value & 0x80U) != 0);
        sw_delay();

        if (!sw_scl_high())
            return 0;

        sw_delay();
        sw_scl_low();
        value <<= 1;
    }

    sw_sda(1); /* 释放SDA，让从机应答 */
    sw_delay();

    if (!sw_scl_high())
        return 0;

    sw_delay();

    uint8_t ack =
        (HAL_GPIO_ReadPin(GPIOB, SW_SDA) == GPIO_PIN_RESET);

    sw_scl_low();
    sw_delay();
    return ack;
}

/* ack=1继续读取，ack=0表示最后一个字节 */
static uint8_t sw_read(uint8_t *value, uint8_t ack)
{
    uint8_t data = 0;

    sw_sda(1);

    for (int i = 0; i < 8; i++)
    {
        sw_scl_low();
        sw_delay();

        if (!sw_scl_high())
            return 0;

        sw_delay();

        data = (uint8_t)(data << 1);

        if (HAL_GPIO_ReadPin(GPIOB, SW_SDA) == GPIO_PIN_SET)
            data |= 1U;

        sw_scl_low();
    }

    sw_sda(ack ? 0 : 1);
    sw_delay();

    if (!sw_scl_high())
        return 0;

    sw_delay();
    sw_scl_low();
    sw_sda(1);

    *value = data;
    return 1;
}

static void SoftMotor_Init(void)
{
    /* 关闭硬件I2C，避免与GPIO操作冲突 */
    HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Cortex-M3周期计数器，用于微秒级延时 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_GPIO_WritePin(GPIOB, SW_SCL | SW_SDA, GPIO_PIN_SET);

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = SW_SCL | SW_SDA;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    sw_delay();
}

/* 给四个通道发送零速度 */
static uint8_t SoftMotor_Stop4(void)
{
    soft_error = 0;

    if (!sw_start())       { soft_error = 1; goto fail; }
    if (!sw_write(0xA2))   { soft_error = 2; goto fail; }
    /* 四路开环PWM为0，避免闭环主动维持零速度 */
    if (!sw_write(0x05))   { soft_error = 3; goto fail; }

    for (int i = 0; i < 4; i++)
    {
        if (!sw_write(0))
        {
            soft_error = 4;
            goto fail;
        }
    }

    sw_stop();
    return 1;

fail:
    sw_stop();
    return 0;
}

/* 按厂家顺序读取四路20ms增量 */
static uint8_t SoftMotor_Read4(void)
{
    uint8_t buf[8] = {0};

    soft_error = 0;

    if (!sw_start())       { soft_error = 10; goto fail; }
    if (!sw_write(0xA2))   { soft_error = 11; goto fail; }
    if (!sw_write(0x02))   { soft_error = 12; goto fail; }

    /* 保持总线，不发送STOP */
    HAL_Delay(2);

    /* 重复START */
    if (!sw_start())       { soft_error = 13; goto fail; }
    if (!sw_write(0xA3))   { soft_error = 14; goto fail; }

    for (int i = 0; i < 8; i++)
    {
        if (!sw_read(&buf[i], i < 7))
        {
            soft_error = 15;
            goto fail;
        }
    }

    sw_stop();

    for (int i = 0; i < 8; i++)
        soft_raw[i] = buf[i];

    for (int i = 0; i < 4; i++)
    {
        uint16_t value =
            ((uint16_t)buf[i * 2] << 8) |
            buf[i * 2 + 1];

        soft_encoder[i] = (int16_t)value;
    }

    return 1;

fail:
    sw_stop();
    return 0;
}
static uint8_t SoftMotor_PWM4(int8_t m1, int8_t m2,
                             int8_t m3, int8_t m4)
{
    uint8_t data[4] = {
        (uint8_t)m1, (uint8_t)m2,
        (uint8_t)m3, (uint8_t)m4
    };

    soft_error = 0;

    if (!sw_start())     { soft_error = 20; goto fail; }
    if (!sw_write(0xA2)) { soft_error = 21; goto fail; }
    if (!sw_write(0x05)) { soft_error = 22; goto fail; }

    for (int i = 0; i < 4; i++)
    {
        if (!sw_write(data[i]))
        {
            soft_error = 23;
            goto fail;
        }
    }

    sw_stop();
    return 1;

fail:
    sw_stop();
    return 0;
}
/* 四路实际值分别为编码器20ms增量；
   四路目标位置暂时填0，仅作为零参考线。 */
static void Encoder_SendToPC(void)
{
    char line[128];

    int len = snprintf(
        line, sizeof(line),
        "%d.0,0.0,%d.0,0.0,%d.0,0.0,%d.0,0.0\n",
        (int)soft_encoder[0],
        (int)soft_encoder[1],
        (int)soft_encoder[2],
        (int)soft_encoder[3]
    );

    if (len > 0 && len < (int)sizeof(line))
    {
        HAL_UART_Transmit(
            &huart1, (uint8_t *)line, (uint16_t)len, 100);
    }
}
/* 软件I2C：向驱动板一个寄存器写入一个字节 */
static uint8_t SoftMotor_WriteConfig(uint8_t reg, uint8_t value)
{
    soft_error = 0;

    if (!sw_start())       { soft_error = 30; goto fail; }
    if (!sw_write(0xA2))   { soft_error = 31; goto fail; }
    if (!sw_write(reg))    { soft_error = 32; goto fail; }
    if (!sw_write(value))  { soft_error = 33; goto fail; }

    sw_stop();
    return 1;

fail:
    sw_stop();
    return 0;
}
/* 四路内置闭环速度控制，指令范围 -100～100 */
static uint8_t SoftMotor_Speed4(int8_t m1, int8_t m2,
                               int8_t m3, int8_t m4)
{
    uint8_t data[4] = {
        (uint8_t)m1, (uint8_t)m2,
        (uint8_t)m3, (uint8_t)m4
    };

    soft_error = 0;

    if (!sw_start())       { soft_error = 40; goto fail; }
    if (!sw_write(0xA2))   { soft_error = 41; goto fail; }
    if (!sw_write(0x06))   { soft_error = 42; goto fail; }

    for (int i = 0; i < 4; i++)
    {
        if (!sw_write(data[i]))
        {
            soft_error = 43;
            goto fail;
        }
    }

    sw_stop();
    return 1;

fail:
    sw_stop();
    return 0;
}
/* PS2：按厂家接线，PA3输入，PA0/1/2输出 */
#define PAD_CLK GPIO_PIN_0
#define PAD_CS  GPIO_PIN_1
#define PAD_DO  GPIO_PIN_2
#define PAD_DI  GPIO_PIN_3

static uint8_t pad_data[9];

static void Pad_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = (SystemCoreClock / 1000000U) * us;

    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {}
}

static void Pad_Pin(uint16_t pin, uint8_t high)
{
    HAL_GPIO_WritePin(GPIOA, pin,
                     high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 低位先传；保留厂家例程的时钟顺序 */
static uint8_t Pad_Transfer(uint8_t tx)
{
    uint8_t rx = 0;

    for (uint8_t bit = 0; bit < 8; bit++)
    {
        Pad_Pin(PAD_DO, (tx >> bit) & 1U);

        Pad_Pin(PAD_CLK, 1);
        Pad_DelayUs(5);
        Pad_Pin(PAD_CLK, 0);
        Pad_DelayUs(5);
        Pad_Pin(PAD_CLK, 1);

        if (HAL_GPIO_ReadPin(GPIOA, PAD_DI) == GPIO_PIN_SET)
            rx |= (uint8_t)(1U << bit);
    }

    Pad_DelayUs(16);
    return rx;
}

static void Pad_Frame(const uint8_t *tx, uint8_t *rx,
                      uint8_t count)
{
    Pad_Pin(PAD_CS, 0);
    Pad_DelayUs(16);

    for (uint8_t i = 0; i < count; i++)
    {
        uint8_t value = Pad_Transfer(tx[i]);
        if (rx != NULL)
            rx[i] = value;
    }

    Pad_Pin(PAD_CS, 1);
    Pad_Pin(PAD_DO, 1);
    Pad_DelayUs(16);
}

static void Pad_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_GPIO_WritePin(GPIOA, PAD_CLK | PAD_CS | PAD_DO,
                      GPIO_PIN_SET);

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = PAD_CLK | PAD_CS | PAD_DO;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = PAD_DI;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &gpio);

    HAL_Delay(500);

    const uint8_t poll[5] = {0x01, 0x42, 0, 0, 0};
    const uint8_t enter[9] =
        {0x01, 0x43, 0, 1, 0, 0, 0, 0, 0};
    const uint8_t analog[9] =
        {0x01, 0x44, 0, 1, 3, 0, 0, 0, 0};
    const uint8_t leave[9] =
        {0x01, 0x43, 0, 0, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A};

    for (int i = 0; i < 3; i++)
    {
        Pad_Frame(poll, NULL, 5);
        HAL_Delay(20);
    }

    Pad_Frame(enter, NULL, 9);
    HAL_Delay(20);
    Pad_Frame(analog, NULL, 9);
    HAL_Delay(20);
    Pad_Frame(leave, NULL, 9);
    HAL_Delay(20);
}

static uint8_t Pad_Read(void)
{
    const uint8_t poll[9] =
        {0x01, 0x42, 0, 0, 0, 0, 0, 0, 0};

    Pad_Frame(poll, pad_data, 9);

    /* 本版接受厂家配置的0x73模拟模式 */
    return (pad_data[1] == 0x73 &&
            pad_data[2] == 0x5A);
}

/* 左摇杆Y：中心死区，最大指令±20 */
static int8_t Pad_Speed(uint8_t ly)
{
    int value = 128 - (int)ly;

    if (value >= -20 && value <= 20)
        return 0;

    if (value > 20)
        value -= 20;
    else
        value += 20;

    value = value * 20 / 108;

    if (value > 20)  value = 20;
    if (value < -20) value = -20;

    return (int8_t)value;
}
/* 摇杆0～255 -> -65～65，中心死区20 */
static int16_t Car_Axis(uint8_t raw)
{
    int16_t value = (int16_t)raw - 128;

    if (value >= -20 && value <= 20)
        return 0;

    if (value > 0)
        value -= 20;
    else
        value += 20;

    value = value * CAR_PWM_MAX / 108;

    if (value > CAR_PWM_MAX)  value = CAR_PWM_MAX;
    if (value < -CAR_PWM_MAX) value = -CAR_PWM_MAX;
    return value;
}

/*
 * forward：正值前进
 * right：正值向右横移
 * turn：正值向右旋转
 *
 * command顺序：M1左前、M2右前、M3左后、M4右后
 */
static void Car_Mix(int16_t forward, int16_t right,
                    int16_t turn, int8_t command[4])
{
    int16_t wheel[4];

    /* 先计算各轮沿车身前进方向的速度 */
    wheel[0] = forward + right + turn;
    wheel[1] = forward - right - turn;
    wheel[2] = forward - right + turn;
    wheel[3] = forward + right - turn;

    /* 同比例缩放，保证混合后不超过PWM 65 */
    int16_t peak = CAR_PWM_MAX;

    for (int i = 0; i < 4; i++)
    {
        int16_t magnitude =
            (wheel[i] >= 0) ? wheel[i] : -wheel[i];

        if (magnitude > peak)
            peak = magnitude;
    }

    /* 你实测的四轮前进符号：--+- */
    const int8_t direction[4] = {-1, -1, 1, -1};

    for (int i = 0; i < 4; i++)
    {
        command[i] = (int8_t)\
        		wheel[i] * CAR_PWM_MAX / peak * direction[i];
    }
}
/* TIM2 已配置为每 1us 计数一次 */
static void US_DelayUs(uint16_t delay_us)
{
    uint16_t start =
        (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

    while ((uint16_t)(
        (uint16_t)__HAL_TIM_GET_COUNTER(&htim2) - start
    ) < delay_us)
    {
    }
}

static void US_Init(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

    us_state = 0;
    us_valid = 0;
    us_echo_us = 0;
    us_distance_mm = 0;

    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    /* 允许第一次调用 US_Task 时立即开始测量 */
    us_last_trigger_ms = HAL_GetTick() - 100U;
}

/* 由 HAL_GPIO_EXTI_IRQHandler 调用，不要在主循环手动调用 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != GPIO_PIN_0)
    {
        return;
    }

    uint16_t now =
        (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

    /* 超过本次测量期限的边沿不再接收 */
    if ((uint32_t)(HAL_GetTick() - us_start_ms) >= 30U)
    {
        return;
    }

    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET)
    {
        if (us_state == 1U)
        {
            us_rise = now;
            us_state = 2U;
        }
    }
    else
    {
        if (us_state == 2U)
        {
            /* uint16_t 相减允许计数器跨越一次回绕 */
            us_width = (uint16_t)(now - us_rise);
            us_state = 3U;
        }
    }
}

/* 在主循环反复调用；不会阻塞等待 Echo */
static void US_Task(void)
{
    uint32_t now = HAL_GetTick();
    uint16_t width = 0;
    uint8_t result = 0;  /* 0=没有新结果，1=完整脉冲，2=超时 */

    /* 避免主循环处理状态时被 Echo 中断打断 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (us_state == 3U)
    {
        width = us_width;
        us_state = 0U;
        result = 1U;
    }
    else if ((us_state == 1U || us_state == 2U) &&
             (uint32_t)(now - us_start_ms) >= 30U)
    {
        us_state = 0U;
        result = 2U;
    }

    __set_PRIMASK(primask);

    if (result == 1U)
    {
        us_echo_us = width;

        /* 保留原始脉宽供排查；过滤明显异常脉冲 */
        if (width >= 100U && width <= 27000U)
        {
            /* 按声速约 343m/s 换算，单位 mm */
            us_distance_mm =
                ((uint32_t)width * 343U + 1000U) / 2000U;
            us_valid = 1U;
        }
        else
        {
            us_distance_mm = 0U;
            us_valid = 0U;
        }
    }
    else if (result == 2U)
    {
        us_echo_us = 0U;
        us_distance_mm = 0U;
        us_valid = 0U;
    }

    /* 每 100ms 发起一次测量 */
    if (us_state == 0U &&
        (uint32_t)(now - us_last_trigger_ms) >= 100U)
    {
        us_last_trigger_ms = now;

        /* Echo 未恢复低电平时，不发起新测量 */
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET)
        {
            us_valid = 0U;
            us_echo_us = 0U;
            us_distance_mm = 0U;
            return;
        }

        us_start_ms = now;
        us_state = 1U;

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
        US_DelayUs(12);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    }
}

/* Diagnostic read: manufacturer register 0x01, four signed big-endian 32-bit totals. */
static uint8_t SoftMotor_ReadTotal4(void)
{
    uint8_t buf[16];
    soft_error = 0;
    if (!sw_start())       { soft_error = 30; goto fail; }
    if (!sw_write(0xA2))   { soft_error = 31; goto fail; }
    if (!sw_write(0x01))   { soft_error = 32; goto fail; }
    HAL_Delay(2);
    if (!sw_start())       { soft_error = 33; goto fail; }
    if (!sw_write(0xA3))   { soft_error = 34; goto fail; }
    for (int i=0; i<16; ++i) {
        if (!sw_read(&buf[i], i<15)) { soft_error=35; goto fail; }
    }
    sw_stop();
    for (int i=0; i<16; ++i) encoder_total_raw[i]=buf[i];
    for (int i=0; i<4; ++i) {
        uint32_t v=((uint32_t)buf[4*i]<<24) |
                   ((uint32_t)buf[4*i+1]<<16) |
                   ((uint32_t)buf[4*i+2]<<8) | buf[4*i+3];
        encoder_total[i]=(int32_t)v;
    }
    return 1;
fail:
    sw_stop();
    return 0;
}

static void Encoder_SendDiagnostic(void)
{
    char line[360];
    int n=snprintf(line,sizeof(line),
        "D ok=%u err=%u [%d,%d,%d,%d] raw=%02X %02X %02X %02X %02X %02X %02X %02X | "
        "T ok=%u err=%u [%ld,%ld,%ld,%ld] raw="
        "%02X %02X %02X %02X %02X %02X %02X %02X "
        "%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
        (unsigned)soft_read_ok,(unsigned)encoder_read_error,
        (int)soft_encoder[0],(int)soft_encoder[1],(int)soft_encoder[2],(int)soft_encoder[3],
        (unsigned)soft_raw[0],(unsigned)soft_raw[1],(unsigned)soft_raw[2],(unsigned)soft_raw[3],
        (unsigned)soft_raw[4],(unsigned)soft_raw[5],(unsigned)soft_raw[6],(unsigned)soft_raw[7],
        (unsigned)encoder_total_ok,(unsigned)encoder_total_error,
        (long)encoder_total[0],(long)encoder_total[1],(long)encoder_total[2],(long)encoder_total[3],
        (unsigned)encoder_total_raw[0],(unsigned)encoder_total_raw[1],
        (unsigned)encoder_total_raw[2],(unsigned)encoder_total_raw[3],
        (unsigned)encoder_total_raw[4],(unsigned)encoder_total_raw[5],
        (unsigned)encoder_total_raw[6],(unsigned)encoder_total_raw[7],
        (unsigned)encoder_total_raw[8],(unsigned)encoder_total_raw[9],
        (unsigned)encoder_total_raw[10],(unsigned)encoder_total_raw[11],
        (unsigned)encoder_total_raw[12],(unsigned)encoder_total_raw[13],
        (unsigned)encoder_total_raw[14],(unsigned)encoder_total_raw[15]);
    if(n>0 && n<(int)sizeof(line))
        HAL_UART_Transmit(&huart1,(uint8_t *)line,(uint16_t)n,100);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
#if ARM_BENCH_MODE
  /* Keep motor driver power OFF. This path sends no wheel commands. */
  CarArm_Init();
  Pad_Init();
  CarOLED_Init();
  US_Init();
  uint32_t arm_last_poll = HAL_GetTick();
  while (1) {
      if ((uint32_t)(HAL_GetTick() - arm_last_poll) >= 20U) {
          uint32_t now = HAL_GetTick();
          /* Excessive scheduling gap invalidates old held commands. */
          if ((uint32_t)(now - arm_last_poll) > 250U) CarArm_PadUpdate(0, 0);
          arm_last_poll = now;
          uint8_t valid = Pad_Read();
          /* 每秒打印一次PS2原始数据 */
          static uint32_t pad_debug_ms = 0;

          if ((uint32_t)(HAL_GetTick() - pad_debug_ms) >= 1000U)
          {
              pad_debug_ms = HAL_GetTick();

              char msg[100];
              int len = snprintf(msg, sizeof(msg),
                  "PS2 RAW: %02X %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                  (unsigned)pad_data[0], (unsigned)pad_data[1],
                  (unsigned)pad_data[2], (unsigned)pad_data[3],
                  (unsigned)pad_data[4], (unsigned)pad_data[5],
                  (unsigned)pad_data[6], (unsigned)pad_data[7],
                  (unsigned)pad_data[8]);

              if (len > 0 && len < (int)sizeof(msg))
              {
                  HAL_UART_Transmit(&huart1,
                                   (uint8_t *)msg, (uint16_t)len, 100);
              }
          }
          uint16_t raw = (uint16_t)pad_data[3] | ((uint16_t)pad_data[4] << 8);
          CarArm_PadUpdate(valid, (uint16_t)~raw);
      }
      CarArm_Task();
      US_Task();
      CarOLED_Task(us_valid, us_distance_mm);
      HAL_Delay(2);
  }
#endif


  /* 低电平触发无源蜂鸣器：
     TIM4_CH3，PWM mode 2，极性 High */
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);

  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK)
  {
      Error_Handler();
  }

  HAL_Delay(100);

  /* 响 300 ms */
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 250);
  HAL_Delay(300);

  /* 关闭：保持输出高电平 */
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);

  SoftMotor_Init();
  HAL_Delay(200);

  uint8_t stop_ok = SoftMotor_Stop4();
  HAL_Delay(20);

  uint8_t type_ok = SoftMotor_WriteConfig(0x03, 0);
  HAL_Delay(20);

  uint8_t polarity_ok = SoftMotor_WriteConfig(0x04, 0);
  HAL_Delay(20);

  uint8_t motor_ready = stop_ok && type_ok && polarity_ok;

  Pad_Init();

  CarOLED_Init();
  /*{
      char boot_msg[100];
      int n = snprintf(boot_msg, sizeof(boot_msg),
          "OLED ready=%u addr=0x%02X err=0x%08lX\r\n",
          (unsigned)oled_ready, (unsigned)oled_address,
          (unsigned long)oled_error);
      if (n > 0 && n < (int)sizeof(boot_msg))
          HAL_UART_Transmit(&huart1, (uint8_t *)boot_msg, (uint16_t)n, 100);
  }*/
  US_Init();

  uint32_t last_print = HAL_GetTick();
  while (1)
  {
      US_Task();

      uint8_t valid = Pad_Read();
      uint8_t l1 = 0;
      int8_t command[4] = {0, 0, 0, 0};

      if (valid)
      {
          /* 按键低有效；L1对应第10位 */
          uint16_t buttons =
              (uint16_t)pad_data[3] |
              ((uint16_t)pad_data[4] << 8);

          l1 = ((buttons & (1U << 10)) == 0);

          if (motor_ready && l1)
          {
              /* 厂家数据顺序：RX=5，RY=6，LX=7，LY=8 */
              int16_t forward = -Car_Axis(pad_data[8]);
              int16_t right   =  Car_Axis(pad_data[7]);
              int16_t turn    =  Car_Axis(pad_data[5]) / 2;

              Car_Mix(forward, right, turn, command);
          }
      }

      uint8_t tx_ok;
      if (command[0] != 0 || command[1] != 0 ||
          command[2] != 0 || command[3] != 0
      )
      {
          tx_ok = SoftMotor_PWM4
      (
              command[0], command[1], command[2], command[3
      ]);
      }
      else
      {
          tx_ok = SoftMotor_Stop4
      ();
      }

      /* 必须放在上面if/else的外面、串口打印的前面 */
      uint8_t tx_error = soft_error
      ;
      /* 电机通信失败，锁定停车，复位后重新初始化 */
      if (!tx_ok)
      {
          motor_ready = 0;
          SoftMotor_Stop4();
      }


      if ((uint32_t)(HAL_GetTick() - last_print) >= 200U)
      {
          last_print = HAL_GetTick();

          /* 给前一次电机写命令留出处理间隔：
             2ms是本次诊断值，并非已确认的协议要求 */
          HAL_Delay(2);

          soft_read_ok = SoftMotor_Read4();

          /* 必须紧接读取函数，避免其他通信覆盖错误码 */
          encoder_read_error = soft_error;

          if (soft_read_ok)
          {
              encoder_read_success++;
              soft_read_count++;
              /* Diagnostic text sent below, not PID plot frames. */
          }
          else
          {
              encoder_read_fail++;
          }
          HAL_Delay(2);
          encoder_total_ok = SoftMotor_ReadTotal4();
          encoder_total_error = soft_error;
          Encoder_SendDiagnostic();
      }
      CarOLED_Task(us_valid, us_distance_mm);
      HAL_Delay(20);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

      if (soft_stop_ok)
      {
          soft_read_ok = SoftMotor_Read4();

          if (soft_read_ok)
              soft_read_count++;
      }

      HAL_Delay(100);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
