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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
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
  /* USER CODE BEGIN 2 */


  /* 保留这些局部变量，供现有while代码使用 */
  int32_t previous_count[4] = {0};
  int32_t current_count[4] = {0};
  uint32_t run_start_ms = 0;
  uint32_t last_sample_ms = 0;
  uint8_t running = 0;

  /* 禁止进入原来的触发测试，直到重新下载其他测试程序 */
  test_run = 0;
  test_fault = 0;
  test_state = 0;

  /* 上电等待3秒，然后自动测试M3一次 */
  HAL_Delay(3000);

  motor_i2c_status = Motor_SetSpeed4(0, 0, 0, 0);

  if (motor_i2c_status == HAL_OK)
  {
      HAL_Delay(100);
      motor_i2c_status = Motor_SetType520();
  }

  if (motor_i2c_status == HAL_OK)
  {
      HAL_Delay(100);
      motor_i2c_status = Motor_SetPolarity();
  }

  if (motor_i2c_status == HAL_OK)
  {
      HAL_Delay(100);

      /* 四通道仍然保留，只启动M3 */
      motor_i2c_status = Motor_SetSpeed4(0, 0, 10, 0);

      if (motor_i2c_status == HAL_OK)
      {
          test_state = 2;
          HAL_Delay(1000);
      }
  }

  /* 保留启动/初始化是否失败的结果 */
  if (motor_i2c_status != HAL_OK)
  {
      test_fault = 1;
  }

  /* 无论之前成功失败，都尝试停车 */
  motor_i2c_status = Motor_SetSpeed4(0, 0, 0, 0);

  if (motor_i2c_status != HAL_OK)
  {
      test_fault = 2;
  }
  /* 电机已停车，等待稳定后只读一次 */
  if (test_fault == 0)
  {
      HAL_Delay(200);

      encoder_read_ok =
          (Motor_ReadEncoderTotal(current_count) == HAL_OK);

      if (encoder_read_ok)
      {
          for (int i = 0; i < 4; i++)
          {
              encoder_now[i] = current_count[i];
          }
      }
  }
  test_state = (test_fault == 0) ? 3 : 9;

  /* 本次只做一次测试，不进入下面原有的主循环 */
  while (1)
  {
      /* 重复发送停车，避免后续误触发 */
      Motor_SetSpeed4(0, 0, 0, 0);
      HAL_Delay(100);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* USER CODE END WHILE */

      /* USER CODE BEGIN 3 */

      /* 接收一次测试请求 */
      if (test_run == 1)
      {
          test_run = 0;

          if (!running && test_fault == 0)
          {
              /* 初期限制速度，避免误填较大数值 */
              if (test_motor < 1 || test_motor > 4 ||
                  test_speed < -20 || test_speed > 20)
              {
                  test_fault = 5;
              }
              else if (Motor_ReadEncoderTotal(previous_count) != HAL_OK)
              {
                  test_fault = 6;
              }
              else
              {
                  for (int i = 0; i < 4; i++)
                  {
                      speed_cmd[i] = 0;
                      encoder_now[i] = previous_count[i];
                      encoder_inc[i] = 0;
                  }

                  speed_cmd[test_motor - 1] = test_speed;

                  motor_i2c_status = Motor_SetSpeed4(
                      speed_cmd[0], speed_cmd[1],
                      speed_cmd[2], speed_cmd[3]);

                  if (motor_i2c_status != HAL_OK)
                  {
                      test_fault = 7;
                  }
                  else
                  {
                      run_start_ms = HAL_GetTick();
                      last_sample_ms = run_start_ms;
                      running = 1;
                      test_state = 2;
                  }
              }
          }
      }

      if (running)
      {
          uint32_t now = HAL_GetTick();

          /* 运行约2秒后先停车 */
          if ((uint32_t)(now - run_start_ms) >= 2000)
          {
              motor_i2c_status = Motor_SetSpeed4(0, 0, 0, 0);
              running = 0;

              for (int i = 0; i < 4; i++)
              {
                  speed_cmd[i] = 0;
              }

              if (motor_i2c_status == HAL_OK)
              {
                  test_state = 3;
              }
              else
              {
                  test_fault = 8;
              }
          }
          /* 约每100ms读取一次四路累计计数 */
          else if ((uint32_t)(now - last_sample_ms) >= 100)
          {
              if (Motor_ReadEncoderTotal(current_count) != HAL_OK)
              {
                  test_fault = 9;
              }
              else
              {
                  uint32_t sample_time = HAL_GetTick();

                  sample_dt_ms = sample_time - last_sample_ms;
                  last_sample_ms = sample_time;

                  for (int i = 0; i < 4; i++)
                  {
                      encoder_now[i] = current_count[i];

                      /* 使用无符号差值处理计数回绕 */
                      encoder_inc[i] = (int32_t)(
                          (uint32_t)current_count[i] -
                          (uint32_t)previous_count[i]);

                      previous_count[i] = current_count[i];
                  }
              }
          }
      }

      /* 故障后锁定，并持续尝试停车 */
      if (test_fault != 0)
      {
          Motor_SetSpeed4(0, 0, 0, 0);
          running = 0;
          test_run = 0;
          test_state = 9;

          for (int i = 0; i < 4; i++)
          {
              speed_cmd[i] = 0;
          }

          HAL_Delay(50);
      }

      HAL_Delay(1);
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
