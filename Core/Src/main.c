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
/*HAL_StatusTypeDef Motor_ReadEncoderTotal(int32_t enc[4])
{
    uint8_t reg = 0x01;
    uint8_t buf[16];

    HAL_StatusTypeDef status;

    // 告诉电机板要读取哪个寄存器
    status = HAL_I2C_Master_Transmit(
        &hi2c1, (0x51 << 1),
        &reg, 1, 100
    );

    if (status != HAL_OK)
        return status;
    // 保存驱动板返回的原始16字节
    for (int i = 0; i < 16; i++)
    {
        encoder_last_raw[i] = buf[i];
    }

    // 按厂家例程等待数据准备
    HAL_Delay(2);

    // 读取四路编码器累计值
    status = HAL_I2C_Master_Receive(
        &hi2c1, (0x51 << 1),
        buf, 16, 100
    );

    if (status != HAL_OK)
        return status;

    // 四个编码器，每个占4字节
    for (int i = 0; i < 4; i++)
    {
        uint32_t value =
            ((uint32_t)buf[i * 4] << 24) |
            ((uint32_t)buf[i * 4 + 1] << 16) |
            ((uint32_t)buf[i * 4 + 2] << 8) |
            ((uint32_t)buf[i * 4 + 3]);

        // 保留32位有符号编码器值的位模式
        enc[i] = (int32_t)value;
    }

    return HAL_OK;
}*/
// 读取四路编码器累计计数
HAL_StatusTypeDef Motor_ReadEncoderTotal(int32_t enc[4])
{
    uint8_t buf[16] = {0};

    // 使用 HAL 硬件 I2C 的寄存器读取方式
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        MOTOR_ADDR,             // 0x51 << 1
        0x01,                   // 累计编码器寄存器
        I2C_MEMADD_SIZE_8BIT,
        buf,
        16,
        200
    );

    if (status != HAL_OK)
    {
        return status;
    }

    // 保留原始数据供调试使用
    for (int i = 0; i < 16; i++)
    {
        encoder_last_raw[i] = buf[i];
    }

    // 每个通道占4字节，高位在前
    for (int i = 0; i < 4; i++)
    {
        uint32_t value =
            ((uint32_t)buf[i * 4] << 24) |
            ((uint32_t)buf[i * 4 + 1] << 16) |
            ((uint32_t)buf[i * 4 + 2] << 8) |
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



  /* USER CODE BEGIN 2 */

  // 临时数组：读取四个电机的编码器
  int32_t before[4] = {0};
  int32_t after[4]  = {0};

  // 清空本次测试状态
  m3_test_done = 0;
  m3_start_ok = 0;
  m3_stop_ok = 0;
  m3_read_before_ok = 0;
  m3_read_after_ok = 0;
  motor_test_step = 0;

  for (int i = 0; i < 4; i++)
  {
      m3_before[i] = 0;
      m3_after[i] = 0;
      m3_delta[i] = 0;
  }

  // 1. 检查电机驱动板通信
  HAL_Delay(200);

  motor_comm_ok = (HAL_I2C_IsDeviceReady(
      &hi2c1, MOTOR_ADDR, 3, 100) == HAL_OK);

  if (motor_comm_ok == 0)
  {
      motor_test_step = 90;
      goto TEST_END;
  }

  // 2. 全部电机停止
  motor_i2c_status = Motor_SetSpeed4(0, 0, 0, 0);

  if (motor_i2c_status != HAL_OK)
  {
      motor_test_step = 91;
      goto TEST_END;
  }

  HAL_Delay(100);

  // 3. 设置520编码器电机类型
  motor_i2c_status = Motor_SetType520();

  if (motor_i2c_status != HAL_OK)
  {
      motor_test_step = 92;
      goto TEST_END;
  }

  HAL_Delay(100);

  // 4. 设置编码器极性
  motor_i2c_status = Motor_SetPolarity();

  if (motor_i2c_status != HAL_OK)
  {
      motor_test_step = 93;
      goto TEST_END;
  }

  HAL_Delay(100);

  // 5. 读取M3转动前的四路累计计数
  motor_test_step = 1;

  if (Motor_ReadEncoderTotal(before) == HAL_OK)
  {
      m3_read_before_ok = 1;

      for (int i = 0; i < 4; i++)
          m3_before[i] = before[i];

      for (int i = 0; i < 16; i++)
          m3_raw_before[i] = encoder_last_raw[i];
  }

  HAL_Delay(100);

  // 6. 启动M3，其他三个电机停止
  motor_test_step = 2;

  motor_i2c_status = Motor_SetSpeed4(0, 0, 10, 0);

  if (motor_i2c_status != HAL_OK)
  {
      motor_test_step = 94;
      goto TEST_END;
  }

  m3_start_ok = 1;

  // M3转动2秒
  HAL_Delay(2000);

  // 7. 停止全部电机
  motor_test_step = 3;

  motor_i2c_status = Motor_SetSpeed4(0, 0, 0, 0);

  if (motor_i2c_status != HAL_OK)
  {
      motor_test_step = 95;
      goto TEST_END;
  }

  m3_stop_ok = 1;
  HAL_Delay(500);

  // 8. 读取M3转动后的四路累计计数
  motor_test_step = 4;

  if (Motor_ReadEncoderTotal(after) == HAL_OK)
  {
      m3_read_after_ok = 1;

      for (int i = 0; i < 4; i++)
          m3_after[i] = after[i];

      for (int i = 0; i < 16; i++)
          m3_raw_after[i] = encoder_last_raw[i];
  }

  // 9. 计算四路编码器变化量
  if (m3_read_before_ok && m3_read_after_ok)
  {
      for (int i = 0; i < 4; i++)
      {
          m3_delta[i] = after[i] - before[i];
      }
  }

  // 正常执行到最后
  motor_test_step = 5;
  m3_test_done = 1;

  // 10. 测试结束，无论成功失败都尝试停车
  TEST_END:
  Motor_SetSpeed4(0, 0, 0, 0);

  /* USER CODE END 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	 // if (Motor_ReadEncoderTotal((int32_t *)encoder_total) == HAL_OK)
	  //{
	  //    encoder_read_ok = 1;
	  //}
	 // else
	  //{
	      //encoder_read_ok = 0;
	 // }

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
