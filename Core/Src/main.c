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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include <stdio.h>
#include "pid.h"
#include "servo.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Encoder configuration */
#define ENCODER_CPR       1296.0f
#define SPEED_SAMPLE_MS   100U
#define MOTOR_COMMAND_TIMEOUT_MS  1000U

/* Encoder direction correction */
#define LEFT_ENCODER_SIGN   1
#define RIGHT_ENCODER_SIGN -1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */


/* Two independent PID controllers */
PID_t left_pid;
PID_t right_pid;

/* Left motor encoder variables */
volatile uint16_t left_encoder_count = 0;
volatile int16_t left_encoder_delta = 0;
static uint16_t left_encoder_last_count = 0;
volatile float left_actual_rpm = 0.0f;
volatile float left_target_rpm = 0.0f;
volatile float left_pid_output = 0.0f;

/* Right motor encoder variables */
volatile uint16_t right_encoder_count = 0;
volatile int16_t right_encoder_delta = 0;
static uint16_t right_encoder_last_count = 0;
volatile float right_actual_rpm = 0.0f;
volatile float right_target_rpm = 0.0f;
volatile float right_pid_output = 0.0f;

/* Motor command states */
uint8_t left_motor_active = 0;
uint8_t right_motor_active = 0;

uint32_t last_command_tick = 0;
static uint32_t last_speed_tick = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Set left motor target speed */
static void SetLeftTarget(float rpm)
{
    if (rpm != 0.0f)
    {
        if (!left_motor_active || rpm * left_target_rpm < 0.0f)
        {
            PID_Reset(&left_pid);
            Motor_SetLeftSpeed(0);
            Motor_EnableLeft();
        }

        left_target_rpm = rpm;
        left_motor_active = 1;
    }
    else
    {
        left_target_rpm = 0.0f;
        left_motor_active = 0;
        left_pid_output = 0.0f;

        PID_Reset(&left_pid);
        Motor_StopLeft();
    }
}

/* Set right motor target speed */
static void SetRightTarget(float rpm)
{
    if (rpm != 0.0f)
    {
        if (!right_motor_active ||  rpm * right_target_rpm < 0.0f)
        {
            PID_Reset(&right_pid);
            Motor_SetRightSpeed(0);
            Motor_EnableRight();
        }

        right_target_rpm = rpm;
        right_motor_active = 1;
    }
    else
    {
        right_target_rpm = 0.0f;
        right_motor_active = 0;
        right_pid_output = 0.0f;

        PID_Reset(&right_pid);
        Motor_StopRight();
    }
}

/* Stop both motors */
static void StopBothMotors(void)
{
    left_motor_active = 0;
    right_motor_active = 0;

    left_target_rpm = 0.0f;
    right_target_rpm = 0.0f;

    left_pid_output = 0.0f;
    right_pid_output = 0.0f;

    PID_Reset(&left_pid);
    PID_Reset(&right_pid);

    Motor_Stop();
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
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
	

uint8_t rx_data;
char cmd_buffer[8] = {0};
uint8_t cmd_index = 0;

Motor_Init();

/* Initialize servo driver */
Servo_Init();

/* Clear pending TIM1 update flag */
__HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);

/* Enable TIM1 update interrupt */
__HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);

/* Initialize left PID */
PID_Init(&left_pid,
         0.3f,
         0.1f,
         0.0f,
         -80.0f,
         80.0f);

/* Initialize right PID */
PID_Init(&right_pid,
         0.3f,
         0.1f,
         0.0f,
         -80.0f,
         80.0f);

/* Start left encoder: TIM3 */
HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

/* Start right encoder: TIM4 */
HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

/* Reset encoder counters */
__HAL_TIM_SET_COUNTER(&htim3, 0);
__HAL_TIM_SET_COUNTER(&htim4, 0);

/* Initialize encoder sampling references */
left_encoder_last_count =
    __HAL_TIM_GET_COUNTER(&htim3);

right_encoder_last_count =
    __HAL_TIM_GET_COUNTER(&htim4);

last_speed_tick = HAL_GetTick();

/* Initialize UART */
uint8_t startup_msg[] = "Dual Motor UART Ready!\r\n";

HAL_UART_Transmit(&huart2,
                  startup_msg,
                  sizeof(startup_msg) - 1,
                  1000);



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
/* Variables for periodic UART printing */
static uint32_t last_encoder_print = 0;

/* Get current system time */
uint32_t now = HAL_GetTick();

/* Update motor speed every 100 ms */
uint32_t dt_ms = now - last_speed_tick;

if (dt_ms >= SPEED_SAMPLE_MS)
{
    /* Read left encoder */
    uint16_t left_current_count =
        __HAL_TIM_GET_COUNTER(&htim3);

    /* Read right encoder */
    uint16_t right_current_count =
        __HAL_TIM_GET_COUNTER(&htim4);
	
		/* Update encoder values for debugging */
left_encoder_count = left_current_count;
right_encoder_count = right_current_count;

    /* Calculate left encoder increment */
    left_encoder_delta =
        (int16_t)(left_current_count - left_encoder_last_count);

    /* Calculate right encoder increment */
    right_encoder_delta =
        (int16_t)(right_current_count - right_encoder_last_count);

    /* Correct encoder direction */
    left_encoder_delta *= LEFT_ENCODER_SIGN;
    right_encoder_delta *= RIGHT_ENCODER_SIGN;

    /* Calculate left motor RPM */
    left_actual_rpm =
        (float)left_encoder_delta * 60000.0f /
        (ENCODER_CPR * (float)dt_ms);

    /* Calculate right motor RPM */
    right_actual_rpm =
        (float)right_encoder_delta * 60000.0f /
        (ENCODER_CPR * (float)dt_ms);

    /* Save current encoder counts */
    left_encoder_last_count = left_current_count;
    right_encoder_last_count = right_current_count;

    /* Update sampling reference */
    last_speed_tick = now;

    /* Left motor closed-loop control */
    if (left_motor_active)
    {
        left_pid_output = PID_Update(
            &left_pid,
            left_target_rpm,
            left_actual_rpm,
            (float)dt_ms / 1000.0f
        );

        Motor_SetLeftSpeed((int16_t)left_pid_output);
    }

    /* Right motor closed-loop control */
    if (right_motor_active)
    {
        right_pid_output = PID_Update(
            &right_pid,
            right_target_rpm,
            right_actual_rpm,
            (float)dt_ms / 1000.0f
        );

        Motor_SetRightSpeed((int16_t)right_pid_output);
    }
}


/* Print motor information every 500 ms */
if (HAL_GetTick() - last_encoder_print >= 500)
{
    last_encoder_print = HAL_GetTick();

    char msg[120];

    int len = sprintf(msg,
        "L:T%d A%d PWM%d%% | R:T%d A%d PWM%d%%\r\n",
        (int)left_target_rpm,
        (int)left_actual_rpm,
        (int)left_pid_output,
        (int)right_target_rpm,
        (int)right_actual_rpm,
        (int)right_pid_output);

    HAL_UART_Transmit(&huart2,
                      (uint8_t *)msg,
                      len,
                      100);
}


/* Receive UART command */
if (HAL_UART_Receive(&huart2, &rx_data, 1, 10) == HAL_OK)
{
    if (rx_data == '\r' || rx_data == '\n')
    {
        if (cmd_index > 0)
        {
            cmd_buffer[cmd_index] = '\0';

            /* Stop both motors */
            if (cmd_buffer[0] == 'S' && cmd_index == 1)
            {
                StopBothMotors();

                HAL_UART_Transmit(&huart2,
                    (uint8_t *)"OK Stop\r\n", 9, 100);
            }
						
						
/* Servo angle commands: Y90, P90 */
else if ((cmd_buffer[0] == 'Y' ||
          cmd_buffer[0] == 'P') &&
         cmd_index >= 2)
{
    int angle = 0;
    uint8_t valid = 1;

    /* Parse target angle */
    for (uint8_t i = 1; i < cmd_index; i++)
    {
        if (cmd_buffer[i] < '0' ||
            cmd_buffer[i] > '9')
        {
            valid = 0;
            break;
        }

        angle = angle * 10 +
                (cmd_buffer[i] - '0');
    }

    /* Check safe angle range */
    if (valid && angle >= 63 && angle <= 117)
    {
        if (cmd_buffer[0] == 'Y')
        {
            Servo_SetYaw((uint16_t)angle);
        }
        else
        {
            Servo_SetPitch((uint16_t)angle);
        }

        HAL_UART_Transmit(&huart2,
            (uint8_t *)"OK Servo\r\n", 10, 100);
    }
    else
    {
        HAL_UART_Transmit(&huart2,
            (uint8_t *)"Invalid Angle\r\n", 15, 100);
    }
}


            /* Speed commands: F100, L100, R100 */
            else if ((cmd_buffer[0] == 'F' ||
                      cmd_buffer[0] == 'L' ||
                      cmd_buffer[0] == 'R' ||
											cmd_buffer[0] == 'A' ||
											cmd_buffer[0] == 'D' ||
											cmd_buffer[0] == 'B') &&
                     cmd_index >= 2)
            {
                int speed = 0;
                uint8_t valid = 1;

                for (uint8_t i = 1; i < cmd_index; i++)
                {
                    if (cmd_buffer[i] < '0' ||
                        cmd_buffer[i] > '9')
                    {
                        valid = 0;
                        break;
                    }

                    speed = speed * 10 +
                            (cmd_buffer[i] - '0');
                }

                if (valid && speed <= 150)
                {
                    /* F: Set both motors */
                    if (cmd_buffer[0] == 'F')
                    {
                        SetLeftTarget((float)speed);
                        SetRightTarget((float)speed);
                    }

                    /* L: Set left motor only */
                    else if (cmd_buffer[0] == 'L')
                    {
                        SetLeftTarget((float)speed);
                    }

                    /* R: Set right motor only */
                    else if (cmd_buffer[0] == 'R')
                    {
                        SetRightTarget((float)speed);
                    }
										
										/* A: Turn left */
										else if (cmd_buffer[0] == 'A')
										{
												SetLeftTarget((float)speed * 0.5f);
												SetRightTarget((float)speed);
										}

										/* D: Turn right */
										else if (cmd_buffer[0] == 'D')
										{
												SetLeftTarget((float)speed);
												SetRightTarget((float)speed * 0.5f);
										}
										
										/* B: Move backward */
										else if (cmd_buffer[0] == 'B')
										{
												SetLeftTarget(-(float)speed);
												SetRightTarget(-(float)speed);
										}

                    last_command_tick = HAL_GetTick();

                    HAL_UART_Transmit(&huart2,
                        (uint8_t *)"OK Target\r\n", 11, 100);
                }
                else
                {
                    HAL_UART_Transmit(&huart2,
                        (uint8_t *)"Invalid Speed\r\n", 15, 100);
                }
            }
            else
            {
                HAL_UART_Transmit(&huart2,
                    (uint8_t *)"Unknown Command\r\n", 17, 100);
            }

            cmd_index = 0;
        }
    }
    else
    {
        /* Store received character */
        if (cmd_index < sizeof(cmd_buffer) - 1)
        {
            cmd_buffer[cmd_index++] = (char)rx_data;
        }
        else
        {
            cmd_index = 0;
        }
    }
}

/* Stop both motors if communication times out */
if ((left_motor_active || right_motor_active) &&
    HAL_GetTick() - last_command_tick >
    MOTOR_COMMAND_TIMEOUT_MS)
{
    StopBothMotors();

    HAL_UART_Transmit(&huart2,
        (uint8_t *)"Timeout: Motors Stopped\r\n",
        25, 100);
}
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

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 3599;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 3599;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, MOTOR_R_EN_Pin|MOTOR_L_EN_Pin|RIGHT_R_EN_Pin|RIGHT_L_EN_Pin
                          |SERVO_YAW_Pin|SERVO_PITCH_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : MOTOR_R_EN_Pin MOTOR_L_EN_Pin RIGHT_R_EN_Pin RIGHT_L_EN_Pin
                           SERVO_YAW_Pin SERVO_PITCH_Pin */
  GPIO_InitStruct.Pin = MOTOR_R_EN_Pin|MOTOR_L_EN_Pin|RIGHT_R_EN_Pin|RIGHT_L_EN_Pin
                          |SERVO_YAW_Pin|SERVO_PITCH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}


/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        Servo_Tick();
    }
}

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
