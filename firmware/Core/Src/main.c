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
#include "ik.h"
#include "pid.h"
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
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
/* Plate center, in camera half pixels. */
static const int center_x = 160;
static const int center_y = 140;
static const int deadband = 10;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ===== 1. SERVOS: D13 (TIM2), D12 + D11 (TIM3), 50 Hz ===== */

/* 0..180 deg -> 500..2500 us */
static uint16_t deg_to_us(int degrees)
{
  if (degrees < 0) {
    degrees = 0;
  }
  if (degrees > 180) {
    degrees = 180;
  }
  return (uint16_t)(500 + degrees * 2000 / 180);
}

/* Start the next pulse now, after the current one (max 2500 us) ends. */
static void pulse_restart(TIM_TypeDef *tim)
{
  while (tim->CNT <= 2600) {
  }
  tim->EGR = TIM_EGR_UG;
}

static void servos_set_deg(int a, int b, int c)
{
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, deg_to_us(a - 10)); /* D13, -10 deg trim */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, deg_to_us(b));      /* D12 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, deg_to_us(c));      /* D11 */
  pulse_restart(TIM2);
  pulse_restart(TIM3);
}

/* Ends at 62 deg: plate level. */
static void servos_startup(void)
{
  servos_set_deg(95, 95, 95);
  HAL_Delay(600);
  servos_set_deg(10, 10, 10);
  HAL_Delay(600);
  servos_set_deg(62, 62, 62);
  HAL_Delay(1000);
}

static int float_to_deg(float degrees)
{
  int rounded;

  if (degrees < 0.0f) {
    return 0;
  }
  rounded = (int)(degrees + 0.5f);
  return rounded > 180 ? 180 : rounded;
}

/* ===== 2. UART: USART1 RX D2 <- camera, USART2 TX -> USB log ===== */

static void uart_init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_USART2_CLK_ENABLE();

  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = GPIO_AF7_USART1;
  gpio.Pin = GPIO_PIN_10;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio.Alternate = GPIO_AF7_USART2;
  gpio.Pin = GPIO_PIN_2;
  HAL_GPIO_Init(GPIOA, &gpio);

  /* 460800 (16 MHz / 35), must match kStm32Baud in ball_track.ino */
  USART1->CR1 = 0;
  USART1->BRR = 35;
  USART1->CR1 = USART_CR1_UE | USART_CR1_RE;

  USART2->CR1 = 0;
  USART2->BRR = 139;  /* 115200 */
  USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void log_char(char c)
{
  while ((USART2->SR & USART_SR_TXE) == 0) {
  }
  USART2->DR = (uint8_t)c;
}

static void log_str(const char *text)
{
  while (*text != '\0') {
    log_char(*text++);
  }
}

static void log_int(int value)
{
  char digits[11];
  int count = 0;

  if (value < 0) {
    log_char('-');
    value = -value;
  }
  do {
    digits[count++] = (char)('0' + value % 10);
    value /= 10;
  } while (value > 0);
  while (count > 0) {
    log_char(digits[--count]);
  }
}

/* ===== 3. CAMERA LINE: "x: 1, y: 2, ..." ===== */

/* Number after a label like "x:". Returns 0 if missing. */
static int read_labeled(const char *text, const char *key, int *out)
{
  const char *p = text;

  while (*p != '\0') {
    const char *k = key;
    const char *n = p;
    int boundary = (p == text) || p[-1] == ' ' || p[-1] == ',';

    if (boundary) {
      while (*k != '\0' && *n == *k) {
        n++;
        k++;
      }
      if (*k == '\0') {
        int sign = 1;
        int value = 0;
        int any = 0;

        while (*n == ' ') {
          n++;
        }
        if (*n == '-') {
          sign = -1;
          n++;
        }
        while (*n >= '0' && *n <= '9') {
          value = value * 10 + (*n - '0');
          any = 1;
          n++;
        }
        if (any) {
          *out = sign * value;
          return 1;
        }
        return 0;
      }
    }
    p++;
  }
  return 0;
}

/* Returns 1 when a full line with x and y arrived. */
static int camera_read(int *x, int *y)
{
  static char line[96];
  static int length = 0;
  int got = 0;

  while ((USART1->SR & USART_SR_RXNE) != 0) {
    char c = (char)(USART1->DR & 0xFF);

    if (c == '\n' || c == '\r') {
      int lx;
      int ly;

      line[length] = '\0';
      if (length > 0 && read_labeled(line, "x:", &lx) && read_labeled(line, "y:", &ly)) {
        *x = lx;
        *y = ly;
        got = 1;
      }
      length = 0;
    } else if (length < (int)sizeof(line) - 1) {
      line[length++] = c;
    }
  }
  return got;
}

/* ===== 4. CONTROL: error -> PID -> IK -> servos ===== */

static void control_step(int x, int y)
{
  int err_x = x - center_x;
  int err_y = y - center_y;
  float theta;  /* tilt amount */
  float phi;    /* tilt direction */
  float deg1;
  float deg2;
  float deg3;

  if (err_x >= -deadband && err_x <= deadband) {
    err_x = 0;
  }
  if (err_y >= -deadband && err_y <= deadband) {
    err_y = 0;
  }

  pid((float)err_x, (float)err_y, &theta, &phi);
  phi += 180.0f;
  if (phi >= 360.0f) {
    phi -= 360.0f;
  }

  if (ik_solve(theta, phi, &deg1, &deg2, &deg3)) {
    servos_set_deg(float_to_deg(deg1), float_to_deg(deg2), float_to_deg(deg3));
  }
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
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); /* PA5, D13 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); /* PA6, D12 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); /* PA7, D11 */

  servos_startup();
  uart_init();
  /* USER CODE END 2 */

   
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    static uint32_t last_ms = 0;
    static int have_last = 0;
    int x;
    int y;

    if (camera_read(&x, &y)) {
      uint32_t now_ms = HAL_GetTick();

      control_step(x, y);

      /* log "x y dt" for MATLAB */
      log_int(x);
      log_char(' ');
      log_int(y);
      log_char(' ');
      log_int(have_last ? (int)(now_ms - last_ms) : 0);
      log_str("\r\n");
      last_ms = now_ms;
      have_last = 1;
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  htim2.Init.Prescaler = 15;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 15;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
