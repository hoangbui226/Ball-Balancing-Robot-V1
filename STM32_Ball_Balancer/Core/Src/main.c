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
static const int deadband = 10;
static int ball_x = 160;
static int ball_y = 140;
static int err_x = 0;
static int err_y = 0;
/* Timing of the last camera line, for the debug print. */
static int esp_q_us = 0;          /* ESP32: frame timestamp -> start of locate() */
static int esp_det_us = 0;        /* ESP32: locate() */
static int esp_frame_ms = 0;      /* ESP32: between the timestamps of the last two frames the driver handed over */
static uint32_t rx_first_us = 0;  /* STM32: first byte of the line arrived */
static uint32_t rx_end_us = 0;    /* STM32: newline arrived */
static uint32_t rx_lost = 0;      /* USART1 overruns: bytes lost because the loop was busy */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
static uint32_t servos_set_deg(uint8_t a, uint8_t b, uint8_t c);
static void servos_startup(void);
static void uart_cam_init(void);
static int filter_x_y(int x, int y);
static int uart_poll(void);
static uint8_t float_to_deg(float degrees);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static uint16_t deg_to_us(uint8_t degrees)
{
  if (degrees > 180) {
    degrees = 180;
  }
  return (uint16_t)(500 + ((uint32_t)degrees * 2000) / 180);
}

/* Start the new pulse now instead of at the next 20 ms period. Returns the microseconds waited.
   A running pulse (max 2500 us) is never cut short: below 2600 us, busy-wait until it has ended
   (at most 2.6 ms, no camera line is due then). The update also loads the new compare values. */
static uint32_t pulse_restart(TIM_TypeDef *tim)
{
  uint32_t start = tim->CNT;

  while (tim->CNT <= 2600) {
  }
  tim->EGR = TIM_EGR_UG;
  return start <= 2600 ? 2600u - start : 0;
}

/* Returns the longest wait, in microseconds, before the new pulses start.
   The two timers are waited for one after the other, so TIM3 starts after both waits. */
static uint32_t servos_set_deg(uint8_t a, uint8_t b, uint8_t c)
{
  uint32_t wait2;
  uint32_t wait3;

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, deg_to_us(a - 10)); /* PA5, D13 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, deg_to_us(b)); /* PA6, D12 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, deg_to_us(c)); /* PA7, D11 */
  wait2 = pulse_restart(TIM2);
  wait3 = pulse_restart(TIM3);
  return wait2 + wait3;
}

/* Ends on 62, the pose the plate is leveled to. Runs before uart_cam_init,
   so no camera lines are read during the hold. */
static void servos_startup(void) {
	servos_set_deg(95, 95, 95);
	HAL_Delay(600);
	servos_set_deg(10, 10, 10);
	HAL_Delay(600);
	servos_set_deg(62, 62, 62);
	HAL_Delay(1000);
}

/* ESP32 GPIO1 TX -> PA10 D2 USART1 RX. */
static void uart_cam_init(void)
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

  /* Camera USART1: 16 MHz clock, 460800 baud (16e6 / 35 = 457143, 0.8% off), oversampling 16.
     Must match kStm32Baud in ball_track.ino. 921600 would be 2.1% off on HSI, too close to the limit. */
  USART1->CR1 = 0;
  USART1->BRR = 35;
  USART1->CR1 = USART_CR1_UE | USART_CR1_RE;

  /* Debug USART2 stays at 115200. */
  USART2->CR1 = 0;
  USART2->BRR = 139;
  USART2->CR1 = USART_CR1_UE | USART_CR1_TE;
}

// send character to UART
static void uart_tx(char c)
{
  while ((USART2->SR & USART_SR_TXE) == 0) {
  }
  USART2->DR = (uint8_t)c;
}

static void uart_write_str(const char *text)
{
  while (*text != '\0') {
    uart_tx(*text++);
  }
}

/* Microseconds since boot. SysTick is the 1 ms HAL tick. */
static uint32_t time_us(void)
{
  uint32_t ms;
  uint32_t ticks;
  uint32_t load = SysTick->LOAD + 1u;

  do {
    ms = HAL_GetTick();
    ticks = SysTick->VAL;
  } while (ms != HAL_GetTick());
  return ms * 1000u + ((load - ticks) * 1000u) / load;
}

// write integer to UART
static void uart_write_int(int value)
{
  char digits[8];
  int count = 0;

  if (value < 0) {
    uart_tx('-');
    value = -value;
  }
  if (value == 0) {
    uart_tx('0');
    return;
  }
  while (value > 0 && count < 8) {
    digits[count++] = (char)('0' + (value % 10));
    value /= 10;
  }
  while (count > 0) {
    uart_tx(digits[--count]);
  }
}

// write microseconds as milliseconds with one decimal, e.g. 1530 -> "1.5"
static void uart_write_ms(uint32_t us)
{
  uart_write_int((int)(us / 1000u));
  uart_tx('.');
  uart_tx((char)('0' + (us % 1000u) / 100u));
}

// Read the number after a label such as "x:" or "dt:".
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

static uint8_t float_to_deg(float degrees)
{
  int rounded;

  if (degrees < 0.0f) {
    return 0;
  }
  rounded = (int)(degrees + 0.5f);
  if (rounded > 180) {
    return 180;
  }
  return (uint8_t)rounded;
}

static int filter_x_y(int x, int y)
{
  ball_x += (x - ball_x) * 10 / 10;
  ball_y += (y - ball_y) * 10 / 10;
  err_x = ball_x - 160;
  err_y = ball_y - 140;
  if (err_x >= -deadband && err_x <= deadband) {
    err_x = 0;
  }
  if (err_y >= -deadband && err_y <= deadband) {
    err_y = 0;
  }
  return 1;
}

static int uart_poll(void)
{
  static char line[96];
  static int length = 0;
  int got = 0;

  while ((USART1->SR & USART_SR_RXNE) != 0) {
    char c;
    if ((USART1->SR & USART_SR_ORE) != 0) {
      rx_lost++;  /* cleared by the DR read below */
    }
    c = (char)(USART1->DR & 0xFF);
    if (c == '\n' || c == '\r') {
      if (length > 0) {
        int x = 0;
        int y = 0;
        line[length] = '\0';
        if (read_labeled(line, "x:", &x) && read_labeled(line, "y:", &y)) {
          rx_end_us = time_us();
          esp_q_us = 0;
          esp_det_us = 0;
          esp_frame_ms = 0;
          read_labeled(line, "frame:", &esp_frame_ms);
          read_labeled(line, "q:", &esp_q_us);
          read_labeled(line, "det:", &esp_det_us);
          filter_x_y(x, y);
          got = 1;
        }
        length = 0;
      }
    } else if (length < (int)sizeof(line) - 1) {
      if (length == 0) {
        rx_first_us = time_us();
      }
      line[length++] = c;
    }
  }
  return got;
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
  uart_cam_init();
   /* USER CODE END 2 */

   
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (uart_poll()) {
      static uint32_t last_us = 0;
      static int have_us = 0;
      float theta_deg;
      float phi_deg;
      float deg1;
      float deg2;
      float deg3;
      uint32_t now_us = time_us();
      uint32_t dt_ms = 0;

      if (have_us) {
        dt_ms = (now_us - last_us) / 1000u;
      }
      last_us = now_us;
      have_us = 1;

      pid((float)err_x, (float)err_y, &theta_deg, &phi_deg);
      phi_deg += 180.0f;
      if (phi_deg >= 360.0f) {
        phi_deg -= 360.0f;
      }
      uint32_t pwm_wait_us = 0;
      uint32_t pulse_us = 0;
      if (ik_solve(theta_deg, phi_deg, &deg1, &deg2, &deg3)) {
        pwm_wait_us = servos_set_deg(float_to_deg(deg1), float_to_deg(deg2), float_to_deg(deg3));
        /* A servo knows the new angle only when its pulse ends, so the longest pulse counts. */
        pulse_us = TIM2->CCR1;
        if (TIM3->CCR1 > pulse_us) pulse_us = TIM3->CCR1;
        if (TIM3->CCR2 > pulse_us) pulse_us = TIM3->CCR2;
      }
      uint32_t calc_us = time_us() - rx_end_us;
      uint32_t uart_us = rx_end_us - rx_first_us;
      uint32_t total_us = (uint32_t)esp_q_us + (uint32_t)esp_det_us + uart_us + calc_us + pwm_wait_us + pulse_us;

      /* First three numbers stay "x y dt" for the MATLAB scripts (sscanf "%f %f %f").
         dt: milliseconds between two received position lines. The first line is 0.
         Then, in ms: frame = between the last two frames the ESP32 camera driver handed over
         (frame about dt: frames never reached the sketch; frame 17 but dt 50: the sketch skipped them),
         cam = frame timestamp -> locate() start, det = locate(), uart = line on the wire,
         calc = PID + IK + set PWM, pwm = wait for the next pulse to start, pulse = longest new pulse,
         total = sum = frame timestamp -> every servo has its new angle. lost = USART1 overruns since boot. */
      uart_write_int(ball_x);
      uart_write_str(" ");
      uart_write_int(ball_y);
      uart_write_str(" ");
      uart_write_int((int)dt_ms);
      uart_write_str(" | frame ");
      uart_write_int(esp_frame_ms);
      uart_write_str(" cam ");
      uart_write_ms((uint32_t)esp_q_us);
      uart_write_str(" det ");
      uart_write_ms((uint32_t)esp_det_us);
      uart_write_str(" uart ");
      uart_write_ms(uart_us);
      uart_write_str(" calc ");
      uart_write_ms(calc_us);
      uart_write_str(" pwm ");
      uart_write_ms(pwm_wait_us);
      uart_write_str(" pulse ");
      uart_write_ms(pulse_us);
      uart_write_str(" | total ");
      uart_write_ms(total_us);
      uart_write_str(" lost ");
      uart_write_int((int)rx_lost);
      uart_write_str("\r\n");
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
