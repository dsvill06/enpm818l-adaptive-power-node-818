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
#include "adxl345.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  uint32_t id;
  uint32_t ts_ms;
  uint8_t  n_samples;
  int16_t  peak_mg;
  uint8_t  policy;  /* 0=always-on 1=fixed-stop 2=adapt-normal 3=adapt-low-v */
} EventRecord;

typedef enum { NODE_IDLE=0, NODE_HOLDOFF=1, NODE_ACTIVE_WINDOW=2 } NodeState;
typedef enum {
  POL_ALWAYS_ON=0, POL_FIXED_STOP=1,
  POL_ADAPT_NORMAL=2, POL_ADAPT_LOW_V=3
} PolicyID;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Select exactly ONE configuration before building: */
#define CONFIG_A          /* A = always-on baseline   */
/* #define CONFIG_B */    /* B = fixed Stop            */
/* #define CONFIG_C */    /* C = adaptive policy       */

#if !defined(CONFIG_A) && !defined(CONFIG_B) && !defined(CONFIG_C)
#error "Define exactly one of CONFIG_A, CONFIG_B, or CONFIG_C"
#endif

#define N_SAMPLES        5u    /* XYZ captures per event         */
#define SAMPLE_MS        10u   /* ms between samples (100 Hz)    */
#define INACT_THRESH     3u    /* 3 × 62.5 mg = 187.5 mg         */
#define INACT_TIME_S     1u    /* seconds of quiet = burst end   */
#define V_LOW_MV      2900u   /* enter low-V policy below this  */
#define V_HIGH_MV     3050u   /* exit  low-V policy above this  */
#define ACTIVE_WIN_MS 2000u   /* Config C: stay awake after tap */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t  motionFlag     = 0;
volatile uint8_t  buttonFlag     = 0;
uint32_t          eventCount     = 0;
NodeState         nodeState      = NODE_IDLE;
PolicyID          policyID       = POL_ALWAYS_ON;
uint32_t          activeWinStart = 0;
uint32_t          simVoltage_mv  = 0; /* non-zero: injected VCC for threshold tests */
#if defined(CONFIG_B)
uint8_t           activeConfig   = 1;
#elif defined(CONFIG_C)
uint8_t           activeConfig   = 2;
#else
uint8_t           activeConfig   = 0;
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void     say(const char *s);
static void     log_event(const EventRecord *e);
static uint32_t measure_vcc_mv(void);
static void     capture_event(EventRecord *e);
static void     stop_enter(void);
static void     clock_restore(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void say(const char *s) {
  uint16_t len = strlen(s);
  HAL_UART_Transmit(&huart2, (uint8_t *)s, len, 100);  /* USB / ST-Link    */
  HAL_UART_Transmit(&huart1, (uint8_t *)s, len, 100);  /* PA9 → Uno pin 10 */
}

static void beep(void) {
  for (int i = 0; i < 150; i++) {
    HAL_GPIO_WritePin(MARKER_GPIO_Port, MARKER_Pin, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(MARKER_GPIO_Port, MARKER_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin) {
  if (pin == GPIO_PIN_10) motionFlag = 1;  /* activity or inactivity from ADXL345 */
  if (pin == GPIO_PIN_13) buttonFlag = 1;  /* B1 user button on PC13              */
}

static void log_event(const EventRecord *e) {
  char m[128];
  snprintf(m, sizeof m,
    "EVT id=%lu ts=%lums n=%u peak=%dmg pol=%u\r\n",
    (unsigned long)e->id, (unsigned long)e->ts_ms,
    e->n_samples, (int)e->peak_mg, (unsigned)e->policy);
  say(m);
}

static uint32_t measure_vcc_mv(void) {
  if (simVoltage_mv != 0) return simVoltage_mv;  /* injected for threshold testing */
  ADC_ChannelConfTypeDef cfg = {0};
  cfg.Channel      = ADC_CHANNEL_VREFINT;        /* HAL enables TSVREFE automatically */
  cfg.Rank         = 1;
  cfg.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  HAL_ADC_ConfigChannel(&hadc1, &cfg);
  HAL_Delay(1);                                  /* VREFINT startup > 10 µs */
  HAL_ADC_Start(&hadc1);
  if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) return 3300UL;
  uint32_t raw = HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return (raw > 0u) ? (1210UL * 4096UL) / raw : 3300UL;
}

static void capture_event(EventRecord *e) {
  uint8_t src;
  adxl_read_int_source(&src);  /* clear ADXL interrupt latch */
  e->ts_ms    = HAL_GetTick();
  e->n_samples = 0;
  e->peak_mg  = 0;
  for (uint8_t i = 0; i < N_SAMPLES; i++) {
    int16_t x, y, z;
    adxl_read_xyz(&x, &y, &z);
    int16_t mag = (int16_t)(((int32_t)abs(x) + abs(y) + abs(z)) * 39 / 10);
    if (mag > e->peak_mg) e->peak_mg = mag;
    e->n_samples++;
    if (i < N_SAMPLES - 1u) HAL_Delay(SAMPLE_MS);
  }
  e->id = ++eventCount;
}

__attribute__((unused))
static void clock_restore(void) {
  /* After Stop, HSI is active. Restore PLL and re-init I2C. */
  SystemClock_Config();
  MX_I2C1_Init();
}

__attribute__((unused))
static void stop_enter(void) {
  if (motionFlag) return;  /* pending event: skip sleep to avoid missing it */
  say("[STOP]\r\n");
  HAL_SuspendTick();
  HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
  /* execution resumes here after EXTI wake */
  HAL_ResumeTick();
  clock_restore();
  say("[WAKE]\r\n");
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
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  {
    char m[80];
    if (adxl_init(&hi2c1, 3) != 0) {  /* 3 × 62.5 mg = 187.5 mg activity threshold */
      say("ADXL345 not found - check wiring\r\n");
      while (1) { HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin); HAL_Delay(150); }
    }
    adxl_set_inactivity(INACT_THRESH, INACT_TIME_S);
    adxl_arm_activity();
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_10);
    motionFlag = 0;

#if defined(CONFIG_A)
    policyID = POL_ALWAYS_ON;
    say("=== Config A: always-on ===\r\n");
#elif defined(CONFIG_B)
    policyID = POL_FIXED_STOP;
    say("=== Config B: fixed Stop ===\r\n");
#elif defined(CONFIG_C)
    policyID = POL_ADAPT_NORMAL;
    say("=== Config C: adaptive ===\r\n");
#endif

    snprintf(m, sizeof m, "ADXL345 0x%02X ready. VCC=%lumV\r\n",
             adxl_addr(), (unsigned long)measure_vcc_mv());
    say(m);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* heartbeat every 5 s — confirms UART is alive regardless of motion */
    {
      static uint32_t lastHB = 0;
      if (HAL_GetTick() - lastHB >= 5000) {
        lastHB = HAL_GetTick();
        say("HB\r\n");
      }
    }

    /* ---- Button: cycle Config A → B → C → A ---- */
    if (buttonFlag) {
      buttonFlag = 0;
      static uint32_t lastPress = 0;
      if (HAL_GetTick() - lastPress >= 500) {        /* 500 ms debounce */
        lastPress    = HAL_GetTick();
        activeConfig = (activeConfig + 1) % 3;
        nodeState    = NODE_IDLE;
        policyID     = (activeConfig == 0) ? POL_ALWAYS_ON  :
                       (activeConfig == 1) ? POL_FIXED_STOP : POL_ADAPT_NORMAL;
        adxl_arm_activity();
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_10);
        motionFlag = 0;
        if      (activeConfig == 0) say("=== Config A: always-on ===\r\n");
        else if (activeConfig == 1) say("=== Config B: fixed Stop ===\r\n");
        else                        say("=== Config C: adaptive ===\r\n");
      }
    }

    if (activeConfig == 0) {
      /* ---- Config A: always-on ---- */
      if (motionFlag) {
        motionFlag = 0;
        if (nodeState == NODE_IDLE) {
          HAL_GPIO_WritePin(MARKER_GPIO_Port, MARKER_Pin, GPIO_PIN_SET);
          EventRecord e = {0}; e.policy = POL_ALWAYS_ON;
          capture_event(&e);
          log_event(&e);
          beep();
          HAL_GPIO_WritePin(MARKER_GPIO_Port, MARKER_Pin, GPIO_PIN_RESET);
          adxl_arm_inactivity();
          motionFlag = 0;
          nodeState = NODE_HOLDOFF;
          say("STATE->HOLDOFF\r\n");
        } else if (nodeState == NODE_HOLDOFF) {
          adxl_arm_activity();
          nodeState = NODE_IDLE;
          say("STATE->IDLE\r\n");
        }
      }
    } else if (activeConfig == 1) {
      /* ---- Config B: fixed Stop ---- */
      if (motionFlag) {
        motionFlag = 0;
        if (nodeState == NODE_IDLE) {
          HAL_GPIO_WritePin(MARKER_GPIO_Port, MARKER_Pin, GPIO_PIN_SET);
          EventRecord e = {0}; e.policy = POL_FIXED_STOP;
          capture_event(&e);
          log_event(&e);
          beep();
          HAL_GPIO_WritePin(MARKER_GPIO_Port, MARKER_Pin, GPIO_PIN_RESET);
          adxl_arm_inactivity();
          motionFlag = 0;
          nodeState = NODE_HOLDOFF;
          say("STATE->HOLDOFF\r\n");
        } else if (nodeState == NODE_HOLDOFF) {
          adxl_arm_activity();
          nodeState = NODE_IDLE;
          say("STATE->IDLE\r\n");
        }
      }
      stop_enter();
    } else {
      /* ---- Config C: adaptive ---- */
      if (motionFlag) {
        motionFlag = 0;
        if (nodeState != NODE_HOLDOFF) {
          HAL_GPIO_WritePin(MARKER_GPIO_Port, MARKER_Pin, GPIO_PIN_SET);
          EventRecord e = {0}; e.policy = policyID;
          capture_event(&e);
          log_event(&e);
          beep();
          HAL_GPIO_WritePin(MARKER_GPIO_Port, MARKER_Pin, GPIO_PIN_RESET);
          adxl_arm_inactivity();
          motionFlag = 0;
          nodeState = NODE_HOLDOFF;
          say("STATE->HOLDOFF\r\n");
        } else {
          adxl_arm_activity();
          nodeState = NODE_ACTIVE_WINDOW;
          activeWinStart = HAL_GetTick();
          say("STATE->ACTIVE_WIN\r\n");
        }
      }

      /* Adaptive policy: check voltage every 5 s and active-window expiry */
      {
        static uint32_t lastVccCheck = 0;
        static uint32_t vcc = 3300;
        if (HAL_GetTick() - lastVccCheck >= 5000) {
          lastVccCheck = HAL_GetTick();
          vcc = measure_vcc_mv();
        }
        if (policyID != POL_ADAPT_LOW_V && vcc < V_LOW_MV) {
          policyID = POL_ADAPT_LOW_V;
          adxl_set_odr(ADXL_ODR_12_5HZ);
          say("POL->LOW_V\r\n");
        } else if (policyID == POL_ADAPT_LOW_V && vcc > V_HIGH_MV) {
          policyID = POL_ADAPT_NORMAL;
          adxl_set_odr(ADXL_ODR_100HZ);
          say("POL->NORMAL\r\n");
        }
        if (nodeState == NODE_ACTIVE_WINDOW &&
            (HAL_GetTick() - activeWinStart) > ACTIVE_WIN_MS) {
          nodeState = NODE_IDLE;
          say("STATE->IDLE (win expired)\r\n");
        }
      }

      if (nodeState == NODE_ACTIVE_WINDOW) {
        __WFI();
      } else {
        stop_enter();
      }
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  huart2.Init.BaudRate = 115200;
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|MARKER_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin MARKER_Pin */
  GPIO_InitStruct.Pin = LD2_Pin|MARKER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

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
