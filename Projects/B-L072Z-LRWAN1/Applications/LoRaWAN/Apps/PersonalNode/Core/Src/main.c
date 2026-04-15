/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "app_lorawan.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sys_app.h"
#include "sys_sensors.h"
#include "lora_app.h"
#include "app_config.h"
#include <stdint.h>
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

static volatile uint8_t sosTriggered = 0;

/* Détection de chute */
static uint8_t  inFreefall   = 0;
static uint32_t freefallTick = 0;
static uint8_t  fallDetected = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Fall_Update    (float ax, float ay, float az);
static void LED_Blink_Mine (GPIO_TypeDef *port, uint16_t pin,
                             uint8_t count, uint32_t ms);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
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
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_LoRaWAN_Init();

  /* USER CODE BEGIN 2 */

  /* LED init */
  HAL_GPIO_WritePin(LED_SOS_PORT,       LED_SOS_PIN,       GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_HEARTBEAT_PORT, LED_HEARTBEAT_PIN, GPIO_PIN_RESET);

  /* Premier envoi immédiat */
  AccRead();
  HrRead();
  LoRa_Send(STATUS_OK);

  uint32_t lastAccTick   = HAL_GetTick();
  uint32_t lastHrTick    = HAL_GetTick();
  uint32_t lastPrintTick = HAL_GetTick();
  uint32_t lastTxTick    = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    MX_LoRaWAN_Process();

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    /* ── Accéléromètre + détection de chute ─────────────────────────── */
    if (acc_present && (now - lastAccTick) >= PN_ACC_READ_PERIOD_MS)
    {
      lastAccTick = now;
      AccRead();
      Fall_Update(accData.acc_x, accData.acc_y, accData.acc_z);
    }

    /* ── HR / SpO2 ───────────────────────────────────────────────────── */
    if (hr_present && (now - lastHrTick) >= PN_HR_READ_PERIOD_MS)
    {
      lastHrTick = now;
      HrRead();
    }

    /* ── Affichage série (toutes les 3s comme l'ancien) ──────────────── */
    if ((now - lastPrintTick) >= PN_PRINT_PERIOD_MS)
    {
      lastPrintTick = now;
      HAL_GPIO_TogglePin(LED_HEARTBEAT_PORT, LED_HEARTBEAT_PIN);
      DisplaySensorData();
    }

    /* ── SOS (bouton PA0) ────────────────────────────────────────────── */
    if (sosTriggered)
    {
      sosTriggered = 0;
      HAL_Delay(50);   /* anti-rebond */
      if (HAL_GPIO_ReadPin(SOS_BUTTON_PORT, SOS_BUTTON_PIN) == GPIO_PIN_RESET)
      {
        APP_LOG(TS_OFF, VLEVEL_M, "!!! SOS ALERT !!!\r\n");
        LED_Blink_Mine(LED_SOS_PORT, LED_SOS_PIN, 6, 100);
        AccRead(); HrRead();
        LoRa_Send(STATUS_SOS);
        lastTxTick = HAL_GetTick();
      }
    }

    /* ── Chute détectée ──────────────────────────────────────────────── */
    if (acc_present && fallDetected)
    {
      fallDetected = 0;
      APP_LOG(TS_OFF, VLEVEL_M, "!!! FALL DETECTED !!!\r\n");
      LED_Blink_Mine(LED_SOS_PORT, LED_SOS_PIN, 10, 80);
      AccRead(); HrRead();
      LoRa_Send(STATUS_FALL);
      lastTxTick = HAL_GetTick();
    }

    /* ── Uplink périodique (toutes les 10s) ─────────────────────────── */
    now = HAL_GetTick();
    if ((now - lastTxTick) >= PN_TX_PERIOD_MS)
    {
      lastTxTick = now;
      LoRa_Send(STATUS_OK);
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

  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSEState            = RCC_HSE_OFF;
  RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLLMUL_6;
  RCC_OscInitStruct.PLL.PLLDIV          = RCC_PLLDIV_3;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  while (__HAL_PWR_GET_FLAG(PWR_FLAG_VOS) != RESET) {}

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                     RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) { Error_Handler(); }
}

/* USER CODE BEGIN 4 */

/* ── Détection de chute ─────────────────────────────────────────────────── */
static void Fall_Update(float ax, float ay, float az)
{
  float tvm2 = ax*ax + ay*ay + az*az;
  const float ff2  = PN_FREE_FALL_THRESHOLD_MG * PN_FREE_FALL_THRESHOLD_MG;
  const float imp2 = PN_IMPACT_THRESHOLD_MG    * PN_IMPACT_THRESHOLD_MG;

  if (!inFreefall) {
    if (tvm2 < ff2) { inFreefall = 1; freefallTick = HAL_GetTick(); }
  } else {
    if (tvm2 > imp2) {
      fallDetected = 1; inFreefall = 0;
    } else if ((HAL_GetTick() - freefallTick) > PN_FALL_WINDOW_MS) {
      inFreefall = 0;
    }
  }
}

/* ── Clignotement LED ───────────────────────────────────────────────────── */
static void LED_Blink_Mine(GPIO_TypeDef *port, uint16_t pin,
                            uint8_t count, uint32_t ms)
{
  for (uint8_t i = 0; i < count; i++) {
    HAL_GPIO_TogglePin(port, pin);
    HAL_Delay(ms);
  }
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

/* ── Bouton SOS — EXTI callback (PA0) ───────────────────────────────────── */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == SOS_BUTTON_PIN) {
    sosTriggered = 1;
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
  __disable_irq();
  while (1) {}
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  while (1) {}
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/