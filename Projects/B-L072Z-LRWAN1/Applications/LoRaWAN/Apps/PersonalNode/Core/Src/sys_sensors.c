/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sys_sensors.c
  * @author  MCD Application Team
  * @brief   Manages the sensors on the application — PersonalNode
  *          LSM303AGR (ACC/chute) + MAX30102 (HR+SpO2)
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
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
#include "stdint.h"
#include "sys_conf.h"
#include "sys_sensors.h"

/* USER CODE BEGIN Includes */
#include "sys_app.h"
#include "app_config.h"
#include "b_l072z_lrwan1_bus.h"
#include "stm32l0xx_hal.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* External variables ---------------------------------------------------------*/
/* USER CODE BEGIN EV */
/* USER CODE END EV */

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

AccData_t accData;
HrData_t  hrData;
uint8_t   acc_present = 0;
uint8_t   hr_present  = 0;

/* ── Buffers algorithme HR/SpO2 ─────────────────────────────────────────── */
static float    redBuffer[PN_MAX_SAMPLES];
static float    irBuffer [PN_MAX_SAMPLES];
static uint16_t sampleIndex = 0;
static uint16_t sampleCount = 0;
static float    irDc   = 0, redDc  = 0;
static float    maxVal = 0, minVal = 0;
static uint32_t lastBeatTime = 0;
static uint8_t  beatDetected = 0;
static uint32_t bpmBuf[PN_BPM_BUFFER_SIZE];
static uint8_t  bpmBufIdx = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static void     I2C_WriteReg    (uint8_t devAddr, uint8_t reg, uint8_t val);
static uint8_t  I2C_ReadReg     (uint8_t devAddr, uint8_t reg);
static void     I2C_ReadRegs    (uint8_t devAddr, uint8_t reg,
                                  uint8_t *buf, uint8_t len);
static uint8_t  ACC_Init_Local  (void);
static uint8_t  MAX30102_Init_Local(void);
static void     MAX30102_ReadBoth(uint32_t *red, uint32_t *ir);
/* USER CODE END PFP */

/* Exported functions --------------------------------------------------------*/

int32_t EnvSensors_Init(void)
{
  /* USER CODE BEGIN EnvSensors_Init */
  SensorsInit();
  return 0;
  /* USER CODE END EnvSensors_Init */
}

int32_t EnvSensors_Read(sensor_t *sensor_data)
{
  /* USER CODE BEGIN EnvSensors_Read */
  /* Non utilisé sur le nœud personnel (pas de HTS221/LPS22HB) */
  if (sensor_data != NULL) {
    sensor_data->temperature = 0.0f;
    sensor_data->humidity    = 0.0f;
    sensor_data->pressure    = 0.0f;
  }
  return 0;
  /* USER CODE END EnvSensors_Read */
}

/* USER CODE BEGIN EF */
/* USER CODE END EF */

/* Private Functions Definition -----------------------------------------------*/
/* USER CODE BEGIN PrFD */

/* ── Helpers I2C (BSP) ───────────────────────────────────────────────────── */
static void I2C_WriteReg(uint8_t devAddr, uint8_t reg, uint8_t val)
{
  BSP_I2C1_WriteReg(devAddr, reg, &val, 1);
}

static uint8_t I2C_ReadReg(uint8_t devAddr, uint8_t reg)
{
  uint8_t val = 0;
  BSP_I2C1_ReadReg(devAddr, reg, &val, 1);
  return val;
}

static void I2C_ReadRegs(uint8_t devAddr, uint8_t reg,
                          uint8_t *buf, uint8_t len)
{
  BSP_I2C1_ReadReg(devAddr, reg, buf, len);
}

/* ════════════════════════════════════════════════════════════════════════════
 * LSM303AGR — accéléromètre
 * ════════════════════════════════════════════════════════════════════════════ */
static uint8_t ACC_Init_Local(void)
{
  uint8_t who = I2C_ReadReg(ACC_ADDR_WRITE, ACC_REG_WHO_AM_I);
  if (who == 0x33) {
    I2C_WriteReg(ACC_ADDR_WRITE, ACC_CTRL_REG1, ACC_CTRL_REG1_VAL);
    I2C_WriteReg(ACC_ADDR_WRITE, ACC_CTRL_REG4, ACC_CTRL_REG4_VAL);
    APP_LOG(TS_OFF, VLEVEL_M, "LSM303AGR ready\r\n");
    return 1;
  }
  APP_LOG(TS_OFF, VLEVEL_M,
          "[WARN] LSM303AGR not found (0x%02X) -- ACC disabled\r\n",
          (unsigned)who);
  return 0;
}

void AccRead(void)
{
  if (!acc_present) return;

  uint8_t status = I2C_ReadReg(ACC_ADDR_WRITE, ACC_STATUS_REG);
  if (!(status & 0x08)) return;   /* ZYXDA pas prêt */

  uint8_t raw[6] = {0};
  I2C_ReadRegs(ACC_ADDR_WRITE, ACC_OUT_X_L, raw, 6);

  int16_t rx = (int16_t)((raw[1] << 8) | raw[0]) >> 4;
  int16_t ry = (int16_t)((raw[3] << 8) | raw[2]) >> 4;
  int16_t rz = (int16_t)((raw[5] << 8) | raw[4]) >> 4;

  accData.acc_x = (float)rx * ACC_SENSITIVITY_MG;
  accData.acc_y = (float)ry * ACC_SENSITIVITY_MG;
  accData.acc_z = (float)rz * ACC_SENSITIVITY_MG;
  accData.raw_x = (int16_t)accData.acc_x;
  accData.raw_y = (int16_t)accData.acc_y;
  accData.raw_z = (int16_t)accData.acc_z;

  float norm = sqrtf(accData.acc_x * accData.acc_x +
                     accData.acc_y * accData.acc_y +
                     accData.acc_z * accData.acc_z);
  accData.vibration = fabsf(norm - 1000.0f);

  accData.angle_x = atan2f(accData.acc_x,
      sqrtf(accData.acc_y * accData.acc_y + accData.acc_z * accData.acc_z))
      * 180.0f / (float)M_PI;
  accData.angle_y = atan2f(accData.acc_y,
      sqrtf(accData.acc_x * accData.acc_x + accData.acc_z * accData.acc_z))
      * 180.0f / (float)M_PI;
  accData.angle_total = sqrtf(accData.angle_x * accData.angle_x +
                              accData.angle_y * accData.angle_y);
}

/* ════════════════════════════════════════════════════════════════════════════
 * MAX30102 — HR + SpO2
 * ════════════════════════════════════════════════════════════════════════════ */
static void MAX30102_ReadBoth(uint32_t *red, uint32_t *ir)
{
  uint8_t raw[6];
  I2C_ReadRegs(MAX30102_ADDR_WRITE, MAX30102_REG_FIFO_DATA, raw, 6);
  *red = ((uint32_t)(raw[0] & 0x03) << 16) |
         ((uint32_t)raw[1] << 8) | (uint32_t)raw[2];
  *ir  = ((uint32_t)(raw[3] & 0x03) << 16) |
         ((uint32_t)raw[4] << 8) | (uint32_t)raw[5];
}

static uint8_t MAX30102_Init_Local(void)
{
  I2C_WriteReg(MAX30102_ADDR_WRITE, MAX30102_REG_MODE_CONFIG, 0x40);
  HAL_Delay(100);
  uint8_t partId = I2C_ReadReg(MAX30102_ADDR_WRITE, MAX30102_REG_PART_ID);
  if (partId == 0x15) {
    I2C_WriteReg(MAX30102_ADDR_WRITE, MAX30102_REG_MODE_CONFIG,  0x03);
    I2C_WriteReg(MAX30102_ADDR_WRITE, MAX30102_REG_FIFO_CONFIG,  0x10);
    I2C_WriteReg(MAX30102_ADDR_WRITE, MAX30102_REG_SPO2_CONFIG,  0x6B);
    I2C_WriteReg(MAX30102_ADDR_WRITE, MAX30102_REG_LED1_PA,      0xFF);
    I2C_WriteReg(MAX30102_ADDR_WRITE, MAX30102_REG_LED2_PA,      0xFF);
    I2C_WriteReg(MAX30102_ADDR_WRITE, MAX30102_REG_FIFO_WR_PTR,  0x00);
    I2C_WriteReg(MAX30102_ADDR_WRITE, MAX30102_REG_FIFO_RD_PTR,  0x00);
    memset(bpmBuf, 0, sizeof(bpmBuf));
    APP_LOG(TS_OFF, VLEVEL_M,
            "MAX30102 ready (part ID 0x%02X)\r\n", (unsigned)partId);
    return 1;
  }
  APP_LOG(TS_OFF, VLEVEL_M,
          "[WARN] MAX30102 not found (0x%02X) -- HR/SpO2 disabled\r\n",
          (unsigned)partId);
  return 0;
}

void HrRead(void)
{
  if (!hr_present) return;

  uint8_t wrPtr = I2C_ReadReg(MAX30102_ADDR_WRITE, MAX30102_REG_FIFO_WR_PTR);
  uint8_t rdPtr = I2C_ReadReg(MAX30102_ADDR_WRITE, MAX30102_REG_FIFO_RD_PTR);
  uint8_t n = (wrPtr >= rdPtr) ? (wrPtr - rdPtr) : (32 - rdPtr + wrPtr);

  for (uint8_t i = 0; i < n; i++)
  {
    uint32_t red, ir;
    MAX30102_ReadBoth(&red, &ir);
    float fRed = (float)red;
    float fIr  = (float)ir;

    /* Doigt absent */
    if (fIr < 50000.0f) {
      sampleCount = 0;
      hrData.bpm_valid = 0; hrData.spo2_valid = 0;
      hrData.finger_present = 0;
      beatDetected = 0; lastBeatTime = 0;
      irDc = 0; redDc = 0; maxVal = 0; minVal = 0;
      continue;
    }
    hrData.finger_present = 1;

    /* Filtre DC */
    if (sampleCount == 0) { irDc = fIr; redDc = fRed; }
    else {
      irDc  = irDc  * (1.0f - PN_DC_FILTER_ALPHA) + fIr  * PN_DC_FILTER_ALPHA;
      redDc = redDc * (1.0f - PN_DC_FILTER_ALPHA) + fRed * PN_DC_FILTER_ALPHA;
    }
    float irAc  = fIr  - irDc;
    float redAc = fRed - redDc;

    redBuffer[sampleIndex] = redAc;
    irBuffer [sampleIndex] = irAc;
    sampleIndex = (sampleIndex + 1) % PN_MAX_SAMPLES;
    if (sampleCount < PN_MAX_SAMPLES) sampleCount++;

    /* Détection pic → BPM */
    if (sampleCount > 10) {
      if (irAc > maxVal) maxVal = irAc;
      if (irAc < minVal) minVal = irAc;
      float thr = (maxVal - minVal) * PN_PEAK_THRESHOLD;

      if (!beatDetected && irAc > thr) {
        beatDetected = 1;
        uint32_t now = HAL_GetTick();
        if (lastBeatTime != 0) {
          uint32_t interval = now - lastBeatTime;
          if (interval > (60000U / (uint32_t)PN_MAX_BPM) &&
              interval < (60000U / (uint32_t)PN_MIN_BPM)) {
            bpmBuf[bpmBufIdx % PN_BPM_BUFFER_SIZE] = 60000U / interval;
            bpmBufIdx++;
            if (bpmBufIdx >= PN_BPM_BUFFER_SIZE) {
              uint32_t sum = 0;
              for (uint8_t j = 0; j < PN_BPM_BUFFER_SIZE; j++)
                sum += bpmBuf[j];
              hrData.bpm = (uint8_t)(sum / PN_BPM_BUFFER_SIZE);
              hrData.bpm_valid = 1;
            }
          }
        }
        lastBeatTime = now;
      } else if (beatDetected && irAc < -thr) {
        beatDetected = 0;
      }
      if ((HAL_GetTick() % 5000U) < 10U) { maxVal = 0; minVal = 0; }
    }
  }

  /* SpO2 */
  if (sampleCount >= (uint16_t)PN_SPO2_MIN_SAMPLES && hrData.bpm_valid) {
    uint16_t start = (sampleIndex + PN_MAX_SAMPLES - PN_SPO2_MIN_SAMPLES)
                     % PN_MAX_SAMPLES;
    float sumR = 0.0f, sumI = 0.0f;
    for (uint8_t i = 0; i < PN_SPO2_MIN_SAMPLES; i++) {
      uint16_t idx = (start + i) % PN_MAX_SAMPLES;
      sumR += fabsf(redBuffer[idx]);
      sumI += fabsf(irBuffer [idx]);
    }
    if (sumI > 0.0f) {
      int spo2 = (int)(110.0f - 25.0f * (sumR / sumI));
      if (spo2 < 70)  spo2 = 70;
      if (spo2 > 100) spo2 = 100;
      hrData.spo2 = (uint8_t)spo2; hrData.spo2_valid = 1;
    }
  }
}

/* ════════════════════════════════════════════════════════════════════════════
 * SensorsInit
 * ════════════════════════════════════════════════════════════════════════════ */
void SensorsInit(void)
{
  BSP_I2C1_Init();
  acc_present = ACC_Init_Local();
  hr_present  = MAX30102_Init_Local();
  memset(&accData, 0, sizeof(accData));
  memset(&hrData,  0, sizeof(hrData));
}

/* ════════════════════════════════════════════════════════════════════════════
 * DisplaySensorData
 *
 * Log identique à l'ancien main.c Semtech :
 *   ACC X:xxxx.x Y:xxxx.x Z:xxxx.x mg | HR: N bpm | SpO2: N%
 *
 * FIX: snprintf + APP_LOG unique pour éviter "expected '}' before else"
 *      causé par la macro APP_LOG do{...}while(0) suivie d'un else.
 * ════════════════════════════════════════════════════════════════════════════ */
void DisplaySensorData(void)
{
  char line[160];

  int16_t xi = accData.raw_x;
  int16_t xd = (int16_t)((xi < 0 ? -xi : xi) % 10);
  int16_t yi = accData.raw_y;
  int16_t yd = (int16_t)((yi < 0 ? -yi : yi) % 10);
  int16_t zi = accData.raw_z;
  int16_t zd = (int16_t)((zi < 0 ? -zi : zi) % 10);

  if (acc_present)
  {
    if (hr_present)
    {
      if (hrData.bpm_valid && hrData.spo2_valid)
      {
        snprintf(line, sizeof(line),
                 "ACC X:%4d.%d Y:%4d.%d Z:%4d.%d mg"
                 " | HR: %d bpm | SpO2: %d%%\r\n",
                 xi, xd, yi, yd, zi, zd,
                 (int)hrData.bpm, (int)hrData.spo2);
      }
      else if (hrData.bpm_valid)
      {
        snprintf(line, sizeof(line),
                 "ACC X:%4d.%d Y:%4d.%d Z:%4d.%d mg"
                 " | HR: %d bpm | SpO2: --\r\n",
                 xi, xd, yi, yd, zi, zd, (int)hrData.bpm);
      }
      else if (hrData.spo2_valid)
      {
        snprintf(line, sizeof(line),
                 "ACC X:%4d.%d Y:%4d.%d Z:%4d.%d mg"
                 " | HR: -- | SpO2: %d%%\r\n",
                 xi, xd, yi, yd, zi, zd, (int)hrData.spo2);
      }
      else
      {
        snprintf(line, sizeof(line),
                 "ACC X:%4d.%d Y:%4d.%d Z:%4d.%d mg"
                 " | HR: -- | SpO2: --\r\n",
                 xi, xd, yi, yd, zi, zd);
      }
    }
    else
    {
      snprintf(line, sizeof(line),
               "ACC X:%4d.%d Y:%4d.%d Z:%4d.%d mg | HR: disabled\r\n",
               xi, xd, yi, yd, zi, zd);
    }
  }
  else
  {
    snprintf(line, sizeof(line),
             "ACC: disabled | HR: %s\r\n",
             !hr_present      ? "disabled" :
             hrData.bpm_valid ? "OK" : "--");
  }

  APP_LOG(TS_OFF, VLEVEL_M, "%s", line);
}

/* USER CODE END PrFD */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/