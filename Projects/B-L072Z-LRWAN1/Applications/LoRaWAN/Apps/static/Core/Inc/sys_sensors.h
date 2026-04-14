/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sys_sensors.h
  * @brief   Mine monitoring sensors + buzzer + alerts
  *
  * PLACE IN: Core/Inc/sys_sensors.h
  * REPLACES: original sys_sensors.h
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __SENSORS_H__
#define __SENSORS_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/**
  * Sensor data parameters -- kept for ST stack compatibility
  */
typedef struct
{
  float    pressure;
  float    temperature;
  float    humidity;
  int32_t  latitude;
  int32_t  longitude;
  int16_t  altitudeGps;
  int16_t  altitudeBar;
  /* USER CODE BEGIN sensor_t */
  /* USER CODE END sensor_t */
} sensor_t;

/* USER CODE BEGIN ET */

/* ── Environmental data ───────────────────────────────────────────────────── */
typedef struct {
  int16_t  temperature;   /* degC x10 */
  uint16_t humidity;      /* %    x10 */
  uint16_t pressure;      /* hPa  x10 */
} EnvData_t;

/* ── Motion data (vibration + tilt) ──────────────────────────────────────── */
typedef struct {
  float acc_x, acc_y, acc_z;
  float vibration;
  float angle_x, angle_y;
  float angle_total;
  bool  alert_vibration;
  bool  alert_vibration_crit;
  bool  alert_tilt;
  bool  alert_tilt_crit;
} MotionData_t;

/* ── Gas data (MQ2) ──────────────────────────────────────────────────────── */
typedef struct {
  uint16_t adc_raw;
  float    rs_ro_ratio;
  float    ppm;
  bool     alert_gas;
  bool     alert_critical;
  bool     alert_explosive;
} GasData_t;

/* ── Exported globals ─────────────────────────────────────────────────────── */
extern EnvData_t    envData;
extern MotionData_t motionData;
extern GasData_t    gasData;
extern uint8_t      mq2_initialized;
extern uint8_t      mq2_preheated;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
/* USER CODE END EC */

/* External variables --------------------------------------------------------*/
/* USER CODE BEGIN EV */
/* USER CODE END EV */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
/* Macros to split float into integer and first decimal */
#define FLOAT_INT(x)   ((int32_t)(x))
#define FLOAT_DEC1(x)  ((int32_t)(((x) - (int32_t)(x)) * 10))
/* USER CODE END EM */

/* Exported functions prototypes----------------------------------------------*/
int32_t EnvSensors_Init( void );
int32_t EnvSensors_Read( sensor_t *sensor_data );

/* USER CODE BEGIN EFP */
/* ── Mine sensor functions ─────────────────────────────────────────────────  */
void SensorsInit    ( void );
void EnvRead        ( void );
void MotionRead     ( void );
void GasRead        ( void );
void MQ2_Calibrate  ( void );

/* ── Display + alert functions ─────────────────────────────────────────────  */
void DisplaySensorData( void );
void DisplayAlertes   ( void );
void ProcessAlertes   ( void );
/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __SENSORS_H__ */