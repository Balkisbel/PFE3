/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    lora_app.c — PersonalNode
  * @brief   LoRa raw TX : Fall + SOS + HR + SpO2
  *
  * ── ARCHITECTURE TIMERS ──────────────────────────────────────────────────────
  *
  * Tous les polling sont gérés par des UTIL_TIMER_PERIODIC.
  * Le RTC réveille le MCU depuis stop mode → le timer expire → callback exécuté.
  * HAL_GetTick() dans while(1) NE FONCTIONNE PAS en mode LPM stop.
  *
  *   AccTimer     50ms  PERIODIC → AccRead() + Fall_Update()
  *   HrTimer      10ms  PERIODIC → HrRead()
  *   DisplayTimer  3s   PERIODIC → DisplaySensorData()
  *   TxTimer      10s   PERIODIC → LoRa_Send(STATUS_OK)
  *
  * SOS  : bouton PA0 → HAL_GPIO_EXTI_Callback → PN_SOS_Trigger()
  *         → UTIL_SEQ_SetTask(SosTask) → exécuté par UTIL_SEQ_Run
  * FALL : détecté dans AccTimer callback → UTIL_SEQ_SetTask(FallTask)
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "platform.h"
#include "sys_app.h"
#include "lora_app.h"
#include "stm32_seq.h"
#include "stm32_timer.h"
#include "utilities_def.h"
#include "stm32_lpm.h"
#include "sys_conf.h"
#include "sys_sensors.h"

/* USER CODE BEGIN Includes */
#include "radio.h"
#include "app_config.h"
#include "stm32l0xx_hal.h"
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  PN_RADIO_IDLE = 0,
  PN_RADIO_TX_DONE,
  PN_RADIO_TX_TIMEOUT
} PnRadioState_t;
/* USER CODE END PTD */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
/* Radio callbacks */
static void OnTxDone    (void);
static void OnTxTimeout (void);
static void OnRxDone    (uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);
static void OnRxTimeout (void);
static void OnRxError   (void);

/* Timer callbacks (PERIODIC) */
static void OnAccTimer    (void *context);
static void OnHrTimer     (void *context);
static void OnDisplayTimer(void *context);
static void OnTxTimer     (void *context);

/* UTIL_SEQ task handlers */
static void SosTask  (void);
static void FallTask (void);
static void TxTask   (void);

/* Fall detection */
static void Fall_Update(float ax, float ay, float az);

/* LED */
static void LED_Blink(GPIO_TypeDef *port, uint16_t pin, uint8_t count, uint32_t ms);
/* USER CODE END PFP */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* Radio */
static volatile PnRadioState_t radioState = PN_RADIO_IDLE;
static uint8_t                 lastTxOk   = 0;
static RadioEvents_t           RadioEvents;

/* PERIODIC timers */
static UTIL_TIMER_Object_t AccTimer;
static UTIL_TIMER_Object_t HrTimer;
static UTIL_TIMER_Object_t DisplayTimer;
static UTIL_TIMER_Object_t TxTimer;

/* Fall detection state */
static uint8_t  inFreefall   = 0;
static uint32_t freefallTick = 0;
static uint8_t  fallPending  = 0;   /* flag ISR-safe pour UTIL_SEQ */

/* SOS flag (depuis IRQ bouton) */
static volatile uint8_t sosPending = 0;

/* USER CODE END PV */

/* ════════════════════════════════════════════════════════════════════════════
 * LoRaWAN_Init
 * ════════════════════════════════════════════════════════════════════════════ */
void LoRaWAN_Init(void)
{
  /* USER CODE BEGIN LoRaWAN_Init_1 */

  APP_LOG(TS_OFF, VLEVEL_M, "\r\n=== BOOT OK ===\r\n");
  APP_LOG(TS_OFF, VLEVEL_M, "PersonalNode %d -- %luMHz SF%d BW125\r\n",
          (int)MY_NODE_ID,
          (unsigned long)(PN_RF_FREQUENCY / 1000000UL),
          (int)PN_SPREADING_FACTOR);

  /* Init radio */
  RadioEvents.TxDone    = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone    = OnRxDone;
  RadioEvents.RxTimeout = OnRxTimeout;
  RadioEvents.RxError   = OnRxError;

  Radio.Init(&RadioEvents);
  Radio.SetChannel(PN_RF_FREQUENCY);
  Radio.SetTxConfig(
      MODEM_LORA, PN_TX_OUTPUT_POWER, 0,
      PN_BANDWIDTH, PN_SPREADING_FACTOR, PN_CODINGRATE,
      PN_PREAMBLE_LENGTH, false, true, 0, 0, false,
      PN_TX_TIMEOUT_MS);

  APP_LOG(TS_OFF, VLEVEL_M, "SX1276 ready\r\n");

  /* Init capteurs */
  SensorsInit();

  /* Affichage immédiat */
  AccRead();
  HrRead();
  DisplaySensorData();

  /*
   * ── Enregistrement des tâches UTIL_SEQ ──────────────────────────────────
   * SosTask  : envoi STATUS_SOS (déclenché par bouton PA0)
   * FallTask : envoi STATUS_FALL (déclenché par détection chute)
   * TxTask   : envoi STATUS_OK périodique (déclenché par TxTimer)
   */
  UTIL_SEQ_RegTask(1 << CFG_SEQ_Task_SOS,  UTIL_SEQ_RFU, SosTask);
  UTIL_SEQ_RegTask(1 << CFG_SEQ_Task_FALL, UTIL_SEQ_RFU, FallTask);
  UTIL_SEQ_RegTask(1 << CFG_SEQ_Task_TX,   UTIL_SEQ_RFU, TxTask);

  /*
   * ── Timers PERIODIC ──────────────────────────────────────────────────────
   *
   * PERIODIC = le RTC redémarre le timer automatiquement.
   * Compatible stop mode LPM : le MCU se réveille à chaque expiration.
   * NE PAS appeler UTIL_TIMER_Start() dans les callbacks.
   */

  /* AccTimer : 50ms — lecture accéléromètre + détection chute */
  UTIL_TIMER_Create(&AccTimer, 0xFFFFFFFFU, UTIL_TIMER_PERIODIC, OnAccTimer, NULL);
  UTIL_TIMER_SetPeriod(&AccTimer, PN_ACC_READ_PERIOD_MS);
  UTIL_TIMER_Start(&AccTimer);

  /* HrTimer : 10ms — lecture FIFO MAX30102 */
  UTIL_TIMER_Create(&HrTimer, 0xFFFFFFFFU, UTIL_TIMER_PERIODIC, OnHrTimer, NULL);
  UTIL_TIMER_SetPeriod(&HrTimer, PN_HR_READ_PERIOD_MS);
  UTIL_TIMER_Start(&HrTimer);

  /* DisplayTimer : 3s — affichage série */
  UTIL_TIMER_Create(&DisplayTimer, 0xFFFFFFFFU, UTIL_TIMER_PERIODIC, OnDisplayTimer, NULL);
  UTIL_TIMER_SetPeriod(&DisplayTimer, PN_PRINT_PERIOD_MS);
  UTIL_TIMER_Start(&DisplayTimer);

  /* TxTimer : 10s — uplink LoRa périodique */
  UTIL_TIMER_Create(&TxTimer, 0xFFFFFFFFU, UTIL_TIMER_PERIODIC, OnTxTimer, NULL);
  UTIL_TIMER_SetPeriod(&TxTimer, PN_TX_PERIOD_MS);
  UTIL_TIMER_Start(&TxTimer);

  APP_LOG(TS_OFF, VLEVEL_M,
          "Running -- TX every %ds, Display every %ds\r\n\r\n",
          (int)(PN_TX_PERIOD_MS / 1000),
          (int)(PN_PRINT_PERIOD_MS / 1000));

  /* Premier TX immédiat */
  UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_TX, CFG_SEQ_Prio_0);

  /* USER CODE END LoRaWAN_Init_1 */
}

/* Private functions ---------------------------------------------------------*/
/* USER CODE BEGIN PrFD */

/* ── Callbacks radio ─────────────────────────────────────────────────────── */
static void OnTxDone(void)    { Radio.Sleep(); radioState = PN_RADIO_TX_DONE;    }
static void OnTxTimeout(void) { Radio.Sleep(); radioState = PN_RADIO_TX_TIMEOUT; }
static void OnRxDone(uint8_t *p, uint16_t s, int16_t r, int8_t n)
{ (void)p;(void)s;(void)r;(void)n; }
static void OnRxTimeout(void) {}
static void OnRxError  (void) {}

/* ── Timer callbacks PERIODIC ────────────────────────────────────────────── */

/*
 * OnAccTimer — 50ms
 * Lit l'accéléromètre et met à jour la détection de chute.
 * Si chute détectée → programme FallTask dans le sequencer.
 */
static void OnAccTimer(void *context)
{
  (void)context;
  if (!acc_present) return;
  AccRead();
  Fall_Update(accData.acc_x, accData.acc_y, accData.acc_z);
  if (fallPending) {
    fallPending = 0;
    UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_FALL, CFG_SEQ_Prio_0);
  }
}

/*
 * OnHrTimer — 10ms
 * Lit le FIFO MAX30102 et met à jour l'algorithme HR/SpO2.
 */
static void OnHrTimer(void *context)
{
  (void)context;
  if (!hr_present) return;
  HrRead();
}

/*
 * OnDisplayTimer — 3s
 * Affiche les données sur série (identique à l'ancien Semtech).
 * S'exécute même en stop mode grâce au RTC.
 */
static void OnDisplayTimer(void *context)
{
  (void)context;
  HAL_GPIO_TogglePin(LED_HEARTBEAT_PORT, LED_HEARTBEAT_PIN);
  DisplaySensorData();
}

/*
 * OnTxTimer — 10s
 * Déclenche un TX STATUS_OK périodique via UTIL_SEQ.
 */
static void OnTxTimer(void *context)
{
  (void)context;
  UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_TX, CFG_SEQ_Prio_0);
}

/* ── UTIL_SEQ tasks ──────────────────────────────────────────────────────── */

/* SosTask — envoi STATUS_SOS suite au bouton PA0 */
static void SosTask(void)
{
  if (sosPending) {
    sosPending = 0;
    HAL_Delay(50);   /* anti-rebond */
    if (HAL_GPIO_ReadPin(SOS_BUTTON_PORT, SOS_BUTTON_PIN) == GPIO_PIN_RESET) {
      APP_LOG(TS_OFF, VLEVEL_M, "!!! SOS ALERT !!!\r\n");
      LED_Blink(LED_SOS_PORT, LED_SOS_PIN, 6, 100);
      AccRead(); HrRead();
      LoRa_Send(STATUS_SOS);
    }
  }
}

/* FallTask — envoi STATUS_FALL suite à détection chute */
static void FallTask(void)
{
  APP_LOG(TS_OFF, VLEVEL_M, "!!! FALL DETECTED !!!\r\n");
  LED_Blink(LED_SOS_PORT, LED_SOS_PIN, 10, 80);
  AccRead(); HrRead();
  LoRa_Send(STATUS_FALL);
}

/* TxTask — envoi STATUS_OK périodique */
static void TxTask(void)
{
  LoRa_Send(STATUS_OK);
}

/* ── Fall detection ──────────────────────────────────────────────────────── */
static void Fall_Update(float ax, float ay, float az)
{
  float tvm2 = ax*ax + ay*ay + az*az;
  const float ff2  = PN_FREE_FALL_THRESHOLD_MG * PN_FREE_FALL_THRESHOLD_MG;
  const float imp2 = PN_IMPACT_THRESHOLD_MG    * PN_IMPACT_THRESHOLD_MG;

  if (!inFreefall) {
    if (tvm2 < ff2) { inFreefall = 1; freefallTick = HAL_GetTick(); }
  } else {
    if (tvm2 > imp2) {
      fallPending = 1;   /* UTIL_SEQ_SetTask() appelé dans OnAccTimer */
      inFreefall  = 0;
    } else if ((HAL_GetTick() - freefallTick) > PN_FALL_WINDOW_MS) {
      inFreefall = 0;
    }
  }
}

/* ── LED ─────────────────────────────────────────────────────────────────── */
static void LED_Blink(GPIO_TypeDef *port, uint16_t pin, uint8_t count, uint32_t ms)
{
  for (uint8_t i = 0; i < count; i++) {
    HAL_GPIO_TogglePin(port, pin); HAL_Delay(ms);
  }
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

/* ════════════════════════════════════════════════════════════════════════════
 * LoRa_Send — construit et envoie le paquet 11 bytes
 * ════════════════════════════════════════════════════════════════════════════ */
void LoRa_Send(uint8_t status)
{
  uint8_t payload[PKT_SIZE];

  payload[PKT_I_TYPE]   = PKT_TYPE_FULL;
  payload[PKT_I_ID]     = (uint8_t)MY_NODE_ID;
  payload[PKT_I_STATUS] = status;
  payload[PKT_I_BPM]    = !hr_present      ? 255 :
                           hrData.bpm_valid ? hrData.bpm : 0;
  payload[PKT_I_AX_H]   = (uint8_t)((uint16_t)accData.raw_x >> 8);
  payload[PKT_I_AX_L]   = (uint8_t)(accData.raw_x & 0xFF);
  payload[PKT_I_AY_H]   = (uint8_t)((uint16_t)accData.raw_y >> 8);
  payload[PKT_I_AY_L]   = (uint8_t)(accData.raw_y & 0xFF);
  payload[PKT_I_AZ_H]   = (uint8_t)((uint16_t)accData.raw_z >> 8);
  payload[PKT_I_AZ_L]   = (uint8_t)(accData.raw_z & 0xFF);
  payload[PKT_I_SPO2]   = hrData.spo2_valid ? hrData.spo2 : 0;

  const char *st[] = {"OK", "FALL", "SOS"};
  APP_LOG(TS_ON, VLEVEL_M,
          "[LoRa] TX node=%d status=%s HR:%s(%dbpm) SpO2:%s(%d%%)"
          " | X:%d Y:%d Z:%d\r\n",
          (int)MY_NODE_ID, status < 3 ? st[status] : "?",
          !hr_present       ? "N/A" : (hrData.bpm_valid  ? "OK" : "--"),
          (int)payload[PKT_I_BPM],
          !hr_present       ? "N/A" : (hrData.spo2_valid ? "OK" : "--"),
          (int)payload[PKT_I_SPO2],
          (int)accData.raw_x, (int)accData.raw_y, (int)accData.raw_z);

  radioState = PN_RADIO_IDLE;
  Radio.Send(payload, PKT_SIZE);

  uint32_t deadline = HAL_GetTick() + (uint32_t)PN_TX_TIMEOUT_MS + 500U;
  while (radioState == PN_RADIO_IDLE && HAL_GetTick() < deadline) { __NOP(); }

  if (radioState == PN_RADIO_TX_DONE) {
    APP_LOG(TS_ON, VLEVEL_L, "[LoRa] TX done\r\n");
    lastTxOk = 1;
  } else {
    APP_LOG(TS_ON, VLEVEL_L, "[LoRa] TX timeout\r\n");
    lastTxOk = 0;
  }
}

uint8_t LoRa_LastTxOk(void) { return lastTxOk; }

/* ── API publique appelée depuis main.c (HAL_GPIO_EXTI_Callback) ─────────── */
void PN_SOS_Trigger(void)
{
  sosPending = 1;
  UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_SOS, CFG_SEQ_Prio_0);
}

/* USER CODE END PrFD */