/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    lora_app.c
  * @author  MCD Application Team
  * @brief   Application of the LRWAN Middleware — PersonalNode LoRa raw TX
  *
  * ── DIFFÉRENCES vs nœud statique ────────────────────────────────────────────
  * Nœud statique          → Nœud personnel
  * LmHandlerInit()        → Radio.Init() + Radio.SetTxConfig()
  * LmHandlerSend()        → Radio.Send(payload, 11)
  * OTAA join              → pas de join
  * CayenneLpp payload     → paquet 11 bytes custom
  * UTIL_SEQ tasks MAC     → aucune tâche UTIL_SEQ
  *
  * Le squelette ST est conservé à l'identique.
  * Le code mine est injecté dans les USER CODE sections uniquement.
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
/* USER CODE END Includes */

/* External variables ---------------------------------------------------------*/
/* USER CODE BEGIN EV */
/* USER CODE END EV */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef enum {
  PN_RADIO_IDLE = 0,
  PN_RADIO_TX_DONE,
  PN_RADIO_TX_TIMEOUT
} PnRadioState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static void OnTxDone    (void);
static void OnTxTimeout (void);
static void OnRxDone    (uint8_t *payload, uint16_t size,
                         int16_t rssi, int8_t snr);
static void OnRxTimeout (void);
static void OnRxError   (void);
/* USER CODE END PFP */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

static volatile PnRadioState_t radioState = PN_RADIO_IDLE;
static uint8_t                 lastTxOk   = 0;
static RadioEvents_t           RadioEvents;

/* USER CODE END PV */

/* Exported functions ---------------------------------------------------------*/
/* USER CODE BEGIN EF */
/* USER CODE END EF */

/* ════════════════════════════════════════════════════════════════════════════
 * LoRaWAN_Init  (appelée par MX_LoRaWAN_Init dans app_lorawan.c)
 * ════════════════════════════════════════════════════════════════════════════ */
void LoRaWAN_Init(void)
{
  /* USER CODE BEGIN LoRaWAN_Init_1 */

  /* Log démarrage (identique ancien Semtech) */
  APP_LOG(TS_OFF, VLEVEL_M, "\r\n=== BOOT OK ===\r\n");
  APP_LOG(TS_OFF, VLEVEL_M, "PersonalNode %d -- LoRa raw TX\r\n",
          (int)MY_NODE_ID);
  APP_LOG(TS_OFF, VLEVEL_M, "%luMHz SF%d BW125 CR4/5\r\n",
          (unsigned long)(PN_RF_FREQUENCY / 1000000UL),
          (int)PN_SPREADING_FACTOR);

  /* Init radio SX1276 en mode LoRa raw TX */
  RadioEvents.TxDone    = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone    = OnRxDone;
  RadioEvents.RxTimeout = OnRxTimeout;
  RadioEvents.RxError   = OnRxError;

  Radio.Init(&RadioEvents);
  Radio.SetChannel(PN_RF_FREQUENCY);
  Radio.SetTxConfig(
      MODEM_LORA,
      PN_TX_OUTPUT_POWER,
      0,
      PN_BANDWIDTH,
      PN_SPREADING_FACTOR,
      PN_CODINGRATE,
      PN_PREAMBLE_LENGTH,
      false,   /* fixed length OFF */
      true,    /* CRC ON */
      0, 0,
      false,   /* IQ inversion OFF */
      PN_TX_TIMEOUT_MS
  );

  APP_LOG(TS_OFF, VLEVEL_M, "SX1276 ready\r\n");

  /* Init capteurs LSM303AGR + MAX30102 */
  SensorsInit();

  APP_LOG(TS_OFF, VLEVEL_M,
          "Running -- TX every %ds\r\n\r\n",
          (int)(PN_TX_PERIOD_MS / 1000));

  /* USER CODE END LoRaWAN_Init_1 */
}

/* Private functions ---------------------------------------------------------*/
/* USER CODE BEGIN PrFD */

/* ── Callbacks radio ─────────────────────────────────────────────────────── */
static void OnTxDone(void)
{
  Radio.Sleep();
  radioState = PN_RADIO_TX_DONE;
}

static void OnTxTimeout(void)
{
  Radio.Sleep();
  radioState = PN_RADIO_TX_TIMEOUT;
}

static void OnRxDone(uint8_t *payload, uint16_t size,
                     int16_t rssi, int8_t snr)
{
  (void)payload; (void)size; (void)rssi; (void)snr;
  /* Nœud personnel TX only */
}

static void OnRxTimeout(void) {}
static void OnRxError  (void) {}

/* ════════════════════════════════════════════════════════════════════════════
 * LoRa_Send
 *
 * Construit le paquet 11 bytes et l'envoie via Radio.Send().
 * Log identique à l'ancien main.c Semtech :
 *   [LoRa] TX node=X status=Y HR:Z(Nbpm) SpO2:W(M%) | X:x Y:y Z:z
 * ════════════════════════════════════════════════════════════════════════════ */
void LoRa_Send(uint8_t status)
{
  uint8_t payload[PKT_SIZE];

  payload[PKT_I_TYPE]   = PKT_TYPE_FULL;
  payload[PKT_I_ID]     = (uint8_t)MY_NODE_ID;
  payload[PKT_I_STATUS] = status;

  /* BPM : 255 si capteur absent (comme ancien code), 0 si pas encore valide */
  payload[PKT_I_BPM]  = !hr_present      ? 255 :
                         hrData.bpm_valid ? hrData.bpm : 0;

  payload[PKT_I_AX_H] = (uint8_t)((uint16_t)accData.raw_x >> 8);
  payload[PKT_I_AX_L] = (uint8_t)(accData.raw_x & 0xFF);
  payload[PKT_I_AY_H] = (uint8_t)((uint16_t)accData.raw_y >> 8);
  payload[PKT_I_AY_L] = (uint8_t)(accData.raw_y & 0xFF);
  payload[PKT_I_AZ_H] = (uint8_t)((uint16_t)accData.raw_z >> 8);
  payload[PKT_I_AZ_L] = (uint8_t)(accData.raw_z & 0xFF);

  payload[PKT_I_SPO2] = hrData.spo2_valid ? hrData.spo2 : 0;

  /* Log identique ancien Semtech */
  const char *st[] = {"OK", "FALL", "SOS"};
  APP_LOG(TS_ON, VLEVEL_M,
          "[LoRa] TX node=%d status=%s HR:%s(%dbpm) SpO2:%s(%d%%)"
          " | X:%d Y:%d Z:%d\r\n",
          (int)MY_NODE_ID,
          status < 3 ? st[status] : "?",
          !hr_present       ? "N/A" : (hrData.bpm_valid  ? "OK" : "--"),
          (int)payload[PKT_I_BPM],
          !hr_present       ? "N/A" : (hrData.spo2_valid ? "OK" : "--"),
          (int)payload[PKT_I_SPO2],
          (int)accData.raw_x, (int)accData.raw_y, (int)accData.raw_z);

  radioState = PN_RADIO_IDLE;
  Radio.Send(payload, PKT_SIZE);

  /* Attente non-bloquante */
  uint32_t deadline = HAL_GetTick() + (uint32_t)PN_TX_TIMEOUT_MS + 500U;
  while (radioState == PN_RADIO_IDLE && HAL_GetTick() < deadline)
  {
    __NOP();
  }

  if (radioState == PN_RADIO_TX_DONE) {
    APP_LOG(TS_ON, VLEVEL_L, "[LoRa] TX done\r\n");
    lastTxOk = 1;
  } else {
    APP_LOG(TS_ON, VLEVEL_L, "[LoRa] TX timeout\r\n");
    lastTxOk = 0;
  }
}

uint8_t LoRa_LastTxOk(void)
{
  return lastTxOk;
}

/* USER CODE END PrFD */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/