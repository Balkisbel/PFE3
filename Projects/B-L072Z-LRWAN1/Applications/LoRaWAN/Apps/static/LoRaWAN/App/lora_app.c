/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    lora_app.c — Nœud statique
  * @brief   Underground Mine Monitoring
  *
  * ── FLUX CORRIGÉ ──────────────────────────────────────────────────────────
  *   1. Join LoRaWAN (OTAA)
  *   2. Après join, ouverture de la réception des nœuds personnels (raw LoRa)
  *   3. Réception PN → fermeture de la RX → envoi LoRaWAN
  *   4. Après confirmation, réouverture de la RX PN
  *   5. Pas d'envoi périodique, pas de conflit radio
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "platform.h"
#include "Region.h"
#include "sys_app.h"
#include "lora_app.h"
#include "stm32_seq.h"
#include "stm32_timer.h"
#include "utilities_def.h"
#include "lora_app_version.h"
#include "lorawan_version.h"
#include "lora_info.h"
#include "LmHandler.h"
#include "stm32_lpm.h"
#include "adc_if.h"
#include "sys_conf.h"
#include "CayenneLpp.h"
#include "sys_sensors.h"

/* USER CODE BEGIN Includes */
#include "radio.h"
#include "app_config.h"
#include <string.h>
#include <math.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint8_t  node_id;
    uint8_t  status;
    uint8_t  bpm;
    uint8_t  spo2;
    int16_t  acc_x, acc_y, acc_z;
    int16_t  rssi;
    int8_t   snr;
    uint8_t  valid;
    uint8_t  urgent;
} PersonalNodeData_t;

typedef enum { PN_RX_IDLE=0, PN_RX_DONE, PN_RX_TIMEOUT, PN_RX_ERROR } PnRxState_t;

#define PN_I_TYPE   0
#define PN_I_ID     1
#define PN_I_STATUS 2
#define PN_I_BPM    3
#define PN_I_AX_H   4
#define PN_I_AX_L   5
#define PN_I_AY_H   6
#define PN_I_AY_L   7
#define PN_I_AZ_H   8
#define PN_I_AZ_L   9
#define PN_I_SPO2   10
/* USER CODE END PTD */

/* Private function prototypes -----------------------------------------------*/
static void SendTxData        (void);
static void OnJoinRequest     (LmHandlerJoinParams_t *joinParams);
static void OnTxData          (LmHandlerTxParams_t *params);
static void OnRxData          (LmHandlerAppData_t *appData, LmHandlerRxParams_t *params);
static void OnMacProcessNotify(void);

/* USER CODE BEGIN PFP */
static void OnTxTimerLedEvent    (void *context);
static void OnRxTimerLedEvent    (void *context);
static void OnJoinTimerLedEvent  (void *context);
static void OnJoinRetryTimerEvent(void *context);
static void OnAlertTimer         (void *context);
static void PersonalNodeRxProcess(void);
static void PN_RxOpen            (void);
static void PN_RxClose           (void);
static PersonalNodeData_t *FindOrCreateNode(uint8_t id);
static void PN_PrintTable        (void);
static void PN_OnRxDone   (uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);
static void PN_OnRxTimeout(void);
static void PN_OnRxError  (void);
static void PN_OnTxDone   (void);
static void PN_OnTxTimeout(void);
static void SystemInitOnce(void);
/* USER CODE END PFP */

/* Private variables ---------------------------------------------------------*/
static ActivationType_t ActivationType = LORAWAN_DEFAULT_ACTIVATION_TYPE;

static LmHandlerCallbacks_t LmHandlerCallbacks =
{
  .GetBatteryLevel = GetBatteryLevel,
  .GetTemperature  = GetTemperatureLevel,
  .GetUniqueId     = GetUniqueId,
  .GetDevAddr      = GetDevAddr,
  .OnMacProcess    = OnMacProcessNotify,
  .OnJoinRequest   = OnJoinRequest,
  .OnTxData        = OnTxData,
  .OnRxData        = OnRxData
};

static LmHandlerParams_t LmHandlerParams =
{
  .ActiveRegion    = ACTIVE_REGION,
  .DefaultClass    = LORAWAN_DEFAULT_CLASS,
  .AdrEnable       = LORAWAN_ADR_STATE,
  .TxDatarate      = LORAWAN_DEFAULT_DATA_RATE,
  .PingPeriodicity = LORAWAN_DEFAULT_PING_SLOT_PERIODICITY
};

/* USER CODE BEGIN PV */
static uint8_t             AppDataBuffer[LORAWAN_APP_DATA_BUFFER_MAX_SIZE];
static LmHandlerAppData_t  AppData       = { 0, 0, AppDataBuffer };
static uint8_t             AppLedStateOn = RESET;
static UTIL_TIMER_Object_t TxLedTimer;
static UTIL_TIMER_Object_t RxLedTimer;
static UTIL_TIMER_Object_t JoinLedTimer;
static UTIL_TIMER_Object_t JoinRetryTimer;

static PersonalNodeData_t   pn_table[PN_MAX_NODES];
static uint8_t              pn_count  = 0;
static volatile uint8_t     rx_active = 0;
static volatile bool        isJoined  = false;
static volatile PnRxState_t pnRxState = PN_RX_IDLE;
static uint8_t              pnRxBuf[PN_PKT_SIZE];
static uint16_t             pnRxSize  = 0;
static int16_t              pnRxRssi  = 0;
static int8_t               pnRxSnr   = 0;

static uint8_t pn_radio_initialized = 0;
static bool    tx_in_progress = false;

static RadioEvents_t RxEvents = {
    .TxDone    = PN_OnTxDone,
    .TxTimeout = PN_OnTxTimeout,
    .RxDone    = PN_OnRxDone,
    .RxTimeout = PN_OnRxTimeout,
    .RxError   = PN_OnRxError,
};

static UTIL_TIMER_Object_t AlertTimer;
/* USER CODE END PV */

/* ════════════════════════════════════════════════════════════════════════════
 * LoRaWAN_Init — appelée par MX_LoRaWAN_Init()
 * ════════════════════════════════════════════════════════════════════════════ */
void LoRaWAN_Init(void)
{
    static bool first = true;
    if (first) {
        SystemInitOnce();
        first = false;
    }
}

/* ─────────────────────────────────────────────────────────────────────────
 * SystemInitOnce — initialisation unique au démarrage
 * ───────────────────────────────────────────────────────────────────────── */
static void SystemInitOnce(void)
{
  LED_Init(LED_BLUE);
  LED_Init(LED_RED1);
  LED_Init(LED_RED2);

  APP_LOG(TS_OFF, VLEVEL_M, "\r\n========================================\r\n");
  APP_LOG(TS_OFF, VLEVEL_M, "  Underground Mine Monitoring\r\n");
  APP_LOG(TS_OFF, VLEVEL_M, "  Join → RX PN → TX LoRaWAN → RX PN...\r\n");
  APP_LOG(TS_OFF, VLEVEL_M, "========================================\r\n\r\n");

  APP_LOG(TS_OFF, VLEVEL_M, "APP_VERSION:        V%X.%X.%X\r\n",
          (uint8_t)(__LORA_APP_VERSION >> __APP_VERSION_MAIN_SHIFT),
          (uint8_t)(__LORA_APP_VERSION >> __APP_VERSION_SUB1_SHIFT),
          (uint8_t)(__LORA_APP_VERSION >> __APP_VERSION_SUB2_SHIFT));
  APP_LOG(TS_OFF, VLEVEL_M, "MW_LORAWAN_VERSION: V%X.%X.%X\r\n",
          (uint8_t)(__LORAWAN_VERSION >> __APP_VERSION_MAIN_SHIFT),
          (uint8_t)(__LORAWAN_VERSION >> __APP_VERSION_SUB1_SHIFT),
          (uint8_t)(__LORAWAN_VERSION >> __APP_VERSION_SUB2_SHIFT));

  UTIL_TIMER_Create(&TxLedTimer,   0xFFFFFFFFU, UTIL_TIMER_ONESHOT,  OnTxTimerLedEvent,   NULL);
  UTIL_TIMER_Create(&RxLedTimer,   0xFFFFFFFFU, UTIL_TIMER_ONESHOT,  OnRxTimerLedEvent,   NULL);
  UTIL_TIMER_Create(&JoinLedTimer, 0xFFFFFFFFU, UTIL_TIMER_PERIODIC, OnJoinTimerLedEvent, NULL);
  UTIL_TIMER_SetPeriod(&TxLedTimer,   500);
  UTIL_TIMER_SetPeriod(&RxLedTimer,   500);
  UTIL_TIMER_SetPeriod(&JoinLedTimer, 500);

  /* Enregistrement des tâches LoRaWAN */
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_LmHandlerProcess),
                    UTIL_SEQ_RFU, LmHandlerProcess);
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent),
                    UTIL_SEQ_RFU, SendTxData);
  /* Tâche de réception personnelle */
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_PersonalNodeRxProcess),
                    UTIL_SEQ_RFU, PersonalNodeRxProcess);

  SensorsInit();
  EnvRead(); MotionRead(); GasRead();
  DisplaySensorData();

  UTIL_TIMER_Create(&AlertTimer, 0xFFFFFFFFU, UTIL_TIMER_PERIODIC, OnAlertTimer, NULL);
  UTIL_TIMER_SetPeriod(&AlertTimer, 1000);
  UTIL_TIMER_Start(&AlertTimer);

  memset(pn_table, 0, sizeof(pn_table));
  pn_radio_initialized = 0;

  APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] Ready %dMHz SF%d BW125\r\n",
          PN_FREQUENCY / 1000000, PN_SF);

  UTIL_TIMER_Create(&JoinRetryTimer, JOIN_RETRY_DELAY_MS,
                    UTIL_TIMER_ONESHOT, OnJoinRetryTimerEvent, NULL);

  /* Initialisation de la pile LoRaWAN (join immédiat) */
  LoraInfo_Init();
  LmHandlerInit(&LmHandlerCallbacks);
  LmHandlerConfigure(&LmHandlerParams);
  LmHandlerJoin(ActivationType);

  /* Pas de timer périodique pour l'envoi */
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);
}

/* USER CODE BEGIN PB_Callbacks */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  switch (GPIO_Pin) {
    case USER_BUTTON_PIN:
      if (!tx_in_progress && isJoined) {
        UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent),
                          CFG_SEQ_Prio_0);
      }
      break;
    default: break;
  }
}
/* USER CODE END PB_Callbacks */

/* ─────────────────────────────────────────────────────────────────────────
 * OnRxData — downlink LoRaWAN (optionnel)
 * ───────────────────────────────────────────────────────────────────────── */
static void OnRxData(LmHandlerAppData_t *appData, LmHandlerRxParams_t *params)
{
  /* USER CODE BEGIN OnRxData_1 */
  if ((appData != NULL) || (params != NULL))
  {
    LED_On(LED_BLUE);
    UTIL_TIMER_Start(&RxLedTimer);
    static const char *slotStr[] = {
        "1","2","C","C Multicast","B Ping-Slot","B Multicast Ping-Slot"
    };
    APP_LOG(TS_OFF, VLEVEL_M,
            "\r\n###### ========== MCPS-Indication ==========\r\n");
    APP_LOG(TS_OFF, VLEVEL_H,
            "###### D/L FRAME:%04d | SLOT:%s | PORT:%d | DR:%d | RSSI:%d | SNR:%d\r\n",
            params->DownlinkCounter, slotStr[params->RxSlot],
            appData->Port, params->Datarate, params->Rssi, params->Snr);
    switch (appData->Port) {
      case LORAWAN_SWITCH_CLASS_PORT:
        if (appData->BufferSize == 1)
          switch (appData->Buffer[0]) {
            case 0: LmHandlerRequestClass(CLASS_A); break;
            case 1: LmHandlerRequestClass(CLASS_B); break;
            case 2: LmHandlerRequestClass(CLASS_C); break;
          }
        break;
      case LORAWAN_USER_APP_PORT:
        if (appData->BufferSize == 1) {
          AppLedStateOn = appData->Buffer[0] & 0x01;
          AppLedStateOn ? LED_On(LED_RED1) : LED_Off(LED_RED1);
        }
        break;
      default: break;
    }
  }
  /* USER CODE END OnRxData_1 */
}

/* ─────────────────────────────────────────────────────────────────────────
 * SendTxData — envoi des données (locales + nœuds personnels)
 * ───────────────────────────────────────────────────────────────────────── */
static void SendTxData(void)
{
  if (LmHandlerIsBusy())
{
  APP_LOG(TS_OFF, VLEVEL_M, "  [LoRa] Stack busy → retry\r\n");

  UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent),
                   CFG_SEQ_Prio_0);
  return;
}
  UTIL_TIMER_Time_t nextTxIn = 0;

  if (!isJoined) {
    APP_LOG(TS_OFF, VLEVEL_M, "  [LoRa] Not joined -- TX skipped\r\n");
    return;
  }

  if (tx_in_progress) {
    APP_LOG(TS_OFF, VLEVEL_M, "  [LoRa] TX already in progress, skipping\r\n");
    return;
  }

  /* Fermer la réception personnelle pour libérer la radio (mais ne pas appeler Radio.Sleep() ici) */
  if (rx_active) {
    PN_RxClose();   // Cette fonction appelle Radio.Sleep()
  }

  /* Lecture capteurs locaux */
  EnvRead();
  MotionRead();
  GasRead();
  ProcessAlertes();
  DisplaySensorData();
  PN_PrintTable();

  CayenneLppReset();

  CayenneLppAddTemperature       (1, (int16_t)(envData.temperature / 10));
  CayenneLppAddRelativeHumidity  (2, (uint16_t)(envData.humidity    / 10));
  CayenneLppAddBarometricPressure(3, (uint16_t)(envData.pressure    / 10));

  CayenneLppAddAccelerometer(4,
      (int16_t)(motionData.acc_x / 1000.0f),
      (int16_t)(motionData.acc_y / 1000.0f),
      (int16_t)(motionData.acc_z / 1000.0f));

  CayenneLppAddAnalogInput(5, (uint16_t)(motionData.vibration / 100.0f));
  CayenneLppAddAnalogInput(6, (uint16_t)(motionData.angle_x > 0 ? motionData.angle_x : 0));
  CayenneLppAddAnalogInput(7, (uint16_t)(motionData.angle_y > 0 ? motionData.angle_y : 0));

  uint8_t am = (motionData.alert_vibration      ? 0x01 : 0) |
               (motionData.alert_tilt            ? 0x02 : 0) |
               (motionData.alert_vibration_crit  ? 0x04 : 0) |
               (motionData.alert_tilt_crit        ? 0x08 : 0);
  CayenneLppAddDigitalInput(8, am);

  CayenneLppAddAnalogInput (9,  (uint16_t)(gasData.ppm / 100.0f));
  uint8_t ag = (gasData.alert_gas       ? 0x01 : 0) |
               (gasData.alert_critical  ? 0x02 : 0) |
               (gasData.alert_explosive ? 0x04 : 0);
  CayenneLppAddDigitalInput(10, ag);

  for (uint8_t i = 0; i < pn_count; i++) {
    PersonalNodeData_t *n = &pn_table[i];
    uint8_t ch = 11 + i * 6;
    CayenneLppAddDigitalInput(ch + 0, n->node_id);
    CayenneLppAddDigitalInput(ch + 1, n->status);
    CayenneLppAddDigitalInput(ch + 2, n->bpm);
    CayenneLppAddDigitalInput(ch + 3, (n->spo2 > 0 && n->spo2 <= 100) ? n->spo2 : 0);
    CayenneLppAddAnalogInput (ch + 4, (uint16_t)((n->rssi + 200) / 10));
    CayenneLppAddAnalogInput (ch + 5, (uint16_t)(n->snr > 0 ? n->snr : 0));
    APP_LOG(TS_OFF, VLEVEL_M,
            "  Node%d ch%d | %s | HR:%d SpO2:%d RSSI:%d\r\n",
            n->node_id, ch,
            n->status==1?"FALL":n->status==2?"SOS":"OK",
            n->bpm, n->spo2, n->rssi);
    n->valid = 0; n->urgent = 0;
  }

  AppData.Port       = LORAWAN_USER_APP_PORT;
  AppData.BufferSize = CayenneLppCopy(AppData.Buffer);

  APP_LOG(TS_ON, VLEVEL_M, "  [LoRa] Sending %d bytes (%d nodes)...\r\n",
          AppData.BufferSize, pn_count);

  tx_in_progress = true;
  LmHandlerErrorStatus_t ret =
    LmHandlerSend(&AppData, LORAMAC_HANDLER_CONFIRMED_MSG, &nextTxIn, false);
  APP_LOG(TS_ON, VLEVEL_M, "  [LoRa] LmHandlerSend returned %d\r\n", ret);

  if (ret == LORAMAC_HANDLER_SUCCESS) {
    LED_On(LED_RED2);
    UTIL_TIMER_Start(&TxLedTimer);
    APP_LOG(TS_ON, VLEVEL_L, "SEND REQUEST\r\n");
    // tx_in_progress sera remis à false dans OnTxData
  } else {
    tx_in_progress = false;
    if (nextTxIn > 0) {
      APP_LOG(TS_ON, VLEVEL_L, "Next Tx in ~%d s\r\n", (int)(nextTxIn / 1000));
    } else {
      APP_LOG(TS_ON, VLEVEL_M, "  [LoRa] Send failed, error %d\r\n", ret);
    }
    /* Réouvrir la RX PN après l'échec (la radio est déjà libre) */
    if (!rx_active) PN_RxOpen();
  }
}

/* USER CODE BEGIN PrFD_LedEvents */
static void OnTxTimerLedEvent  (void *context) { LED_Off(LED_RED2); }
static void OnRxTimerLedEvent  (void *context) { LED_Off(LED_BLUE); }
static void OnJoinTimerLedEvent(void *context) { LED_Toggle(LED_RED1); }
/* USER CODE END PrFD_LedEvents */

/* ─────────────────────────────────────────────────────────────────────────
 * OnTxData — appelée après l'envoi (confirmation ou timeout)
 * ───────────────────────────────────────────────────────────────────────── */
static void OnTxData(LmHandlerTxParams_t *params)
{
  APP_LOG(TS_OFF, VLEVEL_M, "OnTxData called\r\n");

  tx_in_progress = false;

  if (params != NULL)
  {
    APP_LOG(TS_OFF, VLEVEL_M,
        "Uplink done | Frame:%d | Port:%d\r\n",
        params->UplinkCounter,
        params->AppData.Port);
  }

  /* ✅ Réouvrir RX proprement */
  if (isJoined && !rx_active)
  {
    PN_RxOpen();
  }
}

/* ─────────────────────────────────────────────────────────────────────────
 * OnJoinRequest — join réussi : on ouvre la RX PN
 * ───────────────────────────────────────────────────────────────────────── */
static void OnJoinRequest(LmHandlerJoinParams_t *joinParams)
{
  if (joinParams != NULL)
  {
    if (joinParams->Status == LORAMAC_HANDLER_SUCCESS)
    {
      UTIL_TIMER_Stop(&JoinLedTimer);
      LED_Off(LED_RED1);
      APP_LOG(TS_OFF, VLEVEL_M, "\r\n###### = JOINED = ");
      APP_LOG(TS_OFF, VLEVEL_M,
              joinParams->Mode == ACTIVATION_TYPE_ABP ? "ABP\r\n" : "OTAA\r\n");

      isJoined = true;

      /* OUVERTURE DE LA RÉCEPTION PERSONNELLE */
      PN_RxOpen();

      APP_LOG(TS_OFF, VLEVEL_M,
              "  [MQ2] Warm-up %ds -- gas after preheat\r\n",
              MQ2_PREHEAT_MS / 1000);
      APP_LOG(TS_OFF, VLEVEL_M,
              "  [PN-RX] Listening for personal nodes...\r\n");
    }
    else
    {
      APP_LOG(TS_OFF, VLEVEL_M,
              "\r\n###### = JOIN FAILED -- retry in %ds\r\n",
              JOIN_RETRY_DELAY_MS / 1000);
      UTIL_TIMER_SetPeriod(&JoinRetryTimer, JOIN_RETRY_DELAY_MS);
      UTIL_TIMER_Start(&JoinRetryTimer);
    }
  }
}

static void OnMacProcessNotify(void)
{
  UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LmHandlerProcess), CFG_SEQ_Prio_0);
}

/* USER CODE BEGIN PrFD_extra */

static void OnAlertTimer(void *context)
{
  static uint8_t ctr = 0;
  const  uint8_t DISPLAY_EVERY = 10;

  EnvRead();
  MotionRead();
  GasRead();
  ProcessAlertes();

  if (++ctr >= DISPLAY_EVERY) {
    ctr = 0;
    DisplaySensorData();
  }
}

static void PN_RxOpen(void)
{
  if (rx_active) return;
  rx_active = 1;
  pnRxState = PN_RX_IDLE;
  UTIL_LPM_SetStopMode(1 << CFG_LPM_APPLI_Id, UTIL_LPM_DISABLE);

  if (!pn_radio_initialized) {
    Radio.Init(&RxEvents);
    pn_radio_initialized = 1;
    APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] Radio init (once)\r\n");
  }

  Radio.SetChannel(PN_FREQUENCY);
  Radio.SetRxConfig(MODEM_LORA, PN_BANDWIDTH, PN_SF, PN_CODINGRATE,
                    0, PN_PREAMBLE, 5, false, PN_PKT_SIZE,
                    true, 0, 0, false, true);
  Radio.Rx(0);
  APP_LOG(TS_ON, VLEVEL_M, "  [PN-RX] Listening...\r\n");
}

static void PN_RxClose(void)
{
  if (!rx_active) return;
  rx_active = 0;
  pnRxState = PN_RX_IDLE;
  Radio.Standby();
  UTIL_LPM_SetStopMode(1 << CFG_LPM_APPLI_Id, UTIL_LPM_ENABLE);
  APP_LOG(TS_ON, VLEVEL_M, "  [PN-RX] Stopped (radio sleep)\r\n");
}

static void OnJoinRetryTimerEvent(void *context)
{
  if (!isJoined) {
    APP_LOG(TS_ON, VLEVEL_M, "  [LoRa] Retrying join...\r\n");
    if (rx_active) PN_RxClose();
    LmHandlerJoin(ActivationType);
  }
}

static PersonalNodeData_t *FindOrCreateNode(uint8_t id)
{
  for (uint8_t i = 0; i < pn_count; i++)
    if (pn_table[i].node_id == id) return &pn_table[i];
  if (pn_count < PN_MAX_NODES) {
    memset(&pn_table[pn_count], 0, sizeof(PersonalNodeData_t));
    pn_table[pn_count].node_id = id;
    APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] New node: ID=%d\r\n", id);
    return &pn_table[pn_count++];
  }
  memmove(&pn_table[0], &pn_table[1],
          (PN_MAX_NODES - 1) * sizeof(PersonalNodeData_t));
  memset(&pn_table[PN_MAX_NODES - 1], 0, sizeof(PersonalNodeData_t));
  pn_table[PN_MAX_NODES - 1].node_id = id;
  return &pn_table[PN_MAX_NODES - 1];
}

static void PN_PrintTable(void)
{
  if (pn_count == 0) { APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] No nodes.\r\n"); return; }
  const char *st[] = {"OK","FALL","SOS"};
  APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] Nodes (%d):\r\n", pn_count);
  for (uint8_t i = 0; i < pn_count; i++) {
    PersonalNodeData_t *n = &pn_table[i];
    APP_LOG(TS_OFF, VLEVEL_M,
            "    Node%2d | %4s | HR:%3d | SpO2:%3d%% |"
            " ACC:[%5d,%5d,%5d]mg | RSSI:%4ddBm | SNR:%3ddB\r\n",
            n->node_id, n->status < 3 ? st[n->status] : "?",
            n->bpm, (n->spo2 > 0 && n->spo2 <= 100) ? n->spo2 : 0,
            n->acc_x, n->acc_y, n->acc_z, n->rssi, n->snr);
  }
}

static void PN_OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr)
{
  /* ❌ NE PAS appeler Radio.Sleep ici */

  pnRxSize = (size > PN_PKT_SIZE) ? PN_PKT_SIZE : size;
  memcpy(pnRxBuf, payload, pnRxSize);

  pnRxRssi = rssi;
  pnRxSnr  = snr;

  pnRxState = PN_RX_DONE;

  UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_PersonalNodeRxProcess,
                   CFG_SEQ_Prio_0);
}

static void PN_OnRxTimeout(void)
{
  pnRxState = PN_RX_TIMEOUT;
  UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_PersonalNodeRxProcess, CFG_SEQ_Prio_0);
}

static void PN_OnRxError(void)
{
  Radio.Standby();
  pnRxState = PN_RX_ERROR;
  UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_PersonalNodeRxProcess, CFG_SEQ_Prio_0);
}

static void PN_OnTxDone   (void) {}
static void PN_OnTxTimeout(void) {}

/* ─────────────────────────────────────────────────────────────────────────
 * PersonalNodeRxProcess — tâche UTIL_SEQ
 * ───────────────────────────────────────────────────────────────────────── */
static void PersonalNodeRxProcess(void)
{
  if (!rx_active) return;

  PnRxState_t state = pnRxState;
  pnRxState = PN_RX_IDLE;

  switch (state)
  {
  case PN_RX_DONE:
  {
    if (pnRxSize != PN_PKT_SIZE || pnRxBuf[PN_I_TYPE] != PN_PKT_TYPE) {
      APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] Invalid pkt\r\n");
      Radio.Rx(0);
      break;
    }

    uint8_t id     = pnRxBuf[PN_I_ID];
    uint8_t status = pnRxBuf[PN_I_STATUS];
    uint8_t bpm    = pnRxBuf[PN_I_BPM];
    uint8_t spo2   = pnRxBuf[PN_I_SPO2];

    int16_t ax = (int16_t)((pnRxBuf[PN_I_AX_H]<<8)|pnRxBuf[PN_I_AX_L]);
    int16_t ay = (int16_t)((pnRxBuf[PN_I_AY_H]<<8)|pnRxBuf[PN_I_AY_L]);
    int16_t az = (int16_t)((pnRxBuf[PN_I_AZ_H]<<8)|pnRxBuf[PN_I_AZ_L]);

    const char *st[] = {"OK","FALL","SOS"};

    APP_LOG(TS_ON, VLEVEL_M,
        "\r\n  [PN-RX] Node%2d | %4s | HR:%3d | SpO2:%3d%% |"
        " ACC:[%5d,%5d,%5d]mg | RSSI:%4ddBm | SNR:%3ddB\r\n",
        id, status < 3 ? st[status] : "?",
        bpm, spo2, ax, ay, az, pnRxRssi, pnRxSnr);

    /* Mise à jour */
    PersonalNodeData_t *n = FindOrCreateNode(id);
    n->status = status;
    n->bpm    = bpm;
    n->spo2   = spo2;
    n->acc_x  = ax;
    n->acc_y  = ay;
    n->acc_z  = az;
    n->rssi   = pnRxRssi;
    n->snr    = pnRxSnr;
    n->valid  = 1;
    n->urgent = (status == 1 || status == 2);

    /* STOP RX */
    PN_RxClose();

    APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] → Schedule TX\r\n");

    /* ✅ IMPORTANT : scheduler au lieu d'appel direct */
    UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent),
                     CFG_SEQ_Prio_0);

    break;
  }

  case PN_RX_TIMEOUT:
    if (rx_active) Radio.Rx(0);
    break;

  case PN_RX_ERROR:
    Radio.Rx(0);
    break;

  default:
    break;
  }
}

/* USER CODE END PrFD_extra */