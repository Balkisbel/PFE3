/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    lora_app.c
  * @author  MCD Application Team
  * @brief   Application of the LRWAN Middleware -- Underground Mine Monitoring
  *
  * ── STRUCTURE ───────────────────────────────────────────────────────────────
  * This file follows EXACTLY the ST lora_app.c skeleton (doc 23/32).
  * All mine-specific code is placed inside USER CODE sections only.
  *
  * ── PAYLOAD Cayenne LPP ─────────────────────────────────────────────────────
  * ch  1 : Temperature      (°C, float→int16 x10)
  * ch  2 : Relative humidity (%, float→uint8 x2)
  * ch  3 : Barometric press  (hPa, uint16 x10)
  * ch  4 : Accelerometer    (G x0.001 per axis)
  * ch  5 : Vibration        (mg/100 → analog 0.01 unit)
  * ch  6 : Tilt angle X     (deg, analog)
  * ch  7 : Tilt angle Y     (deg, analog)
  * ch  8 : Motion alert bitmap (digital)
  * ch  9 : Gas ppm/100      (analog)
  * ch 10 : Gas alert bitmap (digital)
  * ch 11+(i*6): per personal node: id|status|bpm|spo2|rssi_off|snr
  *
  * ── PERSONAL NODE RX ────────────────────────────────────────────────────────
  * After join: Radio.Init(&RxEvents) + Radio.Rx(0) → continuous RX
  * OnRxDone ISR → UTIL_SEQ_SetTask(PersonalNodeRxProcess)
  * On FALL/SOS  → immediate uplink (stops RX, triggers SendTxData)
  * After TX done (OnTxData) → re-opens RX window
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
/* USER CODE END Includes */

/* External variables --------------------------------------------------------*/
/* USER CODE BEGIN EV */
/* USER CODE END EV */

/* Private typedef -----------------------------------------------------------*/
typedef enum TxEventType_e
{
  TX_ON_TIMER,
  TX_ON_EVENT
  /* USER CODE BEGIN TxEventType_t */
  /* USER CODE END TxEventType_t */
} TxEventType_t;

/* USER CODE BEGIN PTD */

/* ── Personal node data (11-byte packet: type|id|status|bpm|ax|ay|az|spo2) ─ */
typedef struct {
    uint8_t  node_id;
    uint8_t  status;    /* 0=OK  1=FALL  2=SOS */
    uint8_t  bpm;
    uint8_t  spo2;
    int16_t  acc_x, acc_y, acc_z;  /* mg */
    int16_t  rssi;
    int8_t   snr;
    uint8_t  valid;     /* 1 = not yet sent */
    uint8_t  urgent;    /* 1 = immediate uplink required */
} PersonalNodeData_t;

typedef enum {
    PN_RX_IDLE = 0, PN_RX_DONE, PN_RX_TIMEOUT, PN_RX_ERROR
} PnRxState_t;

/* Packet field indices */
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

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private function prototypes -----------------------------------------------*/
static void SendTxData        ( void );
static void OnTxTimerEvent    ( void *context );
static void OnJoinRequest     ( LmHandlerJoinParams_t *joinParams );
static void OnTxData          ( LmHandlerTxParams_t *params );
static void OnRxData          ( LmHandlerAppData_t *appData, LmHandlerRxParams_t *params );
static void OnMacProcessNotify( void );

/* USER CODE BEGIN PFP */
static void OnTxTimerLedEvent   ( void *context );
static void OnRxTimerLedEvent   ( void *context );
static void OnJoinTimerLedEvent ( void *context );
/* Personal node */
static void OnJoinRetryTimerEvent( void *context );
static void PersonalNodeRxProcess( void );
static void PN_RxOpen            ( void );
static void PN_RxClose           ( void );
static PersonalNodeData_t *FindOrCreateNode( uint8_t id );
static void PN_PrintTable        ( void );
/* LoRa raw callbacks */
static void PN_OnRxDone   ( uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr );
static void PN_OnRxTimeout( void );
static void PN_OnRxError  ( void );
static void PN_OnTxDone   ( void );
static void PN_OnTxTimeout( void );
/* Alert timer callback */
static void OnAlertTimer( void *context );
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

static TxEventType_t       EventType = TX_ON_TIMER;
static UTIL_TIMER_Object_t TxTimer;

/* USER CODE BEGIN PV */
static uint8_t             AppDataBuffer[LORAWAN_APP_DATA_BUFFER_MAX_SIZE];
static LmHandlerAppData_t  AppData       = { 0, 0, AppDataBuffer };
static uint8_t             AppLedStateOn = RESET;
static UTIL_TIMER_Object_t TxLedTimer;
static UTIL_TIMER_Object_t RxLedTimer;
static UTIL_TIMER_Object_t JoinLedTimer;

/* ── Personal node state ─────────────────────────────────────────────────── */
static UTIL_TIMER_Object_t  JoinRetryTimer;
static PersonalNodeData_t   pn_table[PN_MAX_NODES];
static uint8_t              pn_count  = 0;
static volatile uint8_t     rx_active = 0;
static volatile bool        isJoined  = false;
static volatile PnRxState_t pnRxState = PN_RX_IDLE;
static uint8_t              pnRxBuf[PN_PKT_SIZE];
static uint16_t             pnRxSize  = 0;
static int16_t              pnRxRssi  = 0;
static int8_t               pnRxSnr   = 0;

/* LoRa raw RX radio events (our callbacks, NOT LoRaWAN MAC) */
static RadioEvents_t RxEvents = {
    .TxDone    = PN_OnTxDone,
    .TxTimeout = PN_OnTxTimeout,
    .RxDone    = PN_OnRxDone,
    .RxTimeout = PN_OnRxTimeout,
    .RxError   = PN_OnRxError,
};

/* Timer for periodic alerts (independent of join) */
static UTIL_TIMER_Object_t AlertTimer;
/* USER CODE END PV */

/* Exported functions --------------------------------------------------------*/
/* USER CODE BEGIN EF */
/* USER CODE END EF */

/* ═══════════════════════════════════════════════════════════════════════════
 * LoRaWAN_Init  (called by MX_LoRaWAN_Init in app_lorawan.c)
 * ═══════════════════════════════════════════════════════════════════════════ */
void LoRaWAN_Init(void)
{
  /* USER CODE BEGIN LoRaWAN_Init_1 */
  LED_Init(LED_BLUE);
  LED_Init(LED_RED1);
  LED_Init(LED_RED2);

  APP_LOG(TS_OFF, VLEVEL_M, "\r\n========================================\r\n");
  APP_LOG(TS_OFF, VLEVEL_M, "  Underground Mine Monitoring\r\n");
  APP_LOG(TS_OFF, VLEVEL_M, "  LoRaWAN OTAA EU868\r\n");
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
  /* USER CODE END LoRaWAN_Init_1 */

  /* Register MAC + Tx tasks */
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_LmHandlerProcess),
                    UTIL_SEQ_RFU, LmHandlerProcess);
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent),
                    UTIL_SEQ_RFU, SendTxData);

  LoraInfo_Init();
  LmHandlerInit(&LmHandlerCallbacks);
  LmHandlerConfigure(&LmHandlerParams);

  /* USER CODE BEGIN LoRaWAN_Init_2 */
  UTIL_TIMER_Start(&JoinLedTimer);

  /* Register personal node RX task */
  UTIL_SEQ_RegTask((1 << CFG_SEQ_Task_PersonalNodeRxProcess),
                    UTIL_SEQ_RFU, PersonalNodeRxProcess);

  /* Init mine sensors (HTS221, LPS22HB, LSM303AGR, MQ2, Buzzer) */
  SensorsInit();

  /* ===== IMMEDIATE SENSOR DISPLAY (before join) ===== */
  EnvRead();
  MotionRead();
  GasRead();
  DisplaySensorData();
  /* ================================================= */

  /* Create and start a periodic timer for alerts (1 second) */
  UTIL_TIMER_Create(&AlertTimer, 0xFFFFFFFFU, UTIL_TIMER_ONESHOT, OnAlertTimer, NULL);
  UTIL_TIMER_SetPeriod(&AlertTimer, 1000);
  UTIL_TIMER_Start(&AlertTimer);

  /* Init personal node table */
  memset(pn_table, 0, sizeof(pn_table));
  APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] Ready %dMHz SF%d BW125\r\n",
          PN_FREQUENCY / 1000000, PN_SF);

  /* Join retry timer */
  UTIL_TIMER_Create(&JoinRetryTimer, JOIN_RETRY_DELAY_MS,
                    UTIL_TIMER_ONESHOT, OnJoinRetryTimerEvent, NULL);
  /* USER CODE END LoRaWAN_Init_2 */

  LmHandlerJoin(ActivationType);

  if (EventType == TX_ON_TIMER)
  {
    /* TxTimer is started AFTER join in OnJoinRequest */
    UTIL_TIMER_Create(&TxTimer, 0xFFFFFFFFU, UTIL_TIMER_ONESHOT, OnTxTimerEvent, NULL);
    UTIL_TIMER_SetPeriod(&TxTimer, APP_TX_DUTYCYCLE);
  }
  else
  {
    /* USER CODE BEGIN LoRaWAN_Init_3 */
    BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);
    /* USER CODE END LoRaWAN_Init_3 */
  }

  /* USER CODE BEGIN LoRaWAN_Init_Last */
  /* USER CODE END LoRaWAN_Init_Last */
}

/* USER CODE BEGIN PB_Callbacks */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  switch (GPIO_Pin)
  {
    case USER_BUTTON_PIN:
      UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent),
                        CFG_SEQ_Prio_0);
      break;
    default: break;
  }
}
/* USER CODE END PB_Callbacks */

/* Private functions ---------------------------------------------------------*/
/* USER CODE BEGIN PrFD */
/* USER CODE END PrFD */

/* ─────────────────────────────────────────────────────────────────────────
 * OnRxData -- LoRaWAN downlink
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
    switch (appData->Port)
    {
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
 * SendTxData -- Mine Cayenne LPP payload
 * ───────────────────────────────────────────────────────────────────────── */
static void SendTxData(void)
{
  /* USER CODE BEGIN SendTxData_1 */
  UTIL_TIMER_Time_t nextTxIn = 0;

  if (!isJoined) {
    APP_LOG(TS_OFF, VLEVEL_M, "  [LoRa] Not joined -- skipped\r\n");
    return;
  }

  /* Stop PN RX to free radio for LoRaWAN TX */
  if (rx_active) PN_RxClose();

  /* Read all sensors */
  EnvRead();
  MotionRead();
  GasRead();
  ProcessAlertes();   /* trigger buzzer, compute alert levels */

  /* Print sensor summary on serial */
  DisplaySensorData();
  PN_PrintTable();

  /* ── Build Cayenne LPP payload ──────────────────────────────────────────── */
  CayenneLppReset();

  /* ch 1-3: T / H / P */
  CayenneLppAddTemperature       (1, (int16_t)(envData.temperature / 10));
  CayenneLppAddRelativeHumidity  (2, (uint16_t)(envData.humidity    / 10));
  CayenneLppAddBarometricPressure(3, (uint16_t)(envData.pressure    / 10));

  /* ch 4: local accelerometer (nœud statique) */
  CayenneLppAddAccelerometer(4,
      (int16_t)(motionData.acc_x / 1000.0f),
      (int16_t)(motionData.acc_y / 1000.0f),
      (int16_t)(motionData.acc_z / 1000.0f));

  /* ch 5-7: vibration + angles */
  CayenneLppAddAnalogInput(5, (uint16_t)(motionData.vibration / 100.0f));
  CayenneLppAddAnalogInput(6, (uint16_t)(motionData.angle_x > 0 ?
                                          motionData.angle_x : 0));
  CayenneLppAddAnalogInput(7, (uint16_t)(motionData.angle_y > 0 ?
                                          motionData.angle_y : 0));

  /* ch 8: motion alert bitmap */
  uint8_t am = (motionData.alert_vibration      ? 0x01 : 0) |
               (motionData.alert_tilt            ? 0x02 : 0) |
               (motionData.alert_vibration_crit  ? 0x04 : 0) |
               (motionData.alert_tilt_crit        ? 0x08 : 0);
  CayenneLppAddDigitalInput(8, am);

  /* ch 9-10: gas + gas alert bitmap */
  CayenneLppAddAnalogInput (9,  (uint16_t)(gasData.ppm / 100.0f));
  uint8_t ag = (gasData.alert_gas       ? 0x01 : 0) |
               (gasData.alert_critical  ? 0x02 : 0) |
               (gasData.alert_explosive ? 0x04 : 0);
  CayenneLppAddDigitalInput(10, ag);

  /* ch 11+ : personal nodes (6 channels each) */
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

  /* ST pattern: CayenneLppCopy into AppData.Buffer */
  AppData.Port       = LORAWAN_USER_APP_PORT;
  AppData.BufferSize = CayenneLppCopy(AppData.Buffer);

  APP_LOG(TS_ON, VLEVEL_M, "  [LoRa] Sending %d bytes (%d nodes)...\r\n",
          AppData.BufferSize, pn_count);

  if (LORAMAC_HANDLER_SUCCESS ==
      LmHandlerSend(&AppData, LORAWAN_DEFAULT_CONFIRMED_MSG_STATE, &nextTxIn, false))
  {
    LED_On(LED_RED2);
    UTIL_TIMER_Start(&TxLedTimer);
    APP_LOG(TS_ON, VLEVEL_L, "SEND REQUEST\r\n");
  }
  else if (nextTxIn > 0)
    APP_LOG(TS_ON, VLEVEL_L, "Next Tx in ~%d s\r\n", (int)(nextTxIn / 1000));

  /* USER CODE END SendTxData_1 */
}

/* ─────────────────────────────────────────────────────────────────────────
 * OnTxTimerEvent
 * ───────────────────────────────────────────────────────────────────────── */
static void OnTxTimerEvent(void *context)
{
  /* USER CODE BEGIN OnTxTimerEvent_1 */
  /* USER CODE END OnTxTimerEvent_1 */
  UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent), CFG_SEQ_Prio_0);
  UTIL_TIMER_Start(&TxTimer);
  /* USER CODE BEGIN OnTxTimerEvent_2 */
  /* USER CODE END OnTxTimerEvent_2 */
}

/* USER CODE BEGIN PrFD_LedEvents */
static void OnTxTimerLedEvent ( void *context ) { LED_Off(LED_RED2); }
static void OnRxTimerLedEvent ( void *context ) { LED_Off(LED_BLUE); }
static void OnJoinTimerLedEvent( void *context ) { LED_Toggle(LED_RED1); }
/* USER CODE END PrFD_LedEvents */

/* ─────────────────────────────────────────────────────────────────────────
 * OnTxData -- uplink done, re-open PN RX window
 * ───────────────────────────────────────────────────────────────────────── */
static void OnTxData(LmHandlerTxParams_t *params)
{
  /* USER CODE BEGIN OnTxData_1 */
  if ((params != NULL) && (params->IsMcpsConfirm != 0))
  {
    LED_On(LED_RED2);
    UTIL_TIMER_Start(&TxLedTimer);
    APP_LOG(TS_OFF, VLEVEL_M,
            "\r\n###### ========== MCPS-Confirm =============\r\n");
    APP_LOG(TS_OFF, VLEVEL_H,
            "###### U/L FRAME:%04d | PORT:%d | DR:%d | PWR:%d | MSG:%s\r\n",
            params->UplinkCounter, params->AppData.Port,
            params->Datarate, params->TxPower,
            params->MsgType == LORAMAC_HANDLER_CONFIRMED_MSG ?
                (params->AckReceived ? "ACK" : "NACK") : "UNCONF");

    /* Reopen PN RX after TX+RX1+RX2 */
    if (isJoined && !rx_active) PN_RxOpen();
  }
  /* USER CODE END OnTxData_1 */
}

/* ─────────────────────────────────────────────────────────────────────────
 * OnJoinRequest
 * ───────────────────────────────────────────────────────────────────────── */
static void OnJoinRequest(LmHandlerJoinParams_t *joinParams)
{
  /* USER CODE BEGIN OnJoinRequest_1 */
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

      /* Start periodic TX */
      UTIL_TIMER_Start(&TxTimer);

      /* Open personal node RX window */
      //PN_RxOpen();

      /* MQ2 warm-up: log reminder */
      APP_LOG(TS_OFF, VLEVEL_M,
              "  [MQ2] Warm-up %ds -- gas readings will start after preheat\r\n",
              MQ2_PREHEAT_MS / 1000);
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
  /* USER CODE END OnJoinRequest_1 */
}

/* ─────────────────────────────────────────────────────────────────────────
 * OnMacProcessNotify
 * ───────────────────────────────────────────────────────────────────────── */
static void OnMacProcessNotify(void)
{
  /* USER CODE BEGIN OnMacProcessNotify_1 */
  /* USER CODE END OnMacProcessNotify_1 */
  UTIL_SEQ_SetTask((1 << CFG_SEQ_Task_LmHandlerProcess), CFG_SEQ_Prio_0);
  /* USER CODE BEGIN OnMacProcessNotify_2 */
  /* USER CODE END OnMacProcessNotify_2 */
}

/* USER CODE BEGIN PrFD_extra */

/* ─────────────────────────────────────────────────────────────────────────
 * Alert timer callback – reads sensors and processes alerts periodically
 * (works even before LoRaWAN join)
 * ───────────────────────────────────────────────────────────────────────── */
static void OnAlertTimer( void *context )
{
    static uint8_t display_counter = 0;
    const uint8_t DISPLAY_EVERY = 10;   // afficher toutes les 10 secondes

    /* Read sensors and process alerts (buzzer) – toujours actif */
    EnvRead();
    MotionRead();
    GasRead();
    ProcessAlertes();

    /* Affichage périodique seulement toutes les DISPLAY_EVERY secondes */
    if (++display_counter >= DISPLAY_EVERY) {
        display_counter = 0;
        DisplaySensorData();
    }

    /* Restart timer */
    UTIL_TIMER_Start(&AlertTimer);
}
/* ─────────────────────────────────────────────────────────────────────────
 * PN_RxOpen / PN_RxClose
 * ───────────────────────────────────────────────────────────────────────── */
static void PN_RxOpen(void)
{
    if (rx_active) return;
    rx_active = 1; pnRxState = PN_RX_IDLE;
    UTIL_LPM_SetStopMode(1 << CFG_LPM_APPLI_Id , UTIL_LPM_DISABLE);

    /* Install our callbacks and configure radio */
    Radio.Init(&RxEvents);
    Radio.SetChannel(PN_FREQUENCY);
    Radio.SetRxConfig(MODEM_LORA, PN_BANDWIDTH, PN_SF, PN_CODINGRATE,
                      0, PN_PREAMBLE, 5, false, PN_PKT_SIZE,
                      true, 0, 0, false, true); /* rxContinuous=true */
    Radio.Rx(0);
    APP_LOG(TS_ON, VLEVEL_M, "  [PN-RX] Listening...\r\n");
}

static void PN_RxClose(void)
{
    if (!rx_active) return;
    rx_active = 0; pnRxState = PN_RX_IDLE;
    Radio.Sleep();
    UTIL_LPM_SetStopMode(1 << CFG_LPM_APPLI_Id , UTIL_LPM_ENABLE);
    APP_LOG(TS_ON, VLEVEL_M, "  [PN-RX] Stopped\r\n");
}

/* ─────────────────────────────────────────────────────────────────────────
 * Join retry
 * ───────────────────────────────────────────────────────────────────────── */
static void OnJoinRetryTimerEvent(void *context)
{
    if (!isJoined) {
        APP_LOG(TS_ON, VLEVEL_M, "  [LoRa] Retrying join...\r\n");
        if (rx_active) PN_RxClose();
        LmHandlerJoin(ActivationType);
    }
}

/* ─────────────────────────────────────────────────────────────────────────
 * Node table
 * ───────────────────────────────────────────────────────────────────────── */
static PersonalNodeData_t *FindOrCreateNode(uint8_t id)
{
    for (uint8_t i = 0; i < pn_count; i++)
        if (pn_table[i].node_id == id) return &pn_table[i];
    if (pn_count < PN_MAX_NODES) {
        memset(&pn_table[pn_count], 0, sizeof(PersonalNodeData_t));
        pn_table[pn_count].node_id = id;
        pn_count++;
        APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] New node: ID=%d\r\n", id);
        return &pn_table[pn_count - 1];
    }
    /* FIFO eviction */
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
        n->bpm,
        (n->spo2 > 0 && n->spo2 <= 100) ? n->spo2 : 0,
        n->acc_x, n->acc_y, n->acc_z, n->rssi, n->snr);
    }
}

/* ─────────────────────────────────────────────────────────────────────────
 * LoRa raw RX callbacks -- ISR context, ONLY set state + schedule task
 * ───────────────────────────────────────────────────────────────────────── */
static void PN_OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr)
{
    Radio.Sleep();
    pnRxSize = (size > PN_PKT_SIZE) ? PN_PKT_SIZE : size;
    memcpy(pnRxBuf, payload, pnRxSize);
    pnRxRssi = rssi; pnRxSnr = snr;
    pnRxState = PN_RX_DONE;
    UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_PersonalNodeRxProcess, CFG_SEQ_Prio_0);
}

static void PN_OnRxTimeout(void)
{
    /* Timeout in continuous mode just means no packet -- re-arm */
    pnRxState = PN_RX_TIMEOUT;
    UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_PersonalNodeRxProcess, CFG_SEQ_Prio_0);
}

static void PN_OnRxError(void)
{
    Radio.Sleep();
    pnRxState = PN_RX_ERROR;
    UTIL_SEQ_SetTask(1 << CFG_SEQ_Task_PersonalNodeRxProcess, CFG_SEQ_Prio_0);
}

static void PN_OnTxDone   (void) {}
static void PN_OnTxTimeout(void) {}

/* ─────────────────────────────────────────────────────────────────────────
 * PersonalNodeRxProcess -- UTIL_SEQ task, NOT ISR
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
        /* Validate */
        if (pnRxSize != PN_PKT_SIZE || pnRxBuf[PN_I_TYPE] != PN_PKT_TYPE) {
            APP_LOG(TS_OFF, VLEVEL_M, "  [PN-RX] Invalid pkt\r\n");
            Radio.Rx(0); break;
        }

        uint8_t id     = pnRxBuf[PN_I_ID];
        uint8_t status = pnRxBuf[PN_I_STATUS];
        uint8_t bpm    = pnRxBuf[PN_I_BPM];
        uint8_t spo2   = pnRxBuf[PN_I_SPO2];
        int16_t ax = (int16_t)((pnRxBuf[PN_I_AX_H]<<8)|pnRxBuf[PN_I_AX_L]);
        int16_t ay = (int16_t)((pnRxBuf[PN_I_AY_H]<<8)|pnRxBuf[PN_I_AY_L]);
        int16_t az = (int16_t)((pnRxBuf[PN_I_AZ_H]<<8)|pnRxBuf[PN_I_AZ_L]);

        PersonalNodeData_t *n = FindOrCreateNode(id);
        n->status = status; n->bpm  = bpm;  n->spo2 = spo2;
        n->acc_x  = ax;     n->acc_y = ay;  n->acc_z = az;
        n->rssi   = pnRxRssi; n->snr = pnRxSnr;
        n->valid  = 1;
        n->urgent = (status == 1 || status == 2) ? 1 : 0;

        const char *st[] = {"OK","FALL","SOS"};
        APP_LOG(TS_ON, VLEVEL_M,
        "\r\n  [PN-RX] Node%2d | %4s | HR:%3d | SpO2:%3d%% |"
        " ACC:[%5d,%5d,%5d]mg | RSSI:%4ddBm | SNR:%3ddB\r\n",
        id, status < 3 ? st[status] : "?",
        bpm, (spo2 > 0 && spo2 <= 100) ? spo2 : 0,
        ax, ay, az, pnRxRssi, pnRxSnr);

        if (n->urgent) {
            APP_LOG(TS_OFF, VLEVEL_M,
                    "  [PN-RX] !!! %s -- IMMEDIATE UPLINK !!!\r\n", st[status]);
            if (isJoined) {
                /* Stop RX and trigger immediate TX */
                PN_RxClose();
                UTIL_SEQ_SetTask(
                    1 << CFG_SEQ_Task_LoRaSendOnTxTimerOrButtonEvent,
                    CFG_SEQ_Prio_0);
            } else Radio.Rx(0);
        } else {
            Radio.Rx(0); /* re-arm continuous RX */
        }
        break;
    }
    case PN_RX_TIMEOUT:
        /* Re-arm -- no packet received in this window */
        if (rx_active) Radio.Rx(0);
        break;
    case PN_RX_ERROR:
        Radio.Rx(0);
        break;
    default: break;
    }
}

/* USER CODE END PrFD_extra */