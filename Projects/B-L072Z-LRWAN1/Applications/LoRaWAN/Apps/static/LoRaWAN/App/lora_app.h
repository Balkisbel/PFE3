/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    lora_app.h
  * @author  MCD Application Team
  * @brief   Header of application of the LRWAN Middleware
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __LORA_APP_H__
#define __LORA_APP_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/

/* LoRaWAN application configuration */
#define ACTIVE_REGION                               LORAMAC_REGION_EU868

/* Cayenne LPP enabled (mine monitoring) */
#define CAYENNE_LPP                                 1

/* Uplink every 60s */
#define APP_TX_DUTYCYCLE                            60000

#define LORAWAN_USER_APP_PORT                       2
#define LORAWAN_SWITCH_CLASS_PORT                   3
#define LORAWAN_DEFAULT_CLASS                       CLASS_A
#define LORAWAN_DEFAULT_CONFIRMED_MSG_STATE         LORAMAC_HANDLER_UNCONFIRMED_MSG
#define LORAWAN_ADR_STATE                           LORAMAC_HANDLER_ADR_ON
#define LORAWAN_DEFAULT_DATA_RATE                   DR_0
#define LORAWAN_DEFAULT_ACTIVATION_TYPE             ACTIVATION_TYPE_OTAA
#define LORAWAN_APP_DATA_BUFFER_MAX_SIZE            242
#define LORAWAN_DEFAULT_PING_SLOT_PERIODICITY       4

/* USER CODE BEGIN EC */

/* ── Personal node LoRa raw RX config ────────────────────────────────────── */
#define PN_FREQUENCY        868000000
#define PN_BANDWIDTH        0           /* 125 kHz */
#define PN_SF               7
#define PN_CODINGRATE       1           /* 4/5 */
#define PN_PREAMBLE         8
#define PN_PKT_SIZE         11          /* bytes incl. SpO2 */
#define PN_PKT_TYPE         0x01U
#define PN_MAX_NODES        4
#define JOIN_RETRY_DELAY_MS 10000

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void LoRaWAN_Init(void);

/* USER CODE BEGIN EFP */
/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /*__LORA_APP_H__*/
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/