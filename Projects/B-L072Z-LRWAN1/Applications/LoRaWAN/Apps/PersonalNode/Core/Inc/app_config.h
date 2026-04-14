/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   PersonalNode — Configuration centrale
  *          Tous les paramètres de l'application ici.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ── Identifiant du nœud ────────────────────────────────────────────────────
 * Modifier avant compilation : 1 = Malek, 2 = Balkis, etc.
 */
#ifndef MY_NODE_ID
#define MY_NODE_ID              1U
#endif

/* ── Format paquet LoRa 11 bytes ───────────────────────────────────────────── */
#define PKT_TYPE_FULL           0x01U
#define PKT_SIZE                11U
#define PKT_I_TYPE              0U
#define PKT_I_ID                1U
#define PKT_I_STATUS            2U
#define PKT_I_BPM               3U
#define PKT_I_AX_H              4U
#define PKT_I_AX_L              5U
#define PKT_I_AY_H              6U
#define PKT_I_AY_L              7U
#define PKT_I_AZ_H              8U
#define PKT_I_AZ_L              9U
#define PKT_I_SPO2              10U

#define STATUS_OK               0U
#define STATUS_FALL             1U
#define STATUS_SOS              2U

/* ── LoRa raw TX (SX1276) ───────────────────────────────────────────────── */
#define PN_RF_FREQUENCY         868000000UL   /* Hz — doit correspondre au nœud statique */
#define PN_TX_OUTPUT_POWER      14            /* dBm */
#define PN_BANDWIDTH            0             /* 0 = 125 kHz */
#define PN_SPREADING_FACTOR     7             /* SF7 */
#define PN_CODINGRATE           1             /* 4/5 */
#define PN_PREAMBLE_LENGTH      8
#define PN_TX_TIMEOUT_MS        3000U

/* ── Timing (identique à l'ancien main.c Semtech) ──────────────────────── */
#define PN_ACC_READ_PERIOD_MS   50U           /* lecture accéléromètre (50ms) */
#define PN_HR_READ_PERIOD_MS    10U           /* lecture MAX30102 FIFO (10ms) */
#define PN_TX_PERIOD_MS         10000U        /* uplink LoRa périodique (10s) */
#define PN_PRINT_PERIOD_MS      3000U         /* affichage série (3s) */

/* ── Détection de chute ─────────────────────────────────────────────────── */
#define PN_FREE_FALL_THRESHOLD_MG   700.0f
#define PN_IMPACT_THRESHOLD_MG      1300.0f
#define PN_FALL_WINDOW_MS           800U

/* ── LSM303AGR (accéléromètre) ──────────────────────────────────────────── */
#define ACC_ADDR_WRITE          0x32U
#define ACC_REG_WHO_AM_I        0x0FU
#define ACC_CTRL_REG1           0x20U
#define ACC_CTRL_REG4           0x23U
#define ACC_STATUS_REG          0x27U
#define ACC_OUT_X_L             0xA8U         /* bit7=1 → auto-increment */
#define ACC_CTRL_REG1_VAL       0x57U         /* ODR=100Hz, X+Y+Z enabled */
#define ACC_CTRL_REG4_VAL       0x88U         /* BDU=1, FS=±2g, HR=1 */
#define ACC_SENSITIVITY_MG      0.98f         /* mg/LSB en mode HR ±2g */

/* ── MAX30102 (HR + SpO2) ───────────────────────────────────────────────── */
#define MAX30102_ADDR_WRITE         0xAEU
#define MAX30102_REG_FIFO_WR_PTR    0x04U
#define MAX30102_REG_FIFO_RD_PTR    0x06U
#define MAX30102_REG_FIFO_DATA      0x07U
#define MAX30102_REG_FIFO_CONFIG    0x08U
#define MAX30102_REG_MODE_CONFIG    0x09U
#define MAX30102_REG_SPO2_CONFIG    0x0AU
#define MAX30102_REG_LED1_PA        0x0CU
#define MAX30102_REG_LED2_PA        0x0DU
#define MAX30102_REG_PART_ID        0xFFU

/* ── Algorithme HR/SpO2 ─────────────────────────────────────────────────── */
#define PN_MAX_SAMPLES          100U
#define PN_DC_FILTER_ALPHA      0.01f
#define PN_PEAK_THRESHOLD       0.1f
#define PN_MIN_BPM              40U
#define PN_MAX_BPM              200U
#define PN_BPM_BUFFER_SIZE      5U
#define PN_SPO2_MIN_SAMPLES     50U

/* ── GPIO ───────────────────────────────────────────────────────────────── */
/* Bouton SOS : PA0 (USER_BUTTON sur B-L072Z-LRWAN1) */
#define SOS_BUTTON_PORT         GPIOA
#define SOS_BUTTON_PIN          GPIO_PIN_0
#define SOS_BUTTON_IRQn         EXTI0_1_IRQn

/* LED SOS : PA5 (LD2 verte sur la carte) */
#define LED_SOS_PORT            GPIOA
#define LED_SOS_PIN             GPIO_PIN_5

/* LED Heartbeat : PB13 (LD3) */
#define LED_HEARTBEAT_PORT      GPIOB
#define LED_HEARTBEAT_PIN       GPIO_PIN_13

#ifdef __cplusplus
}
#endif

#endif /* __APP_CONFIG_H__ */