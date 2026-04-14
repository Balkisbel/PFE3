/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    utilities_def.h
  * @brief   PersonalNode – IDs UTIL_LPM et UTIL_SEQ (version fusionnée)
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __UTILITIES_DEF_H__
#define __UTILITIES_DEF_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Exported types ------------------------------------------------------------*/

/* Low Power Manager IDs (originaux + NBR) */
typedef enum
{
  CFG_LPM_APPLI_Id = 0,
  CFG_LPM_RTC_Id,
  CFG_LPM_UART_TX_Id,
  CFG_LPM_TCXO_WA_Id,
  CFG_LPM_Id_NBR          /* ajouté depuis la version simplifiée */
} CFG_LPM_Id_t;

/* Séquenceur – priorités */
typedef enum
{
  CFG_SEQ_Prio_0 = 0,
  CFG_SEQ_Prio_NBR
} CFG_SEQ_Prio_Id_t;

/* Séquenceur – tâches (une seule, inutilisée) */
typedef enum
{
  CFG_SEQ_Task_None = 0,
  CFG_SEQ_Task_NBR
} CFG_SEQ_Task_Id_t;

/* Événements – aucun */
typedef enum
{
  CFG_SEQ_Evt_NBR
} CFG_SEQ_IdleEvt_Id_t;

#ifdef __cplusplus
}
#endif

#endif /* __UTILITIES_DEF_H__ */