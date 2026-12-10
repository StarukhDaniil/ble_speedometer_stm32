/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    App/custom_stm.h
  * @author  MCD Application Team
  * @brief   Header for custom_stm.c module.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#pragma once
#include "ble.h"

typedef enum {
    CUSTOM_STM_SPD,
    CUSTOM_STM_AX,
    CUSTOM_STM_AY,
    CUSTOM_STM_AZ,
    CUSTOM_STM_CHAR_COUNT
} Custom_STM_Char_Opcode_t;

void SVCCTL_InitCustomSvc(void);
tBleStatus Custom_STM_App_Update_Char(Custom_STM_Char_Opcode_t characteristic, uint8_t *payload);
