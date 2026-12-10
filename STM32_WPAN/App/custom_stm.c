/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    App/custom_stm.c
  * @author  MCD Application Team
  * @brief   Custom Example Service.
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

#include "common_blesvc.h"
#include "custom_stm.h"
#include "ble_app.h"
#include "main.h"

static uint16_t service_handle;
static uint16_t char_handles[CUSTOM_STM_CHAR_COUNT];

static SVCCTL_EvtAckStatus_t acceleration_event(void *packet) {
    hci_event_pckt *event = (hci_event_pckt *)((hci_uart_pckt *)packet)->data;
    if (event->evt != HCI_VENDOR_SPECIFIC_DEBUG_EVT_CODE) return SVCCTL_EvtNotAck;
    evt_blecore_aci *aci = (evt_blecore_aci *)event->data;
    if (aci->ecode != ACI_GATT_READ_PERMIT_REQ_VSEVT_CODE) return SVCCTL_EvtNotAck;
    aci_gatt_read_permit_req_event_rp0 *req = (aci_gatt_read_permit_req_event_rp0 *)aci->data;
    for (unsigned characteristic = 0; characteristic < CUSTOM_STM_CHAR_COUNT; ++characteristic) {
        if (req->Attribute_Handle == char_handles[characteristic] + 1) {
            uint8_t payload[BLE_VALUE_BYTES];
            ble_measurement_payload(characteristic, payload);
            aci_gatt_update_char_value_ext(0, service_handle, char_handles[characteristic], 0,
                                           sizeof(payload), 0, sizeof(payload), payload);
            aci_gatt_allow_read(req->Connection_Handle);
            return SVCCTL_EvtAckFlowEnable;
        }
    }
    return SVCCTL_EvtNotAck;
}

void SVCCTL_InitCustomSvc(void) {
    // ST's GATT API accepts UUIDs least significant byte first.
    Service_UUID_t service = {.Service_UUID_128 = {
        0x8f,0xe5,0xb3,0xd5,0x2e,0x7f,0x4a,0x98,0x2a,0x48,0x7a,0xcc,0,0,0,0}};
    Char_UUID_t uuid = {.Char_UUID_128 = {
        0x19,0xed,0x82,0xae,0xed,0x21,0x4c,0x9d,0x41,0x45,0x22,0x8e,0,0,0,0}};

    SVCCTL_RegisterSvcHandler(acceleration_event);
    if (aci_gatt_add_service(UUID_TYPE_128, &service, PRIMARY_SERVICE,
                             1 + 3 * CUSTOM_STM_CHAR_COUNT, &service_handle) != BLE_STATUS_SUCCESS)
        Error_Handler();

    for (unsigned characteristic = 0; characteristic < CUSTOM_STM_CHAR_COUNT; ++characteristic) {
        uuid.Char_UUID_128[12] = 1 + characteristic;
        if (aci_gatt_add_char(service_handle, UUID_TYPE_128, &uuid, BLE_VALUE_BYTES,
                              CHAR_PROP_READ | CHAR_PROP_NOTIFY | CHAR_PROP_INDICATE,
                              ATTR_PERMISSION_NONE, GATT_NOTIFY_READ_REQ_AND_WAIT_FOR_APPL_RESP,
                              16, CHAR_VALUE_LEN_CONSTANT, &char_handles[characteristic]) != BLE_STATUS_SUCCESS)
            Error_Handler();
    }
}

tBleStatus Custom_STM_App_Update_Char(Custom_STM_Char_Opcode_t characteristic, uint8_t *payload) {
    if ((unsigned)characteristic >= CUSTOM_STM_CHAR_COUNT) return BLE_STATUS_INVALID_PARAMS;
    return aci_gatt_update_char_value(service_handle, char_handles[characteristic], 0, BLE_VALUE_BYTES, payload);
}
