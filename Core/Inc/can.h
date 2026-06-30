/**
 * @file    can.h
 * @brief   Public interface for the FDCAN1 driver (Discharger ECU <-> MPP bus).
 *
 * Declares the CAN initialization, transmit, and receive-processing functions
 * used by the rest of the application. HAL types are intentionally kept out
 * of this header where possible to limit coupling.
 */

#ifndef INC_CAN_H_
#define INC_CAN_H_

#include "main.h"

/**
 * @brief Initialize FDCAN1: configure filters, global filter policy,
 *        enable RX FIFO0 interrupt, and start the peripheral.
 *
 * Filters configured:
 *  - Range filter: 0x70-0x78 (ID/ACK frames)
 *  - Range filter: 0xB0-0xB8 (SOP frames)
 *  - Mask filter:  0x400 / 0x70C (0x4xx voltage-temperature frames)
 *  - Mask filter:  0x500 / 0x70C (0x5xx battery info frames)
 *  - Mask filter:  0x600 / 0x70C (0x6xx cell voltage frames)
 *
 * @return HAL_OK on success, HAL_ERROR if any filter/notification/start call fails.
 */
HAL_StatusTypeDef CAN_Init(void);

/**
 * @brief Send a classic CAN data frame on FDCAN1.
 *
 * @param id   Standard 11-bit CAN identifier.
 * @param data Pointer to the payload bytes to transmit.
 * @param len  Number of payload bytes (0-8).
 *
 * @return HAL_OK on success, HAL_ERROR if len > 8 or the HAL TX FIFO add fails.
 */
HAL_StatusTypeDef CAN_SendFrames(uint32_t id, uint8_t *data, uint8_t len);

/**
 * @brief Process queued/received CAN frames.
 *
 * Intended as the application-facing entry point for consuming frames
 * received via the RX FIFO0 callback.
 */

#endif /* INC_CAN_H_ */
