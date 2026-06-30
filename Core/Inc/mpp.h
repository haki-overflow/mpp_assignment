/**
 * @file    mpp.h
 * @brief   Public interface for the MPP (Motor Power Pack) driver.
 *
 * Declares the three core operations that drive MPP ID assignment,
 * stale-battery purging, and debug telemetry printing.
 */

#ifndef INC_MPP_H_
#define INC_MPP_H_

#include "main.h"
#include "can.h"
#include "data.h"
#include <stdio.h>

/**
 * @brief Drive the MPP ID assignment sequence.
 *
 * Advances the assignment slot once a battery acknowledges its ID, and
 * periodically (re)sends the 0x6E assignment frame
 */
void AssignID(void);

/**
 * @brief Purge data of a single MPP slot if it has gone stale.
 *
 * Cycles through battery slots 1-4 (one slot per call). If the slot's
 * last update timestamp exceeds the timeout, the slot is zeroed and the
 * assignment pointer is rewound if needed.
 */
void Purge();

/**
 * @brief Print formatted telemetry for all assigned MPP batteries over UART.
 */
void PrintData(void);

#endif /* INC_MPP_H_ */
