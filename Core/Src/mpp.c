/**
 * @file    mpp.c
 * @brief   MPP driver: assigns CAN IDs to connected MPP battery units,
 *          removes (purges) batteries that stop responding, and prints
 *          battery telemetry over UART for debugging.
 *
 * This file owns all the state needed to track which MPP slot (1-4) is
 * currently being assigned, and which slot is being checked for timeout.
 * Nothing outside this file needs to know about that state - mymain.c
 * just calls AssignID(), Purge(), and PrintData() once per loop iteration.
 */

#include "mpp.h"

extern UART_HandleTypeDef huart1;
extern volatile uint8_t mpp_id_assigned_flag;
extern MPP_Battery_t battery[MAX_MPP];

/**
 * GPIO pins wired to each MPP slot's ACTIVATE-style signal.
 * Index 0 = slot 1, index 1 = slot 2, and so on.
 * These are toggled to "kick" a battery that isn't responding to ID assignment.
 */
static const uint32_t pin_number[4] = {GPIO_PIN_15, GPIO_PIN_13, GPIO_PIN_11, GPIO_PIN_9};

/**
 * Which MPP slot (1-4) we are currently trying to assign an ID to.
 * Starts at 1 and only moves forward once a battery has acknowledged its ID.
 */
static uint8_t mpp = 1;

/**
 * @brief Handle assigning an ID to the next unassigned MPP battery.
 *
 * How it works, step by step:
 *  1. If the previous battery just acknowledged (mpp_id_assigned_flag == 1)
 *     and its slot is now filled in, move on to the next slot (mpp + 1).
 *  2. Send a "heartbeat" frame (ID 0x88) every call - this is unrelated to
 *     assignment itself but keeps something alive on the bus.
 *  3. If the current slot still has no battery ID and we haven't run out of
 *     slots (mpp < 5), send the actual assignment frame (ID 0x6E) asking
 *     a battery to take this slot number.
 *  4. If we've sent that assignment frame 20 times with no response, assume
 *     the battery on this slot isn't listening, and toggle its GPIO pin off
 *     then back on after a 1 second delay to try to wake it up. Reset the
 *     retry counter afterwards.
 *
 * This function is called once per main loop iteration, so "20 times" and
 * "1000 ms" are real elapsed time, not arbitrary units.
 */
void AssignID(void)
{
    /* Counts how many assignment attempts we've made for the current slot. */
    static int count = 0;

    /* Step 1: previous battery acknowledged -> move to next slot */
    if (mpp_id_assigned_flag == 1)
    {
        if (battery[mpp].mpp_id != 0)
            mpp = mpp + 1;
        mpp_id_assigned_flag = 0;
    }

    /* Step 2: send the periodic heartbeat/status frame */
    uint8_t tx[2] = {mpp, mpp << 4};
    uint8_t tx_data[2] = {0x20, 0x91};
    CAN_SendFrames(0x88, tx_data, 2);

    /* Step 3 + 4: still trying to assign the current slot */
    if (mpp_id_assigned_flag == 0 && battery[mpp].mpp_id == 0 && mpp < 5)
    {
        /* Ask whatever battery is listening to take this slot number */
        CAN_SendFrames(0x6E, tx, 2);
        count++;

        /* No response after enough tries -> retrigger the battery's pin */
        if (count >= 20)
        {
            HAL_GPIO_WritePin(GPIOE, pin_number[mpp - 1], GPIO_PIN_RESET);
            HAL_Delay(1000);
            HAL_GPIO_WritePin(GPIOE, pin_number[mpp - 1], GPIO_PIN_SET);
            count = 0;
        }
    }
}

/**
 * @brief Check ONE MPP slot for a timeout and clear it if it has gone stale.
 *
 * Each call only looks at a single slot (mpp_checker), then moves on to the
 * next slot for the following call. This spreads the timeout check across
 * loop iterations instead of checking all 4 slots every time.
 *
 * Steps:
 *  1. If the slot we're checking actually has a battery assigned to it
 *     (mpp_id != 0), see how long it's been since we last heard from it.
 *  2. If that's more than 500ms, the battery is considered disconnected:
 *     wipe the whole struct back to zero (clears mpp_id, voltages, etc).
 *  3. If the slot we just cleared was "ahead of" the slot we're currently
 *     trying to assign (mpp), rewind mpp back to the cleared slot so the
 *     next AssignID() call reuses that freed-up slot number instead of
 *     skipping it.
 *  4. Move mpp_checker to the next slot (1 -> 2 -> 3 -> 4 -> back to 1).
 *     Slot 0 is intentionally skipped since MPP IDs start at 1.
 */
void Purge()
{
	uint32_t now = HAL_GetTick();

    /* Which slot (1-4) we're checking this call. */
    static uint8_t mpp_checker = 1;

    if (battery[mpp_checker].mpp_id != 0)
    {
        if ((now - battery[mpp_checker].last_mpp_update_counter) > 500)
        {
            /* Timed out - clear everything we know about this battery */
        	battery[mpp_checker] = (MPP_Battery_t){0};

            /* Free up this slot number for reassignment if needed */
        	if(mpp > mpp_checker) mpp = mpp_checker;
        }
    }

    /* Move to the next slot for next time, wrapping 4 -> 1 */
    mpp_checker++;
    if (mpp_checker >= 5) mpp_checker = 1;
}

/**
 * @brief Print a readable status report for all 4 MPP slots over UART1.
 *
 * Purely for debugging - loops through battery[1] to battery[4] and prints,
 * for each one: protocol/control status, cell voltage and temperature
 * extremes, pack voltage/current, charge estimate, RSOC/SOH/remaining
 * capacity, battery ID and ratings, and all 14 individual cell voltages.
 *
 * Each sprintf() builds one chunk of text into msg[], then HAL_UART_Transmit
 * sends it out immediately - this is done in pieces rather than one big
 * string so msg[] doesn't need to be huge.
 */
void PrintData(void)
{
    char msg[500];
    int len;

    for (uint8_t i = 1; i < 5; i++)
    {
        /* Header + basic status bytes */
        len = sprintf(msg, "\n--- MPP %d ---\n"
                      "Protocol: %u  Control: %u  Charge Status: %u\n",
                      battery[i].mpp_id, battery[i].protocol_version,
                      battery[i].control_status, battery[i].charge_status);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);

        /* Cell voltage / temperature extremes (temps stored as tenths of a Kelvin) */
        len = sprintf(msg,
                      "Cell V Max: %u mV  Min: %u mV\n"
                      "Cell T Max: %.1fK  Min: %.1fK\n",
                      battery[i].cell_voltage_max, battery[i].cell_voltage_min,
                      battery[i].cell_temp_max / 10.0, battery[i].cell_temp_min / 10.0);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);

        /* Pack-level electrical data and charge state */
        len = sprintf(msg,
                      "Pack V: %u mV  Pack I: %d mA\n  Estimated Full Charge Time: %u sec\n"
                      "RSOC: %u%%  SOH: %u  Remaining capacity: %u mAh\n",
                      battery[i].pack_voltage * 10,
                      battery[i].pack_current,
                      battery[i].estimated_time_to_full_charge,
                      battery[i].rsoc / 100,
                      battery[i].soh,
                      battery[i].remaining_capacity);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);

        /* Battery identity and rated specs */
        len = sprintf(msg,
                      "Battery ID: %u  Rated Capacity: %u mAh  Rated Voltage: %u mV\n"
                      "Discharge Voltage Min: %u mV\n",
                      battery[i].battery_id, battery[i].rated_capacity,
                      battery[i].rated_voltage, battery[i].discharge_voltage_min);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);

        /* All 14 individual cell voltages, one line each */
        for (int j = 0; j < 14; j++)
        {
            len = sprintf(msg, "Cell %d: %u mV\n", j + 1, battery[i].cell_voltage[j]);
            HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);
        }
    }
}
