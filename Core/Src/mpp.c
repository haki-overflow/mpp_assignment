#include "mpp.h"

extern UART_HandleTypeDef huart1;
extern volatile uint8_t mpp_id_assigned_flag;
extern MPP_Battery_t battery[MAX_MPP];

static const uint32_t pin_number[4] = {GPIO_PIN_15, GPIO_PIN_13, GPIO_PIN_11, GPIO_PIN_9};
static uint8_t mpp = 1;

void AssignID(void)
{
    static int count = 0;

    if (mpp_id_assigned_flag == 1)
    {
        if (battery[mpp].mpp_id != 0)
            mpp = mpp + 1;
        mpp_id_assigned_flag = 0;
    }

    uint8_t tx[2] = {mpp, mpp << 4};
    uint8_t tx_data[2] = {0x20, 0x91};
    CAN_SendFrames(0x88, tx_data, 2);

    if (mpp_id_assigned_flag == 0 && battery[mpp].mpp_id == 0 && mpp < 5)
    {
        CAN_SendFrames(0x6E, tx, 2);
        count++;
        if (count >= 20)
        {
            HAL_GPIO_WritePin(GPIOE, pin_number[mpp - 1], GPIO_PIN_RESET);
            HAL_Delay(1000);
            HAL_GPIO_WritePin(GPIOE, pin_number[mpp - 1], GPIO_PIN_SET);
            count = 0;
        }
    }
}

void Purge()
{
	uint32_t now = HAL_GetTick();
    static uint8_t mpp_checker = 1;

    if (battery[mpp_checker].mpp_id != 0)
    {
        if ((now - battery[mpp_checker].last_mpp_update_counter) > 500)
        {
        	battery[mpp_checker] = (MPP_Battery_t){0};
        	if(mpp > mpp_checker) mpp = mpp_checker;
        }
    }
    mpp_checker++;
    if (mpp_checker >= 5) mpp_checker = 1;
}

void PrintData(void)
{
    char msg[500];
    int len;

    for (uint8_t i = 1; i < 5; i++)
    {
        len = sprintf(msg, "\n--- MPP %d ---\n"
                      "Protocol: %u  Control: %u  Charge Status: %u\n",
                      battery[i].mpp_id, battery[i].protocol_version,
                      battery[i].control_status, battery[i].charge_status);
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);

//        len = sprintf(msg,
//                      "Cell V Max: %u mV  Min: %u mV\n"
//                      "Cell T Max: %.1fK  Min: %.1fK\n",
//                      battery[i].cell_voltage_max, battery[i].cell_voltage_min,
//                      battery[i].cell_temp_max / 10.0, battery[i].cell_temp_min / 10.0);
//        HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);
//
//        len = sprintf(msg,
//                      "Pack V: %u mV  Pack I: %d mA\n  Estimated Full Charge Time: %u sec\n"
//                      "RSOC: %u%%  SOH: %u  Remaining capacity: %u mAh\n",
//                      battery[i].pack_voltage * 10,
//                      battery[i].pack_current,
//                      battery[i].estimated_time_to_full_charge,
//                      battery[i].rsoc / 100,
//                      battery[i].soh,
//                      battery[i].remaining_capacity);
//        HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);
//
//        len = sprintf(msg,
//                      "Battery ID: %u  Rated Capacity: %u mAh  Rated Voltage: %u mV\n"
//                      "Discharge Voltage Min: %u mV\n",
//                      battery[i].battery_id, battery[i].rated_capacity,
//                      battery[i].rated_voltage, battery[i].discharge_voltage_min);
//        HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);
//
//        for (int j = 0; j < 14; j++)
//        {
//            len = sprintf(msg, "Cell %d: %u mV\n", j + 1, battery[i].cell_voltage[j]);
//            HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);
//        }
    }
}
