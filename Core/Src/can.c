#include "can.h"
#include <stdio.h>
#include "data.h"

extern FDCAN_HandleTypeDef hfdcan1;
extern UART_HandleTypeDef  huart1;
extern volatile uint8_t mpp_id_assigned_flag;
extern MPP_Battery_t battery[MAX_MPP];

HAL_StatusTypeDef CAN_Init(void)
{
	FDCAN_FilterTypeDef f = {0};

	f.IdType = FDCAN_STANDARD_ID;
	f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	f.FilterType = FDCAN_FILTER_RANGE;

	f.FilterIndex = 0;
	f.FilterID1 = 0x70;
	f.FilterID2 = 0x78;
	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK)
        return HAL_ERROR;

	f.FilterIndex = 1;
	f.FilterID1 = 0xB0;
	f.FilterID2 = 0xB8;
	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK)
        return HAL_ERROR;

	f.FilterType = FDCAN_FILTER_MASK;

	f.FilterIndex = 2;
	f.FilterID1 = 0x400;
	f.FilterID2 = 0x70C;
	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK)
        return HAL_ERROR;

	f.FilterIndex = 3;
	f.FilterID1 = 0x500;
	f.FilterID2 = 0x70C;
	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK)
        return HAL_ERROR;

	f.FilterIndex = 4;
	f.FilterID1 = 0X600;
	f.FilterID2 = 0x70C;
 	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK)
        return HAL_ERROR;

	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

	if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
        return HAL_ERROR;


	return HAL_FDCAN_Start(&hfdcan1);
}

HAL_StatusTypeDef CAN_SendFrames(uint32_t id, uint8_t *data, uint8_t len)
{
    static const uint32_t dlc_table[] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3,
        FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7,
        FDCAN_DLC_BYTES_8
    };

    if (len > 8) return HAL_ERROR;

    FDCAN_TxHeaderTypeDef tx = {0};
    tx.Identifier          = id;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = dlc_table[len];
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, data);
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rxHeader = {0};
    uint8_t data[8]          = {0};

    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rxHeader, data) != HAL_OK)
        return;


	/*Control Status Frame*/

    if((rxHeader.Identifier > 0x70)&&(rxHeader.Identifier < 0x79) && ((rxHeader.Identifier & 0x7F) > 0x70) && ((rxHeader.Identifier & 0x7F) < 0x79) ){
		battery[rxHeader.Identifier & 0x0F].mpp_id= rxHeader.Identifier & 0xF;
		battery[rxHeader.Identifier & 0x0F].protocol_version = data[0];
		battery[rxHeader.Identifier & 0x0F].control_status = data[1];
		battery[rxHeader.Identifier & 0x0F].bmu_status_1=data[2];
		battery[rxHeader.Identifier & 0x0F].bmu_status_2=data[3];
		battery[rxHeader.Identifier & 0x0F].bmu_status_3=data[4];
		battery[rxHeader.Identifier & 0x0F].charge_status=data[6];
		mpp_id_assigned_flag = 1;
		battery[rxHeader.Identifier & 0x0F].last_mpp_update_counter = HAL_GetTick();
	}

	/*SOP Frame*/

	if(((rxHeader.Identifier & 0xBF) > 0xB0) && ((rxHeader.Identifier & 0xBF) < 0xB9) ){
		battery[rxHeader.Identifier & 0x0F].sop_discharge[0]=  data[0];
		battery[rxHeader.Identifier & 0x0F].sop_discharge[1] = data[1];
		battery[rxHeader.Identifier & 0x0F].sop_discharge[2]=  data[2];
		battery[rxHeader.Identifier & 0x0F].sop_discharge[3]=  data[3];
		battery[rxHeader.Identifier & 0x0F].sop_charge[0]   =  data[4];
		battery[rxHeader.Identifier & 0x0F].sop_charge[1]	=  data[5];
		battery[rxHeader.Identifier & 0x0F].sop_charge[2]	=  data[6];
		battery[rxHeader.Identifier & 0x0F].sop_charge[3]	=  data[7];
		battery[rxHeader.Identifier & 0x0F].last_mpp_update_counter = HAL_GetTick();


	}

	/*Voltage-Temperature data frame*/
	if((rxHeader.Identifier & 0xF0F) == 0x400)
	{

		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage_max = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage_min = ((data[2] << 8) | data[3]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_temp_max    = ((data[4] << 8) | data[5]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_temp_min    = ((data[6] << 8) | data[7]);

	}

	if((rxHeader.Identifier & 0xF0F) == 0x401)
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].pack_voltage = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].pack_current = ((data[2] << 8) | data[3]);
		battery[(rxHeader.Identifier >> 4) & 0xF].command_charge_current = ((data[4] << 8) | data[5]);
	}

	if((rxHeader.Identifier & 0xF0F) == 0x402)
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].rsoc = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].remaining_capacity = ((data[2] << 8) | data[3]);
		battery[(rxHeader.Identifier >> 4) & 0xF].soh = data[4];
	}

	if((rxHeader.Identifier & 0xF0F) == 0x500)
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].battery_id = data[0];
		battery[(rxHeader.Identifier >> 4) & 0xF].rated_capacity = ((data[1] << 8) | data[2]);
		battery[(rxHeader.Identifier >> 4) & 0xF].rated_voltage =  ((data[3] << 8) | data[4]);
		battery[(rxHeader.Identifier >> 4) & 0xF].fet_test_voltage =  ((data[5] << 8) | data[6]);

	}

	if(((rxHeader.Identifier & 0xF0F) == 0x501))
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].discharge_voltage_min = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].discharge_current_max = ((data[2] << 8) | data[3]);
		battery[(rxHeader.Identifier >> 4) & 0xF].rated_capacity = ((data[1] << 8) | data[2]);
		battery[(rxHeader.Identifier >> 4) & 0xF].rated_voltage =  ((data[3] << 8) | data[4]);
		battery[(rxHeader.Identifier >> 4) & 0xF].fet_test_voltage =  ((data[5] << 8) | data[6]);

	}

	if(((rxHeader.Identifier & 0xF0F) == 0x502))
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].charge_voltage_max = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].charge_current_max = ((data[2] << 8) | data[3]);
		battery[(rxHeader.Identifier >> 4) & 0xF].charge_time_max =  ((data[4] << 8) | data[5]);
	}


	if(((rxHeader.Identifier & 0xF0F) == 0x600))
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[0] = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[1] = ((data[2] << 8) | data[3]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[2] = ((data[4] << 8) | data[5]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[3] = ((data[6] << 8) | data[7]);
	}

	if(((rxHeader.Identifier & 0xF0F) == 0x601))
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[4] = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[5] = ((data[2] << 8) | data[3]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[6] = ((data[4] << 8) | data[5]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[7] = ((data[6] << 8) | data[7]);
	}

	if(((rxHeader.Identifier & 0xF0F) == 0x602))
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[8] = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[9] = ((data[2] << 8) | data[3]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[10] = ((data[4] << 8) | data[5]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[11] = ((data[6] << 8) | data[7]);
	}

	if(((rxHeader.Identifier & 0xF0F) == 0x603))
	{
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[12] = ((data[0] << 8) | data[1]);
		battery[(rxHeader.Identifier >> 4) & 0xF].cell_voltage[13] = ((data[2] << 8) | data[3]);
	}

}
