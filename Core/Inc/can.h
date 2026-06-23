#ifndef INC_CAN_H_
#define INC_CAN_H_

#include "main.h"

HAL_StatusTypeDef CAN_Init(void);
HAL_StatusTypeDef CAN_SendFrames(uint32_t id, uint8_t *data, uint8_t len);
void CAN_ProcessFrames(void);
//extern volatile uint8_t mpp_id_assigned_flag;


#endif /* INC_CAN_H_ */
