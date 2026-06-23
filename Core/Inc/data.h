#ifndef DATA_H_
#define DATA_H_

#include <stdint.h>

// BMU STATUS 1

typedef enum
{
    OVP_LEVEL1 = 0x01U,
    OVP_LEVEL2 = 0x02U,
    OVP_LEVEL3 = 0x03U,
    OVP_LEVEL4 = 0x04U,

    UVP_LEVEL1 = 0x09U,
    UVP_LEVEL2 = 0x0AU,
    UVP_LEVEL3 = 0x0BU,
    UVP_LEVEL4 = 0x0CU,
    UVP_LEVEL5 = 0x0DU,
} VoltageProtectiveInfo;

typedef enum
{
    OCC_LEVEL1 = 0x01U,
    OCC_LEVEL2 = 0x02U,

    ODC_LEVEL1 = 0x09U,
    ODC_LEVEL2 = 0x0AU,
    ODC_LEVEL3 = 0x0BU,
    ODC_LEVEL4 = 0x0CU,
} CurrentProtectiveInfo;

// BMU STATUS 2

typedef enum
{
    ODT_LEVEL1 = 0x01U,
    ODT_LEVEL2 = 0x02U,
    ODT_LEVEL3 = 0x03U,
    ODT_LEVEL4 = 0x04U,
    ODT_LEVEL5 = 0x05U,
    ODT_LEVEL6 = 0x06U,

    UDT_LEVEL1 = 0x09U,
    UDT_LEVEL2 = 0x0AU,
    UDT_LEVEL3 = 0x0BU,
    UDT_LEVEL4 = 0x0CU,
    UDT_LEVEL5 = 0x0DU,
} TemperatureProtectiveInfo;


#define MPP_CELL_COUNT                 14U
#define MPP_BMU_STATUS_COUNT           3U
#define MPP_SOP_DISCHARGE_COUNT        4U
#define MPP_SOP_CHARGE_COUNT           4U
#define MPP_FAIL_STATE_COUNT           8U
#define MAX_MPP                        5U

#define MPP_PROTOCOL_VERSION           0x20U

extern uint8_t ECU_STATE;
extern uint8_t BMU_STATE;


typedef struct __attribute__((packed))
{
    /* For IDs 0x7n*/
    uint8_t protocol_version;
    uint8_t control_status;
    uint8_t bmu_status_1;
    uint8_t bmu_status_2;
    uint8_t bmu_status_3;
    uint8_t CHG_status;



    /* For IDs 0x4n0*/
    uint16_t cell_voltage_max;
    uint16_t cell_voltage_min;
    int16_t  cell_temp_max;
    int16_t  cell_temp_min;

    /* For IDs 0x4n1*/
    uint16_t pack_voltage;
    int16_t  pack_current;
    uint16_t command_charge_current;
    uint16_t estimated_time_to_full_charge;

    /* For IDs 0x4n2*/
    uint16_t rsoc;
    uint8_t  soh;
    uint16_t remaining_capacity;

    /* For IDs 0x4n3*/
    uint8_t fault_status_1;
    uint8_t fault_status_2;
    uint8_t fault_status_3;
    uint8_t fault_status_4;
    uint8_t fault_status_5;
    uint8_t fault_status_6;
    uint8_t fault_status_7;
    uint8_t fault_status_8;

    /* For IDs 0x5n0*/
    uint8_t  battery_id;
    uint16_t rated_capacity;
    uint16_t rated_voltage;
    uint16_t fet_test_voltage;

    /* For IDs 0x5n1*/
    uint16_t discharge_voltage_min;
    uint16_t discharge_current_max;

    /* For IDs 0x5n2*/
    uint16_t charge_voltage_max;
    uint16_t charge_current_max;
    uint16_t charge_time_max;
    uint8_t  charge_status;

    uint8_t  sop_discharge[MPP_SOP_DISCHARGE_COUNT];
    uint8_t  sop_charge[MPP_SOP_CHARGE_COUNT];

    uint16_t cell_voltage[MPP_CELL_COUNT];
    uint8_t mpp_id;
    uint32_t last_mpp_update_counter;


} MPP_Battery_t;

extern MPP_Battery_t battery[MAX_MPP];


void MPP_Data_Init(void);


#endif /* DATA_H_ */
