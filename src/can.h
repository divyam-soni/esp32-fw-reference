#ifndef CAN_H
#define CAN_H

#include "driver/gpio.h"
#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <stdint.h>
#include <stdbool.h>

void can_app_start(void);

#define MAX_CAN_SLOTS 63
#define MAX_DATA_LENGTH 8

typedef struct {
    uint32_t can_id;
    uint8_t data[8];
} CanSlot;

typedef struct {
    uint32_t objID;     // Message object index (1..n)
    uint32_t id;        // CAN message ID
    uint8_t  length;    // Length of data (0-8 bytes)
    uint8_t  data[8];   // Data field (maximum 8 bytes for standard CAN)
} CAN_Message;

// Enumeration for message identifiers
typedef enum {
    vSECC_CMS_301 = 0x301,
    vSECC_CMS_303 = 0x303,
    vSECC_CMS_304 = 0x304,
    vSECC_CMS_308 = 0x308,
    vSECC_CMS_30A = 0x30A,
    vSECC_CMS_30B = 0x30B,
    vSECC_CMS_701 = 0x701,
    vSECC_CMS_703 = 0x703,
    vSECC_CMS_704 = 0x704,
    vSECC_CMS_708 = 0x708,
    vSECC_CMS_70A = 0x70A,
    vSECC_CMS_70B = 0x70B,
    CMSTOIOTGunStop_682 = 0x682,
    CMSTOIOT_GUN_1_ENRG = 0x60A,    // check with bhargav
    CMSTOIOT_GUN_2_ENRG = 0x615,    // check with bhargav
    CMSTOIOT_61B = 0x61B,
    CMSTOIOT_617 = 0x617,
    CMSTOIOT_601 = 0x601,
    CMSTOIOT_61D = 0x61D,
    vSECC_CMS_302 = 0x302,
    vSECC_CMS_702 = 0x702,
    vSECC_CMS_306 = 0x306,
    vSECC_CMS_706 = 0x706,
    CMSTOIOT_628 = 0x628,
    CMSTOIOT_629 = 0x629,
    CMSTOIOT_611 = 0x611,




} CAN_MessageID;

typedef enum {
    obj_vSECC_CMS_301 = 1,
    obj_vSECC_CMS_303 = 2,
    obj_vSECC_CMS_304 = 3,
    obj_vSECC_CMS_308 = 4,
    obj_vSECC_CMS_30A = 5,
    obj_vSECC_CMS_30B = 6,
    obj_vSECC_CMS_701 = 7,
    obj_vSECC_CMS_703 = 8,
    obj_vSECC_CMS_704 = 9,
    obj_vSECC_CMS_708 = 10,
    obj_vSECC_CMS_70A = 11,
    obj_vSECC_CMS_70B = 12,
    obj_CMSTOIOTGunStop_682 = 13,
    obj_CMSTOIOT_GUN_1_ENRG = 14,    // check with bhargav
    obj_CMSTOIOT_GUN_2_ENRG = 15,    // check with bhargav
    obj_CMSTOIOT_61B = 16,    
    obj_CMSTOIOT_617 = 17,
    obj_CMSTOIOT_601 = 18,
    obj_CMSTOIOT_61D = 19,
    obj_vSECC_CMS_302 = 20,
    obj_vSECC_CMS_702 = 21,
    obj_vSECC_CMS_306 = 22,
    obj_vSECC_CMS_706 = 23,
    obj_CMSTOIOT_628 = 24,
    obj_CMSTOIOT_629 = 25,
    obj_CMSTOIOT_611 = 26,

} CAN_objID;

typedef union {
    uint8_t raw_bytes[8];  // Access entire 8-byte CAN message
    
    struct {
        // Byte 0: Right Gun Faults (bits 0-7)
        uint8_t RightGunFault : 1;
        uint8_t RightPositiveContactorFault : 1;
        uint8_t RightNegativeContactorFault : 1;
        uint8_t RightGunIMDFault : 1;
        uint8_t RightIMDResFault : 1;
        uint8_t RightTempFault : 1;
        uint8_t RightParmanantFault : 1;
        // uint8_t RightUnusedBit7 : 1;  
        uint8_t LeftGunFault : 1;

        // Byte 1: Left Gun Faults (bits 8-15)
        uint8_t LeftPositiveContactorFault : 1;
        uint8_t LeftNegativeContactorFault : 1;
        uint8_t LeftGunIMDFault : 1;
        uint8_t LeftIMDResFault : 1;
        uint8_t LeftTempFault : 1;
        uint8_t LeftParmanantFault : 1;
        uint8_t ChargerFault : 1;
        // uint8_t LeftUnusedBit15 : 1;  // Padding

        // Byte 2: Charger Faults (bits 16-23)
        uint8_t ChargerPermantFault : 1;
        uint8_t ChargerTempFault : 1;
        uint8_t VoltageBalanceFault : 1;
        uint8_t CurrentBalanceFault : 1;
        uint8_t VoltageLimitFault : 1;
        uint8_t CurrentLimitFault : 1;
        uint8_t FrequncyLimitFault : 1;

        // Byte 3: More Charger Faults (bits 24-31)
        uint8_t EMButtonFault : 1;
        uint8_t SPDFault : 1;
        uint8_t ELRFBFault : 1;
        uint8_t ACContactorFault : 1;
        uint8_t ACEMFault : 1;
        uint8_t DCEM1Fault : 1;
        uint8_t DCEM2Fault : 1;
        uint8_t IMDM1Fault : 1;

        // Byte 4: ModBus/VSECC Faults (bits 32-39)
        uint8_t IMDM2Fault : 1;
        uint8_t VSECCCyclic : 1;
        uint8_t TonheRightCyclic : 1;
        uint8_t TonheLeftCyclic : 1;
        uint8_t TonheRight1Fault : 1;
        uint8_t TonheRight2Fault : 1;
        uint8_t TonheRight3Fault : 1;
        uint8_t TonheLeft1Fault : 1;

        // Byte 5: Tonhe Faults (bits 40-47)
        uint8_t TonheLeft2Fault : 1;
        uint8_t TonheLeft3Fault : 1;
        uint8_t RsvdBit42 : 1;
        uint8_t RsvdBit43 : 1;
        uint8_t RsvdBit44 : 1;
        uint8_t RsvdBit45 : 1;
        uint8_t RsvdBit46 : 1;
        uint8_t RsvdBit47 : 1;

        // Bytes 6-7: Reserved (bits 48-63)
        uint16_t rsvd1;
    } bitfaults;
} Charger_Left_Right_fault;

// Structure to hold all gun data
typedef struct {

    uint8_t gun_index;
    // Signals from 0x301 and 0x701
    bool        targetContactorStatus;
    uint8_t     evConnectionStatus;
    uint8_t     chargingState;
    double       targetVoltage;
    double       targetCurrent;
    uint8_t     batteryStateOfCharge;
    uint16_t    cableCheckVoltage;

    // Signals from 0x303 and 0x703
    double    measuredVoltage;
    double    measuredCurrent;
    uint16_t    status;

    // Signals charging station from 0x304 and 0x704
    uint32_t    limitVoltageMin;
    uint32_t    limitVoltageMax;
    uint32_t    limitPowerMax;
    uint32_t    limitPowerMin;

    // Signals from 0x308 and 0x708
    uint64_t    vehicleId;
    uint64_t    stored_vehicle_id; 

    // Signals from 0x30A and 0x70A
    uint16_t    chargingProfileMaxPowerLimit;
    uint16_t    timeToFullSoC;

    // Signals from 0x30B and 0x70B
    uint16_t    evMaxVoltage;
    uint16_t    evMaxCurrent;
    uint16_t    evMaxPower;

    //stop charging ack
    uint8_t     stopCharging_ack;

    //Energy variables
    uint64_t    energySoFar;
    bool        isEnergyInit;
    uint64_t    intialEnergy;
    double      measuredDeltaEnergy;
    double      diffEnergyFromCAN;
    /*
    for charging mode
    0 -> available to charge
    1 -> slow charging
    2 -> fast charging
    */
    uint8_t     chargingMode;    
    
    uint8_t fault_raw_bytes[8];      // Raw binary data
    char fault_hex_string[17];
    Charger_Left_Right_fault faultData;

    uint16_t tempratureGunPositive;
    uint16_t tempratureGunNegetive;
    uint8_t tempratureBusBar1;
    uint8_t tempratureBusBar2;
    uint8_t tempratureEmb;
    uint8_t tempratureFluid;

    bool isChargingDone;

    uint16_t startSoc;
    bool operative;
    bool showSlowCharging;
    bool reset;

    CanSlot slots[MAX_CAN_SLOTS];
    uint16_t estimatedTimeToFullSoc;

} GunData;

typedef enum {
    ENERGY_PROCESS_SUCCESS = 0,
    ENERGY_PROCESS_NULL_PTR,
    ENERGY_PROCESS_INVALID_SIDE,
    ENERGY_PROCESS_INVALID_DATA_LENGTH,
    ENERGY_PROCESS_ENERGY_OVERFLOW,
    ENERGY_PROCESS_NEGATIVE_DELTA
} EnergyProcessResult;



// CAN function prototypes
void can_receive_task(void *pvParameters);
void process_vSECC_CMS_301_701(GunData* gun, CAN_Message* msg);
void process_vSECC_CMS_303_703(GunData* gun, CAN_Message* msg);
void process_vSECC_CMS_304_704(GunData* gun, CAN_Message* msg);
void process_vSECC_CMS_308_708(GunData* gun, CAN_Message* msg);
void process_vSECC_CMS_30A_70A(GunData* gun, CAN_Message* msg);
void process_vSECC_CMS_30B_70B(GunData* gun, CAN_Message* msg);
void process_CMSTOIOTGunStop_682(GunData* gun, CAN_Message* msg, uint8_t gun_side);
void process_CMSTOIOT_ENRG(GunData* gun, CAN_Message* msg, uint8_t gun_side);
void process_CMSTOIOT_61B(GunData* gun, CAN_Message* msg, uint8_t gun_id);
void process_CMSTOIOT_617(GunData* gun, CAN_Message* msg);
void process_CMSTOIOT_601(GunData* gun, CAN_Message* msg, uint8_t gun_id);
void process_CMSTOIOT_61D(GunData* gun, CAN_Message* msg, uint8_t gun_side);
void process_vSECC_CMS_302_702(GunData* gun, CAN_Message* msg);
void process_vSECC_CMS_306_706(GunData* gun, CAN_Message* msg);
void process_CMSTOIOT_628_629(GunData* gun, CAN_Message* msg);
void check_can_availability();
void send_charging_power(int station_power_kw_left, int gun_id);
void store_can_data(GunData* gun, uint32_t can_id, uint8_t* data);
void process_CMSTOIOT_611(CAN_Message* msg);
void set_gun_slot(GunData* gun, int index, uint32_t can_id, uint8_t* data);
void set_charger_tx_data(GunData* gun, uint32_t can_id, uint8_t* data);
int get_can_index(uint32_t can_id);
esp_err_t can_send_message_for_bootloading(uint32_t identifier, uint8_t *data, uint8_t data_length);

void can_recover_bus();

void firmware_update();
#endif // CAN_H