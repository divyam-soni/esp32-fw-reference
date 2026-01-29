#include "can.h"
#include "esp_log.h"
#include <stdio.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "freertos/queue.h"
#include "globals.h"
#include <math.h> 
#include "esp_timer.h"

#define TAG "CAN"
#define CAN_RX_GPIO GPIO_NUM_15
#define CAN_TX_GPIO GPIO_NUM_16
#define CAN_BAUD_RATE TWAI_TIMING_CONFIG_125KBITS
#define CAN_QUEUE_SIZE 20 // Increased from 5 to handle bursts
#define MUTEX_WAIT_MS 5  // Reduced from 10ms
#define OPERATIONAL_STATUS_OPERATIVE   0x0
#define OPERATIONAL_STATUS_INOPERATIVE 0x1


// Internal prototypes
static void handle_can_message(const twai_message_t *msg);
static inline uint8_t get_gun_index(uint32_t id);

bool leftGunEnergyInitialize = false;
bool rightGunEnergyInitialize = false;


double currentRightEnergy = 0.0;
double currentLeftEnergy = 0.0;

bool lastChargingModeWasFast = false;

static int64_t last_can_message_time = 0;

const char* energyProcessErrorStrings[] = {
    "Success",
    "Null pointer encountered",
    "Invalid gun side specified",
    "Invalid data length for message",
    "Energy value overflow detected",
    "Negative energy delta detected"
};

GunData gun1;
GunData gun2;

CAN_Message canMessages[] = {
    [obj_vSECC_CMS_301]         = {vSECC_CMS_301, vSECC_CMS_301, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_303]         = {vSECC_CMS_303, vSECC_CMS_303, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_304]         = {vSECC_CMS_304, vSECC_CMS_304, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_308]         = {vSECC_CMS_308, vSECC_CMS_308, 6, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_30A]         = {vSECC_CMS_30A, vSECC_CMS_30A, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_30B]         = {vSECC_CMS_30B, vSECC_CMS_30B, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_701]         = {vSECC_CMS_701, vSECC_CMS_701, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_703]         = {vSECC_CMS_703, vSECC_CMS_703, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_704]         = {vSECC_CMS_704, vSECC_CMS_704, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_708]         = {vSECC_CMS_708, vSECC_CMS_708, 6, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_70A]         = {vSECC_CMS_70A, vSECC_CMS_70A, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_70B]         = {vSECC_CMS_70B, vSECC_CMS_70B, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOTGunStop_682]   = {CMSTOIOTGunStop_682, CMSTOIOTGunStop_682, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},  
    [obj_CMSTOIOT_GUN_1_ENRG]   = {CMSTOIOT_GUN_1_ENRG, CMSTOIOT_GUN_1_ENRG, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},  
    [obj_CMSTOIOT_GUN_2_ENRG]   = {CMSTOIOT_GUN_2_ENRG, CMSTOIOT_GUN_2_ENRG, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},  
    [obj_CMSTOIOT_61B]          = {CMSTOIOT_61B, CMSTOIOT_61B, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_617]          = {CMSTOIOT_617, CMSTOIOT_617, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_601]          = {CMSTOIOT_601, CMSTOIOT_601, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_61D]          = {CMSTOIOT_61D, CMSTOIOT_61D, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_302]         = {vSECC_CMS_302, vSECC_CMS_302, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_702]         = {vSECC_CMS_702, vSECC_CMS_702, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_306]         = {vSECC_CMS_306, vSECC_CMS_306, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_vSECC_CMS_706]         = {vSECC_CMS_706, vSECC_CMS_706, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_628]          = {CMSTOIOT_628, CMSTOIOT_628, 6, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_629]          = {CMSTOIOT_629, CMSTOIOT_629, 6, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    [obj_CMSTOIOT_611]         = {CMSTOIOT_611, CMSTOIOT_611, 8, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}}, 


};

static void reset_gun_data_after_disconnect(GunData* data);

void can_app_start(void)
{
    // Loop through all guns and initialize their mutexes and queues
    for (int i = 0; i < NUM_GUNS; i++) {

         // Create a mutex for each gun to allow safe concurrent access
        gun_mutexes[i] = xSemaphoreCreateMutex();

        //check if creation failed
        if (gun_mutexes[i] == NULL) {
            ESP_LOGE(TAG, "Failed to create mutex for Gun %d", i);   // LOGE will print the Error log
            return;  // Abort initialization if mutex fails
        }

        gun_queues[i] = xQueueCreate(CAN_QUEUE_SIZE, sizeof(GunData));
        
        if (gun_queues[i] == NULL) {
            ESP_LOGE(TAG, "Failed to create queue for Gun %d", i);
            return;
        }
    }

    gpio_set_direction(GPIO_NUM_48, GPIO_MODE_OUTPUT);

    gpio_set_level(GPIO_NUM_48, 0);
    gpio_set_level(GPIO_NUM_4, 1);

    // twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_RX_GPIO, CAN_TX_GPIO, TWAI_MODE_NORMAL);   //old esp
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);   //new esp
    twai_timing_config_t t_config = CAN_BAUD_RATE();

    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_ERROR_CHECK(twai_start());

    uint32_t alerts = TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_OFF;
    ESP_ERROR_CHECK(twai_reconfigure_alerts(alerts, NULL));

    gpio_set_level(GPIO_NUM_4, 0);
    //ESP_LOGI(TAG, "CAN initialized successfully.");
}

void can_receive_task(void *pvParameters)
{
    twai_message_t msg;
    TickType_t leftTimerLastTick = xTaskGetTickCount();  // Initialize with current tick
    TickType_t rightTimerLastTick = xTaskGetTickCount(); // Initialize with current tick
    TickType_t faultVerifyTimer = xTaskGetTickCount(); // Initialize with current tick
    TickType_t toggleTimer = xTaskGetTickCount();       
    const TickType_t retryInterval = pdMS_TO_TICKS(1000); // Define interval once
    bool toggler = false;

    while (1) {
        gpio_set_level(GPIO_NUM_5, 1);
        TickType_t currentTick = xTaskGetTickCount();

        if (gstate.fw_update_start && !gstate.fw_update_in_progress) {
            firmware_update();
        }
        
        if (currentTick - toggleTimer >= retryInterval) {
            toggleTimer = currentTick;
            toggler = !toggler;
        }

        // Left gun retransmission check 
        if (currentTick - leftTimerLastTick >= retryInterval) {
            leftTimerLastTick = currentTick;
            if (!atomic_load(&chargingStoppedReceivedLeft)) {  
                if(toggler==false){
                stop_charging(2);
                }
            }else if (!atomic_load(&chargingStartReceivedLeft)) {  
                if(toggler==false){
                start_charging(2);
                }
            }
        }
        
        // Right gun retransmission check 
        if (currentTick - rightTimerLastTick >= retryInterval) {
            rightTimerLastTick = currentTick;

            
            if (!atomic_load(&chargingStoppedReceivedRight)) {  
                if(toggler==true){
                stop_charging(1);
                }
            }else if (!atomic_load(&chargingStartReceivedRight)) {  
                if(toggler==true){
                start_charging(1);
                }
            }
        }


        if (currentTick - faultVerifyTimer >= retryInterval) {
            faultVerifyTimer = currentTick;  // Update the verification timer
    
            // Check and verify left faults
            if (!atomic_load(&verifyLeftFault)) {  
                clear_faults(2);
                atomic_store(&verifyLeftFault, true);
            }
            // Check and verify right faults
            else if (!atomic_load(&verifyRightFault)) {  
                clear_faults(1);
                atomic_store(&verifyRightFault, true);
            }
            // Check and verify all station faults
            else if (!atomic_load(&verifyAllStationFault)) {  
                clear_faults(3);
                atomic_store(&verifyAllStationFault, true);
            }
            // Check and verify guns and stations faults
            else if (!atomic_load(&verifyGunsAndStationsFault)) {  
                clear_faults(4);
                atomic_store(&verifyGunsAndStationsFault, true);
            }
            else if(!atomic_load(&powerUpdatedLeft)){
                send_charging_power(station_power_kw_left, 2);
                atomic_store(&powerUpdatedLeft, true);
            }
            else if(!atomic_load(&powerUpdatedRight)){
                send_charging_power(station_power_kw_right, 1);
                atomic_store(&powerUpdatedRight, true);
            }
        }

        // Original CAN receive logic (unchanged)
        esp_err_t ret = twai_receive(&msg, pdMS_TO_TICKS(1000));
        if (ret == ESP_OK) {
            // printf("Message recived");
            handle_can_message(&msg);

            if ((msg.identifier & 0xF00) == 0x300) {
                store_can_data(&gun1, msg.identifier, msg.data);
            } else {
                store_can_data(&gun2, msg.identifier, msg.data);
            }
            
            // change msg: 
                switch (msg.identifier) {
                case 0x309: {
                    uint32_t value = 99999;
                    uint8_t data_bytes[8] = {0};
                    memcpy(data_bytes, &value, sizeof(value));
                    set_charger_tx_data(&gun1, msg.identifier, data_bytes);
                    break;
                }
                case 0x709: {
                    uint32_t value = 99999;
                    uint8_t data_bytes[8] = {0};
                    memcpy(data_bytes, &value, sizeof(value));
                    set_charger_tx_data(&gun2, msg.identifier, data_bytes);
                    break;
                }
                case 0x306: {
                    uint32_t value = 999999;
                    uint8_t data_bytes[8] = {0};
                    memcpy(data_bytes, &value, sizeof(value));
                    set_charger_tx_data(&gun1, msg.identifier, data_bytes);
                    break;
                }
                case 0x706: {
                    uint32_t value = 999999;
                    uint8_t data_bytes[8] = {0};
                    memcpy(data_bytes, &value, sizeof(value));
                    set_charger_tx_data(&gun2, msg.identifier, data_bytes);
                    break;
                }

            }
            
            isCanAvailable = true;
        } else if (ret != ESP_ERR_TIMEOUT) {
            // Error handling remains empty as per your original
        }
        

        check_can_availability();
        if(isCanAvailable == false){
            memset(canMessages[obj_CMSTOIOT_617].data, 0xFF, 8);
            process_CMSTOIOT_617(&gun1, &canMessages[obj_CMSTOIOT_617]);
            process_CMSTOIOT_617(&gun2, &canMessages[obj_CMSTOIOT_617]);
            handle_can_message(&msg);
        }
        // printf("CAN bus status: %s\n", isCanAvailable ? "Available" : "Not Available");
        gpio_set_level(GPIO_NUM_5, 0);
    }
}

esp_err_t can_send_message(uint32_t identifier, uint8_t *data, uint8_t data_length) {
    twai_message_t message;
    message.identifier = identifier;
    message.flags = TWAI_MSG_FLAG_NONE;  // Standard frame (11-bit ID)
    message.data_length_code = (data_length <= 8) ? data_length : 8;
    memcpy(message.data, data, message.data_length_code);



    esp_err_t result = twai_transmit(&message, pdMS_TO_TICKS(1000));
    
    if (result == ESP_OK) {
        // ESP_LOGI(TAG, "Message sent successfully. ID: 0x%" PRIx32, identifier);
    } else {
        // ESP_LOGE(TAG, "Failed to send message. Error: 0x%x", result);
    }
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "CAN transmit failed: 0x%x", result);
        // Add recovery logic here
            can_recover_bus();
        
    }
    return result;
}

esp_err_t can_send_message_for_bootloading(uint32_t identifier, uint8_t *data, uint8_t data_length) {
    // ESP_LOGI(TAG, "Data to send: %02X %02X %02X %02X %02X %02X %02X %02X", 
    //          data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);

    twai_message_t message;
    message.identifier = identifier;
    
    // Enable 29-bit extended identifier
    message.flags = TWAI_MSG_FLAG_EXTD;

    message.data_length_code = (data_length <= 8) ? data_length : 8;
    memcpy(message.data, data, message.data_length_code);

    esp_err_t result = twai_transmit(&message, pdMS_TO_TICKS(10));
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "Send failed: 0x%x", result);
    }
    return result;
}


static void handle_can_message(const twai_message_t *msg)
{

    // Update the last message time
    last_can_message_time = esp_timer_get_time();
    

    // stop cahrge button check
    if(msg->identifier == 0x709){
        chargingStartReceivedLeft = true;
        came709 = true;
    }
    if(msg->identifier == 0x309){
        chargingStartReceivedRight = true;
        came309 = true;
    }
    size_t msg_index = NUM_CAN_MSGS;
    bool mutex_acquired = false;

    // Attempt to match the incoming CAN ID with our known CAN message list
    for (size_t i = 0; i < NUM_CAN_MSGS; i++) {
        // can messagee[i].data = {0}
                if (canMessages[i].id == msg->identifier) {
            memcpy(canMessages[i].data, msg->data, msg->data_length_code);
            // check for can message and what is my value
            msg_index = i;
            
            break;
        }
        // printf("Out side if condition");
    }
   
    if (msg_index == NUM_CAN_MSGS) {
        // Only log unknown IDs at debug level to reduce noise
        // ESP_LOGD(TAG, "Unknown CAN ID: 0x%03" PRIx32, msg->identifier);
        return;
    }

    
        

    const uint8_t gun_idx = get_gun_index(msg->identifier);
    
    // Try to acquire mutex with shorter timeout
    if (xSemaphoreTake(gun_mutexes[gun_idx], pdMS_TO_TICKS(MUTEX_WAIT_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "Timeout acquiring mutex for Gun %d", gun_idx);
        return;
    }
    mutex_acquired = true;

    

    // Process the message
    // GunData *gun = &guns[gun_idx];
    // const CAN_Message *can_msg = &canMessages[msg_index];

    
    switch (msg->identifier){
        case vSECC_CMS_301:
            process_vSECC_CMS_301_701(&gun1, &canMessages[obj_vSECC_CMS_301]);
            break;
        case vSECC_CMS_701:
            process_vSECC_CMS_301_701(&gun2, &canMessages[obj_vSECC_CMS_701]);
            break;
        case vSECC_CMS_303:
            process_vSECC_CMS_303_703(&gun1, &canMessages[obj_vSECC_CMS_303]);
            break;
        case vSECC_CMS_703:
            process_vSECC_CMS_303_703(&gun2, &canMessages[obj_vSECC_CMS_703]);
            break;
        case vSECC_CMS_304:
            process_vSECC_CMS_304_704(&gun1, &canMessages[obj_vSECC_CMS_304]);
            break;
        case vSECC_CMS_704:
            process_vSECC_CMS_304_704(&gun2, &canMessages[obj_vSECC_CMS_704]);
            break;
        case vSECC_CMS_30A:
            process_vSECC_CMS_30A_70A(&gun1, &canMessages[obj_vSECC_CMS_30A]);
            break;
        case vSECC_CMS_70A:
            process_vSECC_CMS_30A_70A(&gun2, &canMessages[obj_vSECC_CMS_70A]);
            break;
        case vSECC_CMS_30B:
            process_vSECC_CMS_30B_70B(&gun1, &canMessages[obj_vSECC_CMS_30B]);
            break;
        case vSECC_CMS_70B:
            process_vSECC_CMS_30B_70B(&gun2, &canMessages[obj_vSECC_CMS_70B]);
            break;
        case vSECC_CMS_308:
            process_vSECC_CMS_308_708(&gun1, &canMessages[obj_vSECC_CMS_308]);
            break;
        case vSECC_CMS_708:
            process_vSECC_CMS_308_708(&gun2, &canMessages[obj_vSECC_CMS_708]);
            break;
        case CMSTOIOTGunStop_682:
            // printf("can message for stop cahrge: %d", canMessages[obj_CMSTOIOTGunStop_682].data);
            process_CMSTOIOTGunStop_682(&gun1, &canMessages[obj_CMSTOIOTGunStop_682], 1);
            process_CMSTOIOTGunStop_682(&gun2, &canMessages[obj_CMSTOIOTGunStop_682], 2);
            break;
        case CMSTOIOT_GUN_1_ENRG:
            process_CMSTOIOT_ENRG(&gun1, &canMessages[obj_CMSTOIOT_GUN_1_ENRG], 1);
            process_CMSTOIOT_ENRG(&gun2, &canMessages[obj_CMSTOIOT_GUN_1_ENRG], 2);
            break;

        case CMSTOIOT_61B:
            process_CMSTOIOT_61B(&gun1, &canMessages[obj_CMSTOIOT_61B], 1);  // Right gun
            process_CMSTOIOT_61B(&gun2, &canMessages[obj_CMSTOIOT_61B], 2);  // Left gun
            break;
        
        case CMSTOIOT_628:
            process_CMSTOIOT_628_629(&gun1, &canMessages[obj_CMSTOIOT_628]);
            break;
        
        case CMSTOIOT_629:
            process_CMSTOIOT_628_629(&gun2, &canMessages[obj_CMSTOIOT_629]);
            break;

        case CMSTOIOT_617:
            process_CMSTOIOT_617(&gun1, &canMessages[obj_CMSTOIOT_617]);
            process_CMSTOIOT_617(&gun2, &canMessages[obj_CMSTOIOT_617]);
            break;

        case CMSTOIOT_601:
            process_CMSTOIOT_601(&gun1, &canMessages[obj_CMSTOIOT_601], 1);  // Right gun
            process_CMSTOIOT_601(&gun2, &canMessages[obj_CMSTOIOT_601], 2);  // Left gun
            break;

        case CMSTOIOT_61D:
            process_CMSTOIOT_61D(&gun1, &canMessages[obj_CMSTOIOT_61D], 1);  // Right gun
            process_CMSTOIOT_61D(&gun2, &canMessages[obj_CMSTOIOT_61D], 2);  // Left gun
            break;
        
        case vSECC_CMS_302:
            process_vSECC_CMS_302_702(&gun1, &canMessages[obj_vSECC_CMS_302]);
            break;
        
        case vSECC_CMS_702:
            process_vSECC_CMS_302_702(&gun2, &canMessages[obj_vSECC_CMS_702]);
            break;
        case vSECC_CMS_306:
            process_vSECC_CMS_306_706(&gun1, &canMessages[obj_vSECC_CMS_306]);
            break;
        case vSECC_CMS_706:
            process_vSECC_CMS_306_706(&gun2, &canMessages[obj_vSECC_CMS_706]);
            break;
        case CMSTOIOT_611:
            process_CMSTOIOT_611(&canMessages[obj_CMSTOIOT_611]);
            break;
        break;
        default:
            break;
    }

    if (xQueueSend(gun_queues[0], &gun1, 0) != pdPASS) {
        // ESP_LOGW(TAG, "Queue full for Gun %d", i);
    }
    else if (xQueueSend(gun_queues[1], &gun2, 0) != pdPASS) {
        // ESP_LOGW(TAG, "Queue full for Gun %d", i);
    }
    
    gpio_set_level(GPIO_NUM_3, 0);

    // Release mutex if acquired
    if (mutex_acquired) {
        xSemaphoreGive(gun_mutexes[gun_idx]);

    }

}


static inline uint8_t get_gun_index(uint32_t id)
{

    if (id >= 0x700) {
        return 1;  
    } else if (id >= 0x300 && id < 0x700) {
        return 0;  
    }
    
    // ESP_LOGE(TAG, "Invalid CAN ID for gun index: 0x%" PRIX32, id);
    return 0; 
}

void process_vSECC_CMS_301_701(GunData* gun, CAN_Message* msg) {
    gun->evConnectionStatus     = (msg->data[0] & 0x06) >> 1;
    gun->chargingState          = (msg->data[0] & 0x38) >> 3;
    gun->targetVoltage          = (msg->data[1] | (msg->data[2] << 8) )*0.1;
    gun->targetCurrent          = (msg->data[3] | (msg->data[4] << 8) )*0.1;
    gun->batteryStateOfCharge   = (msg->data[5]);

    if(gun->evConnectionStatus == 2){
        if(gun->startSoc == 0){
            gun->startSoc = gun->batteryStateOfCharge;
        }
    }
    

    if(gun->evConnectionStatus == 3){
        gun->reset = false;
    }

    if(gun->evConnectionStatus == 0){
        reset_gun_data_after_disconnect(gun);
    }

    // checking for only connected state (not energy trasfer)
    if(gun->evConnectionStatus == 1){
        if(msg->id == 0x301){
            came309 = false;
        }
        if(msg->id == 0x701){
            came709 = false;
        }
    }

    if(gun->chargingState == 3){
        gun->isChargingDone = true;
    }

    // Handle STOP ACK 
    if(gun->chargingState == 4 || gun->chargingState == 0 || gun->evConnectionStatus == 0) {
        if(msg->id == 0x701) {
            chargingStoppedReceivedLeft = true;
            can_681_data[0] &= ~0x04; // Clear left stop bit (0x04)
        }
        else if(msg->id == 0x301) {
            chargingStoppedReceivedRight = true;
            can_681_data[0] &= ~0x01; // Clear right stop bit (0x01)
        }
    }

    // Handle START ACK 
    if(gun->chargingState == 3 || gun->chargingState == 4 || gun->evConnectionStatus == 0) {
        if(msg->id == 0x701) {
            chargingStartReceivedLeft = true;
            can_681_data[0] &= ~0x08; // Clear left start bit (0x08)
        }
        else if(msg->id == 0x301) {
            chargingStartReceivedRight = true;
            can_681_data[0] &= ~0x02; // Clear right start bit (0x02)
        }
    }

    // if(msg->id == 0x301 && rightEnergyInitialize == false && gun->evConnectionStatus == 0){
    //     if(msg->id == 0x701){
    //         gun->isEnergyInit = false;
    //     }
    //     else if(msg->id == 0x301){
    //         gun->isEnergyInit = false;
    //     }
    // }

    if(msg->id == 0x301 && rightVehicleIDZero){
        rightVehicleIDZero = false;
        gun->vehicleId = 0;
        // send ack at gun id 1
        came309 = false;
        can_send_message(0x681, can_681_data, sizeof(can_681_data));
    }

    if(msg->id == 0x701 && leftVehicleIDZero){
        leftVehicleIDZero = false;
        gun->vehicleId = 0;
        // send ack at gun id 2
        came709 = false;
        can_send_message(0x681, can_681_data, sizeof(can_681_data));
    }

    if(msg->id == 0x301){
        if(gun->evConnectionStatus == 1 || gun->chargingState == 1 ){
            rightEnergyInitialize = false;
            if(lastChargingModeWasFast){
                leftEnergyInitialize = false;
                lastChargingModeWasFast = false;
            }
        }
        
    }

    if(msg->id == 0x701){
        if(gun->evConnectionStatus == 1 || gun->chargingState == 1 ){
            leftEnergyInitialize = false;
            if(lastChargingModeWasFast){
                rightEnergyInitialize = false;
                lastChargingModeWasFast = false;
            }
        }
    }
}

void process_vSECC_CMS_303_703(GunData* gun, CAN_Message* msg){
    gun->measuredVoltage = round(((msg->data[1] << 8) | msg->data[0]) * 10) / 100.0;
    gun->measuredCurrent = round(((msg->data[3] << 8) | msg->data[2]) * 10) / 100.0;
    gun->status          = ((msg->data[5] << 8) | msg->data[4]);
}

void process_vSECC_CMS_304_704(GunData* gun, CAN_Message* msg){
    gun->limitVoltageMin = ((msg->data[1] << 8) | msg->data[0])*0.1;
    gun->limitVoltageMax = ((msg->data[3] << 8) | msg->data[2])*0.1;
    gun->limitPowerMax   = ((msg->data[5] << 8) | msg->data[4])*10;
    gun->limitPowerMin   = ((msg->data[7] << 8) | msg->data[6])*10;

}

void process_vSECC_CMS_30A_70A(GunData* gun, CAN_Message* msg){
    gun->chargingProfileMaxPowerLimit   = ((msg->data[1] << 8) | msg->data[0]);
    gun->timeToFullSoC                  = ((msg->data[3] << 8) | msg->data[2]);

}

void process_vSECC_CMS_30B_70B(GunData* gun, CAN_Message* msg){
    gun->evMaxVoltage   = ((msg->data[1] << 8) | msg->data[0]); // Unit: V
    gun->evMaxCurrent   = ((msg->data[3] << 8) | msg->data[2]); // Unit: A
    gun->evMaxPower     = ((msg->data[5] << 8) | msg->data[4]); // Unit: kW

}

void process_vSECC_CMS_308_708(GunData* gun, CAN_Message* msg){
    gun->vehicleId = 0;
    for(int i = 5; i>=0; i--){
        gun->vehicleId |= msg->data[i];
        if(i==0){ break;}
        gun->vehicleId = gun->vehicleId << 8;
    }

}

// write funciton for stored vehicle id
void process_CMSTOIOT_628_629(GunData* gun, CAN_Message* msg){
    gun->stored_vehicle_id = 0;
    for(int i = 5; i>=0; i--){
        gun->stored_vehicle_id |= msg->data[i];
        if(i==0){ break;}
        gun->stored_vehicle_id = gun->stored_vehicle_id << 8;
    }
}

void process_CMSTOIOTGunStop_682(GunData* gun, CAN_Message* msg, uint8_t gun_side) {
    // printf("Inside 682 function--------------\n");

    if (gun == NULL || msg == NULL) {
        printf("Error: gun or msg is NULL\n");
        return;
    }

    if (gun_side == 1) {
        
       
        if (msg->data[0] & (1 << 0)) {
            gun->stopCharging_ack = 4;

            // printf("stopCharging_ack gun right %d \n", gun->stopCharging_ack);
        }
    } if (gun_side == 2) {
        // Gun 2: check bit 1
        if (msg->data[0] & (1 << 1)) {
            gun->stopCharging_ack = 4;
            // printf("stopCharging_ack gun left %d \n", gun->stopCharging_ack);

        }
    }
}





void process_CMSTOIOT_ENRG(GunData* gun, CAN_Message* msg, uint8_t gun_side) {
    // Input validation
    if (gun == NULL || msg == NULL) {
        // printf("ERROR: %s\n", energyProcessErrorStrings[1]); 
        return;
    }



    
    // Check gun_side is valid
    if (gun_side != 1 && gun_side != 2) {
        printf("ERROR: %s (%d)\n", 
               energyProcessErrorStrings[2], 
               gun_side);
        return;
    }

    // Common variables
    uint64_t newEnergy = 0;
    bool energyValid = true;

    if (gun_side == 1) {
        // Process side 1 data (bytes 0-3)
        for (int i = 0; i < 4; i++) {
            if ((msg->data[i] != 0) && (newEnergy > (UINT64_MAX >> (i*8)))) {
                printf("WARNING: Potential overflow in energy calculation (byte %d)\n", i);
                printf("gunside= %d", 1);
                printf("the value of gun_1 bool is %d", gun->isEnergyInit);
                energyValid = false;
                break;
            }
            newEnergy |= ((uint64_t)msg->data[i] << (i * 8));
        }
    } 
    else {  // gun_side == 2
        // Process side 2 data (bytes 4-7)
        // printf("the value of gun_2 bool is %d", gun->isEnergyInit);
        newEnergy = 0;
        for (int i = 4; i < 8; i++) {
            newEnergy |= ((uint64_t)msg->data[i] << ((i - 4) * 8));
        }
    }

    // Handle energy initialization and calculations
    if(gun_side == 1){
        if (rightEnergyInitialize == false && energyValid) {
            gun->intialEnergy = newEnergy;
            rightEnergyInitialize = true;
            // printf("Initial Energy set to: %" PRIu64 "\n", gun->intialEnergy);
        }
    }
    if(gun_side == 2){
        if (leftEnergyInitialize == false && energyValid) {
            gun->intialEnergy = newEnergy;
            leftEnergyInitialize = true;
            // printf("Initial Energy set to: %" PRIu64 "\n", gun->intialEnergy);
        }
    }

    


    double tempDeltaEnergy = 0.0;
    // bool validDelta = false;

    // Calculate energy values
    if (energyValid) {
        gun->energySoFar = newEnergy;
        
        if (gun->energySoFar >= gun->intialEnergy) {
            tempDeltaEnergy = (double)(gun->energySoFar - gun->intialEnergy) / 1000.0;
            // validDelta = true;
        } else {
            printf("WARNING: Negative delta\n");
            tempDeltaEnergy = 0.0;
        }
        
        // Always update side-specific energy
        if(gun_side == 1) {
            currentRightEnergy = tempDeltaEnergy;
        } else {
            currentLeftEnergy = tempDeltaEnergy;
        }
    } else {
        tempDeltaEnergy = 0.0;
        if(gun_side == 1) {
            currentRightEnergy = 0.0;
        } else {
            currentLeftEnergy = 0.0;
        }
    }

    // Final assignment based on charging mode
    if(gun->chargingMode == 2) {
        gun->measuredDeltaEnergy = currentRightEnergy + currentLeftEnergy;
        lastChargingModeWasFast = true;
    } else if (gun->chargingMode == 1) {
        gun->measuredDeltaEnergy = tempDeltaEnergy;
    } else {
        gun->measuredDeltaEnergy = 0.0;
    }
    // Common debug output
    // printf("----------------------------------------------------------------------------\n");
    // printf("Initial Energy: %" PRIu64 "\n", gun->intialEnergy);
    // printf("Measured Delta Energy: %f and gun index is %d\n", gun->measuredDeltaEnergy, gun->gun_index);
}


void process_CMSTOIOT_61D(GunData* gun, CAN_Message* msg, uint8_t gun_side) {
    // Input validation
    if (gun == NULL || msg == NULL) {
        printf("ERROR: %s\n", energyProcessErrorStrings[1]); 
        return;
    }



    
    // Check gun_side is valid
    if (gun_side != 1 && gun_side != 2) {
        printf("ERROR: %s (%d)\n", 
               energyProcessErrorStrings[2], 
               gun_side);
        return;
    }

    // Common variables
    uint64_t newEnergy = 0;
    // bool energyValid = true;

    if (gun_side == 1) {
        // Process side 1 data (bytes 0-3)
        for (int i = 0; i < 4; i++) {
            newEnergy |= ((uint64_t)msg->data[i] << (i * 8));
        }
        gun->diffEnergyFromCAN = (newEnergy)/1000.0;
    } 
    else {
        newEnergy = 0;
        for (int i = 4; i < 8; i++) {
            newEnergy |= ((uint64_t)msg->data[i] << ((i - 4) * 8));
        }
        gun->diffEnergyFromCAN = (newEnergy)/1000.0;
    }
}


void process_CMSTOIOT_61B(GunData* gun, CAN_Message* msg, uint8_t gun_id) {
    if (gun == NULL || msg == NULL) {
        return;  // Basic input validation
    }

    // printf("Coming in 61B");

    if (gun_id == 1) {
        // Right gun (Gun1) - bits 3-4 (2 bits) in byte 0   change to -> 3rd and 4th
        gun->chargingMode = (msg->data[0] >> 3) & 0x03;
    } 
    else if (gun_id == 2) {
        // Left gun (Gun2) - 17th and 18th bits → bits 1 and 2 of byte 2
        gun->chargingMode = (msg->data[2] >> 1) & 0x03;
    }

    if(gun->chargingMode == 2){
        lastChargingModeWasFast = true;
    }
}

void process_CMSTOIOT_617(GunData* gun, CAN_Message* msg) {
    if (!gun || !msg) return;

    uint8_t data_copy[8];
    memcpy(data_copy, msg->data, 8);

    data_copy[1] &= ~(1 << 4);
    data_copy[5] &= ~(1 << 4);
    data_copy[0] &= ~(1 << 5);
    data_copy[5] &= ~(1 << 3);


    memcpy(gun->fault_raw_bytes, data_copy, 8);
    memcpy(gun->faultData.raw_bytes, data_copy, 8);

    snprintf(gun->fault_hex_string, sizeof(gun->fault_hex_string),
             "%02X%02X%02X%02X%02X%02X%02X%02X",
             data_copy[0], data_copy[1], data_copy[2], data_copy[3],
             data_copy[4], data_copy[5], data_copy[6], data_copy[7]);
}



void process_CMSTOIOT_601(GunData* gun, CAN_Message* msg, uint8_t gun_id) 
{
    // Validate inputs
    if (!gun || !msg ) return;

    // Process temperature data based on gun ID
    switch(gun_id) {
        case 1:  // Right gun (Gun1)
            gun->tempratureGunPositive = msg->data[0];  // Byte 0
            gun->tempratureGunNegetive = msg->data[1];  // Byte 1
            break;
            
        case 2:  // Left gun (Gun2)
            gun->tempratureGunPositive = msg->data[2];  // Byte 2
            gun->tempratureGunNegetive = msg->data[3];  // Byte 3
            break;
            
        default:
            return;  // Invalid gun ID
    }

    // Common temperature measurements (for both guns)
    gun->tempratureBusBar1 = msg->data[4];  // Byte 4
    gun->tempratureBusBar2 = msg->data[5];  // Byte 5
    gun->tempratureEmb     = msg->data[6];  // Byte 6
    gun->tempratureFluid   = msg->data[7];  // Byte 7
}



void process_vSECC_CMS_302_702(GunData* gun, CAN_Message* msg) {
    if (gun == NULL || msg == NULL) return;
    uint8_t status = msg->data[0];
    
    // printf("got the 302/702 and value is : %d \n", status);
    
    if (status == OPERATIONAL_STATUS_OPERATIVE) {
        gun->operative = true;
    } else if(status == OPERATIONAL_STATUS_INOPERATIVE) {
        gun->operative = false;
    }
}

void process_vSECC_CMS_306_706(GunData* gun, CAN_Message* msg) {
    if (gun == NULL || msg == NULL) return;
    gun->reset = true;  // Set reset flag to true
    printf("got the 306/706 and value is : %d \n", gun->reset);
}

void process_CMSTOIOT_611(CAN_Message* msg) {
    if (msg == NULL || msg->length < 8) return;
    
    // Extract each 2-byte pair and convert to decimal
    uint16_t part1 = (msg->data[1] << 8) | msg->data[0];
    uint16_t part2 = (msg->data[3] << 8) | msg->data[2];
    uint16_t part3 = (msg->data[5] << 8) | msg->data[4];
    uint16_t part4 = (msg->data[7] << 8) | msg->data[6];
    
    // Format the version string with safe limits
    snprintf(firmwareVersion, sizeof(firmwareVersion), 
             "%hu.%hu.%hu.%hu",  // %hu for unsigned short (uint16_t)
             part1, part2, part3, part4);
    
    // Optional: Print the version for debugging
    // printf("Firmware Version: %s\n", firmwareVersion);
}


void stop_charging(int id) {
    // Only send if we haven't received ACK yet
    if ((id == 1 && !atomic_load(&chargingStoppedReceivedRight)) ||
        (id == 2 && !atomic_load(&chargingStoppedReceivedLeft))) {
        
        // Clear previous command bits (only for this gun)
        if (id == 1) {
            can_681_data[0] &= ~0x01;  // Clear Gun 1 stop bit
            can_681_data[0] |= 0x01;   // Set Gun 1 stop bit
            set_charger_tx_data(&gun1, 0x681, can_681_data);
        } else if (id == 2) {
            can_681_data[0] &= ~0x04;  // Clear Gun 2 stop bit
            can_681_data[0] |= 0x04;   // Set Gun 2 stop bit
            set_charger_tx_data(&gun2, 0x681, can_681_data);
        }
        can_send_message(0x681, can_681_data, sizeof(can_681_data));
    }
}

void start_charging(int id) {
    // Only send if we haven't received ACK yet
    if ((id == 1 && !atomic_load(&chargingStartReceivedRight)) ||
        (id == 2 && !atomic_load(&chargingStartReceivedLeft))) {
        
        // Clear previous command bits (only for this gun)
        if (id == 1 ) {
            can_681_data[0] &= ~0x02;  // Clear Gun 1 start bit
            can_681_data[0] |= 0x02;   // Set Gun 1 start bit
            set_charger_tx_data(&gun2, 0x681, can_681_data);
        } else if (id == 2) {
            can_681_data[0] &= ~0x08;  // Clear Gun 2 start bit
            can_681_data[0] |= 0x08;   // Set Gun 2 start bit
            set_charger_tx_data(&gun2, 0x681, can_681_data);
        }
        if((id == 1 && came309 == false) || (id == 2 && came709 == false))
        can_send_message(0x681, can_681_data, sizeof(can_681_data));
    }
}

/**
 * @brief Send fault verification command via CAN
 * 
 * This function prepares and sends a CAN message to verify faults
 * for a specific component or group of components.
 * 
 * @param id Identifier for the fault verification type:
 *           1 - Left faults
 *           2 - Right faults
 *           3 - All station faults
 *           4 - Guns and stations faults
 */
void clear_faults(int id) {
    // Initialize CAN data array (8 bytes)
    uint8_t can_682_data[8] = {0x00, 0x00, 0x00, 0x00, 
                               0x00, 0x00, 0x00, 0x00};

    // Set command bytes based on verification type
    switch(id) {
        case 1:  // Left faults
            can_682_data[0] = 0x01;  // Command for right faults
            break;
        case 2:  // Right faults
            can_682_data[0] = 0x02;  // Command for left faults
            break;
        case 3:  // All station faults
            can_682_data[0] = 0x04;  // Command for all stations
            break;
        case 4:  // Guns and stations faults
            can_682_data[0] = 0x07;  // Command for guns and stations
            break;
        default:
            // Unknown ID - don't send anything
            return;
    }

    // Send the CAN message (ID 0x682)
    can_send_message(0x682, can_682_data, sizeof(can_682_data));
}
// void reset_charging_station(int id) {
//     // Only send if we haven't received ACK yet
//     if ((id == 1 && !atomic_load(&resetChargingReceivedRight)) ||
//         (id == 2 && !atomic_load(&resetChargingReceivedLeft))) {
        
//         // Clear previous command bits (only for this gun)
//         can_681_data[0] =can_681_data[0] | 0x20;
        
//         can_send_message(0x681, can_681_data, sizeof(can_681_data));
//     }
// }



static void reset_gun_data_after_disconnect(GunData* data) {

    
    uint8_t data_bytes[8] = {0};

    if(data->gun_index == 0){
        set_charger_tx_data(data, 0x306, data_bytes);
        set_charger_tx_data(data, 0x309, data_bytes);
        set_charger_tx_data(data, 0x681, data_bytes);
    }else {
        set_charger_tx_data(data, 0x706, data_bytes);
        set_charger_tx_data(data, 0x709, data_bytes);
        set_charger_tx_data(data, 0x681, data_bytes);
    }
    


    data->vehicleId = 0;
    // data->limitPowerMax = 0;
    data->batteryStateOfCharge = 0;
    data->measuredVoltage = 0;
    data->measuredCurrent = 0;
    data->timeToFullSoC = 0;
    // data->chargingState = 0;
    data->targetVoltage = 0;
    data->targetCurrent = 0;
    data->cableCheckVoltage = 0;
    data->evMaxPower = 0;
    // data->isEnergyInit = false;
    // data->intialEnergy
    data->energySoFar = 0;
    data->isChargingDone = false;
    data->startSoc = 0;
    data->reset = 0;
    data->stored_vehicle_id = 0;


}

// Function to check CAN availability
void check_can_availability() {
    int64_t current_time = esp_timer_get_time();
    if (isCanAvailable && (current_time - last_can_message_time > 5000000)) { // 5 seconds in microseconds
        isCanAvailable = false;
        printf("CAN bus not available - no messages for 5 seconds\n");
    }
}


void send_charging_power(int power_kw, int gun_id) {
    uint8_t can_power_data[8] = {0};  // Fill with 0s

    // Convert decimal power (int) to 2-byte hex (big-endian)
    can_power_data[0] = (power_kw >> 8) & 0xFF;  // MSB
    can_power_data[1] = power_kw & 0xFF;         // LSB

    uint16_t can_id = (gun_id == 1) ? 0x683 : 0x684;

    printf("Sending power %d kW to CAN ID 0x%X as HEX: [%02X %02X]\n",
           power_kw, can_id, can_power_data[0], can_power_data[1]);

    can_send_message(can_id, can_power_data, sizeof(can_power_data));
}


void store_can_data(GunData* gun, uint32_t can_id, uint8_t* data) {
    int index = -1;

    switch (can_id) {
        // From 0x301 to 0x30E (index 0 to 13)
        case 0x301: index = 0; break;
        case 0x302: index = 1; break;
        case 0x303: index = 2; break;
        case 0x304: index = 3; break;
        case 0x305: index = 4; break;
        case 0x306: index = 5; break;
        case 0x307: index = 6; break;
        case 0x308: index = 7; break;
        case 0x309: index = 8; break;
        case 0x30A: index = 9; break;
        case 0x30B: index = 10; break;
        case 0x30C: index = 11; break;
        case 0x30D: index = 12; break;
        case 0x30E: index = 13; break;
    
        // From 0x701 to 0x70E (index 14 to 27)
        case 0x701: index = 14; break;
        case 0x702: index = 15; break;
        case 0x703: index = 16; break;
        case 0x704: index = 17; break;
        case 0x705: index = 18; break;
        case 0x706: index = 19; break;
        case 0x707: index = 20; break;
        case 0x708: index = 21; break;
        case 0x709: index = 22; break;
        case 0x70A: index = 23; break;
        case 0x70B: index = 24; break;
        case 0x70C: index = 25; break;
        case 0x70D: index = 26; break;
        case 0x70E: index = 27; break;
    
        case 0x601: index = 28; break;
        case 0x602: index = 29; break;
        case 0x603: index = 30; break;
        case 0x604: index = 31; break;
        case 0x605: index = 32; break;
        case 0x606: index = 33; break;
        case 0x607: index = 34; break;
        case 0x608: index = 35; break;
        case 0x609: index = 36; break;
        case 0x60A: index = 37; break;
        case 0x60B: index = 38; break;
        case 0x60C: index = 39; break;
        case 0x60D: index = 40; break;
        case 0x60E: index = 41; break;
        case 0x60F: index = 42; break;
        case 0x610: index = 43; break;
        case 0x611: index = 44; break;
        case 0x612: index = 45; break;
        case 0x613: index = 46; break;
        case 0x614: index = 47; break;
        case 0x615: index = 48; break;
        case 0x616: index = 49; break;
        case 0x617: index = 50; break;
        case 0x618: index = 51; break;
        case 0x619: index = 52; break;
        case 0x61A: index = 53; break;
        case 0x61B: index = 54; break;
        case 0x61C: index = 55; break;
        case 0x61D: index = 56; break;
        case 0x61E: index = 57; break;
        case 0x61F: index = 58; break;

        case 0x628: index = 59; break;
        case 0x629: index = 60; break;

        case 0x681: index = 61; break;

        default: return;
    }
    
    

    gun->slots[index].can_id = can_id;
    memcpy(gun->slots[index].data, data, 8);
}

void can_recover_bus(void) {
    ESP_LOGI(TAG, "Attempting CAN bus recovery");
    
    // Stop the driver
    twai_stop();
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Reinstall driver
    twai_driver_uninstall();
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Reinitialize
    can_app_start();
    ESP_LOGI(TAG, "CAN bus recovery completed");
}

void set_charger_tx_data(GunData* gun, uint32_t can_id, uint8_t* data) {
    int index = get_can_index(can_id);
    set_gun_slot(gun, index, can_id, data);
}


void set_gun_slot(GunData* gun, int index, uint32_t can_id, uint8_t* data) {
    if (index < 0 || index >= 62) return;
    gun->slots[index].can_id = can_id;
    memcpy(gun->slots[index].data, data, 8);
}


int get_can_index(uint32_t can_id) {
    if (can_id == 0x681) {
        // printf("CAN ID 0x681 mapped to index 61\n");
        return 61;
    }
    if (can_id == 0x709)
        return 22;
    else if (can_id == 0x706)
        return 19;
    else if (can_id >= 0x301 && can_id <= 0x30E)
        return can_id - 0x301;  // 0..13
   
    else
        return -1;
}
