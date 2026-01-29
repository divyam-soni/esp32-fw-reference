#include "display.h"
#include <stdint.h>
#include <stdio.h>

// Make state_tracker static if it's shared across multiple calls
static charge_state_t state_tracker1[2] = { STATE_DISCONNECTED, STATE_DISCONNECTED };
static charge_state_t state_tracker2[2] = { STATE_DISCONNECTED, STATE_DISCONNECTED };

StationStatus result = { 
    .gun1_display   = DISPLAY_HOME_PAGE,  // Default value
    .gun1_state     = STATE_DISCONNECTED,    // Default value
    .gun2_display   = DISPLAY_HOME_PAGE,  // Default value
    .gun2_state     = STATE_DISCONNECTED    // Default value
};

int temp = 0;

StationStatus station_state_update(const uint8_t* evConnectionStateType, const uint8_t* chargingStateType, const uint8_t gun_id ) {
    
    // State update logic
    // if(*stopCharging_ack == 4)
    if (*evConnectionStateType == 0) {
        if(gun_id == 1){
            result.gun1_state = STATE_DISCONNECTED;
        }
        else if(gun_id == 2){
            result.gun2_state = STATE_DISCONNECTED;
        }
    } 
    else if (*evConnectionStateType == 1) {
        if(gun_id == 1){
            result.gun1_state = STATE_CONNECTED;
        }
        else if(gun_id == 2){
            result.gun2_state = STATE_CONNECTED;
        }
        } 
    else if (*evConnectionStateType == 2) {
        if (*chargingStateType <= 2) {
            if(gun_id == 1){
                result.gun1_state = STATE_ETA;
            }
            else if(gun_id == 2){
                result.gun2_state = STATE_ETA;
            }
        } 
        else if (*chargingStateType == 3) {
            if(gun_id == 1){
                result.gun1_state = STATE_CHARGE;
            }
            else if(gun_id == 2){
                result.gun2_state = STATE_CHARGE;
            }
        } 
        else if (*chargingStateType == 4) {
            if(gun_id == 1){
                result.gun1_state = STATE_POSTCHARGE;
            }
            else if(gun_id == 2){
                result.gun2_state = STATE_POSTCHARGE;
            }
        }
    }

    // Update state tracker if changed
    if (state_tracker1[1] != result.gun1_state) {
        temp++;
        // printf("evConStat: %d, ChgSts: %d, GunId: %d\n",*evConnectionStateType, *chargingStateType, gun_id);
        // printf("Previous value %d, Current Value %d, Counter %d \n", state_tracker1[0], state_tracker1[1], temp);
        // printf("------------------------------\n");
        state_tracker1[0] = state_tracker1[1];
        state_tracker1[1] = result.gun1_state;
    }
    // Update state tracker if changed
    if (state_tracker2[1] != result.gun2_state) {
        // temp++;
        // printf("Previos value %d, Current Value %d, Counter %d \n", state_tracker[0], state_tracker[1], temp);
        state_tracker2[0] = state_tracker2[1];
        state_tracker2[1] = result.gun2_state;
    }

    // Display logic
    if ((state_tracker1[0] == STATE_DISCONNECTED) && (state_tracker1[1] == STATE_DISCONNECTED)) {
        result.gun1_display = DISPLAY_HOME_PAGE;
        // printf("Line 41");
    }
    else if ((state_tracker1[0] == STATE_CHARGE && state_tracker1[1] == STATE_CONNECTED) ||
        (state_tracker1[0] == STATE_POSTCHARGE && state_tracker1[1] == STATE_CONNECTED) || 
        (state_tracker1[0] == STATE_CHARGE && state_tracker1[1] == STATE_ETA)) {
        result.gun1_display = DISPLAY_STOP_CHARGING_PAGE;
    }
    else if ((state_tracker1[0] == STATE_DISCONNECTED && state_tracker1[1] == STATE_CONNECTED) ||
             (state_tracker1[0] == STATE_CONNECTED && state_tracker1[1] == STATE_ETA) ||
             (state_tracker1[0] == STATE_CONNECTED && state_tracker1[1] == STATE_CHARGE) ||
             (state_tracker1[0] == STATE_ETA && state_tracker1[1] == STATE_CHARGE)) {
        result.gun1_display = DISPLAY_CHARGING_PAGE;
        // printf("Line 48");
    }
    else if ((state_tracker1[0] == STATE_CHARGE) && (state_tracker1[1] == STATE_POSTCHARGE)) {
        result.gun1_display = DISPLAY_STOP_CHARGING_PAGE;
        // printf("Line 52");
    }
    
    else if (state_tracker1[1] == STATE_DISCONNECTED) {
        result.gun1_display = DISPLAY_HOME_PAGE;
        // printf("Line 57");
    }
    
    

    else if ((state_tracker1[1] > STATE_DISCONNECTED) && (state_tracker1[1] < STATE_POSTCHARGE)) {
        result.gun1_display = DISPLAY_CHARGING_PAGE;
    }
    else if (state_tracker1[1] == STATE_POSTCHARGE) {
        result.gun1_display = DISPLAY_STOP_CHARGING_PAGE;
    }

    // For Display 2
        // Display logic
        if ((state_tracker2[0] == STATE_DISCONNECTED) && (state_tracker2[1] == STATE_DISCONNECTED)) {
            result.gun2_display = DISPLAY_HOME_PAGE;
            // printf("Line 41");
        }
        else if ((state_tracker2[0] == STATE_CHARGE && state_tracker2[1] == STATE_CONNECTED) ||
            (state_tracker2[0] == STATE_POSTCHARGE && state_tracker2[1] == STATE_CONNECTED)) {
            result.gun2_display = DISPLAY_STOP_CHARGING_PAGE;
        }
        else if ((state_tracker2[0] == STATE_DISCONNECTED && state_tracker2[1] == STATE_CONNECTED) ||
                 (state_tracker2[0] == STATE_CONNECTED && state_tracker2[1] == STATE_ETA) ||
                 (state_tracker2[0] == STATE_CONNECTED && state_tracker2[1] == STATE_CHARGE) ||
                 (state_tracker2[0] == STATE_ETA && state_tracker2[1] == STATE_CHARGE)) {
            result.gun2_display = DISPLAY_CHARGING_PAGE;
            // printf("Line 48");
        }
        else if ((state_tracker2[0] == STATE_CHARGE) && (state_tracker2[1] == STATE_POSTCHARGE)) {
            result.gun2_display = DISPLAY_STOP_CHARGING_PAGE;
            // printf("Line 52");
        }
        
        else if (state_tracker2[1] == STATE_DISCONNECTED) {
            result.gun2_display = DISPLAY_HOME_PAGE;
            // printf("Line 57");
        }
        
        
    
        else if ((state_tracker2[1] > STATE_DISCONNECTED) && (state_tracker2[1] < STATE_POSTCHARGE)) {
            result.gun2_display = DISPLAY_CHARGING_PAGE;
        }
        else if (state_tracker2[1] == STATE_POSTCHARGE) {
            result.gun2_display = DISPLAY_STOP_CHARGING_PAGE;
        }

    return result;
}