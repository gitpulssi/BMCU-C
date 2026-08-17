#pragma once
#include <stdint.h>
#include <stdbool.h>

void Motion_control_init();
void Motion_control_set_PWM(uint8_t CHx, int PWM);

// Lightweight sensor-read tick – replaces Motion_control_run() in the
// infinity-feeder build.  Reads ADC (microswitch) and AS5600 (Hall
// velocity) without running the BambuBus state machine.
void MC_HW_tick(void);

// Returns the stored direction coefficient (+1 or -1) for channel ch.
// Multiply your logical PWM by this so that a positive value always
// pushes filament forward (toward the printer).
int  MC_get_motor_dir(uint8_t ch);

bool Motion_control_save_dm_key_none_thresholds(void);

void MC_PULL_detect_channels_inserted();

// Externy
extern float   MC_PULL_V_OFFSET[4];
extern float   MC_PULL_V_MIN[4];
extern float   MC_PULL_V_MAX[4];
extern uint8_t MC_PULL_pct[4];
extern float   MC_PULL_pct_f[4];
extern int8_t  MC_PULL_POLARITY[4];
extern float   MC_DM_KEY_NONE_THRESH[4];
extern bool    filament_channel_inserted[4];

// Hall-sensor velocity for each channel (mm/s).
// Positive = filament moving toward printer (feed-forward direction).
// Updated by MC_HW_tick() via AS5600_distance_updata().
extern float   speed_as5600[4];

// Microswitch / ADC filament-presence flag per channel.
// Non-zero = filament detected at the switch.
// Updated by MC_HW_tick() via MC_PULL_ONLINE_read().
extern uint8_t MC_ONLINE_key_stu[4];

// Physical-only microswitch state (no gesture-load override).
// Same voltage thresholds as MC_ONLINE_key_stu, but gst_active
// never injects a fake value.  Use this in the infinity feeder
// to avoid false filament detection at boot.
extern uint8_t MC_ONLINE_key_phys[4];

// platformio.ini: -DBAMBU_BUS_AMS_NUM
#ifndef BAMBU_BUS_AMS_NUM
#define BAMBU_BUS_AMS_NUM 0
#endif

// platformio.ini: -DAMS_RETRACT_LEN
#ifndef AMS_RETRACT_LEN
#define AMS_RETRACT_LEN 0.2f
#endif

// platformio.ini: -DBMCU_DM_TWO_MICROSWITCH=1 (DM dual microswitch + autoload assist)
#ifndef BMCU_DM_TWO_MICROSWITCH
#define BMCU_DM_TWO_MICROSWITCH 0
#endif

// platformio.ini: -DBMCU_ONLINE_LED_FILAMENT_RGB=1 (show filament RGB on ONLINE LED when loaded)
#ifndef BMCU_ONLINE_LED_FILAMENT_RGB
#define BMCU_ONLINE_LED_FILAMENT_RGB 0
#endif

#ifndef motion_control_ams_num
#define motion_control_ams_num BAMBU_BUS_AMS_NUM
#endif

#ifndef motion_control_pull_back_distance
#define motion_control_pull_back_distance AMS_RETRACT_LEN
#endif

#if (BAMBU_BUS_AMS_NUM < 0) || (BAMBU_BUS_AMS_NUM > 3)
#error "BAMBU_BUS_AMS_NUM must be in range 0..3"
#endif