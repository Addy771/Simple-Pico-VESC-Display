
#ifndef LOG_H
#define LOG_H

#include "datatypes.h"
#include "ff.h"
#include "circular_buf.hpp"

extern "C"
{

#include "hw_def.h"
}


#define MIN_FREE_MB 100     // If the SD has less free space than this, the user should be warned
#define LOG_PREFIX "log_"   // Numbered log filename prefix
#define MAX_ESCS 4          // Maximum number of ESCs to request data from (CAN mode only)
#define LOG_BUFFER_SIZE (10 * LOG_SAMPLE_RATE)  // Size of ring buffer used to cache log data. 10 seconds by default to give time for SD card error recovery

// #define DBG_PRINT printf
#define DBG_PRINT print_and_log

void print_and_log(const char* format, ...);

typedef enum 
{
    SD_NOT_PRESENT,
    SD_INIT_FILESYSTEM,
    SD_INIT_DONE,
    SD_CREATE_LOG,
    SD_PRESENT,
    SD_ERROR,
    SD_TEST,
    SD_RESTART
} sd_state;

typedef enum
{
    WRITE_ERROR,
    LOG_CREATED
} sd_flag_t;

typedef struct
{
    // calculated values
    float p_in;
    float speed_kph;
    float odometer;

    // values from vesc
    int ms_today;       // Time of day in ms
    float adc1_decoded;
    float adc2_decoded;

    float v_in;
    float temp_mos;
    float temp_mos_1;
    float temp_mos_2;
    float temp_mos_3;
    float temp_motor;
    float current_motor;
    float current_in;
    float id;
    float iq;
    float duty_now;
    float rpm;
    float amp_hours;
    float amp_hours_charged;
    float watt_hours;
    float watt_hours_charged;
    float battery_level;
    int tachometer;
    int tachometer_abs;
    float position;
    int vesc_id;
    float vd;
    float vq;
    mc_fault_code fault_code;
} log_data_t;


// Log data fields are defined with an X macro to generate the necessary structures
#define COMMON_LOG_FIELDS(X)    \
    X(float, p_in_total)    \
    X(float, speed_avg)    \
    X(float, odometer)      \
    X(uint32_t, time_ms)    


#define ESC_LOG_FIELDS(X)    \
    X(int32_t, ms_today)    \
    X(float, v_in)  \
    X(float, temp_mos)    \
    X(float, temp_mos_1)    \
    X(float, temp_mos_2)    \
    X(float, temp_mos_3)    \
    X(float, temp_motor)    \
    X(float, current_motor)    \
    X(float, current_in)    \
    X(float, p_in)      \
    X(float, id)    \
    X(float, iq)    \
    X(float, duty_now )    \
    X(float, rpm)    \
    X(float, amp_hours_spent)    \
    X(float, amp_hours_charged)    \
    X(float, watt_hours_spent)    \
    X(float, watt_hours_charged)    \
    X(float, battery_level)    \
    X(int32_t, tachometer)    \
    X(int32_t, tachometer_abs)    \
    X(float, position )    \
    X(int32_t, vesc_id)    \
    X(float, adc1_decoded)      \
    X(float, adc2_decoded)      \
    X(float, vd)    \
    X(float, vq)    \
    X(mc_fault_code, fault_code)


#define DECLARE_FIELD(type, name) type name;


typedef struct
{
    COMMON_LOG_FIELDS(DECLARE_FIELD)
} common_log_data_t;


typedef struct 
{
    ESC_LOG_FIELDS(DECLARE_FIELD)
} esc_log_data_t;


typedef struct
{
    float gear_ratio;
    float wheel_diameter;    
    uint8_t motor_poles;
} esc_cfg_t;


// Data for display, not saved to log file
typedef struct
{
    float battery_level_avg;
    float battery_v_avg;
    float battery_cur_avg;
} live_data_t;


typedef struct
{
    common_log_data_t common;
    esc_log_data_t esc[MAX_ESCS];
    esc_cfg_t config[MAX_ESCS];
    live_data_t live_data;
    uint8_t config_received;
} log_data_combined_t;

#undef DECLARE_FIELD

typedef struct
{
    uint8_t write_selection;
    uint8_t read_in_progress;
} double_buf_ctrl_t;

extern log_data_combined_t log_data[2];
extern double_buf_ctrl_t log_ctrl;
extern uint8_t sd_status;
extern circular_buf<log_data_combined_t, LOG_BUFFER_SIZE> log_data_buf; 

FRESULT init_filesystem();
FRESULT create_log_file();
FRESULT append_data_pt(log_data_combined_t *data);
void print_and_log(const char *format, ...);
int32_t generate_csv_head(FIL *log_file, uint8_t esc_count);
FRESULT write_data_row(FIL *log_file, log_data_combined_t *data, uint8_t esc_count);
void run_log_sm(void);
#endif                