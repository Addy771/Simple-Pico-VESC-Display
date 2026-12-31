#include <u8g2.h>
#include <mui_u8g2.h>
#include <mui.h>
#include "mui_def.h"
#include "page_ctrl.hpp"
#include "pico/cyw43_arch.h"
#include "pico/bootrom.h"
#include "pico/sync.h"
#include "pico/stdlib.h"
#include "pico/critical_section.h"
#include "hardware/rtc.h"
#include "hardware/watchdog.h"
#include "hardware/structs/watchdog.h"
#include "nv_flash.hpp"
#include "log.hpp"
#include "user_cfg.h"
#include <cstdarg>
#include <math.h>
#include <stddef.h>
#include "version.h"
#include "crash.h"

extern "C" {
    #include "hw_def.h"
    void set_backlight(unsigned char brightness);
    void set_rtc_time(datetime_t current_time);
}

#include "bitmap/sd_ok.xbm"
#include "bitmap/sd_err.xbm"
#include "bitmap/sd_none.xbm"
#include "bitmap/batt_frame.xbm"
#include "bitmap/batt_unknown.xbm"
#include "bitmap/esc_connected.xbm"
#include "bitmap/esc_disconnected.xbm"
#include "bitmap/code_bug.xbm"


volatile extern uint8_t vesc_connected;
extern char log_filename[];
//extern nv_flash_storage page_ctrl.nv_settings;
extern page_controller page_ctrl;
extern uint8_t vesc_id_count;

datetime_t cfg_datetime;
datetime_t day_start;
datetime_t night_start;
uint8_t is_day;
uint8_t brake_active;
float raw_speed_kph;
uint8_t motor_poles;
float gear_ratio;
float wheel_diameter;
float watt_min;
float watt_max;
uint8_t config_received;
misc_data_t misc_data;
esc_ctrl_t esc_ctrl = {0};

moving_avg<float> motor_amps_avg;
moving_avg<float> batt_amps_avg;

// Define page nodes with their draw functions
page_node_t page_main        = {(page_draw_fn) &page_controller::page_single_main_draw, 0, 0};
page_node_t page_cfg         = {(page_draw_fn) &page_controller::page_cfg_draw, 0, 0};
page_node_t page_log         = {(page_draw_fn) &page_controller::page_log_draw, 0, 0};
page_node_t page_details     = {(page_draw_fn) &page_controller::page_details_draw, 0, 0};
page_node_t page_performance = {(page_draw_fn) &page_controller::page_performance_draw, 0, 0};
page_node_t page_debug       = {(page_draw_fn) &page_controller::page_debug_draw, 0, 0};

volatile perf_tracker pt_page_update;
volatile perf_tracker pt_page_draw;
volatile perf_tracker pt_log_write;

extern volatile absolute_time_t c1_log_timestamp;
extern volatile absolute_time_t c1_comm_timestamp;
log_data_combined_t local_data;
critical_section_t log_buffer_cs;

// Scale value and add SI prefixes to keep length of number printout short
void format_with_si(float value, char *out_buf, size_t buf_len, const char *unit)
{
    static const char* si_prefixes[] = {"u", "m", "", "k", "M"};
    int8_t exp = 0;

    // multiply or divide value as necessary until it's between 1.0 and 1000.0
    while (fabs(value) >= 1000.0 && exp < 2)
    {
        value /= 1000.0;
        exp++;
    }
    while (fabs(value) <= 1.0 && exp > -2)
    {
        value *= 1000.0;
        exp--;
    }

    snprintf(out_buf, buf_len, "%.1f%s%s", value, si_prefixes[exp + 2], unit);
}


// Compute speed using data and config values from ESC
float calc_speed_kph(float erpm)
{
    if (motor_poles <= 0 || wheel_diameter <= 0.0f || config_received == 0) return 0.0f;

    uint8_t pole_pairs = motor_poles / 2;
    float circumference = wheel_diameter * M_PI;
    float mech_rpm = static_cast<float>(erpm) / pole_pairs;
    float mech_rps = mech_rpm / 60.0f;
    float speed_m_per_s = mech_rps * circumference;
    float speed_kph = speed_m_per_s * 3.6f; // speed_m_per_s * 3600 seconds / 1000m
    return speed_kph;
}


// Packs time of day into a uint16_t for fast comparisons
static uint16_t time_packed(const time_of_day_t *time)
{
    return ((uint16_t)time->hour << 8) | time->minute;
}


// Return whether the current time is within the daytime period
uint8_t is_daytime (void)
{
    datetime_t time_now;
    time_of_day_t current_time;
    uint16_t current_time_packed;
    uint16_t day_start_packed;
    uint16_t night_start_packed;

    // Get current time in packed form
    rtc_get_datetime(&time_now);
    current_time.hour = time_now.hour;
    current_time.minute = time_now.min;
    current_time_packed = time_packed(&current_time);

    day_start_packed = time_packed(&page_ctrl.nv_settings.data.day_start);
    night_start_packed = time_packed(&page_ctrl.nv_settings.data.night_start);

    // Comparison is different if it wraps around midnight
    if (day_start_packed < night_start_packed)
    {
        return (current_time_packed >= day_start_packed) && (current_time_packed < night_start_packed);
    }
    else
    {
        return (current_time_packed >= day_start_packed) || (current_time_packed < night_start_packed); 
    }

}


// Convenience function to set node connections
void page_node_connect(page_node_t *node, page_node_t *next, page_node_t *prev)
{
    node->next = next;
    node->prev = prev;
}

page_controller::page_controller(void)
{
    absolute_time_t btn_init;
    mutex_init(&float_mutex);   // Only one core can use float ROM functions at a time
    
    // Button debouncing init
    btn_gpio[PB_LEFT] = PB_LEFT_GPIO;
    btn_gpio[PB_RIGHT] = PB_RIGHT_GPIO;
    btn_gpio[PB_CONFIRM] = PB_CENTER_GPIO;
    btn_init = get_absolute_time();
    btn_retrigger = 0;

    for (uint8_t i = 0; i < BUTTON_COUNT; i++)
    {
        btn_lockouts[i] = btn_init;  // Initialize lockout timestamps with current time
        btn_state[i] = gpio_get(btn_gpio[i]);
        btn_held[i] = 0;
        btn_pressed[i] = 0;
    }

    // External load control init
    load_gpio[LOAD_A] = EXT_LOAD_A_GPIO;
    load_gpio[LOAD_B] = EXT_LOAD_B_GPIO;

    // Read load mode settings from flash
    // Init flash storage system
    nv_settings.init();
    load_mode[LOAD_A] = nv_settings.data.load_modes & 0x0F;         // Lower nibble has A channel mode
    load_mode[LOAD_B] = (nv_settings.data.load_modes & 0xF0) >> 4;  // Upper nibble has B channel mode

    esc_data.odometer = nv_settings.data.odometer;  // Copy odometer value from flash storage
    day_start.hour = nv_settings.data.day_start.hour;
    day_start.min = nv_settings.data.day_start.minute;
    night_start.hour = nv_settings.data.night_start.hour;
    night_start.min = nv_settings.data.night_start.minute;

    // Determine whether it's day or night

    // Connect NV data elements and update functions to config pointers
    config_table[CFG_SPEED_SCALE].store = &speed_max_store;
    config_table[CFG_SPEED_SCALE].value = &nv_settings.data.speed_bar_max;
    config_table[CFG_BACKLIGHT_BRIGHTNESS].value = &nv_settings.data.disp_brightness;
    config_table[CFG_BACKLIGHT_BRIGHTNESS].store = &backlight_bright_store;
    *((uint8_t *)config_table[CFG_LOAD_A].value) = load_mode[LOAD_A];
    config_table[CFG_LOAD_A].store = &load_A_store;
    *((uint8_t *)config_table[CFG_LOAD_B].value) = load_mode[LOAD_B];
    config_table[CFG_LOAD_B].store = &load_B_store;
    *((uint8_t *)config_table[CFG_BACKLIGHT_MODE].value) = (nv_settings.data.flags & 0b110) >> 1;   // Backlight mode is in b2:b1
    config_table[CFG_BACKLIGHT_MODE].store = &backlight_mode_store;
    config_table[CFG_DATE].value = &cfg_datetime;
    config_table[CFG_DATE].store = &datetime_store;
    config_table[CFG_TIME].value = &cfg_datetime;
    config_table[CFG_TIME].store = &datetime_store;  
    config_table[CFG_DISP_RESET_SETTINGS].store = &cfg_reset;
    config_table[CFG_DAY_START].value = &day_start;
    config_table[CFG_DAY_START].store = &day_start_store;
    config_table[CFG_NIGHT_START].value = &night_start;
    config_table[CFG_NIGHT_START].store = &night_start_store;

    //// Temporarily point update functions somewhere that won't cause a crash
    config_table[CFG_ESC_CAN_ID].store = &backlight_bright_store;
    config_table[CFG_DISP_CAN_ID].store = &backlight_bright_store;
    config_table[CFG_ESC_COMM].store = &speed_max_store;


    // Connect pages in the order they should be displayed
    page_node_connect(&page_main, &page_cfg, &page_performance);
    page_node_connect(&page_cfg, &page_log, &page_main);
    page_node_connect(&page_log, &page_details, &page_cfg);
    page_node_connect(&page_details, &page_performance, &page_log);
    page_node_connect(&page_performance, &page_main, &page_details);


    current_page = &page_main;  // Set first page to be shown on startup
    current_page = &page_log;   //////////// DEBUG TEMPORARY
    new_page = 1;

    // If multi mode was previously enabled, change main page to the multi ESC version
    if (nv_settings.get_flag(MULTI_ESC_MODE))
    {
        page_main.draw_fn = (page_draw_fn) &page_controller::page_multi_main_draw;
    }

    // Add page functions to list
    // page_fn[0] = (page_draw_fn) &page_controller::page_single_main_draw;
    // page_fn[1] = (page_draw_fn) &page_controller::page_cfg_draw;    
    // page_fn[2] = (page_draw_fn) &page_controller::page_log_draw;
    // page_fn[3] = (page_draw_fn) &page_controller::page_details_draw;    
    // page_fn[4] = (page_draw_fn) &page_controller::page_performance_draw;
    // page_fn[5] = (page_draw_fn) &page_controller::page_debug_draw;
    // page_idx = 0;   // Default page shown on startup
    // new_page = 1;

    // Log system init
    u8log_Init(&u8log, U8LOG_WIDTH, U8LOG_HEIGHT, u8log_buf);
    mutex_init(&log_mutex);

    // Initialize config with reasonable values
    config_received = 0;
    motor_poles = 46;
    wheel_diameter = 0.66;

    esc_data.battery_level = 0.0;
    wh_used = 0.0f;
    session_distance = 0.0f;

    // Set ratio of weighted moving averages
    v_in_smoothed.set_ratio(1 - pow(M_E, -(LOG_SAMPLE_RATE) / (0.5*(ROLLING_AVG_TC))));
    speed_smoothed.set_ratio(1 - pow(M_E, -(LOG_SAMPLE_RATE) / (ROLLING_AVG_TC)));
    motor_amps_avg.set_ratio(1 - pow(M_E, -(LOG_SAMPLE_RATE) / 0.016666));    // ( 60sec )^-1 = 0.016666
    batt_amps_avg.set_ratio(1 - pow(M_E, -(LOG_SAMPLE_RATE) / 0.016666)); 

    skip_frames = 0;

    mui_Init(&mui, &u8g2, fds_data, muif_list, sizeof(muif_list) / sizeof(muif_t));
}


// Handle common tasks per frame that are needed by page drawing functions
void page_controller::update(void)
{
    uint8_t btn_new_state[BUTTON_COUNT];
    absolute_time_t btn_poll_time;
    uint btn_time_diff;

    is_day = is_daytime();

    // Update backlight depending on mode
    switch (*((uint8_t *)config_table[CFG_BACKLIGHT_MODE].value))
    {
        case BL_MODE_OFF:
            set_backlight(0);
            break;
        
        case BL_MODE_ON:
            set_backlight(*((uint8_t *)config_table[CFG_BACKLIGHT_BRIGHTNESS].value));
            break;

        case BL_MODE_NIGHT:
            if (is_day || !rtc_time_valid)
                set_backlight(0);
            else
                set_backlight(*((uint8_t *)config_table[CFG_BACKLIGHT_BRIGHTNESS].value));
            break;
    }


    // Patch in debug page if a crash happened
    if (page_debug.next == 0 && previous_crash.magic == 0xDEADBEEF && (previous_crash.reason != 0 || previous_crash.watchdog_trip))
    {
        page_node_connect(&page_debug, &page_main, &page_performance);
        page_main.prev = &page_debug;
        page_performance.next = &page_debug;
        DBG_PRINT("Previous display crash data found.\n");
        current_page = &page_debug; //////////// DEBUG TEMPORARY
    }    


    // Enable multi-ESC mode if more than 1 ESC was found
    if (nv_settings.get_flag(MULTI_ESC_MODE) == 0 && vesc_id_count > 1)
    {
        page_main.draw_fn = (page_draw_fn) &page_controller::page_multi_main_draw;  // Use multi-ESC main page now

        nv_settings.set_flag(MULTI_ESC_MODE);
        nv_settings.store_data();
    }


    // Process button inputs
    btn_poll_time = get_absolute_time();    
    for (uint8_t i = 0; i < BUTTON_COUNT; i++)
    {
        btn_time_diff = absolute_time_diff_us(btn_lockouts[i], btn_poll_time);
        btn_new_state[i] = gpio_get(btn_gpio[i]);
        btn_pressed[i] = 0; // Clear button presses before detecting them 
        
        // If state changed and button isn't locked out
        if ((btn_new_state[i] != btn_state[i]) && btn_time_diff > BUTTON_LOCK_TIME_MS*1000)
        {
            // Indicate button was pressed
            if (!btn_new_state[i] && btn_state[i])
                btn_pressed[i] = 1;
            
            btn_lockouts[i] = btn_poll_time;
            btn_time_diff = 0;  // Reset time difference since button was just pressed
        }
        btn_state[i] = btn_new_state[i];       
        
        // Check if button was held
        if (btn_state[i] == 0 && btn_time_diff > BUTTON_LONG_PRESS_MS*1000)
            btn_held[i] = 1;
        else
            btn_held[i] = 0;


        // Do retrigger instead of hold if enabled
        if (btn_retrigger && btn_state[i] == 0 && btn_time_diff > BUTTON_RETRIGGER_MS*1000)
        {
            btn_held[i] = 0;
            btn_pressed[i] = 1;
            btn_lockouts[i] = btn_poll_time;    // reset hold time
        }
    }      
    
    // Check for bootloader button combo
    if 
    (
        !btn_state[PB_LEFT] 
        && !btn_state[PB_RIGHT]
        && absolute_time_diff_us(btn_lockouts[PB_LEFT], btn_poll_time) > BOOTLOADER_BUTTON_TIME_MS*1000
        && absolute_time_diff_us(btn_lockouts[PB_RIGHT], btn_poll_time) > BOOTLOADER_BUTTON_TIME_MS*1000
    )
    {
        //watchdog_disable();   // Not in the SDK version used for this project
        hw_clear_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_ENABLE_BITS);

        // Inform user that bootloader mode is being entered
        u8g2_ClearBuffer(&u8g2);
        u8g2_SetFont(&u8g2, u8g2_font_10x20_tf);    
        draw_string(10, 64, "Entering Bootloader Mode");
        u8g2_SendBuffer(&u8g2);
        sleep_ms(1000);

        // Put up something on the screen to indicate bootloader mode
        u8g2_ClearBuffer(&u8g2);
        u8g2_SetFont(&u8g2, u8g2_font_10x20_tf);    
        u8g2_DrawStr(&u8g2, 10, 64, "Bootloader Active");
        u8g2_SendBuffer(&u8g2);   
        sleep_ms(200);     

        reset_usb_boot(0,0);
    }

    // Switch pages
    // If left PB is held and right PB is not, decrement page index if possible
    if (btn_held[PB_LEFT] && btn_state[PB_RIGHT])
    {
        // if (page_idx > 0)
        //     page_idx--;
        // else
        //     page_idx = PAGE_COUNT-1;    // Wrap to last page
        current_page = current_page->prev;

        new_page = 1;
        btn_lockouts[PB_LEFT] = get_absolute_time();  // Reset time PB was pressed so it's no longer held
    }
    else if (btn_held[PB_RIGHT] && btn_state[PB_LEFT])
    {
        // if(page_idx < PAGE_COUNT-1)
        //     page_idx++;
        // else
        //     page_idx = 0;       // Wrap to first page
        current_page = current_page->next;

        new_page = 1;
        btn_lockouts[PB_RIGHT] = get_absolute_time();  // Reset time PB was pressed so it's no longer held
    }

    crash_info.core0_state = C0_PAGE_UPDATE_CALC;

    // Copy log data from whichever buffer is not in use
    uint8_t read_idx;
    critical_section_enter_blocking(&log_buffer_cs);
    log_ctrl.read_in_progress = 1;
    read_idx = log_ctrl.write_selection ^ 1;
    critical_section_exit(&log_buffer_cs);

    local_data = log_data[read_idx];

    critical_section_enter_blocking(&log_buffer_cs);
    log_ctrl.read_in_progress = 0;  
    critical_section_exit(&log_buffer_cs);


    static uint8_t saw_configs = 0;

    // Common calculations
    mutex_enter_blocking(&float_mutex);

    // The first time we see that all config data was received, note it in the log
    if (saw_configs == 0 && local_data.config_received)
    {
        saw_configs = 1;
        DBG_PRINT("Received motor config from each ESC.\n");

        for (uint8_t esc_n = 0; esc_n < esc_ctrl.esc_count; esc_n++)
            DBG_PRINT(
                "ESC %d: %d poles, %.2f gear ratio, \n"
                "       %.2fmm wheel diameter\n",
                esc_n,
                log_data[0].config[esc_n].motor_poles, 
                log_data[0].config[esc_n].gear_ratio,  
                log_data[0].config[esc_n].wheel_diameter*1000 
            );
    }
    mutex_exit(&float_mutex);

    v_in_smoothed.update(local_data.live_data.battery_v_avg);

    speed_smoothed.update(local_data.common.speed_avg);
    motor_amps_avg.update(fabs(esc_data.current_motor)); 
    batt_amps_avg.update(fabs(local_data.live_data.battery_cur_avg));

    static absolute_time_t last_odometer_count = get_absolute_time();
    absolute_time_t current_time = get_absolute_time();

    // Odometer calculation
    // Distance = avg Speed * time
    int64_t time_between_odometer_check_ms = absolute_time_diff_us(last_odometer_count, current_time)/1000;

    static float prev_speed_for_odometer = 0;
    float average_speed = (abs(local_data.common.speed_avg) + prev_speed_for_odometer)/2;
    float time_hours = time_between_odometer_check_ms / (3600.0 * 1000.0);   
    float distance_travelled = average_speed * time_hours;
    local_data.common.odometer += distance_travelled;
    nv_settings.data.trip_a += distance_travelled;
    nv_settings.data.trip_b += distance_travelled;
    session_distance += distance_travelled;
    prev_speed_for_odometer = local_data.common.speed_avg;
    last_odometer_count = current_time;
    wh_used += time_hours * local_data.common.p_in_total;

    // Decide when odometer and trip counts need to be saved
    static absolute_time_t last_odometer_store_time = get_absolute_time();
    static float last_odometer_store_value = local_data.common.odometer;

    if ((absolute_time_diff_us(last_odometer_store_time, current_time)/1e6) >= ODOMETER_WRITE_INTERVAL_S \
    && (local_data.common.odometer - last_odometer_store_value) >= (ODOMETER_WRITE_DISTANCE_M / 1000.0f))
    {
        crash_info.core0_state = C0_PAGE_UPDATE_FLASH;
        nv_settings.data.odometer = local_data.common.odometer;
        last_odometer_store_value = local_data.common.odometer;
        last_odometer_store_time = current_time;

        // flash mutex will be entered
        crash_info.core0_state = C0_PAGE_FLASH_STORE;
        nv_settings.store_data();

        mutex_enter_blocking(&float_mutex);        
        DBG_PRINT("Stored odometer value: %.1f km at page %d, block %d\n", local_data.common.odometer, nv_settings.page_id, nv_settings.block_id);
        mutex_exit(&float_mutex);
    }

    crash_info.core0_state = C0_PAGE_UPDATE_BRAKE;
    brake_active = esc_data.current_motor < -0.5;     
  

    if (!skip_frames)
        skip_frames = FRAMES_TO_SKIP;
    else
        skip_frames--;

    // Handle load output tasks
    crash_info.core0_state = C0_PAGE_UPDATE_LOADS;
    update_load_outputs();        
}


// Update load GPIO as necessary
void page_controller::update_load_outputs(void)
{
    datetime_t current_time;

    rtc_get_datetime(&current_time);

    for (uint8_t i = 0; i < EXT_LOAD_COUNT; i++)
    {
        switch (load_mode[i])
        {
            case LOAD_MODE_NONE:            
                gpio_put(load_gpio[i], 0);
                break;

            case LOAD_MODE_ALWAYS_ON:     
                gpio_put(load_gpio[i], 1);
                break;      

            case LOAD_MODE_ALWAYS_ON_BLINK:      
                if ((time_us_32() / 750000) & 1)   // Blink with 1.5s period
                    gpio_put(load_gpio[i], 1);
                else
                    gpio_put(load_gpio[i], 0);                
                break;

            case LOAD_MODE_AUTO_LIGHT_AT_DUSK:   
                if (!is_day || !rtc_time_valid)
                    gpio_put(load_gpio[i], 1);
                else
                    gpio_put(load_gpio[i], 0);
                break;

            case LOAD_MODE_AUTO_ON_DAYTIME:
                if (is_day || !rtc_time_valid)
                    gpio_put(load_gpio[i], 1);
                else
                    gpio_put(load_gpio[i], 0);
                break;            

            case LOAD_MODE_BRAKE_LIGHT:  
                if (brake_active)
                    gpio_put(load_gpio[i], 1);
                else
                    gpio_put(load_gpio[i], 0);            
                break;        
        }

    }
}


// Wrapper for external access
void page_controller::log_write_string(char *log_str)
{
    mutex_enter_blocking(&log_mutex);
    u8log_WriteString(&u8log, log_str); 
    mutex_exit(&log_mutex);
}


// Call the draw function for the current page
void page_controller::draw_page(void)
{
    current_page->draw_fn();
}


// Draw a string with sprintf 
void page_controller::draw_string(uint16_t x_coord, uint16_t y_coord, const char* format, ...)
{
    char string_buf[100];
    va_list args;
    va_start(args, format);

    vsnprintf(string_buf, sizeof(string_buf), format, args);
    u8g2_DrawStr(&u8g2, x_coord, y_coord, string_buf);
}

// Draw a string containing multiple lines split by newline characters
void page_controller::draw_string_lines(uint16_t x_coord, uint16_t y_coord, const char* full_string)
{
    uint8_t char_height = u8g2_GetMaxCharHeight(&u8g2);     // Get height of current font
    uint16_t line_start = 0;
    uint16_t str_pos = 0;
    char line_buf[100];

    // Scan string character by character
    do
    {
        // If newline detected, copy previous portion of string up to newline into new buffer
        if (full_string[str_pos] == '\n')
        {
            strncpy(line_buf, full_string + line_start, str_pos - line_start);
            line_buf[str_pos - line_start] = '\0';              // Terminate line string
            u8g2_DrawStr(&u8g2, x_coord, y_coord, line_buf);    // Print line of text at the correct Y position

            y_coord += char_height + 2; // Move down one line with extra clearance
            line_start = str_pos + 1;
        }

    } while (full_string[str_pos++] != '\0');    // End once \0 detected

    // Print last part of string
    u8g2_DrawStr(&u8g2, x_coord, y_coord, full_string + line_start);
}


// Draw the appropriate icon representing the status of the SD card
void page_controller::draw_SD_icon(uint16_t x_coord, uint16_t y_coord)
{
    switch (sd_status)
    {
        case SD_PRESENT:
            u8g2_DrawXBMP(&u8g2, x_coord, y_coord, sd_ok_width, sd_ok_height, sd_ok_bits);
            break;

        case SD_NOT_PRESENT:
        case SD_INIT_FILESYSTEM:
        case SD_INIT_DONE:
        case SD_CREATE_LOG:
            u8g2_DrawXBMP(&u8g2, x_coord, y_coord, sd_none_width, sd_none_height, sd_none_bits);
            break;

        case SD_ERROR:
        case SD_TEST:
        case SD_RESTART:
            u8g2_DrawXBMP(&u8g2, x_coord, y_coord, sd_err_width, sd_err_height, sd_err_bits);
            break;

    }    
}


// Draw the appropriate icon representing the status of the connection to the ESC
void page_controller::draw_ESC_icon(uint16_t x_coord, uint16_t y_coord)
{
    if (vesc_connected)
    {
        u8g2_DrawXBMP(&u8g2, x_coord, y_coord, esc_connected_width, esc_connected_height, esc_connected_bits);
    }
    else
    {
        u8g2_DrawXBMP(&u8g2, x_coord, y_coord, esc_disconnected_width, esc_disconnected_height, esc_disconnected_bits);
    }
}

// Draw the bug icon if the display crashed previously
void page_controller::draw_bug_icon(uint16_t x_coord, uint16_t y_coord)
{
    if (previous_crash.magic == 0xDEADBEEF && (previous_crash.reason != 0 || previous_crash.watchdog_trip))
        u8g2_DrawXBMP(&u8g2, x_coord, y_coord, code_bug_width, code_bug_height, code_bug_bits);
}


// Status overlay, covers top area of screen
void page_controller::draw_overlay_status(void)
{
    datetime_t rtc_time;
    // Border line
    u8g2_DrawHLine(&u8g2, 0, STATUS_HEIGHT - 1, u8g2_GetDisplayWidth(&u8g2));

    u8g2_SetFont(&u8g2, u8g2_font_t0_11_te);

    // VESC connected?
    // RTC connected?
    if (rtc_connected && rtc_time_valid)
    {
        rtc_get_datetime(&rtc_time);
        draw_string(104, 9, "%02d:%02d:%02d", rtc_time.hour, rtc_time.min, rtc_time.sec);
    }
    else
    {
        draw_string(104, 9, "no clock");
    }

    // SD card working?
    draw_SD_icon(170, 0);

    ////// DEBUG TEMPORARY
    //draw_string(183, 9, esc_state_str(esc_ctrl.state));
    //draw_string(183, 9, core1_comm_state_str(crash_info.core1_comm_state));
    int32_t log_diff = (get_absolute_time() - c1_log_timestamp) / 1000;
    int32_t comm_diff = (get_absolute_time() - c1_comm_timestamp) / 1000;
    extern absolute_time_t next_ping_time;
    
    draw_string(183, 9, "dP:%d", (get_absolute_time() - next_ping_time) / 1000);


    // Wifi status?

    // Battery level/voltage
    if (vesc_connected)
    {
        u8g2_DrawXBMP(&u8g2, 0, 0, batt_frame_width, batt_frame_height, batt_frame_bits);
        // Fill bar according to battery level


        mutex_enter_blocking(&float_mutex);
        uint filled_px = 20 * local_data.live_data.battery_level_avg / 100;        
        draw_string(30, 9, "%3.1fV", v_in_smoothed.get_value());
        mutex_exit(&float_mutex);

        u8g2_DrawBox(&u8g2, 2, 2, filled_px, batt_frame_height-4);
    }
    else
    {
        u8g2_DrawXBMP(&u8g2, 0, 0, batt_unknown_width, batt_unknown_height, batt_unknown_bits);
    }

}


//  Draw main page speed UI. Includes bar and text speed displays
void page_controller::draw_speed_bar(uint8_t x, uint8_t y, float speed)
{
    uint8_t bar_max_speed = max_speed_list_values[nv_settings.data.speed_bar_max];
    static const uint8_t bar_width = 120;   // 136
    static const uint8_t bar_height = 8;    // Height at the low end of the bar
    static const uint8_t axis_label_height = 14;
    static const uint8_t axis_tick_height = 5;
    static const float bar_x_2_term = 0.002; // x^2 term of parabola shape

    uint8_t bar_marker_spacing = bar_width / 4;
    uint8_t bar_marker_value = bar_max_speed / 4;
    uint8_t bar_max_height;
    uint8_t bar_filled_cnt;
    uint8_t bar_line_h;
    char axis_value[10];
    uint8_t axis_text_y;
    static float speed_buf = 0.0f;   

    speed = fabs(speed);
    bar_max_height = bar_height + bar_x_2_term * bar_width*bar_width;

    // Update values when the current frame is not being skipped
    if (!skip_frames)
    {
        speed_buf = speed;
    }

    mutex_enter_blocking(&float_mutex);
    // Draw main speed value text
    u8g2_SetFont(&u8g2, u8g2_font_logisoso38_tn);
    if (speed_buf < 10)
        draw_string(x+22, y-55, "%1.1f", speed_buf);
    else if (speed < 100)
        draw_string(x+22, y-55, "%2.1f", speed_buf);
    else
        draw_string(x+22, y-55, "%3.0f", speed_buf);

    mutex_exit(&float_mutex);

    // Keep bars within graph space
    if (speed > bar_max_speed)
        speed = bar_max_speed;

    bar_filled_cnt = (bar_width * speed) / bar_max_speed;

    // Fill bar with vertical lines according to speed value
    for (uint8_t bar_x = 0; bar_x < bar_filled_cnt; bar_x += 2)
    {
        bar_line_h = bar_height + bar_x*bar_x * bar_x_2_term;
        u8g2_DrawVLine(&u8g2, x+bar_x, y-axis_label_height-bar_line_h, bar_line_h);
    }    
    

    // Draw speed bar frame lines
    u8g2_DrawVLine(&u8g2, x, y-axis_label_height-bar_height, bar_height);    // Left edge
    u8g2_DrawHLine(&u8g2, x, y-axis_label_height, bar_width);     // Bottom edge

    u8g2_DrawVLine(&u8g2, x+bar_width, y-axis_label_height-bar_max_height, bar_max_height);  // Right edge

    // Draw axis marker lines and label texts
    u8g2_SetFont(&u8g2, u8g2_font_logisoso16_tr);
    // Speed unit text
    if (nv_settings.get_flag(USE_MPH))
        draw_string(x+15, y-axis_label_height-18, "mph");
    else
        draw_string(x+15, y-axis_label_height-18, "kph");

    u8g2_SetFont(&u8g2, u8g2_font_t0_11_te);
    axis_text_y = y - axis_label_height + axis_tick_height + 2 + u8g2_GetAscent(&u8g2);

    // Left edge marker
    u8g2_DrawVLine(&u8g2, x, y-axis_label_height, axis_tick_height);    
    sprintf(axis_value, "%d", 0);
    draw_string(x-u8g2_GetStrWidth(&u8g2, axis_value)/2, axis_text_y, axis_value);    

    // 1/4 marker
    u8g2_DrawVLine(&u8g2, x+bar_marker_spacing, y-axis_label_height, axis_tick_height); 
    sprintf(axis_value, "%d", bar_marker_value);
    draw_string(x+bar_marker_spacing-u8g2_GetStrWidth(&u8g2, axis_value)/2, axis_text_y, axis_value);

    // 1/2 marker
    u8g2_DrawVLine(&u8g2, x+2*bar_marker_spacing, y-axis_label_height, axis_tick_height); 
    sprintf(axis_value, "%d", 2*bar_marker_value);
    draw_string(x+2*bar_marker_spacing-u8g2_GetStrWidth(&u8g2, axis_value)/2, axis_text_y, axis_value);    

    // 3/4 marker
    u8g2_DrawVLine(&u8g2, x+3*bar_marker_spacing, y-axis_label_height, axis_tick_height); 
    sprintf(axis_value, "%d", 3*bar_marker_value);
    draw_string(x+3*bar_marker_spacing-u8g2_GetStrWidth(&u8g2, axis_value)/2, axis_text_y, axis_value);    

    // Right edge marker
    u8g2_DrawVLine(&u8g2, x+bar_width, y-axis_label_height, axis_tick_height); 
    sprintf(axis_value, "%d", bar_max_speed);
    draw_string(x+bar_width-u8g2_GetStrWidth(&u8g2, axis_value)/2, axis_text_y, axis_value);    

}


// Main page for single ESC mode
void page_controller::page_single_main_draw(void)
{
    static char print_buf[30];
    datetime_t rtc_time;
    static absolute_time_t last_event_time = get_absolute_time();
    static float battery_voltage_buf = 0.0f;
    static float battery_current_buf = 0.0f;
    static float battery_power_buf = 0.0f;
    static float efficiency_wh_km_buf = 0.0f;

    u8g2_ClearBuffer(&u8g2);
    
    // Tasks that happen once when the page first appears
    if (new_page)
    {
        new_page = 0;
        mui_GotoForm(&mui, 2, 0);   // Trip counters unselected
    }

    // Form 5: Reset trip A counter
    if (mui_GetCurrentFormId(&mui) == 5)
    {
        nv_settings.data.trip_a = 0.0f;
        nv_settings.store_data();
        mui_GotoForm(&mui, 3, 0);   // Trip counters selected
    }
    // Form 7: Reset trip B counter
    else if (mui_GetCurrentFormId(&mui) == 7)
    {
        nv_settings.data.trip_b = 0.0f;
        nv_settings.store_data();
        mui_GotoForm(&mui, 3, 0);   // Trip counters selected
    }
  
    // Don't draw page items when in a prompt form
    if (mui_GetCurrentFormId(&mui) != 4 && mui_GetCurrentFormId(&mui) != 6)
    {
        draw_speed_bar(67, 112, speed_smoothed.get_value());    
        const uint8_t side_bar_y = 27;

        // Temperature bars
        static bar_graph FET_temp(&u8g2, 210, side_bar_y, 16, 46, 0, 120, RIGHT_TO_LEFT);
        static bar_graph MTR_temp(&u8g2, 210, side_bar_y+19, 16, 46, 0, 120, RIGHT_TO_LEFT);

        FET_temp.set_font(u8g2_font_t0_11_te);
        MTR_temp.set_font(u8g2_font_t0_11_te);
        
        // Temperature labels
        u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);
        draw_string(210, side_bar_y-19, "Temps \xB0" "C");
        draw_string(190, side_bar_y-4, "FET");
        draw_string(188, side_bar_y+15, "MTR");

        
        // Motor current bar
        static bar_graph MTR_current(&u8g2, 0, side_bar_y, 16, 60, 0,  120, LEFT_TO_RIGHT);
        MTR_current.set_font(u8g2_font_t0_11_te);

        // Motor current label
        u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);
        draw_string(0, side_bar_y-19, "Motor Amps");

        // Battery level bar
        static bar_graph batt_level(&u8g2, 0, side_bar_y+30, 16, 60, 0, 100, LEFT_TO_RIGHT);
        batt_level.set_font(u8g2_font_t0_11_te);

        // Battery level label
        u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);    
        draw_string(0, side_bar_y+11, "Battery (%%)");

        u8g2_DrawFrame(&u8g2, 59, side_bar_y+17, 5, 10);    // Button-tip to make bar look like a battery 

        // Power bar
        const uint8_t pwr_bar_h = 12;

        static bar_graph pwr_bar_neg(&u8g2, 0, 127, pwr_bar_h, 128, 0, 5000, RIGHT_TO_LEFT);
        static bar_graph pwr_bar_pos(&u8g2, 127, 127, pwr_bar_h, 127, 0, 5000, LEFT_TO_RIGHT);

         
        // If this frame is not to be skipped, update values
        if (!skip_frames)
        {
            battery_voltage_buf = v_in_smoothed.get_value();
            battery_current_buf = local_data.live_data.battery_cur_avg;
            battery_power_buf = local_data.common.p_in_total;
            efficiency_wh_km_buf = wh_used / session_distance;
        }

        if (local_data.common.p_in_total >= 0)
        {
            pwr_bar_neg.draw(0);
            pwr_bar_pos.draw(local_data.common.p_in_total);
        }
        else
        {
            pwr_bar_neg.draw(fabs(local_data.common.p_in_total));
            pwr_bar_pos.draw(0);        
        }

        batt_level.draw(local_data.live_data.battery_level_avg);    
        // MTR_current.draw(fabs(esc_data.current_motor));   
        // FET_temp.draw(esc_data.temp_mos);
        // MTR_temp.draw(esc_data.temp_motor);     

        // Text values
        // Battery power
        u8g2_SetFont(&u8g2, u8g2_font_helvB10_tf);   

        mutex_enter_blocking(&float_mutex);
        format_with_si(battery_voltage_buf, print_buf, sizeof(print_buf), "V");
        draw_string(0, side_bar_y+46, print_buf);

        format_with_si(battery_current_buf, print_buf, sizeof(print_buf), "A");
        draw_string(0, side_bar_y+64, print_buf);

        format_with_si(battery_power_buf, print_buf, sizeof(print_buf), "W");
        draw_string(0, side_bar_y+82, print_buf);

        // Odometer related
        uint8_t odo_start_x = 192;
        u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);    
        // draw_string(odo_start_x, side_bar_y+30, "Trip A | B");
        // draw_string(odo_start_x, side_bar_y+44, "1337  1337");
        draw_string(odo_start_x+33, side_bar_y+31, "%.1f", nv_settings.data.trip_a);
        draw_string(odo_start_x+33, side_bar_y+45, "%.1f", nv_settings.data.trip_b);    
        draw_string(odo_start_x, side_bar_y+58, "Odo: %.1f", local_data.common.odometer);
        draw_string(odo_start_x, side_bar_y+72, "Wh/km: %.1f", efficiency_wh_km_buf);

        mutex_exit(&float_mutex);

        // Status / Error icons
        draw_SD_icon(70, 1);
        draw_ESC_icon(87, 0);
        draw_bug_icon(160, 0);
        // Wifi?
        // Load outputs?

        if (rtc_connected)
        {
            rtc_get_datetime(&rtc_time);
            u8g2_SetFont(&u8g2, u8g2_font_t0_11_te);      
            draw_string(113, 9, "%02d:%02d", rtc_time.hour, rtc_time.min);
        }
    }
    
    // Pass button presses to MUI
    if (btn_pressed[PB_LEFT])
    {
        last_event_time = get_absolute_time();
        mui_PrevField(&mui);
    }
    else if (btn_pressed[PB_RIGHT])
    {
        last_event_time = get_absolute_time();
        mui_NextField(&mui);
    }

    if (btn_pressed[PB_CONFIRM])
    {
        last_event_time = get_absolute_time();
        mui_SendSelect(&mui);
    }
    // Trip counters as labels, unselected
    if (mui_GetCurrentFormId(&mui) == 2)
    {
        if (btn_pressed[PB_LEFT] || btn_pressed[PB_RIGHT])
        {
            mui_GotoForm(&mui, 3, 0); 
        }
    }
    // Trip counters as buttons, selected
    else if (mui_GetCurrentFormId(&mui) == 3)
    {
        // If timeout is up, return to form 2
        if ((absolute_time_diff_us(last_event_time, get_absolute_time())/1e6) >= INACTIVITY_TIME_S)
            mui_GotoForm(&mui, 2, 0);
    }

    mui_Draw(&mui); 
    u8g2_SendBuffer(&u8g2);
}

// Main page for multi ESC mode
void page_controller::page_multi_main_draw(void)
{
    static char print_buf[30];
    datetime_t rtc_time;
    static absolute_time_t last_event_time = get_absolute_time();
    static float battery_voltage_buf = 0.0f;
    static float battery_current_buf = 0.0f;
    static float battery_power_buf = 0.0f;
    static float efficiency_wh_km_buf = 0.0f;

    u8g2_ClearBuffer(&u8g2);
    
    // Tasks that happen once when the page first appears
    if (new_page)
    {
        new_page = 0;
        mui_GotoForm(&mui, 2, 0);   // Trip counters unselected
    }

    // Form 5: Reset trip A counter
    if (mui_GetCurrentFormId(&mui) == 5)
    {
        nv_settings.data.trip_a = 0.0f;
        nv_settings.store_data();
        mui_GotoForm(&mui, 3, 0);   // Trip counters selected
    }
    // Form 7: Reset trip B counter
    else if (mui_GetCurrentFormId(&mui) == 7)
    {
        nv_settings.data.trip_b = 0.0f;
        nv_settings.store_data();
        mui_GotoForm(&mui, 3, 0);   // Trip counters selected
    }

    // Don't draw page items when in a prompt form
    if (mui_GetCurrentFormId(&mui) != 4 && mui_GetCurrentFormId(&mui) != 6)
    {
        draw_speed_bar(67, 112, speed_smoothed.get_value());    
        const uint8_t side_bar_y = 27;

        // Temperature bars
        static bar_graph FET_temp(&u8g2, 210, side_bar_y, 16, 46, 0, 120, RIGHT_TO_LEFT);
        static bar_graph MTR_temp(&u8g2, 210, side_bar_y+19, 16, 46, 0, 120, RIGHT_TO_LEFT);

        FET_temp.set_font(u8g2_font_t0_11_te);
        MTR_temp.set_font(u8g2_font_t0_11_te);
        
        // Temperature labels
        u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);
        draw_string(210, side_bar_y-19, "Temps \xB0" "C");
        draw_string(190, side_bar_y-4, "FET");
        draw_string(188, side_bar_y+15, "MTR");

        // Motor current bar
        static bar_graph MTR_current(&u8g2, 0, side_bar_y, 16, 60, 0,  120, LEFT_TO_RIGHT);
        // MTR_current.set_font(u8g2_font_t0_11_te);

        // Motor current label
        // u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);
        // draw_string(0, side_bar_y-19, "Motor Amps");

        // Battery level bar
        static bar_graph batt_level(&u8g2, 0, side_bar_y+30, 16, 60, 0, 100, LEFT_TO_RIGHT);
        batt_level.set_font(u8g2_font_t0_11_te);

        // Battery level label
        u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);    
        draw_string(0, side_bar_y+11, "Battery (%%)");

        u8g2_DrawFrame(&u8g2, 59, side_bar_y+17, 5, 10);    // Button-tip to make bar look like a battery 

        // Power bar
        const uint8_t pwr_bar_h = 12;

        static bar_graph pwr_bar_neg(&u8g2, 0, 127, pwr_bar_h, 128, 0, 5000, RIGHT_TO_LEFT);
        static bar_graph pwr_bar_pos(&u8g2, 127, 127, pwr_bar_h, 127, 0, 5000, LEFT_TO_RIGHT);


        // If this frame is not to be skipped, update values
        if (!skip_frames)
        {
            battery_voltage_buf = v_in_smoothed.get_value();
            battery_current_buf = esc_data.current_in;
            battery_power_buf = esc_data.p_in;
            efficiency_wh_km_buf = wh_used / session_distance;
        }

        if (esc_data.p_in >= 0)
        {
            pwr_bar_neg.draw(0);
            pwr_bar_pos.draw(esc_data.p_in);
        }
        else
        {
            pwr_bar_neg.draw(fabs(esc_data.p_in));
            pwr_bar_pos.draw(0);        
        }

        batt_level.draw(esc_data.battery_level);    
        MTR_current.draw(fabs(esc_data.current_motor));   
        FET_temp.draw(esc_data.temp_mos);
        MTR_temp.draw(esc_data.temp_motor);     

        // Text values
        // Battery power
        u8g2_SetFont(&u8g2, u8g2_font_helvB10_tf);   

        mutex_enter_blocking(&float_mutex);
        format_with_si(battery_voltage_buf, print_buf, sizeof(print_buf), "V");
        draw_string(0, side_bar_y+46, print_buf);

        format_with_si(battery_current_buf, print_buf, sizeof(print_buf), "A");
        draw_string(0, side_bar_y+64, print_buf);

        format_with_si(battery_power_buf, print_buf, sizeof(print_buf), "W");
        draw_string(0, side_bar_y+82, print_buf);

        // Odometer related
        uint8_t odo_start_x = 192;
        u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);    
        // draw_string(odo_start_x, side_bar_y+30, "Trip A | B");
        // draw_string(odo_start_x, side_bar_y+44, "1337  1337");
        draw_string(odo_start_x+33, side_bar_y+31, "%.1f", nv_settings.data.trip_a);
        draw_string(odo_start_x+33, side_bar_y+45, "%.1f", nv_settings.data.trip_b);    
        draw_string(odo_start_x, side_bar_y+58, "Odo: %.1f", esc_data.odometer);
        draw_string(odo_start_x, side_bar_y+72, "Wh/km: %.1f", efficiency_wh_km_buf);

        mutex_exit(&float_mutex);

        // Status / Error icons
        draw_SD_icon(70, 1);
        draw_ESC_icon(87, 0);
        draw_bug_icon(160, 0);
        // Wifi?
        // Load outputs?

        if (rtc_connected)
        {
            rtc_get_datetime(&rtc_time);
            u8g2_SetFont(&u8g2, u8g2_font_t0_11_te);      
            draw_string(113, 9, "%02d:%02d", rtc_time.hour, rtc_time.min);
        }
    }

    // Pass button presses to MUI
    if (btn_pressed[PB_LEFT])
    {
        last_event_time = get_absolute_time();
        mui_PrevField(&mui);
    }
    else if (btn_pressed[PB_RIGHT])
    {
        last_event_time = get_absolute_time();
        mui_NextField(&mui);
    }

    if (btn_pressed[PB_CONFIRM])
    {
        last_event_time = get_absolute_time();
        mui_SendSelect(&mui);
    }
    // Trip counters as labels, unselected
    if (mui_GetCurrentFormId(&mui) == 2)
    {
        if (btn_pressed[PB_LEFT] || btn_pressed[PB_RIGHT])
        {
            mui_GotoForm(&mui, 3, 0); 
        }
    }
    // Trip counters as buttons, selected
    else if (mui_GetCurrentFormId(&mui) == 3)
    {
        // If timeout is up, return to form 2
        if ((absolute_time_diff_us(last_event_time, get_absolute_time())/1e6) >= INACTIVITY_TIME_S)
            mui_GotoForm(&mui, 2, 0);
    }

    mui_Draw(&mui);
    u8g2_SendBuffer(&u8g2);
}


// Log page, shows console text
void page_controller::page_log_draw(void)
{
    u8g2_ClearBuffer(&u8g2);
    draw_overlay_status();
    // Populate button descriptions

    // Set font for log text
    u8g2_SetFont(&u8g2, u8g2_font_t0_11_te);

    mutex_enter_blocking(&log_mutex);
    u8g2_DrawLog(&u8g2, 0, 24, &u8log);    // Draw log text area
    mutex_exit(&log_mutex);

    u8g2_SendBuffer(&u8g2);
}


#define CFG_MENU_ROWS 5
#define LIST_EDIT_ROWS 5
void page_controller::page_cfg_draw(void)
{
    static absolute_time_t last_event_time = get_absolute_time();
    static config_screen cfg_state = CFG_SCREEN_MAIN;
    static uint8_t list_first_shown = 0;
    static uint8_t config_list_selection = 0;
    static uint8_t edit_first_shown = 0;
    static uint8_t edit_list_selection = 0;
    static uint8_t selected_field = 0;
    static uint8_t cfg_element_list_max = MIN(CFG_MENU_ROWS, config_table_size);     // How many elements of the list can be drawn at once
    uint8_t menu_text_y;
    static user_config_setting *editable_setting;
    datetime_t test_time;
    
    // Tasks that happen once when the page first appears
    if (new_page)
    {
        new_page = 0;

    }    

    u8g2_ClearBuffer(&u8g2);
    draw_overlay_status();

    switch (cfg_state)
    {
        case CFG_SCREEN_MAIN:
            btn_retrigger = 0;
            rtc_get_datetime(&cfg_datetime);        // Keep editable time current in case it needs to be edited
            // Label for page
            u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
            draw_string(5, 28, "Display Settings:");

            // Draw config options menu
            u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);

            menu_text_y = 50;   // First element y position
            for (
                uint8_t cfg_n = list_first_shown; 
                cfg_n < config_table_size &&
                cfg_n < list_first_shown + CFG_MENU_ROWS; 
                cfg_n++
            )
            {
                // If the current item is the selected item, draw a bounding box to show it's selected
                if (cfg_n == config_list_selection)
                    u8g2_DrawFrame(&u8g2, 0, menu_text_y - 12, 256, 17);

                draw_string(15, menu_text_y, config_table[cfg_n].display_name);
                menu_text_y += 18;
            }

            // Handle button actions
            if (btn_pressed[PB_LEFT])
            {
                // Move up list if possible
                if (config_list_selection > 0)
                    config_list_selection--;

                if (list_first_shown > 0)
                    list_first_shown--;
            }

            if (btn_pressed[PB_RIGHT])
            {
                // Move down list if possible
                if (config_list_selection < config_table_size - 1)
                    config_list_selection++;

                if (list_first_shown < (config_table_size - CFG_MENU_ROWS))
                    list_first_shown++;
            }

            if (btn_pressed[PB_CONFIRM])
            {
                // Go to edit screen of selected config
                editable_setting = &config_table[config_list_selection];

                switch (editable_setting->cfg_type)
                {
                    case CFG_NUMBER:
                        cfg_state = CFG_SCREEN_EDIT_NUMBER;
                        break;
                    
                    case CFG_LIST:
                        cfg_state = CFG_SCREEN_EDIT_LIST;
                        break;

                    case CFG_DATE_EDIT:
                        cfg_state = CFG_SCREEN_EDIT_DATE;
                        break;

                    case CFG_TIME_EDIT: 
                        cfg_state = CFG_SCREEN_EDIT_TIME;
                        break;

                    case CFG_BOOL:
                        cfg_state = CFG_SCREEN_EDIT_BOOL;
                        break;
                }

                selected_field = 0; // Start at beginning for edit types with multiple fields
            }

            break;

        case CFG_SCREEN_EDIT_NUMBER:
            btn_retrigger = 1;
            // Label for page
            u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
            draw_string(5, 28, editable_setting->display_name);

            // Editable value text
            draw_string(15, 70, "Value:");

            u8g2_DrawBox(&u8g2, 68 , 57, 40, 16);    // Fill background behind value text

            // Inverted text for value itself
            u8g2_SetDrawColor(&u8g2, 0);           

            if (editable_setting->list_count == 0)
                draw_string(70, 70, "%3d", *(uint8_t *)editable_setting->value);
            else
                draw_string(70, 70, "0x%02X", *(uint8_t *)editable_setting->value);

            // Change font settings back to default mode
            u8g2_SetDrawColor(&u8g2, 1);
            u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);

            // Draw description text
            draw_string_lines(5, 90, editable_setting->description);
         
            
            if (btn_pressed[PB_LEFT] && *(uint8_t *)editable_setting->value > editable_setting->min_val)
            {
                (*(uint8_t *)editable_setting->value)--;
            }

            if (btn_pressed[PB_RIGHT] && *(uint8_t *)editable_setting->value < editable_setting->max_val)
            {
                (*(uint8_t *)editable_setting->value)++;
            }            

            if (btn_pressed[PB_CONFIRM])
            {
                cfg_state = CFG_SCREEN_MAIN;
                editable_setting->store();
                page_ctrl.nv_settings.store_data();
            }
            break;
        
        case CFG_SCREEN_EDIT_LIST:
            btn_retrigger = 1;
            // Label for page
            u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
            draw_string(5, 28, editable_setting->display_name);

            // Draw list selection items
            u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);

            menu_text_y = 50;   // First element y position
            for (
                uint8_t cfg_n = edit_first_shown; 
                cfg_n < editable_setting->list_count &&
                cfg_n < list_first_shown + LIST_EDIT_ROWS; 
                cfg_n++
            )
            {
                // If the current item is the selected item, draw a bounding box to show it's selected
                if (cfg_n == edit_list_selection)
                    u8g2_DrawFrame(&u8g2, 0, menu_text_y - 12, 120, 17);

                // If the current item is the existing configuration value, draw a solid square to indicate this
                if (cfg_n == (*(uint8_t *)editable_setting->value))
                    u8g2_DrawBox(&u8g2, 6, menu_text_y - 7, 6, 6);

                draw_string(15, menu_text_y, editable_setting->list_items[cfg_n]);
                menu_text_y += 18;
            }

            // Draw description text
            draw_string_lines(125, 50, editable_setting->description);            

            // Handle button actions
            if (btn_pressed[PB_LEFT])
            {
                // Move up list if possible
                if (edit_list_selection > 0)
                    edit_list_selection--;

                if (edit_first_shown > 0)
                    edit_first_shown--;
            }

            if (btn_pressed[PB_RIGHT])
            {
                // Move down list if possible
                if (edit_list_selection < editable_setting->list_count - 1)
                    edit_list_selection++;

                if (edit_first_shown < (editable_setting->list_count - LIST_EDIT_ROWS))
                    edit_first_shown++;
            }

            if (btn_pressed[PB_CONFIRM])
            {
                // Store selection in value field and store it
                (*(uint8_t *)editable_setting->value) = edit_list_selection;
                editable_setting->store();
                page_ctrl.nv_settings.store_data();

                // Change back to main page
                cfg_state = CFG_SCREEN_MAIN;

                // Restore list selection and position to default
                edit_list_selection = 0;
                edit_first_shown = 0;

            }
            break;

        case CFG_SCREEN_EDIT_DATE:
            btn_retrigger = 1;
            // Label for page
            u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
            draw_string(5, 28, editable_setting->display_name);

            //rtc_get_datetime(&test_time);
            // test_time = (*(datetime_t *)editable_setting->value);
            // draw_string(5, 40, "%02d:%02d:%02d", test_time.hour, test_time.min, test_time.sec);            

            switch (selected_field)
            {
                case 0: // year
                    u8g2_DrawHLine(&u8g2, 87, 73, 15);  // Underline the selected field

                    if (btn_pressed[PB_LEFT])
                    {
                        if ((*(datetime_t *)editable_setting->value).year > 2010)
                            (*(datetime_t *)editable_setting->value).year--;
                        else
                            (*(datetime_t *)editable_setting->value).year = 2099;    // wrap to 2099
                    }
                    else if(btn_pressed[PB_RIGHT])
                    {
                        if((*(datetime_t *)editable_setting->value).year < 2099)
                            (*(datetime_t *)editable_setting->value).year++;
                        else
                            (*(datetime_t *)editable_setting->value).year = 2010;
                    }
                    break;



                case 1: // months
                    //u8g2_DrawBox(&u8g2, 84 , 57, 30, 16);   // Fill behind selected field
                    u8g2_DrawHLine(&u8g2, 114, 73, 15);  // Underline the selected field

                    if (btn_pressed[PB_LEFT])
                    {
                        if ((*(datetime_t *)editable_setting->value).month > 0)
                            (*(datetime_t *)editable_setting->value).month--;
                        else
                            (*(datetime_t *)editable_setting->value).month = 12;    
                    }
                    else if(btn_pressed[PB_RIGHT])
                    {
                        if((*(datetime_t *)editable_setting->value).month < 12)
                            (*(datetime_t *)editable_setting->value).month++;
                        else
                            (*(datetime_t *)editable_setting->value).month = 0;
                    }
                    break;        
                    
                case 2: // day
                    u8g2_DrawHLine(&u8g2, 141, 73, 15);  // Underline the selected field
                    // u8g2_DrawBox(&u8g2, 108 , 57, 30, 8);   // Fill behind selected field

                    if (btn_pressed[PB_LEFT])
                    {
                        if ((*(datetime_t *)editable_setting->value).day > 0)
                            (*(datetime_t *)editable_setting->value).day--;
                        else
                            (*(datetime_t *)editable_setting->value).day = 31;    // wrap to 31
                    }
                    else if (btn_pressed[PB_RIGHT])
                    {
                        if((*(datetime_t *)editable_setting->value).day < 31)
                            (*(datetime_t *)editable_setting->value).day++;
                        else
                            (*(datetime_t *)editable_setting->value).day = 0;
                    }
                    break;                    
            }

            if (btn_pressed[PB_CONFIRM])
            {
                if (selected_field < 2)
                {
                    selected_field++;
                }
                else
                {
                    // Editing finished
                (*(datetime_t *)editable_setting->value) = cfg_datetime;
                editable_setting->store();
                page_ctrl.nv_settings.store_data();

                // Change back to main page
                cfg_state = CFG_SCREEN_MAIN;                    

                }
            }

            u8g2_SetDrawColor(&u8g2, 2);    // XOR mode
            draw_string(68, 70, "%04d/%02d/%02d", (*(datetime_t *)editable_setting->value).year, (*(datetime_t *)editable_setting->value).month, (*(datetime_t *)editable_setting->value).day); // Draw full date

            // Change font settings back to default mode
            u8g2_SetDrawColor(&u8g2, 1);
            u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);

            // Draw description text
            draw_string(5, 90, editable_setting->description);

            break;

        case CFG_SCREEN_EDIT_TIME:
            btn_retrigger = 1;
            // Label for page
            u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
            draw_string(5, 28, editable_setting->display_name);
    
            switch (selected_field)
            {
                case 0: // hours
                    u8g2_DrawHLine(&u8g2, 87, 73, 15);  // Underline the selected field

                    if (btn_pressed[PB_LEFT])
                    {
                        if ((*(datetime_t *)editable_setting->value).hour > 0)
                            (*(datetime_t *)editable_setting->value).hour--;
                        else
                            (*(datetime_t *)editable_setting->value).hour = 23;    // wrap to 23
                    }
                    else if(btn_pressed[PB_RIGHT])
                    {
                        if((*(datetime_t *)editable_setting->value).hour < 23)
                            (*(datetime_t *)editable_setting->value).hour++;
                        else
                            (*(datetime_t *)editable_setting->value).hour = 0;
                    }
                    break;


                case 1: // minutes
                    u8g2_DrawHLine(&u8g2, 114, 73, 15);  // Underline the selected field

                    if (btn_pressed[PB_LEFT])
                    {
                        if ((*(datetime_t *)editable_setting->value).min > 0)
                            (*(datetime_t *)editable_setting->value).min--;
                        else
                            (*(datetime_t *)editable_setting->value).min = 59;    
                    }
                    else if(btn_pressed[PB_RIGHT])
                    {
                        if((*(datetime_t *)editable_setting->value).min < 59)
                            (*(datetime_t *)editable_setting->value).min++;
                        else
                            (*(datetime_t *)editable_setting->value).min = 0;
                    }
                    break;        
                    
                case 2: // seconds
                    u8g2_DrawHLine(&u8g2, 141, 73, 15);  // Underline the selected field

                    if (btn_pressed[PB_LEFT])
                    {
                        if ((*(datetime_t *)editable_setting->value).sec > 0)
                            (*(datetime_t *)editable_setting->value).sec--;
                        else
                            (*(datetime_t *)editable_setting->value).sec = 59;    // wrap to 31
                    }
                    else if (btn_pressed[PB_RIGHT])
                    {
                        if((*(datetime_t *)editable_setting->value).sec < 59)
                            (*(datetime_t *)editable_setting->value).sec++;
                        else
                            (*(datetime_t *)editable_setting->value).sec = 0;
                    }
                    break;                    
            }

            if (btn_pressed[PB_CONFIRM])
            {
                if (selected_field < 2)
                {
                    selected_field++;
                }
                else
                {
                    // Editing finished
                    //(*(datetime_t *)editable_setting->value) = cfg_datetime;
                    editable_setting->store();
                    page_ctrl.nv_settings.store_data();

                    // Change back to main page
                    cfg_state = CFG_SCREEN_MAIN;                    

                }
            }

            u8g2_SetDrawColor(&u8g2, 2);    // XOR mode
            draw_string(86, 70, "%02d:%02d:%02d", (*(datetime_t *)editable_setting->value).hour, (*(datetime_t *)editable_setting->value).min, (*(datetime_t *)editable_setting->value).sec); 

            // Change font settings back to default mode
            u8g2_SetDrawColor(&u8g2, 1);
            u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);

            // Draw description text
            draw_string(5, 90, editable_setting->description);
            break;

        case CFG_SCREEN_EDIT_BOOL:
            // Label for page
            u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
            draw_string(5, 28, editable_setting->display_name);

            if ((*(uint8_t *)editable_setting->value) == 0)
                u8g2_DrawFrame(&u8g2, 48 , 76, 20, 16);    // Fill behind "No" text
            else
                u8g2_DrawFrame(&u8g2, 78 , 76, 30, 16);    // Fill behind "Yes" text

            // Inverted text for value itself
            u8g2_SetDrawColor(&u8g2, 2);    // XOR mode          

            // Yes / No text
            draw_string(50, 90, "No");
            draw_string(80, 90, "Yes");

            // Change font settings back to default mode
            u8g2_SetDrawColor(&u8g2, 1);
            u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);

            // Draw description text
            draw_string(5, 50, editable_setting->description);       
            
            // L/R button toggles value 
            if (btn_pressed[PB_LEFT] || btn_pressed[PB_RIGHT])
            {
                (*(uint8_t *)editable_setting->value) = !(*(uint8_t *)editable_setting->value);
            }

            if (btn_pressed[PB_CONFIRM])
            {
                // Do store action only if "Yes" is selected
                if (*((uint8_t *)editable_setting->value))
                {
                    editable_setting->store();
                    // Store values in NV flash
                    page_ctrl.nv_settings.store_data();                       

                }             

                // Change back to main page
                cfg_state = CFG_SCREEN_MAIN;                    
            }

            break;
    }




    u8g2_SendBuffer(&u8g2);
}


// List details like build date, log file name, etc
void page_controller::page_details_draw()
{
    // Tasks that happen once when the page first appears
    if (new_page)
    {
        new_page = 0;

    }    

    u8g2_ClearBuffer(&u8g2);
    draw_overlay_status();

    // Label for page
    u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
    draw_string(5, 28, "Miscellaneous Info:");

    u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);

    draw_string(15, 50, "Firmware built: " __DATE__ " " __TIME__);
    draw_string(15, 68, "Git Hash: %s", FW_GIT_HASH);
    draw_string(15, 86, "Log filename: %s", log_filename);
    draw_string(15, 104, "Average motor current: %.1f A", motor_amps_avg.get_value());
    draw_string(15, 122, "Average battery current: %.1f A", batt_amps_avg.get_value());

    u8g2_SendBuffer(&u8g2);
}


// Output previous crash details
void page_controller::page_debug_draw()
{
    uint8_t y, y_inc;
    // Tasks that happen once when the page first appears
    if (new_page)
    {
        new_page = 0;
    }    

    u8g2_ClearBuffer(&u8g2);
    draw_overlay_status();

    // Label for page
    u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
    draw_string(5, 28, "Debug Info:");

    u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);
    y = 44;
    y_inc = 16;

    draw_string(15, y, "Watchdog Reset: %s", (previous_crash.watchdog_trip && previous_crash.fault_caused_reset == 0)? "True" : "False");
    y += y_inc;
    draw_string(15, y, "Fault: %s", exception_str(previous_crash.reason));
    y += y_inc;
    if (previous_crash.core == 0 || previous_crash.core == 1)
        draw_string(15, y, "Core: %d", previous_crash.core);
    y += y_inc;
    draw_string(15, y, "Core 0 crash state: %s", core0_state_str(previous_crash.core0_state));
    y += y_inc;
    draw_string(15, y, "Core 1 comm. state: %s", core1_comm_state_str(previous_crash.core1_comm_state));
    y += y_inc;
    draw_string(15, y, "Core 1 log state  : %s", core1_log_state_str(previous_crash.core1_log_state));    

    u8g2_SendBuffer(&u8g2);
}


// Display execution time of various tasks
void page_controller::page_performance_draw()
{
    // Tasks that happen once when the page first appears
    if (new_page)
    {
        new_page = 0;
    }    

    u8g2_ClearBuffer(&u8g2);
    draw_overlay_status();

    // Label for page
    u8g2_SetFont(&u8g2, u8g2_font_t0_18_te);
    draw_string(5, 28, "Software Performance:");

    u8g2_SetFont(&u8g2, u8g2_font_helvR08_tf);

    draw_string(15, 50,  "             Min. (us)  Max. (us)");
    draw_string(15, 68,  "Page Update: %9d  %9d", pt_page_update.duration_min, pt_page_update.duration_max);
    draw_string(15, 86,  "  Page Draw: %9d  %9d", pt_page_draw.duration_min, pt_page_draw.duration_max);
    draw_string(15, 104, "  Log Write: %9d  %9d", pt_log_write.duration_min, pt_log_write.duration_max);
    //draw_string(15, 122, "");

    u8g2_SendBuffer(&u8g2);    
}


// Update speed bar value and store it
void speed_max_store(void)
{

}


// Handle backlight brightness update and store the value in nonvolatile storage
void backlight_bright_store(void)
{
    // Brightness will be set in page update, not needed here.
    //set_backlight(page_ctrl.nv_settings.data.disp_brightness);
}


// Handle load mode update and storage
void load_A_store(void)
{
    page_ctrl.load_mode[LOAD_A] = *((uint8_t *)config_table[CFG_LOAD_A].value);

    page_ctrl.nv_settings.data.load_modes &= 0xF0;    // Clear lower nibble
    page_ctrl.nv_settings.data.load_modes |= page_ctrl.load_mode[LOAD_A]; // store load A mode in lower nibble
}


// Handle load mode update and storage
void load_B_store(void)
{
    page_ctrl.load_mode[LOAD_B] = (*(uint8_t *)config_table[CFG_LOAD_B].value);

    page_ctrl.nv_settings.data.load_modes &= 0x0F;    // Clear upper nibble
    page_ctrl.nv_settings.data.load_modes |= page_ctrl.load_mode[LOAD_B] << 4; // store load B mode in upper nibble
}


// Handle backlight mode update and storage
void backlight_mode_store(void)
{
    page_ctrl.nv_settings.data.flags &= 0b11111001;   // Clear b2:b1
    page_ctrl.nv_settings.data.flags |= (*(uint8_t *)config_table[CFG_BACKLIGHT_MODE].value) << 1;    // Store mode in b2:b1
}


// Handle datetime update and storage
void datetime_store(void)
{

    set_rtc_time((*(datetime_t *)config_table[CFG_DATE].value));
}


// Handle day_start storage
void day_start_store(void)
{
    page_ctrl.nv_settings.data.day_start.hour = (*(datetime_t *)config_table[CFG_DAY_START].value).hour;
    page_ctrl.nv_settings.data.day_start.minute = (*(datetime_t *)config_table[CFG_DAY_START].value).min;
}


// Handle day_start storage
void night_start_store(void)
{
    page_ctrl.nv_settings.data.night_start.hour = (*(datetime_t *)config_table[CFG_NIGHT_START].value).hour;
    page_ctrl.nv_settings.data.night_start.minute = (*(datetime_t *)config_table[CFG_NIGHT_START].value).min;
}


// Reset config to defaults
void cfg_reset(void)
{
    // Set each config item to the minimum value
    for (uint8_t cfg_n = 0; cfg_n < CFG_DISP_RESET_SETTINGS; cfg_n++)
    {
        // u8g2_ClearBuffer(&page_ctrl.u8g2);
        // page_ctrl.draw_string(5, 40, "resetting config %d");
        // u8g2_SendBuffer(&page_ctrl.u8g2);

        // Reset and store config types except date/time related
        if (config_table[cfg_n].cfg_type != CFG_DATE_EDIT && config_table[cfg_n].cfg_type != CFG_TIME_EDIT)
        {
            *((uint8_t *)config_table[cfg_n].value) = config_table[cfg_n].min_val;
            config_table[cfg_n].store();
        }
    }

    //rtc_get_datetime(&cfg_datetime);

    // Clear RTC SRAM key so it looks uninitialized 
    uint8_t sram_key = 0;
    set_rtc_sram(RTC_SRAM_KEY, &sram_key, 1);

    // Set times to sensible default
    cfg_datetime.year = BUILD_YEAR;
    cfg_datetime.month = BUILD_MONTH;
    cfg_datetime.day = BUILD_DAY;
    cfg_datetime.hour = 0;
    (*(datetime_t *)config_table[CFG_DAY_START].value).hour = 9;
    (*(datetime_t *)config_table[CFG_DAY_START].value).min = 0;
    (*(datetime_t *)config_table[CFG_NIGHT_START].value).hour = 17;
    (*(datetime_t *)config_table[CFG_NIGHT_START].value).min = 0;
    day_start_store();
    night_start_store();


    rtc_set_datetime(&cfg_datetime);
    rtc_time_valid = 0;

}