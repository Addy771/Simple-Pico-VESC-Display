#include <u8g2.h>
#include <mui_u8g2.h>
#include <mui.h>
#include "pico/stdlib.h"
#include "hw_def.h"
#include "pico/sync.h"
#include "nv_flash.hpp"
#include "log.hpp"
#include <cstdarg>
#include <cstring>
#include <cstdio>
#include <math.h>

#ifndef PAGE_CTRL_H
#define PAGE_CTRL_H

#define PAGE_COUNT 6
#define BUTTON_COUNT 3  // left, right buttons and center as confirm
#define EXT_LOAD_COUNT 2    // channel A, B

#define BUTTON_LOCK_TIME_MS 50  // After a button is pressed, it won't be checked again until this much time has passed. 

#define U8LOG_WIDTH 42
#define U8LOG_HEIGHT 11
#define STATUS_HEIGHT 12

typedef void (*page_draw_fn)();
extern float raw_speed_kph;
extern uint8_t motor_poles;
extern float gear_ratio;
extern float wheel_diameter;
extern float watt_min;
extern float watt_max;
extern uint8_t config_received;
class perf_tracker;
extern volatile perf_tracker pt_page_update;
extern volatile perf_tracker pt_page_draw;
extern volatile perf_tracker pt_log_write;
extern critical_section_t log_buffer_cs;


// Miscellaneous config data and calculated values that don't get logged
typedef struct
{
    float gear_ratio;
    float wheel_diameter;
    uint8_t motor_poles;
    uint8_t config_received;
} misc_data_t;

extern misc_data_t misc_data;


#define ESC_POLL_STATES(X)      \
    X(STATE_STANDBY)            \
    X(STATE_ESC_RQ)             \
    X(STATE_ESC_WAIT)           \
    X(STATE_ESC_DONE)           \
    X(STATE_CREATE_LOG)         \
    X(STATE_DO_LOGGING)         \
    X(STATE_SCAN_CAN)           \
    X(STATE_REQUEST_CFG_INIT)   \
    X(STATE_REQUEST_CFG_SEND)   \
    X(STATE_REQUEST_CFG_WAIT)

#define ENUM_STATE(name) name,

// State machine to track requesting from multiple ESCs
typedef enum
{
    ESC_POLL_STATES(ENUM_STATE)
} esc_poll_state_t;


// Translate ESC polling states into a string label
static inline const char* esc_state_str(esc_poll_state_t state)
{
    switch (state)
    {
        #define ESC_STATE_CASE(name) case name:     return #name;

        ESC_POLL_STATES(ESC_STATE_CASE)

        default:                    return "Unknown";
    }
}


// ESC polling control data
typedef struct
{
    absolute_time_t timeout;  
    uint32_t esc_dc;  
    esc_poll_state_t state;
    uint8_t esc_selected;
    uint8_t esc_count;
    uint32_t debug_cnt;
} esc_ctrl_t;

extern esc_ctrl_t esc_ctrl;


typedef enum
{
    PB_LEFT = 0,
    PB_RIGHT = 1,
    PB_CONFIRM = 2
} btn_map;

typedef enum
{
    LOAD_A,
    LOAD_B
} ext_load_map;


template<typename TYPE>
class moving_avg
{
    private:
        TYPE data_val;
        float new_ratio;
        float prev_ratio;

    public:
        moving_avg() : data_val(), prev_ratio(0.5), new_ratio(0.5) {}

        // ratio = 1 - e^(-tS/T)
        // tS = update period
        // T = time constant
        void set_ratio(float ratio)
        {
            new_ratio = ratio;
            prev_ratio = 1 - ratio;
        }

        void update(TYPE new_val)
        {
            data_val = new_ratio * new_val + prev_ratio * data_val;
        }

        TYPE get_value(void) const
        {
            return data_val;
        }

};


typedef enum
{
    LEFT_TO_RIGHT,
    RIGHT_TO_LEFT,
    BOTTOM_TO_TOP,
    TOP_TO_BOTTOM
} bar_orientation;


#define BAR_UNITS_BUF 10

class bar_graph
{
    private:
        u8g2_t *u8g2;  
        uint x;
        uint y;
        uint width;
        uint height;
        int min_val;
        int max_val;
        uint8_t orientation;
        char unit_str[BAR_UNITS_BUF];
        u8g2_t *value_font;

    public:       
        bar_graph(u8g2_t *u8, uint origin_x, uint origin_y, uint bar_width, uint bar_height, int min_value, int max_value, bar_orientation bar_type) : 
        u8g2(u8), 
        x(origin_x), 
        y(origin_y), 
        width(bar_width), 
        height(bar_height), 
        min_val(min_value), 
        max_val(max_value), 
        orientation(bar_type),
        value_font(NULL) 
        {}

        void draw(int bar_value)
        {
            int filled_px = std::min((height - 4) * bar_value / (max_val - min_val), height - 4);
            uint bar_center_x;
            uint bar_center_y;
            char text_buf[BAR_UNITS_BUF+10];

            if (value_font != NULL)
                u8g2_SetFont(u8g2, (uint8_t *)value_font);
            u8g2_SetFontMode(u8g2, 1);      // Transparent mode

            // Draw outline using a frame
            // Draw filled portion using a solid box
            // Bar origins are the lower left corners
            switch (orientation)
            {
                case LEFT_TO_RIGHT:
                    u8g2_DrawFrame(u8g2, x, y-width, height, width);
                    u8g2_DrawBox(u8g2, x+2, y+2-width, filled_px, width-4);
                    if (value_font != NULL)
                    {
                        u8g2_SetDrawColor(u8g2, 2);     // XOR mode
                        bar_center_x = x + height/2;
                        bar_center_y = y - width/2;
                        snprintf(text_buf, sizeof(text_buf), "%d", bar_value);

                        u8g2_DrawStr(u8g2, bar_center_x-u8g2_GetStrWidth(u8g2, text_buf)/2, bar_center_y+u8g2_GetAscent(u8g2)/2, text_buf);
                    }     
                    break;

                case RIGHT_TO_LEFT:
                    u8g2_DrawFrame(u8g2, x, y-width, height, width);
                    u8g2_DrawBox(u8g2, x+2+(height-4-filled_px), y+2-width, filled_px, width-4);

                    if (value_font != NULL)
                    {
                        u8g2_SetDrawColor(u8g2, 2);     // XOR mode
                        bar_center_x = x + height/2;
                        bar_center_y = y - width/2;
                        snprintf(text_buf, sizeof(text_buf), "%d", bar_value);

                        u8g2_DrawStr(u8g2, bar_center_x-u8g2_GetStrWidth(u8g2, text_buf)/2, bar_center_y+u8g2_GetAscent(u8g2)/2, text_buf);
                    }                    
                    break;   
                    
                case BOTTOM_TO_TOP:
                    u8g2_DrawFrame(u8g2, x, y-height, width, height);
                    u8g2_DrawBox(u8g2, x+2, y-2-filled_px, width-4, filled_px);

                    if (value_font != NULL)
                    {
                        u8g2_SetDrawColor(u8g2, 2);     // XOR mode
                        bar_center_x = x + width/2;
                        bar_center_y = y - height/2;
                        snprintf(text_buf, sizeof(text_buf), "%d", bar_value);

                        u8g2_DrawStr(u8g2, bar_center_x-u8g2_GetStrWidth(u8g2, text_buf)/2, bar_center_y+u8g2_GetAscent(u8g2)/2, text_buf);
                    }
                    break;                

                case TOP_TO_BOTTOM:
                    u8g2_DrawFrame(u8g2, x, y-height, width, height);
                    u8g2_DrawBox(u8g2, x+2, y-height+2, width-4, filled_px);

                    if (value_font != NULL)
                    {
                        u8g2_SetDrawColor(u8g2, 2);     // XOR mode
                        bar_center_x = x + width/2;
                        bar_center_y = y - height/2;

                        snprintf(text_buf, sizeof(text_buf), "%d", bar_value);
                        u8g2_DrawStr(u8g2, bar_center_x-u8g2_GetStrWidth(u8g2, text_buf)/2, bar_center_y+u8g2_GetAscent(u8g2)/2, text_buf);
                    }                    
                    break;                        
            }

            u8g2_SetDrawColor(u8g2, 1);     // Normal mode
            u8g2_SetFontMode(u8g2, 0);      // Solid mode
        }


        // Set the string to use for the unit display
        // The font must be a transparent type (name ends in _tx)        
        void set_font(const uint8_t *u8_font)
        {
            value_font = (u8g2_t *) u8_font;
        }
};


typedef struct page_node_t
{
    page_draw_fn draw_fn;
    struct page_node_t *next;
    struct page_node_t *prev;

} page_node_t;

void page_node_connect(page_node_t *node, page_node_t *next, page_node_t *prev);


class page_controller
{
    private:
        mutex_t log_mutex;

    public:
        u8g2_t u8g2;
        u8log_t u8log;
        mui_t mui;         
        uint8_t page_idx;
        page_draw_fn page_fn[PAGE_COUNT];
        page_node_t *current_page;
        absolute_time_t btn_lockouts[BUTTON_COUNT];
        uint8_t btn_state[BUTTON_COUNT];
        uint8_t btn_gpio[BUTTON_COUNT];
        uint8_t btn_pressed[BUTTON_COUNT];
        uint8_t btn_held[BUTTON_COUNT];
        uint8_t load_mode[EXT_LOAD_COUNT];
        uint8_t load_gpio[EXT_LOAD_COUNT];
        uint8_t u8log_buf[U8LOG_WIDTH*U8LOG_HEIGHT];
        mutex_t float_mutex;
        nv_flash_storage nv_settings;
        log_data_t esc_data;    //////// OLD log data structure, to be removed
        moving_avg<float> v_in_smoothed;
        moving_avg<float> speed_smoothed;
        float wh_used;
        float session_distance;
        uint8_t skip_frames;
        uint8_t new_page;
        uint8_t btn_retrigger;


        page_controller(void);
        void update(void);
        void draw_page(void);
        void draw_string(uint16_t x_coord, uint16_t y_coord, const char* format, ...);
        void draw_string_lines(uint16_t x_coord, uint16_t y_coord, const char* full_string);        
        void draw_SD_icon(uint16_t x_coord, uint16_t y_coord);
        void draw_ESC_icon(uint16_t x_coord, uint16_t y_coord);
        void draw_bug_icon(uint16_t x_coord, uint16_t y_coord);
        void draw_overlay_status(void);
        void draw_speed_bar(uint8_t x, uint8_t y, float speed);
        void update_load_outputs(void);
        void log_write_string(char *log_str);

        // page functions
        void page_single_main_draw(void);
        void page_multi_main_draw(void);
        void page_log_draw(void);
        void page_cfg_draw(void);
        void page_details_draw(void);
        void page_debug_draw(void);
        void page_performance_draw(void);
};


// Stopwatch class to time execution of code sections
class perf_tracker
{
    private:
        absolute_time_t time_start;

    public:
        uint32_t duration_min;
        uint32_t duration_max;

        perf_tracker(void)
        {
            duration_min = UINT32_MAX;
            duration_max = 0;
        }


        void start(void)
        {
            time_start = get_absolute_time();
        }


        void stop(void)
        {
            absolute_time_t time_stop = get_absolute_time();
            uint32_t duration = time_stop - time_start;

            if (duration < duration_min)
                duration_min = duration;

            if (duration > duration_max)
                duration_max = duration;
        }
};


void format_with_si(float value, char *out_buf, size_t buf_len, const char *unit);
float calc_speed_kph(float erpm);

// Config update functions
void speed_max_store(void);
void backlight_bright_store(void);
void load_A_store(void);
void load_B_store(void);
void backlight_mode_store(void);
void datetime_store(void);
void day_start_store(void);
void night_start_store(void);
void cfg_reset(void);

#endif