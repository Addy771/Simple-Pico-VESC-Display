#include <stdlib.h>
#include <stdio.h>
#include <stddef.h>
#include <time.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/sync.h"
#include "pico/cyw43_arch.h"
#include "pico/rand.h"
#include "pico/stdlib.h"
#include "pico/util/datetime.h"
#include "pico/time.h"

#include "hardware/i2c.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/adc.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/uart.h"
#include "hardware/spi.h"
#include "hardware/rtc.h"
#include "hardware/irq.h"
#include "hardware/watchdog.h"
#include "hardware/exception.h"

#include "nv_flash.hpp"
#include "log.hpp"

#include "datatypes.h"
#include "packet.h"
#include "buffer.h"
#include "crc.h"

#include "util_enum.h"
#include <string.h>
#include "sd_card.h"
#include "ff.h"
#include "f_util.h"
#include "hw_config.h"
#include "rtc.h"
#include "circular_buf.hpp"

extern "C" 
{
#include "hw_def.h"
#include "can2040/src/can2040.h"
#include "crash.h"
}

#include <u8g2.h>
#include "u8x8_interface.hpp"
#include "spi_tx_9bit.pio.h"

#include "page_ctrl.hpp"

// Comment out debug when not using
#define DEBUG

#define DISPLAY_RESET_BUTTON_TIME 2
#define ODOMETER_UPDATE_INTERVAL_MS 100 // time between odometer updates


// function prototypes
void core1_entry();
static void can2040_cb(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg);
void process_data(uint8_t *data, size_t len);

typedef struct
{
    uint8_t msg[6];
    uint8_t length;
    uint8_t id;         
} comm_msg;

static struct can2040 cbus;
volatile circular_buf<can2040_msg, 50> can_rx_buf;
circular_buf<can2040_msg, 10> can_tx_buf;
circular_buf<comm_msg, 10> comm_request_buf;
circular_buf<log_data_combined_t, 16> log_data_buf;
uint8_t vesc_can_ids[VESC_CAN_ID_MAX];
uint8_t vesc_id_count = 0;
uint8_t display_can_id = 0;
uint8_t awaiting_response = 0;

uint32_t real_baudrate = 0;
uint8_t response_code = 0;
volatile uint8_t vesc_connected = 0;

uint8_t get_values_response[100];

float adc_v1, adc_v2;
float b_cur_avg = 0;
float b_volts_avg = 0;
float m_erpm_avg = 0;
float prev_kph_for_odometer = 0;
float fps = 0;
float average_speed = 0;
float distance_travelled = 0;
float prev_kph = 0;
int64_t time_us = 0;
uint8_t b_soc = 0;


absolute_time_t current_time_ms = get_absolute_time();
absolute_time_t bootloader_timer_ms = current_time_ms;
absolute_time_t next_frame_time = current_time_ms;
absolute_time_t left_button_timer = current_time_ms;
absolute_time_t next_fps_count = current_time_ms;
absolute_time_t last_odometer_count = current_time_ms;
absolute_time_t prev_time_sample = current_time_ms;
absolute_time_t buff_write_time;
volatile absolute_time_t core1_last_loop = current_time_ms;

page_controller page_ctrl;
log_data_t *data_pt;
mutex_t *float_mutex;
log_data_combined_t log_write_data;
repeating_timer_t comm_timer;


// Core 0
int main()
{
    critical_section_init(&log_buffer_cs);

    // Check if reset was caused by watchdog or fault
    if (watchdog_caused_reboot())
        crash_info.watchdog_trip = 1;
    else
        crash_info.watchdog_trip = 0;

    if (crash_info.magic == 0xDEADBEEF && (crash_info.reason != 0 || crash_info.watchdog_trip))
    {
        // Copy the previous crash data to a different location so it doesn't get overwritten
        //previous_crash = crash_info;
        memcpy(&previous_crash, (const void *)&crash_info, sizeof(crash_info));
    }
    else
    {
        // Normal boot, initialize crash data
        // crash_info struct doesn't get zeroed, magic number proves it's not random values
        crash_info.magic = 0xDEADBEEF;
        crash_info.reason = 0;
        crash_info.watchdog_trip = 0;
        crash_info.fault_caused_reset = 0;
        crash_info.core0_state = C0_ENTRY;
        crash_info.core1_state = C1_OFF;

        previous_crash = {};    // clear previous_crash
    }

    // Register exception handlers for core 0
    exception_set_exclusive_handler(HARDFAULT_EXCEPTION, hardfault_handler);
    exception_set_exclusive_handler(NMI_EXCEPTION, nmi_handler);

    stdio_init_all();
    time_init();  
    cyw43_arch_init();  

    initialize_gpio();
    init_external_rtc();

    get_rand_32();  // First call of this takes ~1ms to generate the seed

    watchdog_enable(WATCHDOG_TIMEOUT_MS, 1);    // 1 = pause on debug

    // U8G2 init
    //set_backlight(120);
    u8g2_Setup_st75256_jlx256128_f(&page_ctrl.u8g2, U8G2_R0, U8G2_BYTE_FN, u8x8_gpio_and_delay_pico);
    u8g2_InitDisplay(&page_ctrl.u8g2);    // Init sequence, ends with display in sleep mode
    u8g2_SetContrast(&page_ctrl.u8g2, 170); 

    // COG-F206 init sequence

    // EXT=0, Sleep out, EXT=1, autoread disable
    u8g2_SendF(&page_ctrl.u8g2, "ccccd", 0x30, 0x94, 0x31, 0xd7, 0x9f);

    // Analog set, OSC freq. adjust, 6kHz, bias=1/12, grey level
    u8g2_SendF(&page_ctrl.u8g2, "cdddc", 0x32, 0x00, 0x01, 0x02, 0x20);
    u8g2_SendF(&page_ctrl.u8g2, "ccddd", 0x31, 0xf2, 0x1e, 0x28, 0x32);

    u8g2_SendF(&page_ctrl.u8g2, "ddddd", 0x01, 0x03, 0x05, 0x07, 0x09);
    u8g2_SendF(&page_ctrl.u8g2, "ddddd", 0x0b, 0x0d, 0x10, 0x11, 0x13);
    u8g2_SendF(&page_ctrl.u8g2, "dddddd", 0x15, 0x17, 0x19, 0x1b, 0x1d, 0x1f);

    // EXT=0, Page addr, column addr
    u8g2_SendF(&page_ctrl.u8g2, "ccddcdd", 0x30, 0x75, 0x00, 0x14, 0x15, 0x00, 0xff);

    // Duty=128, Nline=off
    u8g2_SendF(&page_ctrl.u8g2, "cddd", 0xca, 0x00, 0x7f, 0x20);

    // Monochrome mode
    u8g2_SendF(&page_ctrl.u8g2, "cd", 0xf0, 0x10);

    // EV control, VOP = 15.0V
    u8g2_SendF(&page_ctrl.u8g2, "cdd", 0x81, 0x06, 0x05);
    
    // Power, VB, VF, VR on
    u8g2_SendF(&page_ctrl.u8g2, "cd", 0x20, 0x0b);

    sleep_us(100);
    u8g2_SetPowerSave(&page_ctrl.u8g2, 0);        


    u8g2_ClearBuffer(&page_ctrl.u8g2);
    u8g2_ClearDisplay(&page_ctrl.u8g2);
    //u8g2_SetFont(&page_ctrl.u8g2, u8g2_font_t0_11_te);
    u8g2_SetFont(&page_ctrl.u8g2, u8g2_font_10x20_tf);
    u8g2_SetDrawColor(&page_ctrl.u8g2, 1);  

  
    DBG_PRINT("Core 0 init complete.\n");

    // Set up some pointers that core1 needs to access
    data_pt = &page_ctrl.esc_data; 
    float_mutex = &page_ctrl.float_mutex;
    multicore_launch_core1(core1_entry);

    datetime_t sram_time;
    datetime_t current_time;
    uint32_t time_past_s;
    uint16_t time_diff_day;
    uint8_t time_diff_hour;
    uint8_t time_diff_min;

    #define SECONDS_IN_MIN  60
    #define SECONDS_IN_HOUR 3600
    #define SECONDS_IN_DAY  86400    


    // Get time that had been stored in RTC SRAM
    if (rtc_connected)
    {
        get_rtc_sram(offsetof(rtc_sram_map_t, LAST_TIME_SEEN), (uint8_t *)&sram_time, sizeof(sram_time));
        rtc_get_datetime(&current_time);

        // Compute the time difference
        time_past_s = datetime_to_sec(&current_time) - datetime_to_sec(&sram_time);
        time_diff_day = time_past_s / SECONDS_IN_DAY;
        time_past_s = time_past_s % SECONDS_IN_DAY;

        time_diff_hour = time_past_s / SECONDS_IN_HOUR;
        time_past_s = time_past_s % SECONDS_IN_HOUR;

        time_diff_min = time_past_s / SECONDS_IN_MIN;

        DBG_PRINT(
            "System was last running on:\n %4d/%02d/%02d, at %02d:%02d:%02d\n (%d days, %d hours and %d minutes ago)\n", \
            sram_time.year, sram_time.month, sram_time.day, \
            sram_time.hour, sram_time.min, sram_time.sec, \
            time_diff_day, time_diff_hour, time_diff_min                    
        );
    }


    crash_info.core0_state = C0_INIT_DONE;

    next_frame_time = get_absolute_time();
    while(1)
    {
        // Only update watchdog if core1 is not stalled
        if (time_us_64() - core1_last_loop < (WATCHDOG_TIMEOUT_MS) * 1000)
            watchdog_update();

        crash_info.core0_state = C0_WAIT_FOR_FRAME;
        sleep_until(next_frame_time);
        next_frame_time = delayed_by_ms(next_frame_time, 1000 / 20);

        crash_info.core0_state = C0_PAGE_UPDATE;
        pt_page_update.start();
        page_ctrl.update();
        pt_page_update.stop();

        crash_info.core0_state = C0_PAGE_DRAW;
        pt_page_draw.start();
        page_ctrl.draw_page();
        pt_page_draw.stop();

        // Use idle time between frames to store current time to RTC SRAM
        rtc_get_datetime(&sram_time);
        set_rtc_sram_nonblocking(offsetof(rtc_sram_map_t, LAST_TIME_SEEN), (const uint8_t *)&sram_time, sizeof(sram_time));
    }
   





    //     // If left button has been pressed for DISPLAY_RESET_BUTTON_TIME
    //     // TODO: fix this to use correct timer
    //     // if(absolute_time_diff_us(bootloader_timer_ms,get_absolute_time()) > DISPLAY_RESET_BUTTON_TIME * 1E06)
    //     // {
    //     //     // Reset display
    //     //     left_button_timer = get_absolute_time();
    //     //     display.oled_init();
    //     // }
        




    

    
    //     // Start display stuff
    //     display.fill(0);

    //     mutex_enter_blocking(&float_mutex);

    //     // Update rolling averages
    //     b_cur_avg = (1 - ROLLING_AVG_RATIO) * b_cur_avg + ROLLING_AVG_RATIO * data_pt.current_in;
    //     b_volts_avg = (1 - ROLLING_AVG_RATIO) * b_volts_avg + ROLLING_AVG_RATIO * data_pt.v_in;

    //     // for now hardcode 13S battery Full =54.6V empty = 39V (3.0/cell) (delta V = 15.6)
    //     b_soc = MIN(((b_volts_avg - 39.0) * 100 / 15.6), 100); // Get scale from min to max batt V

    //     // #ifdef DEBUG

    //     // // Set to Debug state
    //     // display_state = DebugState;

    //     // //DEBUG: use buttons to change speed
    //     // if(pb_left_state == 0)
    //     //     data_pt.rpm -= 600.0;   
    //     // if(pb_right_state == 0)
    //     //     data_pt.rpm += 600.0;
    //     // #else
    //     // m_erpm_avg = (1 - ROLLING_AVG_RATIO) * m_erpm_avg + ROLLING_AVG_RATIO * abs(data_pt.rpm);
    //     // #endif




    //     case DebugState:
    //         {// Do debug stuff

    //         // do debug data here instead of getting from vesc
    //         data_pt.speed_kph = float(data_pt.rpm/23.0 * 660/1000000 * 3.1415 * 60);
    //         // average speed * time travelled * (kph * us to km conversion)
    //         average_speed = (prev_kph + data_pt.speed_kph)/2;
    //         time_us = absolute_time_diff_us(prev_time_sample,get_absolute_time());
    //         distance_travelled = (double)(average_speed * time_us/(3600)); // distance travelled as mm
    //         data_pt.odometer = (double)(data_pt.odometer +  distance_travelled/1000000.0); // convert distance_travelled to km and add to odo
    //         // double check proper math is done and not truncated due to data types

    //         prev_kph = data_pt.speed_kph;
    //         prev_time_sample = get_absolute_time();
    /*
            display.set_cursor(0,0);
            char debug_string[200];
            sprintf(debug_string,"odometer:%f\n\
            kph:%f\n\
            erpm:%f\n\
            prev_kph:%f\n\
            average_speed:%f\n\
            time_us:%d\n\
            distance_trv:%f\n\
            ",data_pt.odometer,data_pt.speed_kph,data_pt.rpm,prev_kph,average_speed,time_us,distance_travelled);
            display.print(debug_string);
    */
    //     default:
    //         break;}
    //     }

        
        

    //     mutex_exit(&float_mutex);
    //     display.render();
    // }
}


void uart0_write(uint8_t * src, size_t len)
{
    uart_write_blocking(uart0, src, len);
    //DBG_PRINT("UART0 write, size: %d\n", len);
}


uint8_t receive_packet_uart(PACKET_STATE_t *rx_packet)
{
    uint bytes_read = 0;

    // Wait up to 20ms for the initial response
    if (uart_is_readable_within_us(uart0, 10000))
    {
        // Read each byte of the response until there is no more data sent for 30 bits worth of time
        while(uart_is_readable_within_us(uart0, (1e6*30)/UART_BAUDRATE))
        {
            packet_process_byte(uart_getc(uart0), rx_packet);
            bytes_read++;
        }
    }

    //DBG_PRINT("receive_packet_uart: %d bytes read\n", bytes_read);

    if (bytes_read > 0)
        return 1;
    else
        return 0;
}


void receive_packet_can(can2040_msg *rx_msg, uint8_t can_command_id)
{
    static uint8_t rx_buffer[PACKET_MAX_PL_LEN];
    uint16_t buffer_len;
    uint8_t vesc_id, first_empty_id, tmp_id, usable_id;

    switch (can_command_id)
    {
        case CAN_PACKET_FILL_RX_BUFFER:
            // Only process this packet if it was sent to the display specifically
            if ((rx_msg->id & 0xFF) == display_can_id)
            {
                //DBG_PRINT("Filling RX buffer at offset 0x%02X\n", rx_msg->data[0]);
                // Copy the 7 data bytes into the rx buffer
                for (uint buf_offset = 0; buf_offset < 7; buf_offset++)
                {
                    rx_buffer[rx_msg->data[0] + buf_offset] = rx_msg->data[1+buf_offset];
                }
            }
            break;

        case CAN_PACKET_PROCESS_RX_BUFFER:
            // Only process this packet if it was sent to the display specifically
            if ((rx_msg->id & 0xFF) == display_can_id)
            {        
                buffer_len = (rx_msg->data[2] << 8) | rx_msg->data[3];
                //DBG_PRINT("Processing RX buf of length %d\n", buffer_len);
                process_data(rx_buffer, buffer_len);
                awaiting_response = 0;
            }
            break;


        case CAN_PACKET_PROCESS_SHORT_BUFFER:
            // Only process this packet if it was sent to the display specifically
            if ((rx_msg->id & 0xFF) == display_can_id)
            {
                buffer_len = rx_msg->dlc - 2;
                memcpy(rx_buffer, rx_msg+2, buffer_len);
                process_data(rx_buffer, buffer_len);
                awaiting_response = 0;
            }
            break;

        //A VESC device replied to a CAN_PACKET_PING
        case CAN_PACKET_PONG:
            awaiting_response = 0;
            vesc_id = rx_msg->data[0];
            //DBG_PRINT("Ping reply from ADDR: 0x%02X, HW_TYPE: %d\n", vesc_id, rx_msg->data[1]);

            // If VESC device is using the same address as the display, change the display ID
            if (vesc_id == display_can_id)
            {
                tmp_id = display_can_id++;  // Start with the next ID

                // Iterate until a usable ID is found or we've wrapped around the whole address space
                while (tmp_id != display_can_id)
                {
                    usable_id = 1;
                    // Check if the ID is valid and not in use already
                    for (uint8_t idn = 0; idn < VESC_CAN_ID_MAX; idn++)
                    {
                        // Don't use broadcast address or 0
                        if (tmp_id == 0 || tmp_id == 255)
                            usable_id = 0;

                        // Don't use a known ID or the one that was currently sent
                        if (tmp_id == vesc_can_ids[idn] || tmp_id == vesc_id)
                            usable_id = 0;
                    }

                    // Select ID and stop searching if it's valid
                    if (usable_id)
                    {
                        display_can_id = tmp_id;
                        break;
                    }
                    else
                    {
                        tmp_id++;
                    }
                }

            }
            
            // Only process pong packets from ESCs
            if (rx_msg->data[1] == HW_TYPE_VESC)
            {
                first_empty_id = 0xFF;
                for (uint8_t idn = 0; idn < VESC_CAN_ID_MAX; idn++)
                {
                    if (vesc_can_ids[idn] == 0 && first_empty_id == 0xFF)
                    {
                        first_empty_id = idn;
                    }
                    // If the ID is in the list already, abort
                    if (vesc_can_ids[idn] == vesc_id)
                        return;
                }
                if (first_empty_id != 0xFF)
                {
                    vesc_can_ids[first_empty_id] = vesc_id;
                    vesc_id_count++;
                    DBG_PRINT("VESC ID 0x%02X added.\n", vesc_id);
                }
            }
            break;


        // case CAN_PACKET_NOTIFY_BOOT:
        //     // Add this VESC's ID if it's not known already
        //     vesc_id = rx_msg->id & 0xFF;
        //     first_empty_id = 0xFF;
        //     for (uint8_t idn = 0; idn < VESC_CAN_ID_MAX; idn++)
        //     {
        //         if (vesc_can_ids[idn] == 0 && first_empty_id == 0xFF)
        //         {
        //             first_empty_id = idn;
        //         }
        //         // If the ID is in the list already, abort
        //         if (vesc_can_ids[idn] == vesc_id)
        //             return;
        //     }
        //     if (first_empty_id != 0xFF)
        //     {
        //         vesc_can_ids[first_empty_id] = vesc_id;
        //         vesc_id_count++;
        //         DBG_PRINT("VESC ID 0x%02X added.\n", vesc_id);
        //     }

        //     break;

        default:
            //DBG_PRINT("Unhandled packet type.\n");
            break;
    }

}


static void PIOx_IRQHandler(void)
{
    can2040_pio_irq_handler(&cbus);
}


// Add the polling requests for a single ESC to the request queue
void generate_requests(uint8_t id)
{
    comm_msg request_msg;
    memset(request_msg.msg, 0, 6); 
    request_msg.id = id;

    // Main data polling
    request_msg.msg[0] = COMM_GET_VALUES;
    request_msg.length = 1;
    comm_request_buf.push(request_msg);

    // Throttle + regen input values
    request_msg.msg[0] = COMM_GET_DECODED_ADC;
    request_msg.length = 1;
    comm_request_buf.push(request_msg);

    // Battery level
    // as this is the last request, when it's received we move on to the next ESC or data processing
    int32_t idx = 1;
    request_msg.msg[0] = COMM_GET_VALUES_SETUP_SELECTIVE;
        // battery_level (1 << 8)
    buffer_append_uint32(request_msg.msg, (1 << 8), &idx);
    request_msg.length = 5;
    comm_request_buf.push(request_msg);    
}


// Calculate values that belong to the system as a whole rather than an individual ESC
void calc_common_values(void)
{
    uint8_t escs_active = 0;
    float speed_sum_m_per_s = 0.0f;
    uint8_t pole_pairs;
    float circumference;
    float mech_rpm;
    float mech_rps;
    float speed_m_per_s;
    
    mutex_enter_blocking(float_mutex);

    log_data[log_ctrl.write_selection].common.p_in_total = 0.0f;

    for (uint8_t esc_n = 0; esc_n < esc_ctrl.esc_count; esc_n++)
    {
        // Make sure current ESC was not flagged as disconnected
        if ((esc_ctrl.esc_dc & (1 << (esc_n + 1))) == 0)
        {
            escs_active++;

            // Sum input power of each ESC  
            log_data[log_ctrl.write_selection].common.p_in_total += log_data[log_ctrl.write_selection].esc[esc_n].p_in; 

            // Calculate and sum speed in meters per second
            pole_pairs = log_data[log_ctrl.write_selection].config[esc_n].motor_poles / 2;
            circumference = log_data[log_ctrl.write_selection].config[esc_n].wheel_diameter * M_PI;
            mech_rpm = static_cast<float>(log_data[log_ctrl.write_selection].esc[esc_n].rpm) / pole_pairs;
            mech_rps = mech_rpm / 60.0f;
            speed_sum_m_per_s += mech_rps * circumference;
        }
        else
        {
            // Current ESC didn't respond, clear its data
            log_data[log_ctrl.write_selection].esc[esc_n] = {0};
        }
    }

    if (escs_active != 0)
    {
        speed_sum_m_per_s /= escs_active;

        if (page_ctrl.nv_settings.get_flag(USE_MPH))
            log_data[log_ctrl.write_selection].common.speed_avg = speed_sum_m_per_s * 2.23694f;   // speed_m_per_s * (3600 seconds / 1609.34m)
        else
            log_data[log_ctrl.write_selection].common.speed_avg = speed_sum_m_per_s * 3.6f;       // speed_m_per_s * (3600 seconds / 1000m)
    }
    else
    {
        log_data[log_ctrl.write_selection].common.speed_avg = 0.0f;
    }
    mutex_exit(float_mutex);  

    log_data[log_ctrl.write_selection].common.time_ms = get_absolute_time() / 1000;
}



// UART related
PACKET_STATE_t vesc_comm;
uint8_t send_payload[50];

// CAN related
can2040_msg cur_msg;
uint8_t cmd_id;
uint8_t temp_id;
//page_ctrl.nv_settings.data.flags |= COMM_USE_CAN;    ///// debug override
absolute_time_t msg_send_time;
absolute_time_t sd_last_attempt;
absolute_time_t next_sample;  
absolute_time_t comm_retry; 
absolute_time_t next_ping_time; 
FRESULT result;
char time_str[25];
datetime_t current_time;
comm_msg request_msg;
uint8_t can_ping_addr;
uint8_t can_scan_active = 0;

// Communication interrupt
// Handles generating CAN/UART packets and processing received data
bool comm_callback(repeating_timer_t *rt)
{

}


// Second core thread. 
// Initializes communication interrupt 
// Handles SD card logging
void core1_entry()
{
    page_ctrl.nv_settings.alt_core_init();     // Allows core 0 to stop this core while doing flash operations

    // Register exception handlers for core 1
    exception_set_exclusive_handler(HARDFAULT_EXCEPTION, hardfault_handler);
    exception_set_exclusive_handler(NMI_EXCEPTION, nmi_handler);    

    DBG_PRINT("Core 1 launched.\n");
    crash_info.core1_state = C1_ENTRY;

    if (rtc_time_valid)
    {
        rtc_get_datetime(&current_time);
        time_to_str(&current_time, time_str, 0);
        DBG_PRINT("RTC time: %s\n", time_str);
    }


    memset(vesc_can_ids, 0, VESC_CAN_ID_MAX); // Clear array of VESC CAN IDs

    // Initialize UART0 
    real_baudrate = uart_init(uart0, UART_BAUDRATE);

    // Initialize can2040
    can2040_setup(&cbus, CAN_PIO_UNIT_NUM);
    can2040_callback_config(&cbus, can2040_cb);

    irq_set_exclusive_handler(CAN_PIO_IRQn, PIOx_IRQHandler);
    irq_set_priority(CAN_PIO_IRQn, 1);
    irq_set_enabled(CAN_PIO_IRQn, true);
    can2040_start(&cbus, frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS)*1000, CAN_BAUDRATE, CAN_RX_GPIO, CAN_TX_GPIO);

    // Apply user CAN IDs if they've been set
    if (page_ctrl.nv_settings.data.user_vesc_can_id)
    {
        vesc_can_ids[0] = page_ctrl.nv_settings.data.user_vesc_can_id;
        vesc_id_count++;
    }

    if (page_ctrl.nv_settings.data.user_disp_can_id)
    {
        display_can_id = page_ctrl.nv_settings.data.user_disp_can_id;
    }    

    if (page_ctrl.nv_settings.get_flag(COMM_USE_CAN) == 0)
    {
        // UART mode
        esc_ctrl.esc_count = 1;     // In UART mode there can only be one ESC
        esc_ctrl.state = STATE_REQUEST_CFG_INIT;
    }
    else
    {
        // CAN mode
        esc_ctrl.state = STATE_SCAN_CAN;
    }
    esc_ctrl.esc_selected = 0;   

    next_sample = get_absolute_time();    
    sd_last_attempt = get_absolute_time();
    comm_retry = delayed_by_ms(get_absolute_time(), 10*COMM_MSG_TIMEOUT_MS);
    next_ping_time = delayed_by_ms(get_absolute_time(), 2000);  // Start ping scanning 2 seconds after boot

    log_data[0] = {0};
    log_data[1] = {0};


    //DBG_PRINT("Comm. interface init complete.\n");
    crash_info.core1_state = C1_INIT_DONE;
    while (true)
    {
        core1_last_loop = get_absolute_time();      
        crash_info.core1_state = C1_LOOP_TOP;

        switch (esc_ctrl.state)
        {
            case STATE_STANDBY:
                // If it's time to get the next set of sample data, move the state machine out of standby
                if (time_reached(next_sample) && esc_ctrl.esc_selected == 0)
                {
                    // Advance deadline until it is in the future
                    do {
                        next_sample = delayed_by_ms(next_sample, 1000 / LOG_SAMPLE_RATE);
                    } while (time_reached(next_sample)); 

                    // Determine which buffer to write data to
                    critical_section_enter_blocking(&log_buffer_cs);
                    if (!log_ctrl.read_in_progress)
                    {
                        // Other core isn't currently reading, flip which buffer is used
                        log_ctrl.write_selection ^= 1; 
                    }
                    critical_section_exit(&log_buffer_cs);

                    esc_ctrl.state = STATE_ESC_RQ;
                    esc_ctrl.esc_dc = 0;    // Clear all disconnect flags
                }
                break;
                
            case STATE_ESC_RQ:
                esc_ctrl.timeout = delayed_by_ms(get_absolute_time(), COMM_MSG_TIMEOUT_MS);
                generate_requests(vesc_can_ids[esc_ctrl.esc_selected]);
                esc_ctrl.state = STATE_ESC_WAIT;
                break;

            case STATE_ESC_WAIT:
                // If responses are received, process_data() will advance the state machine
                // If responses weren't received before the timeout, indicate which ESC didn't respond and proceed
                // if (time_reached(esc_ctrl.timeout))
                // {
                //     esc_ctrl.esc_dc |= (1 << esc_ctrl.esc_selected);
                //     esc_ctrl.state = STATE_ESC_DONE;
                //     DBG_PRINT("ESC %d timed out.\n", esc_ctrl.esc_selected);
                // }
                break;

            case STATE_ESC_DONE:
                if (esc_ctrl.esc_selected != (esc_ctrl.esc_count - 1))
                {
                    // Set up for the next ESC to be polled
                    esc_ctrl.esc_selected++;
                    esc_ctrl.state = STATE_ESC_RQ;
                }
                else
                {
                    // All connected ESCs polled
                    esc_ctrl.esc_selected = 0;
                    esc_ctrl.state = STATE_DO_LOGGING;  
                    calc_common_values();                
                }
                break;

            case STATE_REQUEST_CFG_INIT:
                if (time_reached(comm_retry))
                {
                    esc_ctrl.esc_dc = 0;
                    esc_ctrl.esc_selected = 0;

                    // Flag each ESC to get config from
                    for (uint8_t esc_n = 0; esc_n < esc_ctrl.esc_count; esc_n++)
                    {
                        esc_ctrl.esc_dc |= (1 << esc_n);    // Track each ESC response with a flag bit                        
                    }

                    esc_ctrl.state = STATE_REQUEST_CFG_SEND;
                    comm_retry = delayed_by_ms(get_absolute_time(), 10*COMM_MSG_TIMEOUT_MS);    // Retry later if config requests went unanswered
                }
                break;

            case STATE_REQUEST_CFG_SEND:

                // Add config request to the queue
                memset(request_msg.msg, 0, 6);     
                request_msg.msg[0] = COMM_GET_MCCONF_TEMP;
                request_msg.length = 1;
                request_msg.id = vesc_can_ids[esc_ctrl.esc_selected]; 
                comm_request_buf.push(request_msg);      
                
                esc_ctrl.state = STATE_REQUEST_CFG_WAIT;
                esc_ctrl.timeout = delayed_by_ms(get_absolute_time(), COMM_MSG_TIMEOUT_MS*3);
                break;

            case STATE_REQUEST_CFG_WAIT:
                // If DC flag was cleared, config was received
                if ((esc_ctrl.esc_dc & (1 << esc_ctrl.esc_selected)) == 0)
                {
                    if (esc_ctrl.esc_selected == (esc_ctrl.esc_count - 1))
                    {
                        // Config received from all ESCs, setup complete
                        esc_ctrl.state = STATE_STANDBY;
                        esc_ctrl.esc_selected = 0;
                    }
                    else
                    {
                        // Request config from the next ESC
                        esc_ctrl.state = STATE_REQUEST_CFG_SEND;
                        esc_ctrl.esc_selected++;
                    }
                }
                else if (time_reached(esc_ctrl.timeout))
                {
                    // ESC did not respond in time, restart request process
                    DBG_PRINT("ESC %d didn't provide configuration in time\n", esc_ctrl.esc_selected);
                    DBG_PRINT("ESC flags: 0b%d%d%d%d%d\n",
                        (esc_ctrl.esc_dc & 0x10),
                        (esc_ctrl.esc_dc & 0x08),
                        (esc_ctrl.esc_dc & 0x04),
                        (esc_ctrl.esc_dc & 0x02),
                        (esc_ctrl.esc_dc & 0x01)
                    );
                    esc_ctrl.state = STATE_REQUEST_CFG_INIT;
                }
                break;

            case STATE_DO_LOGGING:
                esc_ctrl.debug_cnt++;
                log_data_buf.push(log_data[log_ctrl.write_selection]);
                // If the SD card is connected and initialized, buffer the data to be written to the log file
                // if (sd_status == SD_PRESENT || sd_status == SD_ERROR)
                // {
                    esc_ctrl.state = STATE_STANDBY;
                // }
                break;
            
            default:
                break;    
        }


        crash_info.core1_state = C1_COMM_RECEIVE;
        // Handle CAN messages if CAN mode is enabled
        if (page_ctrl.nv_settings.get_flag(COMM_USE_CAN))
        {
            if (!can_rx_buf.is_empty())
            {
                crash_info.core1_state = C1_PROCESS_CAN_MSG;
                cur_msg = can_rx_buf.pop();

                // MS bytes should be 0x8000 for VESC messages
                if ((cur_msg.id & 0xFFFF0000) == 0x80000000)
                {
                    //vesc_id = cur_msg.id & 0xFF;        // low byte of ID is VESC unit ID
                    cmd_id = (cur_msg.id & 0xFF00) >> 8;  // second byte of ID is command type

                    //DBG_PRINT("CAN MSG! ID=%08X\n", cur_msg.id);
                    //DBG_PRINT("CAN_ID=%08X VESC ID=0x%02X CMD=%d DAT=%dB\n", cur_msg.id, vesc_id, cmd_id, cur_msg.dlc);

                    // If VESC ID is not known, use the ID from the first VESC message we see
                    // if (vesc_id_count == 0)
                    // {
                    //     vesc_can_ids[0] = vesc_id;
                    //     vesc_id_count++;
                    // }

                    //DBG_PRINT("VESC=0x%02X CMD=%d DATA(%d)=%08X%08X\n", vesc_id, cmd_id, cur_msg.dlc, cur_msg.data32[1], cur_msg.data32[0]);

                    receive_packet_can(&cur_msg, cmd_id);
                }
                else
                {
                    // non VESC message
                    DBG_PRINT("Rx CAN msg: ID 0x%08X, %d data bytes\n", cur_msg.id, cur_msg.dlc);
                }
            }

            // If it's time to poll ESC and an ESC ID is known, send out requests for data


            // Decide on an ID for the display if one isn't known already  
            while (!display_can_id)
            {
                temp_id = (uint8_t) get_rand_32();

                for (uint8_t idn = 0; idn < VESC_CAN_ID_MAX; idn++)
                {
                    // If the ID matches an existing one
                    if (temp_id == vesc_can_ids[idn])
                    {
                        temp_id = 0;
                    }
                }

                // If the temp ID didn't get cleared, we can use it
                if (temp_id && temp_id != 0xFF)
                {
                    display_can_id = temp_id;
                    DBG_PRINT("Display CAN ID selected: 0x%02X\n", display_can_id);
                }
            }
 
            
            // initiate scan to ping all addresses if it wasn't done yet
            if (esc_ctrl.state == STATE_SCAN_CAN && !can_scan_active && next_ping_time < get_absolute_time())
            {
                can_scan_active = 1;
                can_ping_addr = 1;  // Skip address 0
                DBG_PRINT("Initiating CAN bus probe.\n");
            }
            
            if (can_scan_active && next_ping_time < get_absolute_time())
            {
                if (!can_tx_buf.is_full())
                {
                    cur_msg.id = (CAN_PACKET_PING << 8) | can_ping_addr++ | CAN2040_ID_EFF;
                    cur_msg.dlc = 0;    // no data for ping
                    can_tx_buf.push(cur_msg);       
                    next_ping_time = delayed_by_ms(get_absolute_time(), 10);
                    awaiting_response = 0;  // Don't wait, most pings won't get a response
                }

                // Reached end of address range
                if (can_ping_addr == 255)
                {
                    can_scan_active = 0;
                    
                    // Sort VESC IDs in ascending order, with non-IDs (zero) at the end
                    for (uint8_t i = 1; i < VESC_CAN_ID_MAX; i++)
                    {
                        uint8_t key = vesc_can_ids[i];
                        int8_t j = i - 1;

                        while (j >= 0 &&
                            (vesc_can_ids[j] == 0 ||
                            (key != 0 && vesc_can_ids[j] > key)))
                        {
                            vesc_can_ids[j + 1] = vesc_can_ids[j];
                            j--;
                        }

                        vesc_can_ids[j + 1] = key;
                    }

                    // If there's at least one valid ID, the scan was successful
                    if (vesc_id_count > 0)
                    {
                        esc_ctrl.esc_count = vesc_id_count;
                        esc_ctrl.state = STATE_REQUEST_CFG_INIT; // move on to requesting configs
                        DBG_PRINT("CAN bus scan found %d ESCs.\n", esc_ctrl.esc_count);
                    }
                    next_ping_time = delayed_by_ms(get_absolute_time(), 5*1000);    // Don't scan again for 5 seconds
                }
            }


            
            // Process comm requests into CAN request messages
            while (!comm_request_buf.is_empty())
            {
                request_msg = comm_request_buf.pop();

                // Abort if VESC CAN ID is not known yet
                if (vesc_can_ids[0] == 0)
                    break;
                cur_msg.id = (CAN_PACKET_PROCESS_SHORT_BUFFER << 8) | request_msg.id | CAN2040_ID_EFF;
                cur_msg.data[0] = display_can_id;
                cur_msg.data[1] = 0;         
                memcpy(&cur_msg.data[2], request_msg.msg, request_msg.length);
                cur_msg.dlc = 2 + request_msg.length;
                can_tx_buf.push(cur_msg);
            }

            crash_info.core1_state = C1_TX_CAN_MSG;
            // Transmit messages in the queue when possible
            if (!awaiting_response && !can_tx_buf.is_empty() && can2040_check_transmit(&cbus))
            {
                crash_info.core1_state = C1_TX_CAN_START;
                cur_msg = can_tx_buf.pop();

                can2040_transmit(&cbus, &cur_msg);
                msg_send_time = get_absolute_time();    // Record time sent                 
                awaiting_response = 1;
                crash_info.core1_state = C1_TX_CAN_SENT;
            }

            // If we're waiting for a reply and it has taken too long
            if (awaiting_response && (msg_send_time + 1000 * COMM_MSG_TIMEOUT_MS) < get_absolute_time())
            {
                vesc_connected = 0;
                awaiting_response = 0;
            }
        }
        else
        {
            // UART mode; CAN is not being used, keep msg buffer clear
            can_rx_buf.pop();

            // Send out comm request messages and process the responses
            while (!comm_request_buf.is_empty())
            {
                crash_info.core1_state = C1_TX_UART_MSG;
                request_msg = comm_request_buf.pop();

                packet_init(uart0_write, process_data, &vesc_comm);
                memset(send_payload, 0, sizeof(send_payload));
                memcpy(send_payload, request_msg.msg, request_msg.length);

                packet_send_packet(send_payload, request_msg.length, &vesc_comm);

                // Reset packet that was sent so it can be reused
                packet_reset(&vesc_comm);    

                crash_info.core1_state = C1_PROCESS_UART_MSG;
                // Wait for the response packet and process it
                if (receive_packet_uart(&vesc_comm) == 0)
                {
                    // No response, consider vesc connection lost
                    vesc_connected = 0;
                } 
            }
        }


        ///////////// Logging /////////////

        // Compute speed in kph
        // crash_info.core1_state = C1_LOG_PREP_DATA;
   
        switch (sd_status)
        {
            case SD_NOT_PRESENT:
                // If SD_DETECT_GPIO == 0 an SD card is connected
                if (gpio_get(SD_DETECT_GPIO) == 0)
                {
                    sd_status = SD_INIT_FILESYSTEM;
                }       
                break;

            case SD_INIT_FILESYSTEM:
                sd_last_attempt = get_absolute_time();
                DBG_PRINT(/*"\033[2J\033[H"*/ "FILESYSTEM INIT\n");

                // can2040_stop(&cbus);            
                result = init_filesystem();
                // can2040_start(&cbus, frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS)*1000, CAN_BAUDRATE, CAN_RX_GPIO, CAN_TX_GPIO); 

                DBG_PRINT("init_filesystem(): %s\n", FRESULT_str(result));

                if (result == FR_OK)
                {
                    sd_status = SD_CREATE_LOG;
                    sleep_ms(1);            
                }    
                break;

            case SD_CREATE_LOG:
                // Only create log after ESC discovery is done
                if (esc_ctrl.state == STATE_DO_LOGGING)
                {
                    // can2040_stop(&cbus); 
                    result = create_log_file();    
                    // can2040_start(&cbus, frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS)*1000, CAN_BAUDRATE, CAN_RX_GPIO, CAN_TX_GPIO);           
                    
                    DBG_PRINT("create_log_file(): %s\n", FRESULT_str(result));
                    if (result == FR_OK)
                    {
                        sd_status = SD_PRESENT;
                        esc_ctrl.state = STATE_STANDBY;
                        sleep_ms(1);            
                    }     
                }        
                break;

            case SD_ERROR:
            case SD_PRESENT:
                // Check if SD card was removed
                if (gpio_get(SD_DETECT_GPIO))
                {
                    sd_status = SD_NOT_PRESENT;
                }

                if (!log_data_buf.is_empty())
                {
                    crash_info.core1_state = C1_LOG_SAVE_DATA;
                    log_write_data = log_data_buf.pop();
                    // can2040_stop(&cbus);
                    pt_log_write.start();               
                    result = append_data_pt(&log_write_data);    
                    pt_log_write.stop(); 
                    // can2040_start(&cbus, frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS)*1000, CAN_BAUDRATE, CAN_RX_GPIO, CAN_TX_GPIO);

                    if (result != FR_OK)
                        DBG_PRINT("append_data_pt(): %s\n", FRESULT_str(result));     
                }
                break;
        }


        //crash_info.core1_state = C1_LOG_SD_CHECK;
        // Check if SD card was removed
        // if ((sd_status == SD_PRESENT || sd_status == SD_ERROR) && gpio_get(SD_DETECT_GPIO))
        // {
        //     sd_status = SD_NOT_PRESENT;
        // }
        // // If SD_DETECT_GPIO == 0 an SD card is connected
        // else if (sd_status == SD_NOT_PRESENT && gpio_get(SD_DETECT_GPIO) == 0)
        // {
        //     sd_last_attempt = get_absolute_time();
        //     DBG_PRINT(/*"\033[2J\033[H"*/ "FILESYSTEM INIT\n");
        //     can2040_stop(&cbus);            
        //     result = init_filesystem();

        //     DBG_PRINT("init_filesystem(): %s\n", FRESULT_str(result));
        //     sleep_ms(1);

        //     result = create_log_file();    
        //     can2040_start(&cbus, frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS)*1000, CAN_BAUDRATE, CAN_RX_GPIO, CAN_TX_GPIO);           
            
        //     DBG_PRINT("create_log_file(): %s\n", FRESULT_str(result));
        //     sleep_ms(1);

        // }
        // Try to save data to log, even if there was an error previously
        // else if(esc_ctrl.state == STATE_DO_LOGGING && (sd_status == SD_PRESENT || sd_status == SD_ERROR))
        // {
        //     crash_info.core1_state = C1_LOG_SAVE_DATA;
        //     esc_ctrl.state = STATE_STANDBY;
        //     can2040_stop(&cbus);

        //     pt_log_write.start();               
        //     result = append_data_pt(data_pt);    
        //     pt_log_write.stop(); 
                       
        //     can2040_start(&cbus, frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS)*1000, CAN_BAUDRATE, CAN_RX_GPIO, CAN_TX_GPIO);

        //     if (result != FR_OK)
        //         DBG_PRINT("append_data_pt(): %s\n", FRESULT_str(result));            
        // } 
    }
}


void process_data(uint8_t *data, size_t len)
{
    // Check packet ID and handle different packets accordingly ***
    int32_t idx = 0;
    uint8_t packet_id = data[idx++];
    static float prev_kph = 0;
    static absolute_time_t prev_time_sample = get_absolute_time();
    esc_log_data_t *esc_data;

    if (esc_ctrl.esc_selected >= 0 && esc_ctrl.esc_selected < MAX_ESCS)
        esc_data = &log_data[log_ctrl.write_selection].esc[esc_ctrl.esc_selected];
    else
        esc_data = &log_data[log_ctrl.write_selection].esc[0];

    switch (packet_id)
    {
        case COMM_GET_VALUES_SELECTIVE:
            // First 4 bytes are get_values_selective 32b mask
            idx += 4;
        case COMM_GET_VALUES:            
            vesc_connected = 1; 
            mutex_enter_blocking(float_mutex);

            esc_data->ms_today = time_us_64() / 1000;

            // Unpack data from VESC response
            esc_data->temp_mos = buffer_get_float16(data, 1e1, &idx);
            esc_data->temp_motor = buffer_get_float16(data, 1e1, &idx);
            esc_data->current_motor = buffer_get_float32(data, 1e2, &idx);
            esc_data->current_in = buffer_get_float32(data, 1e2, &idx);
            esc_data->id = buffer_get_float32(data, 1e2, &idx);
            esc_data->iq = buffer_get_float32(data, 1e2, &idx);
            esc_data->duty_now = buffer_get_float16(data, 1e3, &idx);
            esc_data->rpm = buffer_get_float32(data, 1e0, &idx);
            esc_data->v_in = buffer_get_float16(data, 1e1, &idx);
            esc_data->amp_hours_spent = buffer_get_float32(data, 1e4, &idx);
            esc_data->amp_hours_charged = buffer_get_float32(data, 1e4, &idx);
            esc_data->watt_hours_spent = buffer_get_float32(data, 1e4, &idx);
            esc_data->watt_hours_charged = buffer_get_float32(data, 1e4, &idx);
            esc_data->tachometer = buffer_get_int32(data, &idx);
            esc_data->tachometer_abs = buffer_get_int32(data, &idx);
            esc_data->fault_code = (mc_fault_code)data[idx++];
            esc_data->position = buffer_get_float32(data, 1e6, &idx);
            esc_data->vesc_id = data[idx++];
            esc_data->temp_mos_1 = buffer_get_float16(data, 1e1, &idx);
            esc_data->temp_mos_2 = buffer_get_float16(data, 1e1, &idx);
            esc_data->temp_mos_3 = buffer_get_float16(data, 1e1, &idx);
            esc_data->vd = buffer_get_float32(data, 1e3, &idx);
            esc_data->vq = buffer_get_float32(data, 1e3, &idx);

            // Calculated values
            // Power
            esc_data->p_in = esc_data->current_in * esc_data->v_in;


            //last byte is int8 status, but data_pt struct has no place for it

            mutex_exit(float_mutex);
            break;

        case COMM_GET_DECODED_ADC:
            vesc_connected = 1; 
            mutex_enter_blocking(float_mutex);
            esc_data->adc1_decoded = buffer_get_float32(data, 1e6, &idx);
            adc_v1 = buffer_get_float32(data, 1e6, &idx);
            esc_data->adc2_decoded = buffer_get_float32(data, 1e6, &idx);
            adc_v2 = buffer_get_float32(data, 1e6, &idx);
            mutex_exit(float_mutex);

            break;

        case COMM_GET_MCCONF_TEMP:
            vesc_connected = 1;         
            
            // Indicate that config was received from the current ESC
            esc_ctrl.esc_dc &= ~(1 << esc_ctrl.esc_selected);

            /*
            All float32 unless specified
            0:  current_min_scale
            4:  current_max_scale
            8:  min_erpm
            12: max_erpm
            16: min_duty
            20: max_duty
             24: watt_min
             28: watt_max
            32: in_current_min
            36: in_current_max
             40: motor_poles (uint8)
             41: gear_ratio
             45: wheel_diameter
            */
            mutex_enter_blocking(float_mutex);  

            // idx = 24+1;
            // watt_min = buffer_get_float32_auto(data, &idx);
            // watt_max = buffer_get_float32_auto(data, &idx);

            idx = 40+1;  
            log_data[0].config[esc_ctrl.esc_selected].motor_poles = data[idx++];
            log_data[0].config[esc_ctrl.esc_selected].gear_ratio = buffer_get_float32_auto(data, &idx);
            log_data[0].config[esc_ctrl.esc_selected].wheel_diameter = buffer_get_float32_auto(data, &idx);
            DBG_PRINT("Received motor config of ESC %d:\n", esc_ctrl.esc_selected);
            DBG_PRINT(
                "%d poles, %.2f gear ratio, \n%.2fmm wheel diameter\n",
                log_data[0].config[esc_ctrl.esc_selected].motor_poles, 
                log_data[0].config[esc_ctrl.esc_selected].gear_ratio,  
                log_data[0].config[esc_ctrl.esc_selected].wheel_diameter*1000 
            );
            //DBG_PRINT("watt_min: %.0f, watt_max: %.0f\n", watt_min, watt_max);
            mutex_exit(float_mutex);     
            // Also copy config to the other buffer
            log_data[1].config[esc_ctrl.esc_selected] = log_data[0].config[esc_ctrl.esc_selected];       
            break;

        case COMM_GET_VALUES_SETUP_SELECTIVE:
            vesc_connected = 1;

            // Skip selection mask
            idx += 4;
            mutex_enter_blocking(float_mutex);   
            
            // Scale battery level to be within range of 0-100.0
            esc_data->battery_level = std::max(0.0f, buffer_get_float16(data, 1e1, &idx));   
            if (esc_data->battery_level > 100.0f)
                esc_data->battery_level = 100.0f;

            //DBG_PRINT("battery_level=%f\n", data_pt->battery_level);
            mutex_exit(float_mutex);  
            // This is the last request packet response, so now we can mark this ESC's requests finished
            esc_ctrl.state = STATE_ESC_DONE;
            break;

        /*
        COMM_PING_CAN:
        B0: COMM_PING_CAN
        Bn: device ID
        */
        // case COMM_PING_CAN:
        //     DBG_PRINT("PING_CAN: ");
        //     for (; idx < len; idx++)
        //         DBG_PRINT("%02X", data[idx]);
        //     DBG_PRINT("\n");
        //     break;

    }

}


// Callback to handle CAN messages
static void __not_in_flash_func(can2040_cb)(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg)
{
    switch(notify)
    {
        case CAN2040_NOTIFY_RX:
            // DBG_PRINT("Rx'd\n");
            can_rx_buf.push(*msg);
            break;

        case CAN2040_NOTIFY_TX:
            // DBG_PRINT("Tx'd\n");
            break;

        case CAN2040_NOTIFY_ERROR:
            DBG_PRINT("CAN error.\n");
            break;
    }
}

