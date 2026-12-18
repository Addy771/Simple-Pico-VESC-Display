#include <cstdlib>
#include <pico/stdlib.h>
#include <stdio.h>
#include <string.h>
#include "log.hpp"

#include "sd_card.h"
#include "ff.h"
#include "f_util.h"
#include "hw_config.h"
#include "hw_def.h"
#include "page_ctrl.hpp"

#include <cstdarg>

#define STR_BUF_LEN 1024    // Length of string buffer which holds a single line of log data text

extern page_controller page_ctrl;
uint8_t sd_status = SD_NOT_PRESENT;
log_data_combined_t log_data[2];
double_buf_ctrl_t log_ctrl;
char log_filename[30] = "";
char log_row[STR_BUF_LEN] = "";
sd_card_t *pSD = sd_get_by_num(0);
FIL csv_file;


// Write the csv column names depending on how many ESCs are connected
// Return value will have sign bit set if any writes encountered an error
int32_t generate_csv_head(FIL *log_file, uint8_t esc_count)
{
    int32_t result = 0;

    #define CSV_COMMON_HEADER(type, name)   \
        result |= f_printf(log_file, #name ",");

    #define CSV_ESC_HEADER(type, name)  \
        for (uint8_t esc = 0; esc < esc_count; esc++)   \
            result |= f_printf(log_file, "ESC%d_%s" ",", esc + 1, #name);

    COMMON_LOG_FIELDS(CSV_COMMON_HEADER)
    ESC_LOG_FIELDS(CSV_ESC_HEADER)

    result |= f_printf(log_file, "\n");
    return result;
}


#define FORMAT_float            "%.3f,"
#define FORMAT_uint32_t         "%d,"
#define FORMAT_int32_t          "%d,"
#define FORMAT_mc_fault_code    "%d,"


// Write a single row of data values depending on how many ESCs are connected
// Return value will have sign bit set if any writes encountered an error
FRESULT write_data_row(FIL *log_file, log_data_combined_t *data, uint8_t esc_count)
{
    FRESULT fr;
    uint32_t bytes_to_write = 0;
    uint32_t bytes_written;

    #define CSV_COMMON_VALUE(type, name)    \
        bytes_to_write += snprintf(log_row + bytes_to_write, STR_BUF_LEN - bytes_to_write, FORMAT_##type, data->common.name);

    #define CSV_ESC_VALUE(type, name)   \
        for (uint8_t esc = 0; esc < esc_count; esc++)   \
            bytes_to_write += snprintf(log_row + bytes_to_write, STR_BUF_LEN - bytes_to_write, FORMAT_##type, data->esc[esc].name);

    COMMON_LOG_FIELDS(CSV_COMMON_VALUE)
    ESC_LOG_FIELDS(CSV_ESC_VALUE)

    bytes_to_write += snprintf(log_row + bytes_to_write, STR_BUF_LEN - bytes_to_write, "\n");

    fr = f_write(log_file, log_row, bytes_to_write, &bytes_written);
    return fr;
}


void print_and_log(const char* format, ...)
{
    char log_buf[256];
    va_list args;
    va_start(args, format);

    // Pass to printf for output to usb serial console
    vprintf(format, args);

    // Pass to display log system
    vsnprintf(log_buf, sizeof(log_buf), format, args);
    page_ctrl.log_write_string(log_buf);
}


FRESULT init_filesystem()
{
    sd_card_t *pSD = sd_get_by_num(0);

    sd_status = SD_NOT_PRESENT; // Status will be updated if init is successful, otherwise it remains not present

    // Try to mount SD card
    FRESULT fr = f_mount(&pSD->fatfs, pSD->pcName, 1);


    // Check if formatting is needed
    // FR_NO_FILESYSTEM
    if (fr == FR_NO_FILESYSTEM)
    {
        return 1;   // temporarily abort, code needs to be adapted to new page system
    //     display.draw_boxed_text("SD CARD NEEDS FORMATTING.\nPRESS LEFT TO CANCEL\nPRESS RIGHT TO FORMAT", 1, 1, 8, 20);
    //     display.render();
    //     display.fill(0);
    //     sleep_ms(500);


    //     while (1)
    //     {
    //         // Left button pressed?
    //         if (debouncer.read(PB_LEFT_GPIO))
    //         {
    //             // Abort, return status
    //             f_unmount(pSD->pcName);
    //             return 1;
    //         }

    //         // Right button pressed? 
    //         if (debouncer.read(PB_RIGHT_GPIO))
    //         {
    //             // Format SD card

    //             BYTE work[FF_MAX_SS];   // Work area for formatting

    //             // unmount first
    //             f_unmount(pSD->pcName);

    //             // Create FAT volume with default parameters
    //             fr = f_mkfs("", 0, work, sizeof(work));

    //             if (fr != FR_OK)
    //             {
    //                 // Failed to format, do something
    //                 f_unmount(pSD->pcName);
    //                 return 2;
    //             }

    //             // Set volume label (Can't use in this fatfs implementation)
    //             //f_setlabel("SPVD SD");


    //             // Mount once again so the filesystem can be used
    //             fr = f_mount(&pSD->fatfs, pSD->pcName, 1);

    //             if (fr != FR_OK)
    //             {
    //                 // Still can't use the SD card??
    //                 f_unmount(pSD->pcName);
    //                 return 3;
    //             }

    //             break;  
    //         }
    //     }

    }
    if (fr == FR_NOT_READY)
    {
        // No SD card found
        f_unmount(pSD->pcName);
        return 4;
    }


    // Check if enough free space exists on the SD card??
    DWORD free_clust;
    uint32_t free_mb;
    FATFS *fs_ptr = &pSD->fatfs;

    fr = f_getfree(pSD->pcName, &free_clust, &fs_ptr);

    if (fr != FR_OK)
    {
        // Couldn't get free space
        f_unmount(pSD->pcName);
        return 5;
    }
    else
    {
        free_mb = (free_clust * pSD->fatfs.csize) / (2 * 1024); // sectors / 2 = KB, /1024 = MB
        DBG_PRINT("FREE SPACE: %dMB\n", free_mb);   

        // Warn user if free space is low
        if (free_mb < MIN_FREE_MB)
        {
            DBG_PRINT("WARNING! SD CARD NEARLY FULL\n");
        }
    }

    // Create log file directory if it doesn't exist
    // FR_NO_PATH, FR_NO_FILE
    char log_path[30] = "";
    strcat(log_path, pSD->pcName);
    strcat(log_path, "/logs");

    fr = f_mkdir(log_path);

    if (fr != FR_OK && fr != FR_EXIST)
    {
        // Couldn't make log dir
        f_unmount(pSD->pcName);
        return 6;
    }


    // Iterate through files in log dir
    DIR log_dir;
    FILINFO f_info;
    uint16_t log_num = 0;

    DBG_PRINT("Checking files in directory \'%s\'\n", log_path);

    fr = f_opendir(&log_dir, log_path);
    
    if (fr != FR_OK)
    {
        // Couldn't open log dir
        f_unmount(pSD->pcName);
        return 7;        
    }

    while (1)
    {
        fr = f_readdir(&log_dir, &f_info);

        if (fr != FR_OK || f_info.fname[0] == 0)
            break;  // Break on error or end of directory


        // If directory item is a FILE
        if ((f_info.fattrib & AM_DIR) == 0)
        {
            char *log_num_str;
            uint8_t prefix_len = strlen(LOG_PREFIX);

            // If the start of the filename matches the logfile prefix
            if (strncmp(LOG_PREFIX, f_info.fname, prefix_len) == 0)
            {
                log_num_str = f_info.fname + prefix_len;
                char *end_char = strchr(log_num_str, '.');

                if (end_char != NULL)
                {
                    *end_char = 0;
                    uint16_t log_file_num = atoi(log_num_str);
                    
                    //DBG_PRINT("<LOG n=%d > ", log_file_num); 

                    // Record the log num if it's the highest we've seen
                    if (log_file_num > log_num)
                        log_num = log_file_num;
                    
                }              
            }

            //DBG_PRINT("FILE: %s\n", f_info.fname);
        }

    }

    log_num++;
    DBG_PRINT("The next log number should be %d\n", log_num);

    // Put together log filename if we didn't do this before
    if (strlen(log_filename) == 0)
    {
        strcat(log_filename, log_path);
        strcat(log_filename, "/");
        strcat(log_filename, LOG_PREFIX);
        itoa(log_num, (char *) (log_filename + strlen(log_filename)), 10);
        strcat(log_filename, ".csv");
    }

    DBG_PRINT("Filename: %s\n", log_filename);

    f_unmount(pSD->pcName);

    sd_status = SD_PRESENT;
    return 0;
}


/// @brief Create next log file and set the CSV columns
/// @return FRESULT of file operations
FRESULT create_log_file()
{
    // Try to mount SD card
    FRESULT fr = f_mount(&pSD->fatfs, pSD->pcName, 1);    

    if (fr != FR_OK)
    {
        sd_status = SD_ERROR;
        DBG_PRINT("SD mount failed during write attempt!\n%s\n", FRESULT_str(fr));
        return fr;
    }

    fr = f_open(&csv_file, log_filename, FA_WRITE | FA_CREATE_ALWAYS);

    if (fr != FR_OK)
    {
        sd_status = SD_ERROR;
        DBG_PRINT("SD open failed during write attempt!\n%s\n", FRESULT_str(fr));
        f_unmount(pSD->pcName);        
        return fr;
    }    

    int32_t write_result = generate_csv_head(&csv_file, esc_ctrl.esc_count);

    if (write_result < 0)
    {
        sd_status = SD_ERROR;
        DBG_PRINT("SD write failed!\n");
        DBG_PRINT("Error while writing CSV columns.\n");
        f_close(&csv_file);
        f_unmount(pSD->pcName);        
        return FR_DISK_ERR;
    }        

    fr = f_sync(&csv_file);

    if (fr != FR_OK)
    {
        sd_status = SD_ERROR;
        DBG_PRINT("Failed to sync log creation!\n%s\n", FRESULT_str(fr));   
        return fr;
    }       

    return 0;

}


/// @brief 
/// @return 
FRESULT append_data_pt(log_data_combined_t *data)
{
    // Write out one row worth of data
    FRESULT fr = write_data_row(&csv_file, data, esc_ctrl.esc_count);

    if (fr != FR_OK)
    {
        sd_status = SD_ERROR;
        DBG_PRINT("Failed to write log data row!\n%s\n", FRESULT_str(fr));
        return fr;
    }    

    fr = f_sync(&csv_file);

    if (fr != FR_OK)
    {
        sd_status = SD_ERROR;
        DBG_PRINT("Failed to sync write data!\n%s\n", FRESULT_str(fr));   
        return fr;
    }        

    sd_status = SD_PRESENT; // No problems encountered
    return 0;
}


