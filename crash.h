/*
crash.h
store information preserved between resets to debug crashes
*/

#ifndef CRASH_H
#define CRASH_H

#include "pico/stdlib.h"
#include "hardware/exception.h"

typedef enum
{
    C0_ENTRY,
    C0_INIT_DONE,
    C0_WAIT_FOR_FRAME,
    C0_PAGE_UPDATE,
    C0_PAGE_UPDATE_CALC,
    C0_PAGE_UPDATE_FLASH,
    C0_PAGE_FLASH_STORE,
    C0_PAGE_UPDATE_BRAKE,
    C0_PAGE_UPDATE_LOADS,
    C0_PAGE_DRAW
} core0_status;


// Translate state number into a string label
static inline const char* core0_state_str(core0_status state)
{
    switch(state)
    {
        case C0_ENTRY:              return "C0_ENTRY";
        case C0_INIT_DONE:          return "C0_INIT_DONE";
        case C0_WAIT_FOR_FRAME:     return "C0_WAIT_FOR_FRAME";
        case C0_PAGE_UPDATE:        return "C0_PAGE_UPDATE";
        case C0_PAGE_UPDATE_CALC:   return "C0_PAGE_UPDATE_CALC";
        case C0_PAGE_UPDATE_FLASH:  return "C0_PAGE_UPDATE_FLASH";
        case C0_PAGE_FLASH_STORE:   return "C0_PAGE_FLASH_STORE";
        case C0_PAGE_UPDATE_BRAKE:  return "C0_PAGE_UPDATE_BRAKE";
        case C0_PAGE_UPDATE_LOADS:  return "C0_PAGE_UPDATE_LOADS";
        case C0_PAGE_DRAW:          return "C0_PAGE_DRAW";
        default:                    return "Unknown";
    }
}


#define C1_LOG_STATES(X)    \
    X(C1_LOG_INIT)          \
    X(C1_LOG_LOOP_TOP)      \
    X(C1_LOG_CREATE_FILE)   \
    X(C1_LOG_SAVE_DATA)     \
    X(C1_LOG_ERROR)         \
    X(C1_LOG_TEST)          \
    X(C1_LOG_RESTART)       

#define C1_COMM_STATES(X)   \
    X(C1_COMM_INIT)         \
    X(C1_COMM_LOOP_TOP)     \
    X(C1_COMM_STANDBY)      \
    X(C1_COMM_ESC_RQ)       \
    X(C1_COMM_ESC_DONE)     \    
    X(C1_COMM_DO_LOG)       \
    X(C1_COMM_RECEIVE)      \
    X(C1_COMM_CAN_RX)       \
    X(C1_COMM_CAN_TX)       \
    X(C1_COMM_CAN_TX_SENT)  \
    X(C1_COMM_UART_TX)      \
    X(C1_COMM_UART_RX)



#define DECLARE_STATE(name) name,

typedef enum
{
    C1_LOG_STATES(DECLARE_STATE)
}core1_log_status;


typedef enum
{
    C1_COMM_STATES(DECLARE_STATE)
}core1_comm_status;


// Translate Core1 Log loop states into a string label
static inline const char* core1_log_state_str(core1_log_status state)
{
    switch (state)
    {
        #define CS_LOG_CASE(name) case name:     return #name;

        C1_LOG_STATES(CS_LOG_CASE)

        default:                    return "Unknown";
    }
}


// Translate Core1 Comm loop states into a string label
static inline const char* core1_comm_state_str(core1_comm_status state)
{
    switch (state)
    {
        #define CS_COMM_CASE(name) case name:     return #name;

        C1_COMM_STATES(CS_COMM_CASE)

        default:                    return "Unknown";
    }
}


// Translate exception number into a string label
static inline const char* exception_str(int8_t exception)
{
    switch (exception)
    {
        case HARDFAULT_EXCEPTION:       return "HARDFAULT";
        case NMI_EXCEPTION:             return "NMI";
        case SVCALL_EXCEPTION:          return "SVCALL";
        case PENDSV_EXCEPTION:          return "PENDSV";
        case SYSTICK_EXCEPTION:         return "SYSTICK";
        default:                        return "Unknown";
    }
}


typedef struct
{
    uint32_t magic;
    int8_t reason;
    uint32_t core; 
    uint8_t watchdog_trip;
    uint8_t fault_caused_reset;
    core0_status core0_state;
    core1_log_status core1_log_state;
    core1_comm_status core1_comm_state;
} crash_info_t;

extern volatile crash_info_t crash_info;
extern volatile crash_info_t previous_crash;

void nmi_handler(void);
void hardfault_handler(void);
void exception_handler(int8_t exception);

#endif