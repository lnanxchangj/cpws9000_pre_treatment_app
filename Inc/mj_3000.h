#ifndef __MJ_3000_H
#define __MJ_3000_H

#include "main.h"
#include "usart.h"

#define CAMERA_HANDLE &huart3
#define CAMERA_NAME USART3
#define CAMERA_TARGET_GROUP GPIOG
#define CAMERA_TARGET_PIN GPIO_PIN_6
#define CAMERA_TIME 10
#define CAMERA_OPEN() HAL_GPIO_WritePin(CAMERA_TARGET_GROUP, CAMERA_TARGET_PIN, GPIO_PIN_RESET)
#define CAMERA_CLOSE() HAL_GPIO_WritePin(CAMERA_TARGET_GROUP, CAMERA_TARGET_PIN, GPIO_PIN_SET)

// Camera task
#define CAMERA_THREAD_NAME "camera"
#define CAMERA_STACK_SIZE 512
#define CAMERA_PRIORITY 8
#define CAMERA_TIMESLICE 5
// Camera task suspension time
#define CAMERA_EVENT_WAIT_TIME 20
// Camera always on time
#define CAMERA_SCAN_TIME 2000UL
// Camera scan timeout (the above is 2000, which is equivalent to on for two seconds, off for two seconds, and then on for two seconds)
#define CAMERA_SCAN_TIME_OUT 6000UL

struct gpio_group_pin
{
    GPIO_TypeDef *gpio_group;
    rt_uint16_t gpio_pin;
};

struct uart_buffer
{
    rt_uint8_t uart_flg;
    rt_uint8_t uart_size;
    rt_uint8_t uart_buf[64];
};

struct camera_ops
{
    UART_HandleTypeDef *camera_handle;
    USART_TypeDef *camera_name;
    struct gpio_group_pin target_pin;
    rt_uint16_t read_delay;
    rt_mutex_t camera_mutex;
    struct uart_buffer camera_uart_buffer;
};

#define CAMERA_EVENT_NO 0x00

#define CAMERA_EVENT_SELF_INSPECTION (1 << 0)
#define CAMERA_EVENT_SCAN_TUBE (1 << 1)

extern rt_event_t camera_event;
extern uint8_t camera_finish;
extern uint8_t scan_code_buff[64];
#endif
