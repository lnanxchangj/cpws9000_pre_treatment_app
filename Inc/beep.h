#ifndef __BEEP_H__
#define __BEEP_H__

#include "main.h"

#define BEEP_TIME 100 //(ms)
#define BEEP_TIMES 2

#define BEEP_START HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_SET)
#define BEEP_STOP HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_RESET)

#define BEEP_THREAD_NAME "beep"
#define BEEP_STACK_SIZE 256
#define BEEP_PRIORITY 13
#define BEEP_TIMESLICE 5

// #define BEEP_WAIT_TIME 500

extern rt_sem_t beep_sem;
void beep_init(void);
void beep_ctrl(void);

#endif
