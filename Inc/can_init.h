#ifndef __CAN_INIT_H
#define __CAN_INIT_H

#include "main.h"
#include "can.h"

#define CAN_RX_BUFFER_SIZE 256
#define CAN_MSG_QUEUE_SIZE 10
#define CAN_MSG_SIZE 8

struct can_message
{
    uint32_t id;
    uint8_t data[CAN_MSG_SIZE];
    uint8_t len;
};

void CAN_Send_end(void);
HAL_StatusTypeDef CAN_Send_Message(uint32_t id, uint8_t *data, uint8_t len);
extern rt_mq_t can_msg_queue;
#endif
