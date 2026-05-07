#include "can_init.h"

#define LOG_TAG "can_init:"

rt_mq_t can_msg_queue = RT_NULL;

static void can_send_thread_entry(void *parameter)
{
    struct can_message msg;
    HAL_StatusTypeDef status;

    while (1)
    {
        if (rt_mq_recv(can_msg_queue, &msg, sizeof(msg), RT_WAITING_FOREVER) == RT_EOK)
        {
            status = CAN_Send_Message(msg.id, msg.data, msg.len);
            if (status == HAL_OK)
            {
                CAN_Send_end();
            }
            else
            {
                debug_error(LOG_TAG, "CAN message sending error\n");
            }
        }
    }
}
/**********************************************************************************
 * @brief     Configure CAN filter
 *            This function configures the CAN bus filter to receive data for a specific ID.
 * @author    xx
 * @date      2024-12-23
 *********************************************************************************/
static void BSP_CAN_ConfigFilter(void)
{
    CAN_FilterTypeDef sFilterConfig;

    // Filter Bank 0: Accept extended IDs 0x000-0x03F
    // Mask: match ID[28:6] and IDE, don't care ID[5:0] and RTR
    // FilterID = 0x000 (extended, IDE=1)  => FilterIdHigh=0x0000, FilterIdLow=0x0004
    // Mask: ID[28:6]=1, IDE=1, ID[5:0]=0, RTR=0  => FilterMaskIdHigh=0xFFFF, FilterMaskIdLow=0xFE04
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0004;
    sFilterConfig.FilterMaskIdHigh = 0xFFFF;
    sFilterConfig.FilterMaskIdLow = 0xFE04;
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
    {
        debug_error(LOG_TAG, "CAN ConfigFilter bank0 error\n");
        Error_Handler();
    }

    // Filter Bank 1: Accept extended ID 0x66B (XCP bootloader response)
    // Exact match: all ID bits and IDE must match
    // FilterID = 0x66B (extended, IDE=1)  => FilterIdHigh=0x0000, FilterIdLow=0x335C
    // Mask: all ID bits must match, IDE=1, RTR don't care  => FilterMaskIdHigh=0xFFFF, FilterMaskIdLow=0xFFFC
    sFilterConfig.FilterBank = 1;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x335C;
    sFilterConfig.FilterMaskIdHigh = 0xFFFF;
    sFilterConfig.FilterMaskIdLow = 0xFFFC;
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
    {
        debug_error(LOG_TAG, "CAN ConfigFilter bank1 error\n");
        Error_Handler();
    }
}
/**********************************************************************************
 * @brief     Start CAN bus
 *            This function starts the CAN bus and activates the receive interrupt notification.
 * @author    xx
 * @date      2024-12-23
 *********************************************************************************/
static void BSP_CAN_Start(void)
{
    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        debug_error(LOG_TAG, "CAN start error\n");
        Error_Handler();
    }

    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        debug_error(LOG_TAG, "CAN notification activation error\n");
        Error_Handler();
    }
}
/**********************************************************************************
 * @brief     Initialize CAN bus
 *            This function configures the CAN filter and starts the CAN bus.
 * @author    xx
 * @date      2024-12-23
 * @return    int
 *********************************************************************************/
static int BSP_CAN_Init(void)
{
    // Create a message queue
    can_msg_queue = rt_mq_create("can_msg_queue", sizeof(struct can_message), CAN_MSG_QUEUE_SIZE, RT_IPC_FLAG_FIFO);
    if (can_msg_queue == RT_NULL)
    {
        debug_error(LOG_TAG, "Failed to create CAN message queue\n");
        return -1;
    }

    // Create a CAN sending thread
    rt_thread_t thread = rt_thread_create("can_send_thread",
                                          can_send_thread_entry,
                                          RT_NULL,
                                          1024,
                                          7,
                                          10);
    if (thread != RT_NULL)
    {
        rt_thread_startup(thread);
    }

    BSP_CAN_ConfigFilter();
    BSP_CAN_Start();
    return 0;
}
INIT_DEVICE_EXPORT(BSP_CAN_Init);
/**********************************************************************************
 * @brief     Wait for CAN transmission to complete
 *            This function waits for all CAN messages to be transmitted.
 * @author    xx
 * @date      2024-12-23
 *********************************************************************************/
void CAN_Send_end(void)
{
    uint32_t timeout = 0x000FFFFF;
    // debug_printf(LOG_TAG, "Waiting for CAN transmission to complete...\n");
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3)
    {
        if (--timeout == 0)
        {
            debug_error(LOG_TAG, "CAN send timeout, bus may be offline\n");
            return;
        }
    }
    // debug_printf(LOG_TAG, "CAN transmission complete.\n");
    return;
}

/**********************************************************************************
 * @brief     Send CAN message
 *            This function sends a message via the CAN bus.
 * @author    xx
 * @date      2024-11-12
 * @param     id message ID
 * @param     data message data
 * @param     len data length
 * @return    HAL_StatusTypeDef returns the operating status of the HAL library
 *********************************************************************************/

HAL_StatusTypeDef CAN_Send_Message(uint32_t id, uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint32_t TxMailbox;

    TxHeader.StdId = id;
    TxHeader.ExtId = id;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.IDE = CAN_ID_EXT;
    TxHeader.DLC = len;
    TxHeader.TransmitGlobalTime = DISABLE;

    HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(&hcan1, &TxHeader, data, &TxMailbox);

    if (status != HAL_OK)
    {
        debug_error(LOG_TAG, "CAN message sending error\n");
    }
    else
    {
        // debug_printf(LOG_TAG, "CAN message sent successfully.\n");
    }

    return status;
}
