#include "communication.h"
#include "beep.h"
#include "process.h"
#include "can_init.h"
#include "mj_3000.h"
#include "motor.h"
#include "stmflash.h"

#define LOG_TAG "communication:"

static rt_thread_t communication_thread_id = RT_NULL;
struct communication_obj communication_obj_t = {.communication_message_queue = RT_NULL, .communication_send_mutex = RT_NULL};

uint32_t communication_assignment_flag = 0;                   // Flag variables for firmware parameters
uint32_t communication_motor_ctrl_buff[MOTOR_QUANTITY] = {0}; // Temporary buffering for individual motor control

/**********************************************************************************
 * @brief     Send the outermost function of the CAN frame
 * @author    xx
 * @date      2024-12-23
 * @param     communication_obj_send
 * @param     pData
 * @param     Size
 * @return    int
 *********************************************************************************/
int send_can_message(struct communication_obj *communication_obj_send, uint8_t *pData, uint16_t Size)
{
    rt_mutex_take(communication_obj_send->communication_send_mutex, RT_WAITING_FOREVER);

    struct can_message msg;
    msg.id = 0x14;
    msg.len = Size;

    memcpy(msg.data, pData, Size);

    if (communication_obj_send->communication_send_mutex == RT_NULL)
    {
        return -1;
    }

    if (rt_mq_send(can_msg_queue, &msg, sizeof(msg)) != RT_EOK)
    {
        rt_mutex_release(communication_obj_send->communication_send_mutex);
        return -1;
    }

    rt_mutex_release(communication_obj_send->communication_send_mutex);
    return 0;
}

void reply_master_control(uint8_t num3, uint8_t num4, uint8_t num5, uint8_t num6, uint8_t num7, uint8_t num8)
{
    uint8_t data[8] = {0x04, 0x01, num3, num4, num5, num6, num7, num8};
    send_can_message(&communication_obj_t, data, sizeof(data));
}

uint8_t scan_mode = 1; // The sending data mode flag used for scanning once and scanning a row of codes
/**********************************************************************************
 * @brief     Scan code string upload function
 * @author    xx
 * @date      2024-12-23
 * @param     uart_buffer
 *********************************************************************************/
void send_can_frame(const rt_uint8_t *uart_buffer)
{
    uint8_t data[8], num = 0, variable = 0x00;
    uint8_t buffer_size = strlen((char *)uart_buffer) - 2;
    // debug_printf(LOG_TAG, "buffer_size=%d\n", buffer_size);
    data[0] = 0x04;
    data[1] = 0x01;
    data[2] = 0x00;
    if (scan_mode == 1)
    {
        data[3] = horizontal_par.current_tube_num;
        data[3] <<= 4;
        data[3] |= 0x03;
    }
    else if (scan_mode == 8)
    {
        data[3] = horizontal_par.current_tube_num;
        data[3] <<= 4;
        data[3] |= 0x0B;
    }
    else
    {
        debug_printf(LOG_TAG, "scan_mode select is error\n");
    }

    while (1)
    {
        if (buffer_size < 4)
        {
            variable = 0x05;
            variable <<= 4;
            variable |= 0x08;
            data[2] = variable;
            for (int i = 0; i < 4; i++)
            {
                if (buffer_size == 0)
                {
                    data[4 + i] = 0x00;
                }
                else
                {
                    data[4 + i] = *(uart_buffer + i);
                }
            }

            if (buffer_size % 4 != 0)
            {
                data[4 + buffer_size % 4] = 0xFF;
            }
            reply_master_control(data[2], data[3], data[4], data[5], data[6], data[7]);
            // debug_printf(LOG_TAG, "%x %x %x %x %x %x %x %x\n", data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);
            break;
        }
        else
        {
            variable |= 0x05;
            variable <<= 4;
            variable |= num++;
            data[2] = variable;
            for (int i = 0; i < 4; i++)
            {
                data[4 + i] = *(uart_buffer + i);
            }
            uart_buffer += 4;
            reply_master_control(data[2], data[3], data[4], data[5], data[6], data[7]);
            // debug_printf(LOG_TAG, "%x %x %x %x %x %x %x %x\n", data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);
            buffer_size -= 4;
        }
        variable = 0x00;
    }
}
/**********************************************************************************
 * @brief     send shanke sensor scan result
 * @author    xx
 * @date      2025-04-10
 * @param     tube_state
 * @param     mode 0 - one tube, 1 - all tubes
 *********************************************************************************/
void send_tube_state(uint8_t tube_state)
{
    uint8_t data[8] = {0x04, 0x01, 0x62, 0x6C, horizontal_par.current_tube_num, horizontal_par.tube_exist[horizontal_par.current_tube_num - 1], 0x00, 0xFF};
    send_can_message(&communication_obj_t, data, sizeof(data));
}
void send_tube_state_all(uint8_t *tube_state)
{
    uint8_t data[8] = {0x04, 0x01, 0x62, 0x6B, 0x00, 0x00, 0x00, 0xFF};
    uint8_t tube_num = 0;
    for (int i = 0; i < 4; i++)
    {
        data[4] = i + 1;
        data[5] = tube_state[tube_num];
        data[6] = tube_state[tube_num + 1];
        tube_num += 2;
        send_can_message(&communication_obj_t, data, sizeof(data));
    }
}
/**********************************************************************************
 * @brief     Parsing message data
 * @author    xx
 * @date      2024-10-08
 * @param     communication_obj_rx_decode
 *********************************************************************************/
static void communication_rx_message_decode(struct communication_obj *communication_obj_rx_decode)
{
    static uint8_t communication_buffer[8] = {0}; // Specific message data
    rt_mq_recv(communication_obj_rx_decode->communication_message_queue,
               communication_buffer, sizeof(communication_buffer),
               RT_WAITING_FOREVER);

    if ((communication_buffer[0] == MASTER_CONTROL_HEAD) && (communication_buffer[1] == PRETREATMENT_HEAD)) //&& (communication_buffer[2] == 0x64)
    {
        switch (communication_buffer[3])
        {
        case 0x01:
        {
            SEND_REPLY_IMMEDIATELY(0x01, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_RESET_ALL;
            break;
        }
        case 0x02:
        {
            SEND_REPLY_IMMEDIATELY(0x02, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SAMPLE_IN;
            break;
        }
        case 0x03:
        {
            horizontal_par.current_tube_num = communication_buffer[4];
            SEND_REPLY_IMMEDIATELY(0x03, horizontal_par.current_tube_num, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SCAN_CODE_ONE;
            break;
        }
        case 0x04:
        {
            horizontal_par.current_tube_num = communication_buffer[4];
            horizontal_par.shake_times = communication_buffer[5];
            SEND_REPLY_IMMEDIATELY(0x04, horizontal_par.current_tube_num, horizontal_par.shake_times, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SHAKE_START;
            break;
        }
        case 0x05:
        {
            horizontal_par.current_tube_num = communication_buffer[4];
            SEND_REPLY_IMMEDIATELY(0x05, horizontal_par.current_tube_num, horizontal_par.shake_times, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_COVER_REMOVE;
            break;
        }
        case 0x06:
        {
            SEND_REPLY_IMMEDIATELY(0x06, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_COVER_CLOSE;
            break;
        }
        case 0x07:
        {
            SEND_REPLY_IMMEDIATELY(0x07, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SAMPLE_OUT;
            break;
        }
        case 0x08:
        {
            SEND_REPLY_IMMEDIATELY(0x08, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SLEEP;
            break;
        }
        case 0x09:
        {
            SEND_REPLY_IMMEDIATELY(0x09, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SHAKE_STOP;
            break;
        }
        case 0x0A:
        {
            SEND_REPLY_IMMEDIATELY(0x0A, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_RESET_HORIZONTAL;
            break;
        }
        case 0x0B:
        {
            SEND_REPLY_IMMEDIATELY(0x0B, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SCAN_CODE_ALL;
            break;
        }
        case 0x0C:
        {
            SEND_REPLY_IMMEDIATELY(0x0C, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_RESET_SUCCESS;
            break;
        }
        case 0x0D:
        {
            SEND_REPLY_IMMEDIATELY(0x0D, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_RESET_NOT;
            break;
        }
        case 0x0E:
        {
            SEND_REPLY_IMMEDIATELY(0x0E, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_BEEP;
            break;
        }
        case 0x0F:
        {
            SEND_REPLY_IMMEDIATELY(0x0F, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_BEEP_ONCE;
            break;
        }
        case 0x10:
        {
            SEND_REPLY_IMMEDIATELY(0x10, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_TUBE_REPLACE;
            break;
        }
        case 0x11:
        {
            communication_obj_rx_decode->communication_instruction_t = T_VERSION;
            break;
        }
        case 0x12:
        {
            SEND_REPLY_IMMEDIATELY(0x12, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_BOOTLOADER;
            break;
        }
        case 0x33:
        {
            horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
            uint8_t data[3] = {0};
            memcpy(&data[0], &horizontal_par.encoder.current_position, 3);
            SEND_REPLY_IMMEDIATELY(0x33, data[0], data[1], data[2], 0xFF);
            communication_obj_rx_decode->communication_instruction_t = P_SCAN_HEAD_GET;
            break;
        }
        case 0x34:
        {
            horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
            uint8_t data[3] = {0};
            memcpy(&data[0], &horizontal_par.encoder.current_position, 3);
            SEND_REPLY_IMMEDIATELY(0x34, data[0], data[1], data[2], 0xFF);
            communication_obj_rx_decode->communication_instruction_t = P_SHAKE_GET;
            break;
        }
        case 0x35:
        {
            horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
            uint8_t data[3] = {0};
            memcpy(&data[0], &horizontal_par.encoder.current_position, 3);
            SEND_REPLY_IMMEDIATELY(0x35, data[0], data[1], data[2], 0xFF);
            communication_obj_rx_decode->communication_instruction_t = P_CAP_GET;
            break;
        }
        case 0x36:
        {
            horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
            uint8_t data[3] = {0};
            memcpy(&data[0], &horizontal_par.encoder.current_position, 3);
            SEND_REPLY_IMMEDIATELY(0x36, data[0], data[1], data[2], 0xFF);
            communication_obj_rx_decode->communication_instruction_t = P_SCAN_TAIL_GET;
            break;
        }
        case 0x37:
        {
            memcpy(&horizontal_par.scan_count, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &horizontal_par.scan_count, 3);
            SEND_REPLY_IMMEDIATELY(0x37, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_SCAN_HEAD_SET - 23);
            break;
        }
        case 0x38:
        {
            memcpy(&horizontal_par.shake_count, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &horizontal_par.shake_count, 3);
            SEND_REPLY_IMMEDIATELY(0x38, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_SHAKE_SET - 23);
            break;
        }
        case 0x39:
        {
            memcpy(&horizontal_par.cap_count, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &horizontal_par.cap_count, 3);
            SEND_REPLY_IMMEDIATELY(0x39, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_CAP_SET - 23);
            break;
        }
        case 0x3A:
        {
            memcpy(&horizontal_par.scan_count_8, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &horizontal_par.scan_count_8, 3);
            SEND_REPLY_IMMEDIATELY(0x3A, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_SCAN_TAIL_SET - 23);
            break;
        }
        case 0x3B:
        {
            memcpy(&firmware_parameter.Step_Injection, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Injection, 3);
            SEND_REPLY_IMMEDIATELY(0x3B, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_INJECTION_ADD - 23);
            break;
        }
        case 0x3C:
        {
            memcpy(&firmware_parameter.Step_Shake_Range, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Shake_Range, 3);
            SEND_REPLY_IMMEDIATELY(0x3C, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_SHAKE_Range - 23);
            break;
        }
        case 0x3D:
        {
            memcpy(&firmware_parameter.Step_Shake_Lift_Get_Toss, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Shake_Lift_Get_Toss, 3);
            SEND_REPLY_IMMEDIATELY(0x3D, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_SHAKE_LIFT_GET_TOSS - 23);
            break;
        }
        case 0x3E:
        {
            memcpy(&firmware_parameter.Step_Shake_Inside_Get_Toss, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Shake_Inside_Get_Toss, 3);
            SEND_REPLY_IMMEDIATELY(0x3E, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_SHAKE_INSIDE_GET_TOSS - 23);
            break;
        }
        case 0x3F:
        {
            memcpy(&firmware_parameter.Step_Uncap_Lift_Get_Lid, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Uncap_Lift_Get_Lid, 3);
            SEND_REPLY_IMMEDIATELY(0x3F, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_UNCAPP_LIFT_GET_LID - 23);
            break;
        }
        case 0x40:
        {
            memcpy(&firmware_parameter.Step_Uncap_Lift_Close_Lid, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Uncap_Lift_Close_Lid, 3);
            SEND_REPLY_IMMEDIATELY(0x40, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_UNCAPP_LIFT_CLOSE_LID - 23);
            break;
        }
        case 0x41:
        {
            memcpy(&firmware_parameter.Step_Uncap_Close_Gripper, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Uncap_Close_Gripper, 3);
            SEND_REPLY_IMMEDIATELY(0x41, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_UNCAPP_CLOSE_GRIPPER - 23);
            break;
        }
        case 0x42:
        {
            memcpy(&firmware_parameter.Step_Uncap_Inside_Get_Lid, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Uncap_Inside_Get_Lid, 3);
            SEND_REPLY_IMMEDIATELY(0x42, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_UNCAPP_INSIDE_GET_LID - 23);
            break;
        }
        case 0x43:
        {
            memcpy(&firmware_parameter.Step_Extraction, &communication_buffer[4], 3);
            uint8_t data[3] = {0};
            memcpy(&data[0], &firmware_parameter.Step_Extraction, 3);
            SEND_REPLY_IMMEDIATELY(0x43, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag |= 1 << (P_EXTRACTION_ADD - 23);
            break;
        }
        case 0x50:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_SAMPLE_IN], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x50, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_INJECTION;
            break;
        }
        case 0x51:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_HORIZONTAL], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x51, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_HORIZONTAL;
            break;
        }
        case 0x52:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_SCAN_CAM], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x52, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_SCAN_CAM;
            break;
        }
        case 0x53:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_SCAN_ROTATION], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x53, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_SCAN_ROTATION;
            break;
        }
        case 0x54:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_SHAKE_FRONT_BEHIND], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x54, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_SHAKE_FORWARD_BACKWARD;
            break;
        }
        case 0x55:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_SHAKE_LIFT], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x55, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_SHAKE_LIFT;
            break;
        }
        case 0x56:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_CAP_FRONT_BEHIND], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x56, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_CAP_FORWARD_BACKWARD;
            break;
        }
        case 0x57:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_CAP_LIFT], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x57, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_CAP_LIFT;
            break;
        }
        case 0x58:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_CAP_GRIPPER], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x58, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_CAP_GRIPPER;
            break;
        }
        case 0x59:
        {
            memcpy(&communication_motor_ctrl_buff[MOTOR_SAMPLE_OUT], &communication_buffer[4], 3);
            SEND_REPLY_IMMEDIATELY(0x59, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_MOTOR_EXTRACTION;
            break;
        }
        case 0x5A:
        {
            SEND_REPLY_IMMEDIATELY(0x5A, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_SCAN;
            break;
        }
        case 0x60:
        {
            SEND_REPLY_IMMEDIATELY(0x60, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_INJECTION;
            break;
        }
        case 0x61:
        {
            SEND_REPLY_IMMEDIATELY(0x61, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_SCAN_CAM;
            break;
        }
        case 0x62:
        {
            SEND_REPLY_IMMEDIATELY(0x62, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_SCAN_ROTATION;
            break;
        }
        case 0x63:
        {
            SEND_REPLY_IMMEDIATELY(0x63, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_SHAKE_FORWARD_BACKWARD;
            break;
        }
        case 0x64:
        {
            SEND_REPLY_IMMEDIATELY(0x64, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_SHAKE_LIFT;
            break;
        }
        case 0x65:
        {
            SEND_REPLY_IMMEDIATELY(0x65, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_CAP_FORWARD_BACKWARD;
            break;
        }
        case 0x66:
        {
            SEND_REPLY_IMMEDIATELY(0x66, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_CAP_LIFT;
            break;
        }
        case 0x67:
        {
            SEND_REPLY_IMMEDIATELY(0x67, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_CAP_GRIPPER;
            break;
        }
        case 0x68:
        {
            SEND_REPLY_IMMEDIATELY(0x68, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_EXTRACTION;
            break;
        }
        case 0x69:
        {
            SEND_REPLY_IMMEDIATELY(0x69, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_HORIZONTAL;
            break;
        }
        case 0x6A:
        {
            SEND_REPLY_IMMEDIATELY(0x6A, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = A_RESET_SHAKE_LIFT_SENSOR;
            break;
        }
#if USE_SHAKE_TUBE_SENSOR
        case 0x6C:
        {
            horizontal_par.current_tube_num = communication_buffer[4];
            SEND_REPLY_IMMEDIATELY(0x6C, communication_buffer[4], 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SHAKE_SENSOR_SCAN;
            break;
        }
        case 0x6B:
        {
            SEND_REPLY_IMMEDIATELY(0x6B, 0x00, 0x00, 0x00, 0xFF);
            communication_obj_rx_decode->communication_instruction_t = T_SHAKE_SENSOR_SCAN_ALL;
            break;
        }
#endif
        default:
        {
            communication_obj_rx_decode->communication_instruction_t = T_NO_INSTRUCTION;
            break;
        }
        }
    }
}

/* 根据指令触发相关事件 */
static void communication_assignment(struct communication_obj *communication_obj_assignment)
{
    if (communication_assignment_flag)
    {
        if (communication_assignment_flag & (1 << P_SCAN_HEAD_SET - 23))
        {
            SEND_REPLY_FINISH(0x37, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_SCAN_HEAD_SET - 23);
        }

        if (communication_assignment_flag & (1 << P_SHAKE_SET - 23))
        {
            SEND_REPLY_FINISH(0x38, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_SHAKE_SET - 23);
        }

        if (communication_assignment_flag & (1 << P_CAP_SET - 23))
        {
            SEND_REPLY_FINISH(0x39, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_CAP_SET - 23);
        }

        if (communication_assignment_flag & (1 << P_SCAN_TAIL_SET - 23))
        {
            SEND_REPLY_FINISH(0x3A, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_SCAN_TAIL_SET - 23);
        }

        if (communication_assignment_flag & (1 << P_INJECTION_ADD - 23))
        {
            SEND_REPLY_FINISH(0x3B, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_INJECTION_ADD - 23);
        }

        if (communication_assignment_flag & (1 << P_SHAKE_Range - 23))
        {
            SEND_REPLY_FINISH(0x3C, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_SHAKE_Range - 23);
        }

        if (communication_assignment_flag & (1 << P_SHAKE_LIFT_GET_TOSS - 23))
        {
            SEND_REPLY_FINISH(0x3D, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_SHAKE_LIFT_GET_TOSS - 23);
        }

        if (communication_assignment_flag & (1 << P_SHAKE_INSIDE_GET_TOSS - 23))
        {
            SEND_REPLY_FINISH(0x3E, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_SHAKE_INSIDE_GET_TOSS - 23);
        }

        if (communication_assignment_flag & (1 << P_UNCAPP_LIFT_GET_LID - 23))
        {
            SEND_REPLY_FINISH(0x3F, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_UNCAPP_LIFT_GET_LID - 23);
        }

        if (communication_assignment_flag & (1 << P_UNCAPP_LIFT_CLOSE_LID - 23))
        {
            SEND_REPLY_FINISH(0x40, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_UNCAPP_LIFT_CLOSE_LID - 23);
        }

        if (communication_assignment_flag & (1 << P_UNCAPP_CLOSE_GRIPPER - 23))
        {
            SEND_REPLY_FINISH(0x41, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_UNCAPP_CLOSE_GRIPPER - 23);
        }

        if (communication_assignment_flag & (1 << P_UNCAPP_INSIDE_GET_LID - 23))
        {
            SEND_REPLY_FINISH(0x42, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_UNCAPP_INSIDE_GET_LID - 23);
        }

        if (communication_assignment_flag & (1 << P_EXTRACTION_ADD - 23))
        {
            SEND_REPLY_FINISH(0x43, 0x00, 0x00, 0x00, 0xFF);
            communication_assignment_flag &= (0 << P_EXTRACTION_ADD - 23);
        }
    }

    switch (communication_obj_assignment->communication_instruction_t)
    {
    case T_RESET_ALL:
    {
        debug_printf(LOG_TAG, "order is T_RESTART_ALL\n");
        rt_event_send(process_event, RESET_EVENT_ALL);
        break;
    }
    case T_SAMPLE_IN:
    {
        debug_printf(LOG_TAG, "order is T_SAMPLE_IN\n");
        rt_event_send(process_event, PROCESS_EVENT_SAMPLE_IN);
        break;
    }

    case T_SCAN_CODE_ONE:
    {
        debug_printf(LOG_TAG, "order is T_SCAN_CODE_ONE\n");
        rt_event_send(process_event, PROCESS_EVENT_SCAN_CODE);
        break;
    }

    case T_SCAN_CODE_ALL:
    {
        debug_printf(LOG_TAG, "order is T_SCAN_CODE_ALL\n");
        rt_event_send(process_event, PROCESS_EVENT_SCAN_CODE_ALL);
        break;
    }

    case T_SHAKE_START:
    {
        debug_printf(LOG_TAG, "order is T_SHAKE_START\n");
        rt_event_send(process_event, PROCESS_EVENT_SHAKE_START);
        break;
    }

    case T_SHAKE_STOP:
    {
        debug_printf(LOG_TAG, "order is T_SHAKE_STOP\n");
        rt_event_send(process_event, PROCESS_EVENT_SHAKE_STOP);
        break;
    }

    case T_COVER_REMOVE:
    {
        debug_printf(LOG_TAG, "order is T_COVER_REMOVE\n");
        rt_event_send(process_event, PROCESS_EVENT_COVER_REMOVE);
        break;
    }

    case T_COVER_CLOSE:
    {
        debug_printf(LOG_TAG, "order is T_COVER_CLOSE\n");
        rt_event_send(process_event, PROCESS_EVENT_COVER_CLOSE);
        break;
    }

    case T_SAMPLE_OUT:
    {
        debug_printf(LOG_TAG, "order is T_SAMPLE_OUT\n");
        rt_event_send(process_event, PROCESS_EVENT_SAMPLE_OUT);
        break;
    }

    case T_RESET_HORIZONTAL:
    {
        debug_printf(LOG_TAG, "order is T_RESET_HORIZONTAL\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_HORIZONTAL);
        rt_thread_mdelay(2000);
        SEND_REPLY_FINISH(0x0A, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case T_TUBE_REPLACE:
    {
        debug_printf(LOG_TAG, "order is T_TUBE_REPLACE\n");
        break;
    }

    case T_REQUEST_STATE:
    {
        debug_printf(LOG_TAG, "order is T_REQUEST_STATE\n");
        break;
    }

    case T_RESET_NOT:
    {
        debug_printf(LOG_TAG, "order is T_RESET_NOT\n");
        break;
    }

    case T_VERSION:
    {
        debug_printf(LOG_TAG, "order is T_VERSION\n");
        uint8_t data[] = SOFTWARE_VERSION_DATA;
        send_can_message(&communication_obj_t, data, sizeof(data));
        break;
    }

    case T_BOOTLOADER:
    {
        // debug_printf(LOG_TAG, "order is T_BOOTLOADER\n");
        // test_write(UPDATA_STATE, UPDATA_ON);
        // HAL_NVIC_SystemReset();
        break;
    }

    case T_BEEP:
    {
        debug_printf(LOG_TAG, "order is T_BEEP\n");
        rt_sem_release(beep_sem);
        SEND_REPLY_FINISH(0x0E, 0xFF, 0x00, 0x00, 0x00);
        break;
    }

    case T_BEEP_ONCE:
    {
        debug_printf(LOG_TAG, "order is T_BEEP_ONCE\n");
        rt_sem_release(beep_sem);
        SEND_REPLY_FINISH(0x0F, 0xFF, 0x00, 0x00, 0x00);
        break;
    }

    case T_RESET_SUCCESS:
    {
        debug_printf(LOG_TAG, "order is T_RESET_SUCCESS\n");
        break;
    }

    case T_SLEEP:
    {
        debug_printf(LOG_TAG, "order is T_SLEEP\n");
        rt_event_send(process_event, PROCESS_EVENT_SLEEP);
        break;
    }
#if USE_SHAKE_TUBE_SENSOR
    case T_SHAKE_SENSOR_SCAN:
    {
        debug_printf(LOG_TAG, "order is T_SHAKE_SENSOR_SCAN\n");
        rt_event_send(process_event, PROCESS_EVENT_SHAKE_SENSOR_SCAN);
        break;
    }

    case T_SHAKE_SENSOR_SCAN_ALL:
    {
        debug_printf(LOG_TAG, "order is T_SHAKE_SENSOR_SCAN_ALL\n");
        rt_event_send(process_event, PROCESS_EVENT_SHAKE_SENSOR_SCAN_ALL);
        break;
    }
#endif
    case P_SCAN_HEAD_GET:
    {
        debug_printf(LOG_TAG, "order is P_SCAN_HEAD_GET\n");
        uint8_t data[3] = {0};
        memcpy(&data[0], &horizontal_par.encoder.current_position, 3);
        SEND_REPLY_FINISH(0x33, data[0], data[1], data[2], 0xFF);
        break;
    }

    case P_SCAN_TAIL_GET:
    {
        debug_printf(LOG_TAG, "order is P_SCAN_TAIL_GET\n");
        uint8_t data[3] = {0};
        memcpy(&data[0], &horizontal_par.encoder.current_position, 3);
        SEND_REPLY_FINISH(0x36, data[0], data[1], data[2], 0xFF);
        break;
    }

    case P_SHAKE_GET:
    {
        debug_printf(LOG_TAG, "order is P_SHAKE_GET\n");
        uint8_t data[3] = {0};
        memcpy(&data[0], &horizontal_par.encoder.current_position, 3);
        SEND_REPLY_FINISH(0x34, data[0], data[1], data[2], 0xFF);
        break;
    }

    case P_CAP_GET:
    {
        debug_printf(LOG_TAG, "order is P_CAP_GET\n");
        uint8_t data[3] = {0};
        memcpy(&data[0], &horizontal_par.encoder.current_position, 3);
        SEND_REPLY_FINISH(0x35, data[0], data[1], data[2], 0xFF);
        break;
    }

    case A_MOTOR_INJECTION:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_INJECTION\n");
        DIR dir = CCW;
        if ((communication_motor_ctrl_buff[MOTOR_SAMPLE_IN] >> 23) & 0x01 == 1)
        {
            dir = DIR_MOTOR_SAMPLE_IN_BEHIND;
        }
        else
        {
            dir = DIR_MOTOR_SAMPLE_IN_FRONT;
        }
        communication_motor_ctrl_buff[MOTOR_SAMPLE_IN] <<= 9;
        communication_motor_ctrl_buff[MOTOR_SAMPLE_IN] >>= 9;
        motor_movement_ctrl(&motor_sample_in, dir, ON, communication_motor_ctrl_buff[MOTOR_SAMPLE_IN], OFF);
        SEND_REPLY_FINISH(0x50, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_HORIZONTAL:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_HORIZONTAL\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_HORIZONTAL] >> 23 & 0x01 == 1)
        {
            dir = DIR_MOTOR_HORIZONTAL_RIGHT;
        }
        else
        {
            dir = DIR_MOTOR_HORIZONTAL_LEFT;
        }
        communication_motor_ctrl_buff[MOTOR_HORIZONTAL] <<= 9;
        communication_motor_ctrl_buff[MOTOR_HORIZONTAL] >>= 9;
        motor_movement_ctrl(&motor_horizontal, dir, ON, communication_motor_ctrl_buff[MOTOR_HORIZONTAL], OFF);
        SEND_REPLY_FINISH(0x51, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_SCAN_CAM:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_SCAN_CAM\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_SCAN_CAM] >> 23 & 0x01 == 1)
        {
            dir = DIR_MOTOR_SCAN_CAM_FRONT;
        }
        else
        {
            dir = DIR_MOTOR_SCAN_CAM_BEHIND;
        }
        communication_motor_ctrl_buff[MOTOR_SCAN_CAM] <<= 9;
        communication_motor_ctrl_buff[MOTOR_SCAN_CAM] >>= 9;
        motor_movement_ctrl(&motor_scan_cam, dir, ON, communication_motor_ctrl_buff[MOTOR_SCAN_CAM], OFF);
        SEND_REPLY_FINISH(0x52, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_SCAN_ROTATION:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_SCAN_ROTATION\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_SCAN_ROTATION] >> 23 & 0x01 == 1)
        {
            dir = CW;
        }
        else
        {
            dir = CCW;
        }
        communication_motor_ctrl_buff[MOTOR_SCAN_ROTATION] <<= 9;
        communication_motor_ctrl_buff[MOTOR_SCAN_ROTATION] >>= 9;
        motor_movement_ctrl(&motor_scan_rotation, dir, ON, communication_motor_ctrl_buff[MOTOR_SCAN_ROTATION], OFF);
        SEND_REPLY_FINISH(0x53, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_SHAKE_FORWARD_BACKWARD:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_SHAKE_FORWARD_BACKWARD\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_SHAKE_FRONT_BEHIND] >> 23 & 0x01 == 1)
        {
            dir = DIR_MOTOR_SHAKE_F_B_BEHIND;
        }
        else
        {
            dir = DIR_MOTOR_SHAKE_F_B_FRONT;
        }
        communication_motor_ctrl_buff[MOTOR_SHAKE_FRONT_BEHIND] <<= 9;
        communication_motor_ctrl_buff[MOTOR_SHAKE_FRONT_BEHIND] >>= 9;
        motor_movement_ctrl(&motor_shake_front_behind, dir, ON, communication_motor_ctrl_buff[MOTOR_SHAKE_FRONT_BEHIND], OFF);
        SEND_REPLY_FINISH(0x54, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_SHAKE_LIFT:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_SHAKE_LIFT\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_SHAKE_LIFT] >> 23 & 0x01 == 1)
        {
            dir = DIR_MOTOR_SHAKE_LIFT_DOWN;
        }
        else
        {
            dir = DIR_MOTOR_SHAKE_LIFT_TOP;
        }
        communication_motor_ctrl_buff[MOTOR_SHAKE_LIFT] <<= 9;
        communication_motor_ctrl_buff[MOTOR_SHAKE_LIFT] >>= 9;
        motor_movement_ctrl(&motor_shake_lift, dir, ON, communication_motor_ctrl_buff[MOTOR_SHAKE_LIFT], OFF);
        SEND_REPLY_FINISH(0x55, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_CAP_FORWARD_BACKWARD:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_CAP_FORWARD_BACKWARD\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_CAP_FRONT_BEHIND] >> 23 & 0x01 == 1)
        {
            dir = DIR_MOTOR_CAP_F_B_BEHIND;
        }
        else
        {
            dir = DIR_MOTOR_CAP_F_B_FRONT;
        }
        communication_motor_ctrl_buff[MOTOR_CAP_FRONT_BEHIND] <<= 9;
        communication_motor_ctrl_buff[MOTOR_CAP_FRONT_BEHIND] >>= 9;
        motor_movement_ctrl(&motor_cap_front_behind, dir, ON, communication_motor_ctrl_buff[MOTOR_CAP_FRONT_BEHIND], OFF);
        SEND_REPLY_FINISH(0x56, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_CAP_LIFT:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_CAP_LIFT\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_CAP_LIFT] >> 23 & 0x01 == 1)
        {
            dir = DIR_MOTOR_CAP_LIFT_TOP;
        }
        else
        {
            dir = DIR_MOTOR_CAP_LIFT_DOWN;
        }
        communication_motor_ctrl_buff[MOTOR_CAP_LIFT] <<= 9;
        communication_motor_ctrl_buff[MOTOR_CAP_LIFT] >>= 9;
        motor_movement_ctrl(&motor_cap_lift, dir, ON, communication_motor_ctrl_buff[MOTOR_CAP_LIFT], OFF);
        SEND_REPLY_FINISH(0x57, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_CAP_GRIPPER:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_CAP_GRIPPER\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_CAP_GRIPPER] >> 23 & 0x01 == 1)
        {
            dir = DIR_MOTOR_CAP_GRIPPER_CLOSE;
        }
        else
        {
            dir = DIR_MOTOR_CAP_GRIPPER_RELEASE;
        }
        communication_motor_ctrl_buff[MOTOR_CAP_GRIPPER] <<= 9;
        communication_motor_ctrl_buff[MOTOR_CAP_GRIPPER] >>= 9;
        motor_movement_ctrl(&motor_cap_gripper, dir, ON, communication_motor_ctrl_buff[MOTOR_CAP_GRIPPER], OFF);
        SEND_REPLY_FINISH(0x58, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_MOTOR_EXTRACTION:
    {
        debug_printf(LOG_TAG, "order is A_MOTOR_EXTRACTION\n");
        DIR dir = CCW;
        if (communication_motor_ctrl_buff[MOTOR_SAMPLE_OUT] >> 23 & 0x01 == 1)
        {
            dir = DIR_MOTOR_SAMPLE_OUT_FRONT;
        }
        else
        {
            dir = DIR_MOTOR_SAMPLE_OUT_BEHIND;
        }
        communication_motor_ctrl_buff[MOTOR_SAMPLE_OUT] <<= 9;
        communication_motor_ctrl_buff[MOTOR_SAMPLE_OUT] >>= 9;
        motor_movement_ctrl(&motor_sample_out, dir, ON, communication_motor_ctrl_buff[MOTOR_SAMPLE_OUT], OFF);
        SEND_REPLY_FINISH(0x59, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_SCAN:
    {
        debug_printf(LOG_TAG, "order is A_SCAN\n");
        rt_event_send(camera_event, CAMERA_EVENT_SCAN_TUBE);
        SEND_REPLY_FINISH(0x5A, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_RESET_INJECTION:
    {
        debug_printf(LOG_TAG, "order is A_RESET_INJECTION\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_SAMPLE_IN);
        break;
    }

    case A_RESET_SCAN_CAM:
    {
        debug_printf(LOG_TAG, "order is A_RESET_SCAN_CAM\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_SCAN_CAM);
        SEND_REPLY_FINISH(0x61, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_RESET_SCAN_ROTATION:
    {
        debug_printf(LOG_TAG, "order is A_RESET_SCAN_ROTATION\n");
        motor_movement_ctrl(&motor_scan_rotation, CCW, ON, SPR, OFF);
        rt_thread_mdelay(1500);
        SEND_REPLY_FINISH(0x62, 0x00, 0x00, 0x00, 0xFF);
        break;
    }

    case A_RESET_SHAKE_FORWARD_BACKWARD:
    {
        debug_printf(LOG_TAG, "order is A_RESET_SHAKE_FORWARD_BACKWARD\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_SHAKE_FORWARD_BACKWARD);
        break;
    }

    case A_RESET_SHAKE_LIFT:
    {
        debug_printf(LOG_TAG, "order is A_RESET_SHAKE_LIFT\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_SHAKE_LIFT);
        break;
    }

    case A_RESET_CAP_FORWARD_BACKWARD:
    {
        debug_printf(LOG_TAG, "order is A_RESET_CAP_FORWARD_BACKWARD\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_CAP_FRONT_BEHIND);
        break;
    }

    case A_RESET_CAP_LIFT:
    {
        debug_printf(LOG_TAG, "order is A_RESET_CAP_LIFT\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_CAP_LIFT);
        break;
    }

    case A_RESET_CAP_GRIPPER:
    {
        debug_printf(LOG_TAG, "order is A_RESET_CAP_GRIPPER\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_CAP_GRIPPER);
        break;
    }

    case A_RESET_EXTRACTION:
    {
        debug_printf(LOG_TAG, "order is A_RESET_EXTRACTION\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_SAMPLE_OUT);
        break;
    }

    case A_RESET_HORIZONTAL:
    {
        debug_printf(LOG_TAG, "order is A_RESET_HORIZONTAL\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_HORIZONTAL);
        break;
    }
    case A_RESET_SHAKE_LIFT_SENSOR:
    {
        debug_printf(LOG_TAG, "order is A_RESET_SHAKE_LIFT_SENSOR\n");
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_SHAKE_LIFT_SENSOR);
        break;
    }
    default:
    {
        break;
    }
    }
    communication_obj_assignment->communication_instruction_t = T_NO_INSTRUCTION;
}

static void communication_thread_entry(void *arg)
{
    while (1)
    {
        communication_rx_message_decode(&communication_obj_t);
        communication_assignment(&communication_obj_t);
    }
}

static int communication_thread_init(void)
{
    communication_thread_id = rt_thread_create(COMMUNICATION_THREAD_NAME,
                                               communication_thread_entry, RT_NULL,
                                               COMMUNICATION_STACK_SIZE,
                                               COMMUNICATION_PRIORITY,
                                               COMMUNICATION_TIMESLICE);
    if (communication_thread_id != RT_NULL)
    {
        rt_thread_startup(communication_thread_id);
    }
    else
    {
        debug_error(LOG_TAG, "Failed to create communication thread.\n");
        return -1;
    }

    return 0;
}

INIT_APP_EXPORT(communication_thread_init);

static int bsp_communication_init(void)
{
    communication_obj_t.communication_message_queue = rt_mq_create("communication", 8, 128, RT_IPC_FLAG_PRIO);
    if (communication_obj_t.communication_message_queue == RT_NULL)
    {
        debug_error(LOG_TAG, "communication mq create error.\n");
        return -1;
    }

    communication_obj_t.communication_send_mutex = rt_mutex_create("communication send", RT_IPC_FLAG_PRIO);
    if (communication_obj_t.communication_send_mutex == RT_NULL)
    {
        debug_error(LOG_TAG, "communication send mutex create error\n");
        return -1;
    }
    communication_obj_t.communication_instruction_t = T_NO_INSTRUCTION;
    return 0;
}

INIT_DEVICE_EXPORT(bsp_communication_init);
#define UPGRADE_FLAG_VALUE (0xDEADBEEF)
#define RTC_BKP_DR0_ADDR (0x40002850)
/**********************************************************************************
 * @brief     Receive CAN message callback function
 * @author    xx
 * @date      2024-12-23
 * @param     hcan
 *********************************************************************************/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
    {
        Error_Handler();
    }
    if ((RxHeader.IDE == CAN_ID_EXT) &&
        (RxHeader.ExtId == 0x66A) &&
        (RxData[0] == 0xFF) &&
        (RxHeader.DLC == 2))
    {
        __HAL_RCC_PWR_CLK_ENABLE();
        PWR->CR |= PWR_CR_DBP;
        __HAL_RCC_RTC_ENABLE();
        *(volatile uint32_t *)RTC_BKP_DR0_ADDR = UPGRADE_FLAG_VALUE;
        #define SCB_AIRCR (*(volatile unsigned long *)0xE000ED0C)
  #define SCB_RESET_VALUE 0x05FA0004
  SCB_AIRCR = SCB_RESET_VALUE;
    }
    if (rt_mq_send(communication_obj_t.communication_message_queue, RxData, sizeof(RxData)) != RT_EOK)
    {
        debug_error(LOG_TAG, "Failed to send to message queue.\n");
    }
}
