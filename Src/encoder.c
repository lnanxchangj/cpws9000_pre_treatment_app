#include "encoder.h"
#include "motor.h"

#define LOG_TAG "encoder:"

static int encoder_init(void)
{
    __HAL_TIM_CLEAR_FLAG(ENCODER_TIMER, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(ENCODER_TIMER) != HAL_OK)
    {
        debug_error(LOG_TAG, "ERROR: Unable to start TIM timer ENCODER_TIMER\n");
    }
    if (HAL_TIM_Encoder_Start_IT(ENCODER_TIMER, TIM_CHANNEL_ALL) != HAL_OK)
    {
        debug_error(LOG_TAG, "ERROR: Unable to start TIM timer IT ENCODER_TIMER\n");
    }
    return 0;
}
INIT_DEVICE_EXPORT(encoder_init);

static rt_thread_t encoder_thread_id = RT_NULL;
rt_event_t encoder_event;

void encoder_thread_entry(void *parameter)
{
    rt_uint32_t recv_event;

    while (1)
    {
        if (rt_event_recv(encoder_event, 0xFFFFFFFF,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          10, &recv_event) == RT_EOK)
        {
            if (recv_event & MOTOR_EVENT_HORIZONTAL_SCAN)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_SCAN\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0);
                DIR direction = DIR_MOTOR_HORIZONTAL_LEFT;
                encoder_error_step = motor_horizontal.step_count;
                horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                horizontal_par.encoder.last_position = horizontal_par.encoder.current_position;
                horizontal_par.encoder.position_difference = (horizontal_par.scan_count - horizontal_par.encoder.current_position);
                if (horizontal_par.encoder.position_difference <= 0 - ENCODER_ERROR_RANGE)
                {
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference);
                    direction = DIR_MOTOR_HORIZONTAL_RIGHT;
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference) * 1.6f;
                    horizontal_par.encoder.position_difference -= (horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 152.4f;
                }
                else
                {
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference) * 1.6f;
                    horizontal_par.encoder.position_difference += (horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 152.4f;
                }
                if (horizontal_par.encoder.position_difference <= 0 - ENCODER_ERROR_RANGE)
                {
                    direction = DIR_MOTOR_HORIZONTAL_LEFT;
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference);
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference);
                }
                else if (horizontal_par.encoder.position_difference >= 0 + ENCODER_ERROR_RANGE)
                {
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference);
                }
                encoder_error_decation_flag = 1;
            }
            else if (recv_event & MOTOR_EVENT_HORIZONTAL_SHAKE)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_SHAKE\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0);
                enum DIR direction = DIR_MOTOR_HORIZONTAL_LEFT;
                encoder_error_step = motor_horizontal.step_count;
                horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                horizontal_par.encoder.last_position = horizontal_par.encoder.current_position;
                horizontal_par.encoder.position_difference = (horizontal_par.shake_count - horizontal_par.encoder.current_position);
                if (horizontal_par.encoder.position_difference <= 0 - ENCODER_ERROR_RANGE)
                {
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference);
                    direction = DIR_MOTOR_HORIZONTAL_RIGHT;
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference) * 1.6f;
                    horizontal_par.encoder.position_difference -= (horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 152.4f;
                }
                else
                {
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference) * 1.6f;
                    horizontal_par.encoder.position_difference += (horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 152.4f;
                }
                if (horizontal_par.encoder.position_difference <= 0 - ENCODER_ERROR_RANGE)
                {
                    direction = DIR_MOTOR_HORIZONTAL_LEFT;
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference);
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference);
                }
                else if (horizontal_par.encoder.position_difference >= 0 + ENCODER_ERROR_RANGE)
                {
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference);
                }
                encoder_error_decation_flag = 1;
            }
            else if (recv_event & MOTOR_EVENT_HORIZONTAL_CAP)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_CAP\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0);
                enum DIR direction = DIR_MOTOR_HORIZONTAL_LEFT;
                encoder_error_step = motor_horizontal.step_count;
                horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                horizontal_par.encoder.last_position = horizontal_par.encoder.current_position;
                horizontal_par.encoder.position_difference = (horizontal_par.cap_count - horizontal_par.encoder.current_position);
                if (horizontal_par.encoder.position_difference <= 0 - ENCODER_ERROR_RANGE)
                {
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference);
                    direction = DIR_MOTOR_HORIZONTAL_RIGHT;
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference) * 1.6f;
                    horizontal_par.encoder.position_difference -= (horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 152.4f;
                }
                else
                {
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference) * 1.6f;
                    horizontal_par.encoder.position_difference += (horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 152.4f;
                }
                if (horizontal_par.encoder.position_difference <= 0 - ENCODER_ERROR_RANGE)
                {
                    direction = DIR_MOTOR_HORIZONTAL_LEFT;
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference);
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference);
                }
                else if (horizontal_par.encoder.position_difference >= 0 + ENCODER_ERROR_RANGE)
                {
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference);
                }
                encoder_error_decation_flag = 1;
            }
            else if (recv_event & MOTOR_EVENT_HORIZONTAL_INTAKE)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_INTAKE\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0);
                enum DIR direction = DIR_MOTOR_HORIZONTAL_LEFT;
                encoder_error_step = motor_horizontal.step_count;
                horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                horizontal_par.encoder.last_position = horizontal_par.encoder.current_position;
                horizontal_par.encoder.position_difference = (horizontal_par.cap_count - 6750 - horizontal_par.encoder.current_position);
                if (horizontal_par.encoder.position_difference <= 0 - ENCODER_ERROR_RANGE)
                {
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference);
                    direction = DIR_MOTOR_HORIZONTAL_RIGHT;
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference) * 1.6f;
                    horizontal_par.encoder.position_difference -= (horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 152.4f;
                }
                else
                {
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference) * 1.6f;
                    horizontal_par.encoder.position_difference += (horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 152.4f;
                }
                if (horizontal_par.encoder.position_difference <= 0 - ENCODER_ERROR_RANGE)
                {
                    direction = DIR_MOTOR_HORIZONTAL_LEFT;
                    horizontal_par.encoder.position_difference = abs(horizontal_par.encoder.position_difference);
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference);
                }
                else if (horizontal_par.encoder.position_difference >= 0 + ENCODER_ERROR_RANGE)
                {
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference);
                }
                encoder_error_decation_flag = 1;
            }
        }
    }
}
static int encoder_thread_init(void)
{
    encoder_event = rt_event_create("encoder_event", RT_IPC_FLAG_FIFO);
    if (encoder_event == RT_NULL)
    {
        debug_printf(LOG_TAG, "Failed to create event object.\n");
        return -1;
    }

    encoder_thread_id = rt_thread_create("encoder_thread",
                                       encoder_thread_entry, RT_NULL,
                                       512,
                                       10,
                                       10);
    if (encoder_thread_id != NULL)
    {
        rt_thread_startup(encoder_thread_id);
    }
    else
    {
        return -1;
    }
    return 0;
}
INIT_APP_EXPORT(encoder_thread_init);
