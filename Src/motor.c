#include "motor.h"
#include "sensor.h"
#include "math.h"
#include "communication.h"

#define LOG_TAG "motor:"

motor_t motor_sample_in = {
    .group_dir = MOTOR_SAMPLE_IN_DIR_GROUP,
    .group_en = MOTOR_SAMPLE_IN_EN_GROUP,
    .group_step = MOTOR_SAMPLE_IN_STEP_GROUP,
    .pin_dir = MOTOR_SAMPLE_IN_DIR_PIN,
    .pin_en = MOTOR_SAMPLE_IN_EN_PIN,
    .pin_step = MOTOR_SAMPLE_IN_STEP_PIN,
    .timer = MOTOR_SAMPLE_IN_TIM,
    .pwm_channel = MOTOR_SAMPLE_IN_TIM_CH,
    .speed = 60,
    .accel = 100,
    .decel = 150,
};
motor_t motor_sample_out = {
    .group_dir = MOTOR_SAMPLE_OUT_DIR_GROUP,
    .group_en = MOTOR_SAMPLE_OUT_EN_GROUP,
    .group_step = MOTOR_SAMPLE_OUT_STEP_GROUP,
    .pin_dir = MOTOR_SAMPLE_OUT_DIR_PIN,
    .pin_en = MOTOR_SAMPLE_OUT_EN_PIN,
    .pin_step = MOTOR_SAMPLE_OUT_STEP_PIN,
    .timer = MOTOR_SAMPLE_OUT_TIM,
    .pwm_channel = MOTOR_SAMPLE_OUT_TIM_CH,
    .speed = 50,
    .accel = 50,
    .decel = 100,
};
motor_t motor_scan_rotation = {
    .group_dir = MOTOR_SCAN_ROTATION_DIR_GROUP,
    .group_en = MOTOR_SCAN_ROTATION_EN_GROUP,
    .group_step = MOTOR_SCAN_ROTATION_STEP_GROUP,
    .pin_dir = MOTOR_SCAN_ROTATION_DIR_PIN,
    .pin_en = MOTOR_SCAN_ROTATION_EN_PIN,
    .pin_step = MOTOR_SCAN_ROTATION_STEP_PIN,
    .timer = MOTOR_SCAN_ROTATION_TIM,
    .pwm_channel = MOTOR_SCAN_ROTATION_TIM_CH,
    .speed = 100,
    .accel = 300,
    .decel = 300,
};
motor_t motor_scan_cam = {
    .group_dir = MOTOR_SCAN_CAM_DIR_GROUP,
    .group_en = MOTOR_SCAN_CAM_EN_GROUP,
    .group_step = MOTOR_SCAN_CAM_STEP_GROUP,
    .pin_dir = MOTOR_SCAN_CAM_DIR_PIN,
    .pin_en = MOTOR_SCAN_CAM_EN_PIN,
    .pin_step = MOTOR_SCAN_CAM_STEP_PIN,
    .timer = MOTOR_SCAN_CAM_TIM,
    .pwm_channel = MOTOR_SCAN_CAM_TIM_CH,
    .speed = 500,
    .accel = 1000,
    .decel = 1000,
};
motor_t motor_shake_lift = {
    .group_dir = MOTOR_SHAKE_LIFT_DIR_GROUP,
    .group_en = MOTOR_SHAKE_LIFT_EN_GROUP,
    .group_step = MOTOR_SHAKE_LIFT_STEP_GROUP,
    .pin_dir = MOTOR_SHAKE_LIFT_DIR_PIN,
    .pin_en = MOTOR_SHAKE_LIFT_EN_PIN,
    .pin_step = MOTOR_SHAKE_LIFT_STEP_PIN,
    .timer = MOTOR_SHAKE_LIFT_TIM,
    .pwm_channel = MOTOR_SHAKE_LIFT_TIM_CH,
    .speed = 300,
    .accel = 200,
    .decel = 200,
};
motor_t motor_shake_front_behind = {
    .group_dir = MOTOR_SHAKE_FRONT_BEHIND_DIR_GROUP,
    .group_en = MOTOR_SHAKE_FRONT_BEHIND_EN_GROUP,
    .group_step = MOTOR_SHAKE_FRONT_BEHIND_STEP_GROUP,
    .pin_dir = MOTOR_SHAKE_FRONT_BEHIND_DIR_PIN,
    .pin_en = MOTOR_SHAKE_FRONT_BEHIND_EN_PIN,
    .pin_step = MOTOR_SHAKE_FRONT_BEHIND_STEP_PIN,
    .timer = MOTOR_SHAKE_FRONT_BEHIND_TIM,
    .pwm_channel = MOTOR_SHAKE_FRONT_BEHIND_TIM_CH,
    .speed = 300,
    .accel = 200,
    .decel = 200,
};
motor_t motor_cap_gripper = {
    .group_dir = MOTOR_CAP_GRIPPER_DIR_GROUP,
    .group_en = MOTOR_CAP_GRIPPER_EN_GROUP,
    .group_step = MOTOR_CAP_GRIPPER_STEP_GROUP,
    .pin_dir = MOTOR_CAP_GRIPPER_DIR_PIN,
    .pin_en = MOTOR_CAP_GRIPPER_EN_PIN,
    .pin_step = MOTOR_CAP_GRIPPER_STEP_PIN,
    .timer = MOTOR_CAP_GRIPPER_TIM,
    .pwm_channel = MOTOR_CAP_GRIPPER_TIM_CH,
    .speed = 400,
    .accel = 400,
    .decel = 400,
};
motor_t motor_cap_lift = {
    .group_dir = MOTOR_CAP_LIFT_DIR_GROUP,
    .group_en = MOTOR_CAP_LIFT_EN_GROUP,
    .group_step = MOTOR_CAP_LIFT_STEP_GROUP,
    .pin_dir = MOTOR_CAP_LIFT_DIR_PIN,
    .pin_en = MOTOR_CAP_LIFT_EN_PIN,
    .pin_step = MOTOR_CAP_LIFT_STEP_PIN,
    .timer = MOTOR_CAP_LIFT_TIM,
    .pwm_channel = MOTOR_CAP_LIFT_TIM_CH,
    .speed = 500,
    .accel = 600,
    .decel = 700,
};
motor_t motor_cap_front_behind = {
    .group_dir = MOTOR_CAP_FRONT_BEHIND_DIR_GROUP,
    .group_en = MOTOR_CAP_FRONT_BEHIND_EN_GROUP,
    .group_step = MOTOR_CAP_FRONT_BEHIND_STEP_GROUP,
    .pin_dir = MOTOR_CAP_FRONT_BEHIND_DIR_PIN,
    .pin_en = MOTOR_CAP_FRONT_BEHIND_EN_PIN,
    .pin_step = MOTOR_CAP_FRONT_BEHIND_STEP_PIN,
    .timer = MOTOR_CAP_FRONT_BEHIND_TIM,
    .pwm_channel = MOTOR_CAP_FRONT_BEHIND_TIM_CH,
    .speed = 400,
    .accel = 300,
    .decel = 300,
};
motor_t motor_horizontal = {
    .group_dir = MOTOR_HORIZONTAL_DIR_GROUP,
    .group_en = MOTOR_HORIZONTAL_EN_GROUP,
    .group_step = MOTOR_HORIZONTAL_STEP_GROUP,
    .pin_dir = MOTOR_HORIZONTAL_DIR_PIN,
    .pin_en = MOTOR_HORIZONTAL_EN_PIN,
    .pin_step = MOTOR_HORIZONTAL_STEP_PIN,
    .timer = MOTOR_HORIZONTAL_TIM,
    .pwm_channel = MOTOR_HORIZONTAL_TIM_CH,
    .speed = 400,
    .accel = 400,
    .decel = 400,
};

Horizontal_Par_t horizontal_par = {.cap_count = ENCODER_CAP_COUNT,
                                   .shake_count = ENCODER_SHAKE_COUNT,
                                   .scan_count = ENCODER_SCAN_COUNT,
                                   .current_tube_num = 1,
                                   .shake_times = 0,
                                   .step_count = 0,
                                   .scan_count_8 = 0,
                                   .encoder.current_position = 0,
                                   .encoder.error_count = 0,
                                   .encoder.error_limit = 5,
                                   .encoder.last_position = 0,
                                   .encoder.position_difference = 0,
                                   .encoder.overflow_count = 0,
                                   .tube_exist = {0}};

Firmware_parameter_t firmware_parameter = {.Step_Extraction = 5000,
                                           .Step_Injection = 300,
                                           .Step_Shake_Inside_Get_Toss = 65000,
                                           .Step_Shake_Lift_Get_Toss = 55000,
                                           .Step_Shake_Range = 13000,
                                           .Step_Uncap_Close_Gripper = 30000,
                                           .Step_Uncap_Inside_Get_Lid = 27000,
                                           .Step_Uncap_Lift_Close_Lid = 84000,
                                           .Step_Uncap_Lift_Get_Lid = 80000,
                                           .Step_Shake_Lift_Top_Add=2000};

/**********************************************************************************
 * @brief     motor pulse output timer control
 * @author    xx
 * @date      2024-09-29
 * @param     motor - motor object
 * @param     state   - enable status
 * @return    0 - Timer disabled successfully
 *            1 - Timer enabled successfully
 *            2 - Enable status parameter is illegal
 *********************************************************************************/
static uint8_t motor_timer_ctrl(motor_t *motor, EN_STATE state)
{
    if (state == 0)
    {
        motor->state_tim = state;
        HAL_TIM_OC_Stop_IT(motor->timer, motor->pwm_channel);
        HAL_TIM_Base_Stop_IT(motor->timer);
        return 0;
    }
    else if (state == 1)
    {
        motor->state_tim = state;
        HAL_TIM_Base_Start_IT(motor->timer);
        HAL_TIM_OC_Start_IT(motor->timer, motor->pwm_channel);
        return 1;
    }
    else
    {
        return 2;
    }
}
/**********************************************************************************
 * @brief     motor pulse output timer control
 * @author    xx
 * @date      2024-10-09
 * @param     motor
 * @param     dir
 * @return    0 - counterclockwise rotation
 *            1 - clockwise rotation
 *            2 - invalid parameter
 *********************************************************************************/
static uint8_t motor_dir_ctrl(motor_t *motor, DIR dir)
{
    if (dir == 0)
    {
        motor->state_dir = dir;
        HAL_GPIO_WritePin(motor->group_dir, motor->pin_dir, GPIO_PIN_RESET);
        return 0;
    }
    else if (dir == 1)
    {
        motor->state_dir = dir;
        HAL_GPIO_WritePin(motor->group_dir, motor->pin_dir, GPIO_PIN_SET);
        return 1;
    }
    else
    {
        return 2;
    }
}
/**********************************************************************************
 * @brief     motor enable control function
 * @author    xx
 * @date      2024-12-23
 * @param     motor
 * @param     en
 * @return    0 - Disabled state
 *            1 - Enabled state
 *            2 - Illegal parameter
 *********************************************************************************/
static uint8_t motor_en_ctrl(motor_t *motor, EN_STATE en)
{
    if (en == 0)
    {
        motor->state_en = en;
        HAL_GPIO_WritePin(motor->group_en, motor->pin_en, GPIO_PIN_SET);
        return 0;
    }
    else if (en == 1)
    {
        motor->state_en = en;
        HAL_GPIO_WritePin(motor->group_en, motor->pin_en, GPIO_PIN_RESET);
        return 1;
    }
    else
    {
        return 2;
    }
}

static void encoder_init(void)
{
    __HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim8);
    HAL_TIM_Encoder_Start_IT(&htim8, TIM_CHANNEL_ALL);
}
/**********************************************************************************
 * @brief     Single motor initialization
 * @author    xx
 * @date      2024-12-23
 * @param     motor_t
 *********************************************************************************/
static void motor_common_init(motor_t *motor)
{
    motor->step_req = 0;
    motor->state_dir = CW;
    motor->state_en = OFF;
    motor->state_run = STOP;
    motor->state_tim = OFF;
    motor->pulse_cnt = 0;
    motor->new_rest = 0;
    motor->decel_start = 0;
    motor->step_count = 0;
    motor->min_delay = 0;
    motor->accel_count = 0;
    motor->state_error = 0;
    motor->keep_torque = 0;

    motor->reversal = REVERSAL_DELAY;

    motor_en_ctrl(motor, OFF);
    motor_timer_ctrl(motor, OFF);
}

void all_motor_stop(void)
{
    motor_common_init(&motor_sample_in);
    motor_common_init(&motor_sample_out);
    motor_common_init(&motor_scan_rotation);
    motor_common_init(&motor_scan_cam);
    motor_common_init(&motor_shake_lift);
    motor_common_init(&motor_shake_front_behind);
    motor_common_init(&motor_cap_gripper);
    motor_common_init(&motor_cap_lift);
    motor_common_init(&motor_cap_front_behind);
    motor_common_init(&motor_horizontal);
    horizontal_par.current_tube_num = 1;
    horizontal_par.shake_times = 0;
    memset(horizontal_par.tube_exist, 0, 8);
    horizontal_par.encoder.error_count = 0;
    // // debug_printf(LOG_TAG, "all motor stop\n");
}

static int motor_init(void)
{
    motor_common_init(&motor_sample_in);
    motor_common_init(&motor_sample_out);
    motor_common_init(&motor_scan_rotation);
    motor_common_init(&motor_scan_cam);
    motor_common_init(&motor_shake_lift);
    motor_common_init(&motor_shake_front_behind);
    motor_common_init(&motor_cap_gripper);
    motor_common_init(&motor_cap_lift);
    motor_common_init(&motor_cap_front_behind);
    motor_common_init(&motor_horizontal);
    encoder_init();
    // debug_printf(LOG_TAG, "all motor init\n");
    return 0;
}
INIT_DEVICE_EXPORT(motor_init);

/**
 * @brief     Ladder motor acceleration and deceleration function
 * @author    xx
 * @date      2024-10-09
 * @param     motor_t
 */
static void acc_dece_run_step_set(motor_t *motor)
{
    if (motor->state_run != STOP)
    {
        return;
    }

    if (motor->step_req == 1)
    {
        motor->accel_count = -1;
        motor->state_run = DECEL;
        motor->new_step_delay = motor->speed;
    }
    else if (motor->step_req != 0)
    {
        motor->min_delay = (int32_t)(A_T_x10 / motor->speed);
        motor->new_step_delay = (int32_t)((T1_FREQ_148 * sqrt(A_SQ / (motor->accel))) / 10);
        motor->max_s_lim = (uint32_t)(motor->speed * motor->speed / (A_x200 * motor->accel / 10));

        if (motor->max_s_lim == 0)
        {
            motor->max_s_lim = 1;
        }
        motor->accel_lim = (uint32_t)(motor->step_req * motor->decel / (motor->accel + motor->decel));
        if (motor->accel_lim == 0) // It is not enough to deal with it step by step
        {
            motor->accel_lim = 1;
        }

        if (motor->accel_lim <= motor->max_s_lim) // If don't reach maximum speed in the acceleration phase, we have to slow down
        {
            motor->decel_val = motor->accel_lim - motor->step_req; // The number of steps in the deceleration section
        }
        else
        {
            motor->decel_val = -(motor->max_s_lim * motor->accel / motor->decel);
        }
        if (motor->decel_val == 0)
        {
            motor->decel_val = -1;
        }

        motor->decel_start = motor->step_req + motor->decel_val;
        if (motor->new_step_delay <= motor->min_delay) // If the initial velocity of c0 is greater than the uniform velocity, enter the uniform velocity directly
        {
            motor->new_step_delay = motor->min_delay;
            motor->state_run = RUNNING;
        }
        else
        {
            motor->state_run = ACCEL;
        }
        motor->accel_count = 0;
    }
    motor->tim_count = __HAL_TIM_GET_COUNTER(motor->timer);
    motor->new_ccr = motor->tim_count + motor->new_step_delay / 2;
    __HAL_TIM_SET_COMPARE(motor->timer, motor->pwm_channel, motor->new_ccr);
    HAL_TIM_OC_Start_IT(motor->timer, motor->pwm_channel);
}

void acc_dece_run_step_irq(motor_t *motor)
{
    motor->tim_count = __HAL_TIM_GET_COUNTER(motor->timer);
    motor->new_ccr = motor->tim_count + motor->new_step_delay / 2;
    __HAL_TIM_SET_COMPARE(motor->timer, motor->pwm_channel, motor->new_ccr);
    motor->pulse_cnt++;
    if (motor->pulse_cnt == 2)
    {
        motor->pulse_cnt = 0;
        switch (motor->state_run)
        {
        case STOP:
            motor_en_ctrl(motor, OFF);
            motor_timer_ctrl(motor, OFF);
            break;
        case ACCEL:
            motor->step_count++;
            motor->accel_count++; // Accelerometer value

            motor->new_step_delay = motor->new_step_delay - (((2 * motor->new_step_delay) + motor->new_rest) / (4 * motor->accel_count + 1)); // Calculate the new (next) step pulse period (time interval)
            motor->new_rest = ((2 * motor->new_step_delay) + motor->new_rest) % (4 * motor->accel_count + 1);                                 // Calculate the remainder and make up for it in the next calculation to reduce the error

            if (motor->step_count >= motor->decel_start) // Check if you have reached the step number where you need to slow down
            {
                motor->accel_count = motor->decel_val; // The acceleration count value is the initial value of the deceleration count value
                motor->state_run = DECEL;              // The next pulse enters the deceleration phase
            }
            else if (motor->new_step_delay <= motor->min_delay) // Check whether the expected maximum speed is reached
            {
                motor->last_accel_delay = motor->new_step_delay; // Save the last delay (pulse cycle) during acceleration
                motor->new_step_delay = motor->min_delay;        // Use min_delay (corresponding to maximum speed)
                motor->new_rest = 0;
                motor->state_run = RUNNING;
            }
            break;

        case RUNNING:
            motor->step_count++;
            motor->new_step_delay = motor->min_delay; // Use min_delay (corresponding to maximum speed)

            if (motor->step_count >= motor->decel_start) // Need to start slowing down
            {
                motor->accel_count = motor->decel_val;           // Deceleration steps as acceleration count value
                motor->new_step_delay = motor->last_accel_delay; // The final delay of the acceleration phase is used as the starting delay of the deceleration phase (pulse cycle)
                motor->state_run = DECEL;
            }
            break;

        case DECEL:
            motor->step_count++;
            motor->accel_count++;
            motor->new_step_delay = motor->new_step_delay - (((2 * motor->new_step_delay) + motor->new_rest) / (4 * motor->accel_count + 1)); // Calculate the next step pulse period (time interval)
            motor->new_rest = ((2 * motor->new_step_delay) + motor->new_rest) % (4 * motor->accel_count + 1);                                 // Calculate the remainder and make up for it in the next calculation to reduce the error

            // Check if it is the last step
            if (motor->accel_count >= 0) // Determine whether the deceleration step number increases from a negative value to 0. If yes, deceleration is completed.
            {
                if (motor->keep_torque)
                {
                    motor->state_run = HOLD;
                }
                else
                {
                    motor->state_run = STOP;
                }
                motor->step_req = 0;
                motor->step_count = 0;
                motor->new_rest = 0;
            }
            break;

        case HOLD:
            motor_timer_ctrl(motor, OFF);
            break;
        }
    }
}

void motor_movement_ctrl(motor_t *motor_t, DIR dir, EN_STATE state, uint32_t step, uint8_t keep_torque)
{
    if (state)
    {
        if (motor_t->state_run == STOP || motor_t->state_run == HOLD)
        {
            motor_common_init(motor_t);
            motor_t->step_req = step;
            motor_t->keep_torque = keep_torque;

            motor_dir_ctrl(motor_t, dir);
            motor_timer_ctrl(motor_t, state);
            motor_en_ctrl(motor_t, state);

            acc_dece_run_step_set(motor_t);
        }
    }
    else
    {
        motor_t->step_req = 0;
        motor_t->keep_torque = keep_torque;

        motor_timer_ctrl(motor_t, state);
        motor_en_ctrl(motor_t, state);
        motor_common_init(motor_t);
    }
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        acc_dece_run_step_irq(&motor_sample_in);
    }
    if (htim->Instance == TIM10)
    {
        acc_dece_run_step_irq(&motor_scan_rotation);
    }
    if (htim->Instance == TIM9)
    {
        acc_dece_run_step_irq(&motor_scan_cam);
    }
    if (htim->Instance == TIM4)
    {
        acc_dece_run_step_irq(&motor_shake_lift);
    }
    if (htim->Instance == TIM12)
    {
        acc_dece_run_step_irq(&motor_shake_front_behind);
    }
    if (htim->Instance == TIM1)
    {
        acc_dece_run_step_irq(&motor_cap_gripper);
    }
    if (htim->Instance == TIM3)
    {
        acc_dece_run_step_irq(&motor_cap_lift);
    }
    if (htim->Instance == TIM13)
    {
        acc_dece_run_step_irq(&motor_cap_front_behind);
    }
    if (htim->Instance == TIM5)
    {
        acc_dece_run_step_irq(&motor_horizontal);
    }
    if (htim->Instance == TIM11)
    {
        acc_dece_run_step_irq(&motor_sample_out);
    }
}

static rt_thread_t motor_position_control_thread_id = RT_NULL;
rt_event_t motor_position_control_event;

void motor_position_control_thread_entry(void *parameter)
{
    rt_uint32_t recv_event;
    rt_uint32_t time_cnt[SENSOR_QUANTITY] = {0};
    SENSOR_STATE sensor_flag_before_move[SENSOR_QUANTITY] = {UNCHECK};
    rt_uint8_t sensor_check_cnt[SENSOR_QUANTITY] = {0};
    rt_uint32_t sensor_flag = 0;
    rt_uint32_t encoder_error_time = 0, encoder_error_step = 0;
    rt_uint8_t encoder_error_decation_flag = 0;
    while (1)
    {
        if (rt_event_recv(motor_position_control_event, 0xFFFFFFFF,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          10, &recv_event) == RT_EOK)
        {
            if (recv_event & MOTOR_EVENT_SAMPLE_IN_FRONT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SAMPLE_IN_FRONT\n");
                if (sensor_state_check(SENSOR_SAMPLE_IN_FRONT) == SENSOR_MOTOR_SAMPLE_IN_FRONT_CHECK)
                {
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_BEHIND, ON, SPR, OFF);
                    sensor_flag_before_move[SENSOR_SAMPLE_IN_FRONT] = SENSOR_MOTOR_SAMPLE_IN_FRONT_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, ON, 15800, OFF);
                    sensor_flag_before_move[SENSOR_SAMPLE_IN_FRONT] = SENSOR_MOTOR_SAMPLE_IN_FRONT_UNCHECK;
                }
                time_cnt[SENSOR_SAMPLE_IN_FRONT] = 0;
                time_cnt[SENSOR_SAMPLE_IN_LIMIT] = 0;
                sensor_check_cnt[SENSOR_SAMPLE_IN_FRONT] = 0;
                sensor_check_cnt[SENSOR_SAMPLE_IN_LIMIT] = 0;
                sensor_flag |= ON << SENSOR_SAMPLE_IN_FRONT;
                sensor_flag |= ON << SENSOR_SAMPLE_IN_LIMIT;
                sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_BEHIND);
            }
            else if (recv_event & MOTOR_EVENT_SAMPLE_IN_BEHIND)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SAMPLE_IN_BEHIND\n");
                if (sensor_state_check(SENSOR_SAMPLE_IN_BEHIND) == SENSOR_MOTOR_SAMPLE_IN_BEHIND_CHECK)
                {
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, ON, SPR, OFF);
                    sensor_flag_before_move[SENSOR_SAMPLE_IN_BEHIND] = SENSOR_MOTOR_SAMPLE_IN_BEHIND_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_BEHIND, ON, 15800, OFF);
                    sensor_flag_before_move[SENSOR_SAMPLE_IN_BEHIND] = SENSOR_MOTOR_SAMPLE_IN_BEHIND_UNCHECK;
                }
                time_cnt[SENSOR_SAMPLE_IN_BEHIND] = 0;
                sensor_check_cnt[SENSOR_SAMPLE_IN_BEHIND] = 0;
                sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_FRONT);
                sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_LIMIT);
                sensor_flag |= ON << SENSOR_SAMPLE_IN_BEHIND;
            }

            if (recv_event & MOTOR_EVENT_SAMPLE_OUT_FRONT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SAMPLE_OUT_FRONT\n");
                if (sensor_state_check(SENSOR_SAMPLE_OUT_FRONT) == SENSOR_MOTOR_SAMPLE_OUT_FRONT_CHECK)
                {
                    motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_BEHIND, ON, 600, OFF);
                    sensor_flag_before_move[SENSOR_SAMPLE_OUT_FRONT] = SENSOR_MOTOR_SAMPLE_OUT_FRONT_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, ON, firmware_parameter.Step_Extraction + 100, OFF);
                    sensor_flag_before_move[SENSOR_SAMPLE_OUT_FRONT] = SENSOR_MOTOR_SAMPLE_OUT_FRONT_UNCHECK;
                }
                time_cnt[SENSOR_SAMPLE_OUT_FRONT] = 0;
                sensor_check_cnt[SENSOR_SAMPLE_OUT_FRONT] = 0;
                sensor_flag |= ON << SENSOR_SAMPLE_OUT_FRONT;
                sensor_flag &= ~(ON << SENSOR_SAMPLE_OUT_BEHIND);
            }
            else if (recv_event & MOTOR_EVENT_SAMPLE_OUT_BEHIND)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SAMPLE_OUT_BEHIND\n");

                motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_BEHIND, ON, firmware_parameter.Step_Extraction, OFF);
                time_cnt[SENSOR_SAMPLE_OUT_BEHIND] = 0;
                sensor_check_cnt[SENSOR_SAMPLE_OUT_BEHIND] = 0;
                sensor_flag |= ON << SENSOR_SAMPLE_OUT_BEHIND;
                sensor_flag &= ~(ON << SENSOR_SAMPLE_OUT_FRONT);
            }

            if (recv_event & MOTOR_EVENT_SCAN_CAM_FRONT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SCAN_CAM_FRONT\n");
                motor_movement_ctrl(&motor_scan_cam, DIR_MOTOR_SCAN_CAM_FRONT, ON, 1450, ON);
            }
            else if (recv_event & MOTOR_EVENT_SCAN_CAM_BEHIND)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SCAN_CAM_FRONT\n");
                motor_movement_ctrl(&motor_scan_cam, DIR_MOTOR_SCAN_CAM_FRONT, ON, 1200, OFF);
                time_cnt[SENSOR_SCANCODE] = 0;
                sensor_check_cnt[SENSOR_SCANCODE] = 0;
                sensor_flag |= ON << SENSOR_SCANCODE;
            }

            if (recv_event & MOTOR_EVENT_SHAKE_LIFT_TOP)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SHAKE_LIFT_TOP\n");
                if (sensor_state_check(SENSOR_SHAKE_LIFT) == SENSOR_MOTOR_SHAKE_LIFT_CHECK)
                {
                    motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_DOWN, ON, 3 * SPR, OFF);
                    sensor_flag_before_move[SENSOR_SHAKE_LIFT] = SENSOR_MOTOR_SHAKE_LIFT_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, ON, firmware_parameter.Step_Shake_Lift_Get_Toss + firmware_parameter.Step_Shake_Lift_Top_Add, OFF);
                    sensor_flag_before_move[SENSOR_SHAKE_LIFT] = SENSOR_MOTOR_SHAKE_LIFT_UNCHECK;
                }
                time_cnt[SENSOR_SHAKE_LIFT] = 0;
                sensor_check_cnt[SENSOR_SHAKE_LIFT] = 0;
                sensor_flag |= ON << SENSOR_SHAKE_LIFT;
            }
            else if (recv_event & MOTOR_EVENT_SHAKE_LIFT_DOWN)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SHAKE_LIFT_DOWN\n");
                motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_DOWN, ON, firmware_parameter.Step_Shake_Lift_Get_Toss, OFF);
            }

            if (recv_event & MOTOR_EVENT_SHAKE_FRONT_BEHIND_FRONT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SHAKE_FRONT_BEHIND_FRONT\n");

#if USE_SHAKE_FRONT_SENSOR
                if (sensor_state_check(SENSOR_SHAKE_FRONT) == SENSOR_MOTOR_SHAKE_F_B_FRONT_CHECK)
                {
                    motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_BEHIND, ON, 2 * SPR, OFF);
                    sensor_flag_before_move[SENSOR_SHAKE_FRONT] = SENSOR_MOTOR_SHAKE_F_B_FRONT_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_FRONT, ON, firmware_parameter.Step_Shake_Inside_Get_Toss, OFF);
                    sensor_flag_before_move[SENSOR_SHAKE_FRONT] = SENSOR_MOTOR_SHAKE_F_B_FRONT_UNCHECK;
                }
#else
                motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_FRONT, ON, firmware_parameter.Step_Shake_Inside_Get_Toss, OFF);
#endif
                time_cnt[SENSOR_SHAKE_FRONT] = 0;
                sensor_check_cnt[SENSOR_SHAKE_FRONT] = 0;
                sensor_flag |= ON << SENSOR_SHAKE_FRONT;
                sensor_flag &= ~(ON << SENSOR_SHAKE_BEHIND);
            }
            else if (recv_event & MOTOR_EVENT_SHAKE_FRONT_BEHIND_BEHIND)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SHAKE_FRONT_BEHIND_BEHIND\n");
                if (sensor_state_check(SENSOR_SHAKE_BEHIND) == SENSOR_MOTOR_SHAKE_F_B_BEHIND_CHECK)
                {
                    motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_FRONT, ON, 2 * SPR, OFF);
                    sensor_flag_before_move[SENSOR_SHAKE_BEHIND] = SENSOR_MOTOR_SHAKE_F_B_BEHIND_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_BEHIND, ON, firmware_parameter.Step_Shake_Inside_Get_Toss + 200, OFF);
                    sensor_flag_before_move[SENSOR_SHAKE_BEHIND] = SENSOR_MOTOR_SHAKE_F_B_BEHIND_UNCHECK;
                }
                time_cnt[SENSOR_SHAKE_BEHIND] = 0;
                sensor_check_cnt[SENSOR_SHAKE_BEHIND] = 0;
                sensor_flag &= ~(ON << SENSOR_SHAKE_FRONT);
                sensor_flag |= ON << SENSOR_SHAKE_BEHIND;
            }

            if (recv_event & MOTOR_EVENT_CAP_GRIPPER_RELEASE)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_CAP_GRIPPER_RELEASE\n");
                if (sensor_state_check(SENSOR_CAP_CLAMPING) == SENSOR_MOTOR_CAP_GRIPPER_CHECK)
                {
                    motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_CLOSE, ON, 2 * SPR, OFF);
                    sensor_flag_before_move[SENSOR_CAP_CLAMPING] = SENSOR_MOTOR_CAP_GRIPPER_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_RELEASE, ON, firmware_parameter.Step_Uncap_Close_Gripper + 200, OFF);
                    sensor_flag_before_move[SENSOR_CAP_CLAMPING] = SENSOR_MOTOR_CAP_GRIPPER_UNCHECK;
                }
                time_cnt[SENSOR_CAP_CLAMPING] = 0;
                sensor_check_cnt[SENSOR_CAP_CLAMPING] = 0;
                sensor_flag |= ON << SENSOR_CAP_CLAMPING;
            }
            else if (recv_event & MOTOR_EVENT_CAP_GRIPPER_CLAMP)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_CAP_GRIPPER_CLAMP\n");
                motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_CLOSE, ON, firmware_parameter.Step_Uncap_Close_Gripper, ON);
            }

            if (recv_event & MOTOR_EVENT_CAP_LIFT_TOP)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_CAP_LIFT_TOP\n");
                if (sensor_state_check(SENSOR_CAP_LIFT) == SENSOR_MOTOR_CAP_LIFT_CHECK)
                {
                    motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_DOWN, ON, 2 * SPR, OFF);
                    sensor_flag_before_move[SENSOR_CAP_LIFT] = SENSOR_MOTOR_CAP_LIFT_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_TOP, ON, firmware_parameter.Step_Uncap_Lift_Close_Lid + 500, OFF);
                    sensor_flag_before_move[SENSOR_CAP_LIFT] = SENSOR_MOTOR_CAP_LIFT_UNCHECK;
                }
                time_cnt[SENSOR_CAP_LIFT] = 0;
                sensor_check_cnt[SENSOR_CAP_LIFT] = 0;
                sensor_flag |= ON << SENSOR_CAP_LIFT;
            }
            else if (recv_event & MOTOR_EVENT_CAP_LIFT_DOWN_GET_LID)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_CAP_LIFT_TOP\n");
                motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_DOWN, ON, firmware_parameter.Step_Uncap_Lift_Get_Lid, OFF);
            }
            else if (recv_event & MOTOR_EVENT_CAP_LIFT_DOWN_CLOSE_LID)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_CAP_LIFT_TOP\n");
                motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_DOWN, ON, firmware_parameter.Step_Uncap_Lift_Close_Lid, OFF);
            }

            if (recv_event & MOTOR_EVENT_CAP_FRONT_BEHIND_FRONT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_CAP_FRONT_BEHIND_BEHIND\n");
                motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_FRONT, ON, firmware_parameter.Step_Uncap_Inside_Get_Lid, OFF);
            }
            else if (recv_event & MOTOR_EVENT_CAP_FRONT_BEHIND_BEHIND)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_CAP_FRONT_BEHIND_BEHIND\n");
                if (sensor_state_check(SENSOR_CAP_FRONT) == SENSOR_MOTOR_CAP_F_B_CHECK)
                {
                    motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_FRONT, ON, 2 * SPR, OFF);
                    sensor_flag_before_move[SENSOR_CAP_FRONT] = SENSOR_MOTOR_CAP_F_B_CHECK;
                }
                else
                {
                    motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_BEHIND, ON, firmware_parameter.Step_Uncap_Inside_Get_Lid + 200, OFF);
                    sensor_flag_before_move[SENSOR_CAP_FRONT] = SENSOR_MOTOR_CAP_F_B_UNCHECK;
                }
                time_cnt[SENSOR_CAP_FRONT] = 0;
                sensor_check_cnt[SENSOR_CAP_FRONT] = 0;
                sensor_flag |= ON << SENSOR_CAP_FRONT;
            }

            if (recv_event & MOTOR_EVENT_HORIZONTAL_LEFT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_LEFT\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, ON, 62000, OFF);
                time_cnt[SENSOR_CROSS_LEFT] = 0;
                sensor_check_cnt[SENSOR_CROSS_LEFT] = 0;
                sensor_flag |= ON << SENSOR_CROSS_LEFT;
                sensor_flag &= ~(ON << SENSOR_CROSS_RIGHT);
            }
            else if (recv_event & MOTOR_EVENT_HORIZONTAL_RIGHT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_RIGHT\n");
                motor_horizontal.speed=200;
                    motor_horizontal.accel=400;
                    motor_horizontal.decel=400;
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_RIGHT, ON, 62000, OFF);
                time_cnt[SENSOR_CROSS_RIGHT] = 0;
                sensor_check_cnt[SENSOR_CROSS_RIGHT] = 0;
                sensor_flag |= ON << SENSOR_CROSS_RIGHT;
                sensor_flag &= ~(ON << SENSOR_CROSS_LEFT);
            }

            else if (recv_event & MOTOR_EVENT_HORIZONTAL_SCAN)
            {
                // // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_SCAN\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0, OFF);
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
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference, OFF);
                }
                else if (horizontal_par.encoder.position_difference >= 0 + ENCODER_ERROR_RANGE)
                {
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference, OFF);
                }
                encoder_error_decation_flag = 1;
            }
            else if (recv_event & MOTOR_EVENT_HORIZONTAL_SHAKE)
            {
                // // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_SHAKE\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0, OFF);
                DIR direction = DIR_MOTOR_HORIZONTAL_LEFT;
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
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference, OFF);
                }
                else if (horizontal_par.encoder.position_difference >= 0 + ENCODER_ERROR_RANGE)
                {
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference, OFF);
                }
                encoder_error_decation_flag = 1;
            }
            else if (recv_event & MOTOR_EVENT_HORIZONTAL_CAP)
            {
                // // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_CAP\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0, OFF);
                DIR direction = DIR_MOTOR_HORIZONTAL_LEFT;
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
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference, OFF);
                }
                else if (horizontal_par.encoder.position_difference >= 0 + ENCODER_ERROR_RANGE)
                {
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference, OFF);
                }
                encoder_error_decation_flag = 1;
            }
            else if (recv_event & MOTOR_EVENT_HORIZONTAL_INTAKE)
            {
                // // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_INTAKE\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0, OFF);
                DIR direction = DIR_MOTOR_HORIZONTAL_LEFT;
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
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference, OFF);
                }
                else if (horizontal_par.encoder.position_difference >= 0 + ENCODER_ERROR_RANGE)
                {
                    motor_movement_ctrl(&motor_horizontal, direction, ON, (uint32_t)horizontal_par.encoder.position_difference, OFF);
                }
                encoder_error_decation_flag = 1;
            }
        }

        if (sensor_flag) // Implementing trigger sensor stop
        {
            if (sensor_flag & (ON << SENSOR_SAMPLE_IN_FRONT))
            {
                time_cnt[SENSOR_SAMPLE_IN_FRONT]++;
                if (sensor_state_check(SENSOR_SAMPLE_IN_FRONT) != sensor_flag_before_move[SENSOR_SAMPLE_IN_FRONT])
                {
                    sensor_check_cnt[SENSOR_SAMPLE_IN_FRONT]++;
                    if (sensor_check_cnt[SENSOR_SAMPLE_IN_FRONT] > 2)
                    {
                        sensor_check_cnt[SENSOR_SAMPLE_IN_FRONT] = 0;
                        // debug_printf(LOG_TAG, "sensor sample_in front is triggered\n");
                        motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, OFF, 0, OFF);
                        motor_sample_in.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_FRONT);
                        sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_LIMIT);
                    }
                }
                else if (time_cnt[SENSOR_SAMPLE_IN_FRONT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor sample_in front is not triggered and over time\n");
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, OFF, 0, OFF);
                    motor_sample_in.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_FRONT);
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_LIMIT);
                }
                else if (!motor_sample_in.state_run && ((sensor_state_check(SENSOR_SAMPLE_IN_FRONT) == sensor_flag_before_move[SENSOR_SAMPLE_IN_LIMIT]) || (sensor_state_check(SENSOR_SAMPLE_IN_LIMIT) == sensor_flag_before_move[SENSOR_SAMPLE_IN_LIMIT])))
                {
                    // debug_printf(LOG_TAG, "sensor sample_in motor is stop but the front sensor is not triggered \n");
                    motor_sample_in.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_FRONT);
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_LIMIT);
                }
            }

            if (sensor_flag & (ON << SENSOR_SAMPLE_IN_BEHIND))
            {
                time_cnt[SENSOR_SAMPLE_IN_BEHIND]++;
                if (sensor_state_check(SENSOR_SAMPLE_IN_BEHIND) != sensor_flag_before_move[SENSOR_SAMPLE_IN_BEHIND])
                {
                    sensor_check_cnt[SENSOR_SAMPLE_IN_BEHIND]++;
                    if (sensor_check_cnt[SENSOR_SAMPLE_IN_BEHIND] > 2)
                    {
                        sensor_check_cnt[SENSOR_SAMPLE_IN_BEHIND] = 0;
                        // debug_printf(LOG_TAG, "sensor sample_in behind is triggered\n");
                        motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, OFF, 0, OFF);
                        motor_sample_in.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_BEHIND);
                    }
                }
                else if (time_cnt[SENSOR_SAMPLE_IN_BEHIND] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor sample_in behind is not triggered and over time\n");
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, OFF, 0, OFF);
                    motor_sample_in.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_BEHIND);
                }
                else if (!motor_sample_in.state_run && (sensor_state_check(SENSOR_SAMPLE_IN_BEHIND) == sensor_flag_before_move[SENSOR_SAMPLE_IN_BEHIND]))
                {
                    // debug_printf(LOG_TAG, "sensor sample_in motor is stop but the behind sensor is not triggered \n");
                    motor_sample_in.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_BEHIND);
                }
            }

            if (sensor_flag & (ON << SENSOR_SAMPLE_IN_LIMIT))
            {
                time_cnt[SENSOR_SAMPLE_IN_LIMIT]++;
                if (sensor_state_check(SENSOR_SAMPLE_IN_LIMIT) == SENSOR_MOTOR_SAMPLE_IN_LIMIT_CHECK)
                {
                    sensor_check_cnt[SENSOR_SAMPLE_IN_LIMIT]++;
                    if (sensor_check_cnt[SENSOR_SAMPLE_IN_LIMIT] > 2)
                    {
                        sensor_check_cnt[SENSOR_SAMPLE_IN_LIMIT] = 0;
                        // debug_printf(LOG_TAG, "sensor sample_in limit is triggered\n");
                        motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, OFF, 0, OFF);
                        motor_sample_in.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_FRONT);
                        sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_LIMIT);
                    }
                }
                else if (time_cnt[SENSOR_SAMPLE_IN_LIMIT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor sample_in limit is not triggered and over time\n");
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, OFF, 0, OFF);
                    motor_sample_in.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_FRONT);
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_LIMIT);
                }
                else if (!motor_sample_in.state_run && ((sensor_state_check(SENSOR_SAMPLE_IN_FRONT) == sensor_flag_before_move[SENSOR_SAMPLE_IN_LIMIT]) || (sensor_state_check(SENSOR_SAMPLE_IN_LIMIT) == sensor_flag_before_move[SENSOR_SAMPLE_IN_LIMIT])))
                {
                    // debug_printf(LOG_TAG, "sensor sample_in motor is stop but the front limit sensor is not triggered \n");
                    motor_sample_in.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_FRONT);
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_IN_LIMIT);
                }
            }

            if (sensor_flag & (ON << SENSOR_SAMPLE_OUT_FRONT))
            {
                time_cnt[SENSOR_SAMPLE_OUT_FRONT]++;
                if (sensor_state_check(SENSOR_SAMPLE_OUT_FRONT) != sensor_flag_before_move[SENSOR_SAMPLE_OUT_FRONT])
                {
                    sensor_check_cnt[SENSOR_SAMPLE_OUT_FRONT]++;
                    if (sensor_check_cnt[SENSOR_SAMPLE_OUT_FRONT] > 2)
                    {
                        sensor_check_cnt[SENSOR_SAMPLE_OUT_FRONT] = 0;
                        // debug_printf(LOG_TAG, "sensor sample_out front is triggered\n");
                        motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, OFF, 0, OFF);
                        motor_sample_out.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_SAMPLE_OUT_FRONT);
                    }
                }
                else if (time_cnt[SENSOR_SAMPLE_OUT_FRONT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor sample_out front is not triggered and over time\n");
                    motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, OFF, 0, OFF);
                    motor_sample_out.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_OUT_FRONT);
                }
                else if (!motor_sample_out.state_run && (sensor_state_check(SENSOR_SAMPLE_OUT_FRONT) == sensor_flag_before_move[SENSOR_SAMPLE_OUT_FRONT]))
                {
                    // debug_printf(LOG_TAG, "sensor sample_out motor is stop but the front sensor is not triggered\n");
                    motor_sample_out.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_OUT_FRONT);
                }
            }

            if (sensor_flag & (ON << SENSOR_SAMPLE_OUT_BEHIND))
            {
                time_cnt[SENSOR_SAMPLE_OUT_BEHIND]++;
                if (time_cnt[SENSOR_SAMPLE_OUT_BEHIND] > TIME_MOTOR_SENSOR_OVER_TIME && sensor_state_check(SENSOR_SAMPLE_OUT_FRONT) == SENSOR_MOTOR_SAMPLE_OUT_FRONT_CHECK)
                {
                    // debug_printf(LOG_TAG, "sensor sample_out behind is not triggered and over time\n");
                    motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_BEHIND, OFF, 0, OFF);
                    motor_sample_out.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SAMPLE_OUT_BEHIND);
                }
            }

            if (sensor_flag & (ON << SENSOR_SCANCODE))
            {
                time_cnt[SENSOR_SCANCODE]++;
                if (sensor_state_check(SENSOR_SCANCODE) == SENSOR_MOTOR_SCAN_CAM_CHECK)
                {
                    sensor_check_cnt[SENSOR_SCANCODE]++;
                    if (sensor_check_cnt[SENSOR_SCANCODE] > 2)
                    {
                        sensor_check_cnt[SENSOR_SCANCODE] = 0;
                        motor_scan_cam.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_SCANCODE);
                    }
                }
                if (time_cnt[SENSOR_SCANCODE] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor scan cam error\n");
                    motor_movement_ctrl(&motor_scan_cam, DIR_MOTOR_SCAN_CAM_FRONT, OFF, 0, OFF);
                }
            }

            if (sensor_flag & (ON << SENSOR_SHAKE_LIFT))
            {
                time_cnt[SENSOR_SHAKE_LIFT]++;
                if (sensor_state_check(SENSOR_SHAKE_LIFT) != sensor_flag_before_move[SENSOR_SHAKE_LIFT])
                {
                    sensor_check_cnt[SENSOR_SHAKE_LIFT]++;
                    if (sensor_check_cnt[SENSOR_SHAKE_LIFT] > 2)
                    {
                        sensor_check_cnt[SENSOR_SHAKE_LIFT] = 0;
                        // debug_printf(LOG_TAG, "sensor shake lift is triggered\n");
                        motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_DOWN, OFF, 0, OFF);
                        motor_shake_lift.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_SHAKE_LIFT);
                    }
                }
                else if (time_cnt[SENSOR_SHAKE_LIFT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor shake_lift is not triggered and over time\n");
                    motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, OFF, 0, OFF);
                    motor_shake_lift.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SHAKE_LIFT);
                }
                else if (!motor_shake_lift.state_run && (sensor_state_check(SENSOR_SHAKE_LIFT) == sensor_flag_before_move[SENSOR_SHAKE_LIFT]))
                {
                    // debug_printf(LOG_TAG, "sensor shake_lift motor is stop but the front sensor is not triggered\n");
                    motor_shake_lift.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SHAKE_LIFT);
                }
            }

            if (sensor_flag & (ON << SENSOR_SHAKE_FRONT))
            {
                time_cnt[SENSOR_SHAKE_FRONT]++;
#if USE_SHAKE_FRONT_SENSOR
                if (sensor_state_check(SENSOR_SHAKE_FRONT) != sensor_flag_before_move[SENSOR_SHAKE_FRONT])
                {
                    sensor_check_cnt[SENSOR_SHAKE_FRONT]++;
                    if (sensor_check_cnt[SENSOR_SHAKE_FRONT] > 2)
                    {
                        sensor_check_cnt[SENSOR_SHAKE_FRONT] = 0;
                        // debug_printf(LOG_TAG, "sensor shake front is triggered\n");
                        motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_BEHIND, OFF, 0, OFF);
                        motor_shake_front_behind.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_SHAKE_FRONT);
                    }
                }
                else if (time_cnt[SENSOR_SHAKE_FRONT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor shake front is not triggered and over time\n");
                    motor_movement_ctrl(&motor_shake_front_behind, CCW, OFF, 0, OFF);
                    motor_shake_front_behind.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SHAKE_FRONT);
                }
                else if (!motor_shake_front_behind.state_run && (sensor_state_check(SENSOR_SHAKE_FRONT) == sensor_flag_before_move[SENSOR_SHAKE_FRONT]))
                {
                    // debug_printf(LOG_TAG, "sensor shake front motor is stop but the front sensor is not triggered\n");
                    motor_shake_front_behind.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SHAKE_FRONT);
                }
#else
                if (sensor_state_check(SENSOR_SHAKE_BEHIND) == SENSOR_MOTOR_SHAKE_F_B_BEHIND_UNCHECK && !motor_shake_front_behind.state_run)
                {
                    // debug_printf(LOG_TAG, "sensor shake front is triggered\n");
                    motor_shake_front_behind.state_error = 0;
                    sensor_flag &= ~(ON << SENSOR_SHAKE_FRONT);
                }
                else if (time_cnt[SENSOR_SHAKE_FRONT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor shake front is not triggered and over time\n");
                    motor_movement_ctrl(&motor_shake_front_behind, CCW, OFF, 0, OFF);
                    motor_shake_front_behind.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SHAKE_FRONT);
                }
#endif
            }

            if (sensor_flag & (ON << SENSOR_SHAKE_BEHIND))
            {
                time_cnt[SENSOR_SHAKE_BEHIND]++;
                if (sensor_state_check(SENSOR_SHAKE_BEHIND) != sensor_flag_before_move[SENSOR_SHAKE_BEHIND])
                {
                    sensor_check_cnt[SENSOR_SHAKE_BEHIND]++;
                    if (sensor_check_cnt[SENSOR_SHAKE_BEHIND] > 2)
                    {
                        sensor_check_cnt[SENSOR_SHAKE_BEHIND] = 0;
                        // debug_printf(LOG_TAG, "sensor shake behind is triggered\n");
                        motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_FRONT, OFF, 0, OFF);
                        motor_shake_front_behind.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_SHAKE_BEHIND);
                    }
                }
                else if (time_cnt[SENSOR_SHAKE_BEHIND] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor shake behind is not triggered and over time\n");
                    motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_FRONT, OFF, 0, OFF);
                    motor_shake_front_behind.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SHAKE_BEHIND);
                }
                else if (!motor_shake_front_behind.state_run && (sensor_state_check(SENSOR_SHAKE_BEHIND) == sensor_flag_before_move[SENSOR_SHAKE_BEHIND]))
                {
                    // debug_printf(LOG_TAG, "sensor shake behind motor is stop but the front sensor is not triggered\n");
                    motor_shake_front_behind.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_SHAKE_BEHIND);
                }
            }

            if (sensor_flag & (ON << SENSOR_CAP_CLAMPING))
            {
                time_cnt[SENSOR_CAP_CLAMPING]++;
                if (sensor_state_check(SENSOR_CAP_CLAMPING) != sensor_flag_before_move[SENSOR_CAP_CLAMPING])
                {
                    sensor_check_cnt[SENSOR_CAP_CLAMPING]++;
                    if (sensor_check_cnt[SENSOR_CAP_CLAMPING] > 2)
                    {
                        sensor_check_cnt[SENSOR_CAP_CLAMPING] = 0;
                        // debug_printf(LOG_TAG, "sensor cap clamping is triggered\n");
                        motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_CLOSE, OFF, 0, OFF);
                        motor_cap_gripper.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_CAP_CLAMPING);
                    }
                }
                else if (time_cnt[SENSOR_CAP_CLAMPING] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor cap clamping is not triggered and over time\n");
                    motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_CLOSE, OFF, 0, OFF);
                    motor_cap_gripper.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CAP_CLAMPING);
                }
                else if (!motor_cap_gripper.state_run && (sensor_state_check(SENSOR_CAP_CLAMPING) == sensor_flag_before_move[SENSOR_CAP_CLAMPING]))
                {
                    // debug_printf(LOG_TAG, "sensor cap_gripper motor is stop but the front sensor is not triggered\n");
                    motor_cap_gripper.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CAP_CLAMPING);
                }
            }

            if (sensor_flag & (ON << SENSOR_CAP_LIFT))
            {
                time_cnt[SENSOR_CAP_LIFT]++;
                if (sensor_state_check(SENSOR_CAP_LIFT) != sensor_flag_before_move[SENSOR_CAP_LIFT])
                {
                    sensor_check_cnt[SENSOR_CAP_LIFT]++;
                    if (sensor_check_cnt[SENSOR_CAP_LIFT] > 2)
                    {
                        sensor_check_cnt[SENSOR_CAP_LIFT] = 0;
                        // debug_printf(LOG_TAG, "sensor cap lift is triggered\n");
                        motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_DOWN, OFF, 0, OFF);
                        motor_cap_lift.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_CAP_LIFT);
                    }
                }
                else if (!motor_cap_lift.state_run && (sensor_state_check(SENSOR_CAP_LIFT) == sensor_flag_before_move[SENSOR_CAP_LIFT]))
                {
                    // debug_printf(LOG_TAG, "sensor cap lift motor is stop but the front sensor is not triggered\n");
                    motor_cap_lift.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CAP_LIFT);
                }
                else if (time_cnt[SENSOR_CAP_LIFT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor cap lift is not triggered and over time\n");
                    motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_DOWN, OFF, 0, OFF);
                    motor_cap_lift.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CAP_LIFT);
                }
            }

            if (sensor_flag & (ON << SENSOR_CAP_FRONT))
            {
                time_cnt[SENSOR_CAP_FRONT]++;
                if (sensor_state_check(SENSOR_CAP_FRONT) != sensor_flag_before_move[SENSOR_CAP_FRONT])
                {
                    sensor_check_cnt[SENSOR_CAP_FRONT]++;
                    if (sensor_check_cnt[SENSOR_CAP_FRONT] > 2)
                    {
                        sensor_check_cnt[SENSOR_CAP_FRONT] = 0;
                        // debug_printf(LOG_TAG, "sensor cap front is triggered\n");
                        motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_BEHIND, OFF, 0, OFF);
                        motor_cap_front_behind.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_CAP_FRONT);
                    }
                }
                else if (time_cnt[SENSOR_CAP_FRONT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor cap behind is not triggered and over time\n");
                    motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_FRONT, OFF, 0, OFF);
                    motor_cap_front_behind.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CAP_FRONT);
                }
                else if (!motor_cap_front_behind.state_run && (sensor_state_check(SENSOR_CAP_FRONT) == sensor_flag_before_move[SENSOR_CAP_FRONT]))
                {
                    // debug_printf(LOG_TAG, "sensor cap_lift motor is stop but the front sensor is not triggered\n");
                    motor_cap_front_behind.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CAP_FRONT);
                }
            }

            if (sensor_flag & (ON << SENSOR_CROSS_LEFT))
            {
                time_cnt[SENSOR_CROSS_LEFT]++;
                if (sensor_state_check(SENSOR_CROSS_LEFT) == SENSOR_MOTOR_HORIZONTAL_LEFT_CHECK)
                {
                    sensor_check_cnt[SENSOR_CROSS_LEFT]++;
                    if (sensor_check_cnt[SENSOR_CROSS_LEFT] > 2)
                    {
                        sensor_check_cnt[SENSOR_CROSS_LEFT] = 0;
                        // debug_printf(LOG_TAG, "sensor cross lift is triggered\n");
                        motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0, OFF);
                        motor_horizontal.state_error = 0;
                        sensor_flag &= ~(ON << SENSOR_CROSS_LEFT);
                    }
                }
                else if (time_cnt[SENSOR_CROSS_LEFT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor cross lift is not triggered and over time\n");
                    motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0, OFF);
                    motor_horizontal.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CROSS_LEFT);
                }
                else if (!motor_horizontal.state_run && sensor_state_check(SENSOR_CROSS_LEFT) != SENSOR_MOTOR_HORIZONTAL_LEFT_CHECK)
                {
                    // debug_printf(LOG_TAG, "sensor cross lift motor is stop but the front sensor is not triggered\n");
                    motor_horizontal.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CROSS_LEFT);
                }
            }

            if (sensor_flag & (ON << SENSOR_CROSS_RIGHT))
            {
                time_cnt[SENSOR_CROSS_RIGHT]++;
                if (sensor_state_check(SENSOR_CROSS_RIGHT) == SENSOR_MOTOR_HORIZONTAL_RIGHT_CHECK)
                {
                    // sensor_check_cnt[SENSOR_CROSS_RIGHT]++;
                    // if (sensor_check_cnt[SENSOR_CROSS_RIGHT] > 2)
                    // {
                    sensor_check_cnt[SENSOR_CROSS_RIGHT] = 0;
                    // debug_printf(LOG_TAG, "sensor cross right is triggered\n");
                    __HAL_TIM_SET_COUNTER(&htim8, 0); // reset the encoder count
                    horizontal_par.encoder.overflow_count = 0;
                    motor_horizontal.state_error = 0;
                    motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_RIGHT, OFF, 0, ON);
                    motor_horizontal.speed=400;
                    motor_horizontal.accel=400;
                    motor_horizontal.decel=400;
                    motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_RIGHT, OFF, 0, OFF);
                    sensor_flag &= ~(ON << SENSOR_CROSS_RIGHT);
                    // }
                }
                else if (time_cnt[SENSOR_CROSS_RIGHT] > TIME_MOTOR_SENSOR_OVER_TIME)
                {
                    // debug_printf(LOG_TAG, "sensor cross right is not triggered and over time\n");
                    motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_RIGHT, OFF, 0, OFF);
                    motor_horizontal.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CROSS_RIGHT);
                }
                else if (!motor_horizontal.state_run && sensor_state_check(SENSOR_CROSS_RIGHT) != SENSOR_MOTOR_HORIZONTAL_RIGHT_CHECK)
                {
                    // debug_printf(LOG_TAG, "sensor cross right motor is stop but the front sensor is not triggered\n");
                    motor_horizontal.state_error = 1;
                    sensor_flag &= ~(ON << SENSOR_CROSS_RIGHT);
                }
            }
        }

        if (encoder_error_decation_flag) // Realize lateral motor stall detection
        {
            encoder_error_time++;
            if (encoder_error_time == 10)
            {
                encoder_error_time = 0;
                horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                uint32_t Encoder_difference = 0, Step_difference = 0;
                Encoder_difference = abs(horizontal_par.encoder.current_position - horizontal_par.encoder.last_position);
                Step_difference = motor_horizontal.step_count - encoder_error_step;
                if (abs(Step_difference - Encoder_difference * 1.6f) > ENCODER_ERROR_RANGE)
                {
                    encoder_error_decation_flag++;
                }
                horizontal_par.encoder.last_position = horizontal_par.encoder.current_position;
                encoder_error_step = motor_horizontal.step_count;
            }

            if (encoder_error_decation_flag >= 3)
            {
                encoder_error_decation_flag = 0;
                // debug_printf(LOG_TAG, "horizontal motor is error\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_RIGHT, OFF, 0, OFF);
                motor_horizontal.state_error = 1;
                // SEND_REPLY_BUG(0x18);
            }

            if (!motor_horizontal.state_run)
            {
                // // debug_printf(LOG_TAG, "encoder_error_decation is over\n");
                motor_horizontal.state_error = 1;
                encoder_error_decation_flag = 0;
            }
        }
    }
}

static rt_thread_t motor_reset_thread_id = RT_NULL;
rt_event_t motor_reset_event;

void motor_reset_thread_entry(void *parameter)
{
    rt_uint32_t recv_event;
    rt_uint16_t motor_reset_task_time[MOTOR_QUANTITY] = {0}, module_reset_task_time[MODULE_QUANTITY] = {0};
    rt_uint16_t motor_reset_task_flag = 0, module_reset_task_flag = 0;
    rt_uint8_t motor_reset_state[MOTOR_QUANTITY] = {0}, module_reset_state[MODULE_QUANTITY] = {0};

    while (1)
    {
        if (rt_event_recv(motor_reset_event, 0xFFFFFFFF,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          10, &recv_event) == RT_EOK)
        {
            if (recv_event & MOTOR_EVENT_RESET_SAMPLE_IN)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_SAMPLE_IN\n");
                motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_SAMPLE_IN] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_SAMPLE_IN;
                motor_reset_state[MOTOR_SAMPLE_IN] = MOTOR_RESET_SAMPLE_IN_BEHIND;
            }

            if (recv_event & MOTOR_EVENT_RESET_SAMPLE_OUT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_SAMPLE_OUT\n");
                motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_SAMPLE_OUT] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_SAMPLE_OUT;
                motor_reset_state[MOTOR_SAMPLE_OUT] = MOTOR_RESET_SAMPLE_OUT_FRONT;
            }

            if (recv_event & MOTOR_EVENT_RESET_SHAKE_FORWARD_BACKWARD)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_SHAKE_FORWARD_BACKWARD\n");
                motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_BEHIND, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_SHAKE_FRONT_BEHIND] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_SHAKE_FORWARD_BACKWARD;
                motor_reset_state[MOTOR_SHAKE_FRONT_BEHIND] = MOTOR_RESET_SHAKE_BEHIND;
            }

            if (recv_event & MOTOR_EVENT_RESET_SHAKE_LIFT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_SHAKE_LIFT\n");
                motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_SHAKE_LIFT] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_SHAKE_LIFT;
                motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_SHAKE_TOP;
            }
            else if (recv_event & MOTOR_EVENT_RESET_SHAKE_LIFT_SENSOR)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_SHAKE_LIFT_SENSOR\n");
                motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_SHAKE_LIFT] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_SHAKE_LIFT_SENSOR;
                motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_SHAKE_TOP_SENSOR;
            }

            if (recv_event & MOTOR_EVENT_RESET_CAP_FRONT_BEHIND)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_CAP_FRONT_BEHIND\n");
                motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_BEHIND, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_CAP_FRONT_BEHIND] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_CAP_FRONT_BEHIND;
                motor_reset_state[MOTOR_CAP_FRONT_BEHIND] = MOTOR_RESET_CAP_BEHIND;
            }

            if (recv_event & MOTOR_EVENT_RESET_CAP_LIFT)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_CAP_LIFT\n");
                motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_TOP, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_CAP_LIFT] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_CAP_LIFT;
                motor_reset_state[MOTOR_CAP_LIFT] = MOTOR_RESET_CAP_TOP;
            }

            if (recv_event & MOTOR_EVENT_RESET_CAP_GRIPPER)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_CAP_GRIPPER\n");
                motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_RELEASE, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_CAP_GRIPPER] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_CAP_GRIPPER;
                motor_reset_state[MOTOR_CAP_GRIPPER] = MOTOR_RESET_CAP_GRIPPER_RELEASE;
            }

            if (recv_event & MOTOR_EVENT_RESET_HORIZONTAL)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_HORIZONTAL\n");
                motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_RIGHT, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_HORIZONTAL] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_HORIZONTAL;
                motor_reset_state[MOTOR_HORIZONTAL] = MOTOR_RESET_HORIZONTAL_LEFT;
            }

            if (recv_event & MOTOR_EVENT_RESET_SCAN_CAM)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_RESET_SCAN_CAM\n");
                motor_movement_ctrl(&motor_scan_cam, DIR_MOTOR_HORIZONTAL_RIGHT, OFF, 0, OFF);
                motor_reset_task_time[MOTOR_SCAN_CAM] = 0;
                motor_reset_task_flag |= MOTOR_EVENT_RESET_SCAN_CAM;
                motor_reset_state[MOTOR_SCAN_CAM] = MOTOR_RESET_SCAN_CAM_FRONT;
            }

            if (recv_event & MOTOR_EVENT_CAP_RESET)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_CAP_RESET\n");
                module_reset_task_time[MODULE_CAP] = 0;
                module_reset_task_flag |= MOTOR_EVENT_CAP_RESET;
                module_reset_state[MODULE_CAP] = MODULE_RESET_CAP_MOTOR_STOP;
            }

            if (recv_event & MOTOR_EVENT_SHAKE_RESET)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SHAKE_RESET\n");
                module_reset_task_time[MODULE_SHAKE] = 0;
                module_reset_task_flag |= MOTOR_EVENT_SHAKE_RESET;
                module_reset_state[MODULE_SHAKE] = MODULE_RESET_SHAKE_MOTOR_STOP;
            }

            if (recv_event & MOTOR_EVENT_SCAN_RESET)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SCAN_RESET\n");
                module_reset_task_time[MODULE_SCAN] = 0;
                module_reset_task_flag |= MOTOR_EVENT_SCAN_RESET;
                module_reset_state[MODULE_SCAN] = MODULE_RESET_SCAN_MOTOR_STOP;
            }

            if (recv_event & MOTOR_EVENT_SAMPLE_IN_RESET)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SAMPLE_IN_RESET\n");
                module_reset_task_time[MODULE_SAMPLE_IN] = 0;
                module_reset_task_flag |= MOTOR_EVENT_SAMPLE_IN_RESET;
                module_reset_state[MODULE_SAMPLE_IN] = MODULE_RESET_SAMPLE_IN_MOTOR_STOP;
            }

            if (recv_event & MOTOR_EVENT_SAMPLE_OUT_RESET)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_SAMPLE_OUT_RESET\n");
                module_reset_task_time[MODULE_SAMPLE_OUT] = 0;
                module_reset_task_flag |= MOTOR_EVENT_SAMPLE_OUT_RESET;
                module_reset_state[MODULE_SAMPLE_OUT] = MODULE_RESET_SAMPLE_OUT_MOTOR_STOP;
            }

            if (recv_event & MOTOR_EVENT_HORIZONTAL_RESET)
            {
                // debug_printf(LOG_TAG, "The current task is changed to MOTOR_EVENT_HORIZONTAL_RESET\n");
                module_reset_task_time[MODULE_HORIZONTAL] = 0;
                module_reset_task_flag |= MOTOR_EVENT_HORIZONTAL_RESET;
                module_reset_state[MODULE_HORIZONTAL] = MODULE_RESET_HORIZONTAL_MOTOR_STOP;
            }
        }

        if (motor_reset_task_flag)
        {
            if (motor_reset_task_flag & MOTOR_EVENT_RESET_SAMPLE_IN)
            {
                motor_reset_task_time[MOTOR_SAMPLE_IN]++;
                switch (motor_reset_state[MOTOR_SAMPLE_IN])
                {
                case MOTOR_RESET_SAMPLE_IN_BEHIND:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_IN_BEHIND);
                    motor_reset_state[MOTOR_SAMPLE_IN] = MOTOR_RESET_SAMPLE_IN_BEHIND_ALLTTLE;
                    break;
                }
                case MOTOR_RESET_SAMPLE_IN_BEHIND_ALLTTLE:
                {

                    if (!motor_sample_in.state_run)
                    {
                        motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_BEHIND, ON, 500, OFF);
                        motor_reset_state[MOTOR_SAMPLE_IN] = MOTOR_RESET_SAMPLE_IN_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_SAMPLE_IN] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset sample in motor task is error\n");
                        SEND_REPLY_BUG(0x10);
                        motor_reset_state[MOTOR_SAMPLE_IN] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_SAMPLE_IN_SEND_CODE:
                {
                    if (!motor_sample_in.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset sample in motor task is over\n");
                        SEND_REPLY_FINISH(0x60, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_SAMPLE_IN] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_SAMPLE_IN] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset sample in motor task is error\n");
                        SEND_REPLY_BUG(0x10);
                        motor_reset_state[MOTOR_SAMPLE_IN] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_SAMPLE_IN;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_SAMPLE_OUT)
            {
                motor_reset_task_time[MOTOR_SAMPLE_OUT]++;
                switch (motor_reset_state[MOTOR_SAMPLE_OUT])
                {
                case MOTOR_RESET_SAMPLE_OUT_FRONT:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_OUT_FRONT);
                    motor_reset_state[MOTOR_SAMPLE_OUT] = MOTOR_RESET_SAMPLE_OUT_FRONT_ALLTTLE;
                    break;
                }
                case MOTOR_RESET_SAMPLE_OUT_FRONT_ALLTTLE:
                {
                    if (!motor_sample_out.state_run)
                    {
                        motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, ON, 300, OFF);
                        motor_reset_state[MOTOR_SAMPLE_OUT] = MOTOR_RESET_SAMPLE_OUT_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_SAMPLE_OUT] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset sample out motor task is error\n");
                        SEND_REPLY_BUG(0x11);
                        motor_reset_state[MOTOR_SAMPLE_OUT] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_SAMPLE_OUT_SEND_CODE:
                {
                    if (!motor_sample_out.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset sample out motor task is over\n");
                        SEND_REPLY_FINISH(0x68, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_SAMPLE_OUT] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_SAMPLE_OUT] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset sample out motor task is error\n");
                        SEND_REPLY_BUG(0x11);
                        motor_reset_state[MOTOR_SAMPLE_OUT] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_SAMPLE_OUT;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_SHAKE_FORWARD_BACKWARD)
            {
                motor_reset_task_time[MOTOR_SHAKE_FRONT_BEHIND]++;
                switch (motor_reset_state[MOTOR_SHAKE_FRONT_BEHIND])
                {
                case MOTOR_RESET_SHAKE_BEHIND:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_FRONT_BEHIND_BEHIND);
                    motor_reset_state[MOTOR_SHAKE_FRONT_BEHIND] = MOTOR_RESET_SHAKE_BEHIND_ALLTTLE;

                    break;
                }
                case MOTOR_RESET_SHAKE_BEHIND_ALLTTLE:
                {
                    if (!motor_shake_front_behind.state_run)
                    {
                        motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_BEHIND, ON, SPR, OFF);
                        motor_reset_task_time[MOTOR_SHAKE_FRONT_BEHIND] = 0;
                        motor_reset_state[MOTOR_SHAKE_FRONT_BEHIND] = MOTOR_RESET_SHAKE_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_SHAKE_FRONT_BEHIND] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset shake F_B motor task is error\n");
                        SEND_REPLY_BUG(0x13);
                        motor_reset_state[MOTOR_SHAKE_FRONT_BEHIND] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_SHAKE_SEND_CODE:
                {
                    if (!motor_shake_front_behind.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset shake F_B motor task is over\n");
                        SEND_REPLY_FINISH(0x63, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_SHAKE_FRONT_BEHIND] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_SHAKE_FRONT_BEHIND] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset shake F_B motor task is error\n");
                        SEND_REPLY_BUG(0x13);
                        motor_reset_state[MOTOR_SHAKE_FRONT_BEHIND] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_SHAKE_FORWARD_BACKWARD;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_SHAKE_LIFT)
            {
                motor_reset_task_time[MOTOR_SHAKE_LIFT]++;
                switch (motor_reset_state[MOTOR_SHAKE_LIFT])
                {
                case MOTOR_RESET_SHAKE_TOP:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                    motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_SHAKE_TOP_ALLTTLE;
                    break;
                }
                case MOTOR_RESET_SHAKE_TOP_ALLTTLE:
                {
                    if (!motor_shake_lift.state_run)
                    {
                        motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, ON, 7900, OFF);
                        motor_reset_task_time[MOTOR_SHAKE_LIFT] = 0;
                        motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_SHAKE_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_SHAKE_LIFT] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset shake lift motor task is error\n");
                        SEND_REPLY_BUG(0x14);
                        motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_SHAKE_SEND_CODE:
                {
                    if (!motor_shake_lift.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset shake lift motor task is over\n");
                        SEND_REPLY_FINISH(0x64, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_SHAKE_LIFT] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset shake lift motor task is error\n");
                        SEND_REPLY_BUG(0x14);
                        motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_SHAKE_LIFT;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_SHAKE_LIFT_SENSOR)
            {
                motor_reset_task_time[MOTOR_SHAKE_LIFT]++;
                switch (motor_reset_state[MOTOR_SHAKE_LIFT])
                {
                case MOTOR_RESET_SHAKE_TOP_SENSOR:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                    motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_SHAKE_TOP_SENSOR_SEND_CODE;
                    break;
                }

                case MOTOR_RESET_SHAKE_TOP_SENSOR_SEND_CODE:
                {
                    if (!motor_shake_lift.state_run)
                    {
                        SEND_REPLY_FINISH(0x6A, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_SHAKE_LIFT] > 1000)
                    {
                        SEND_REPLY_BUG(0x14);
                        motor_reset_state[MOTOR_SHAKE_LIFT] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_SHAKE_LIFT_SENSOR;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_CAP_FRONT_BEHIND)
            {
                motor_reset_task_time[MOTOR_CAP_FRONT_BEHIND]++;
                switch (motor_reset_state[MOTOR_CAP_FRONT_BEHIND])
                {
                case MOTOR_RESET_CAP_BEHIND:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_FRONT_BEHIND_BEHIND);
                    motor_reset_state[MOTOR_CAP_FRONT_BEHIND] = MOTOR_RESET_CAP_BEHIND_ALLTTLE;
                    break;
                }
                case MOTOR_RESET_CAP_BEHIND_ALLTTLE:
                {
                    if (!motor_cap_front_behind.state_run)
                    {
                        motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_BEHIND, ON, SPR, OFF);
                        motor_reset_task_time[MOTOR_CAP_FRONT_BEHIND] = 0;
                        motor_reset_state[MOTOR_CAP_FRONT_BEHIND] = MOTOR_RESET_CAP_TOP_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_CAP_FRONT_BEHIND] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset cap F_B motor task is error\n");
                        SEND_REPLY_BUG(0x15);
                        SEND_REPLY_FINISH(0x65, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_CAP_FRONT_BEHIND] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_CAP_TOP_SEND_CODE:
                {
                    if (!motor_cap_front_behind.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset cap F_B motor task is over\n");
                        SEND_REPLY_FINISH(0x65, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_CAP_FRONT_BEHIND] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_CAP_FRONT_BEHIND] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset cap F_B motor task is error\n");
                        SEND_REPLY_BUG(0x15);
                        motor_reset_state[MOTOR_CAP_FRONT_BEHIND] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_CAP_FRONT_BEHIND;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_CAP_LIFT)
            {
                motor_reset_task_time[MOTOR_CAP_LIFT]++;
                switch (motor_reset_state[MOTOR_CAP_LIFT])
                {
                case MOTOR_RESET_CAP_TOP:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_LIFT_TOP);
                    motor_reset_state[MOTOR_CAP_LIFT] = MOTOR_RESET_CAP_TOP_ALLTTLE;
                    break;
                }
                case MOTOR_RESET_CAP_TOP_ALLTTLE:
                {
                    if (!motor_cap_lift.state_run)
                    {
                        motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_TOP, ON, SPR, OFF);
                        motor_reset_task_time[MOTOR_CAP_LIFT] = 0;
                        motor_reset_state[MOTOR_CAP_LIFT] = MOTOR_RESET_CAP_TOP_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_CAP_LIFT] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset cap lift motor task is error\n");
                        SEND_REPLY_BUG(0x16);
                        motor_reset_state[MOTOR_CAP_LIFT] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_CAP_TOP_SEND_CODE:
                {
                    if (!motor_cap_lift.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset cap lift motor task is over\n");
                        SEND_REPLY_FINISH(0x66, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_CAP_LIFT] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_CAP_LIFT] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset cap lift motor task is error\n");
                        SEND_REPLY_BUG(0x16);
                        motor_reset_state[MOTOR_CAP_LIFT] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_CAP_LIFT;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_CAP_GRIPPER)
            {
                motor_reset_task_time[MOTOR_CAP_GRIPPER]++;
                switch (motor_reset_state[MOTOR_CAP_GRIPPER])
                {
                case MOTOR_RESET_CAP_GRIPPER_RELEASE:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_GRIPPER_RELEASE);
                    motor_reset_state[MOTOR_CAP_GRIPPER] = MOTOR_RESET_CAP_GRIPPER_RELEASE_ALLTTLE;
                    break;
                }
                case MOTOR_RESET_CAP_GRIPPER_RELEASE_ALLTTLE:
                {
                    if (!motor_cap_gripper.state_run)
                    {
                        motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_RELEASE, ON, SPR, OFF);
                        motor_reset_task_time[MOTOR_CAP_GRIPPER] = 0;
                        motor_reset_state[MOTOR_CAP_GRIPPER] = MOTOR_RESET_CAP_GRIPPER_RELEASE_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_CAP_GRIPPER] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset cap gripper motor task is error\n");
                        SEND_REPLY_BUG(0x17);
                        motor_reset_state[MOTOR_CAP_GRIPPER] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_CAP_GRIPPER_RELEASE_SEND_CODE:
                {
                    if (!motor_cap_gripper.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset cap gripper motor task is over\n");
                        SEND_REPLY_FINISH(0x67, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_CAP_GRIPPER] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_CAP_GRIPPER] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset cap gripper motor task is error\n");
                        SEND_REPLY_BUG(0x17);
                        motor_reset_state[MOTOR_CAP_GRIPPER] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_CAP_GRIPPER;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_HORIZONTAL)
            {
                motor_reset_task_time[MOTOR_HORIZONTAL]++;
                switch (motor_reset_state[MOTOR_HORIZONTAL])
                {
                case MOTOR_RESET_HORIZONTAL_LEFT:
                {
                    if (sensor_state_check(SENSOR_CROSS_RIGHT) == SENSOR_MOTOR_HORIZONTAL_RIGHT_CHECK)
                    {
                        motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, ON, SPR, OFF);
                    }
                    motor_reset_state[MOTOR_HORIZONTAL] = MOTOR_RESET_HORIZONTAL_RIGHT;
                    break;
                }
                case MOTOR_RESET_HORIZONTAL_RIGHT:
                {
                    if (!motor_horizontal.state_run)
                    {
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_RIGHT);
                        motor_reset_task_time[MOTOR_HORIZONTAL] = 0;
                        motor_reset_state[MOTOR_HORIZONTAL] = MOTOR_RESET_HORIZONTAL_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_HORIZONTAL] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset horizontal motor task is error\n");
                        SEND_REPLY_BUG(0x19);
                        motor_reset_state[MOTOR_HORIZONTAL] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_HORIZONTAL_SEND_CODE:
                {
                    if (!motor_horizontal.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset horizontal motor task is over\n");
                        SEND_REPLY_FINISH(0x69, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_HORIZONTAL] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_HORIZONTAL] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset horizontal motor task is error\n");
                        SEND_REPLY_BUG(0x19);
                        motor_reset_state[MOTOR_HORIZONTAL] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_HORIZONTAL;
                    break;
                }
            }

            if (motor_reset_task_flag & MOTOR_EVENT_RESET_SCAN_CAM)
            {
                motor_reset_task_time[MOTOR_SCAN_CAM]++;
                switch (motor_reset_state[MOTOR_SCAN_CAM])
                {
                case MOTOR_RESET_SCAN_CAM_FRONT:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_FRONT);
                    motor_reset_state[MOTOR_SCAN_CAM] = MOTOR_RESET_SCAN_CAM_BEHIND;
                    break;
                }
                case MOTOR_RESET_SCAN_CAM_BEHIND:
                {
                    if (motor_scan_cam.state_run == HOLD)
                    {
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                        motor_reset_task_time[MOTOR_SCAN_CAM] = 0;
                        motor_reset_state[MOTOR_SCAN_CAM] = MOTOR_RESET_SCAN_CAM_SEND_CODE;
                    }
                    else if (motor_reset_task_time[MOTOR_SCAN_CAM] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset scan cam motor task is error\n");
                        SEND_REPLY_BUG(0x12);
                        SEND_REPLY_FINISH(0x61, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_SCAN_CAM] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                case MOTOR_RESET_SCAN_CAM_SEND_CODE:
                {
                    if (!motor_scan_cam.state_run)
                    {
                        // debug_printf(LOG_TAG, "reset scan cam motor task is over\n");
                        SEND_REPLY_FINISH(0x61, 0x00, 0x00, 0x00, 0xff);
                        motor_reset_state[MOTOR_SCAN_CAM] = MOTOR_RESET_NO_EVENT;
                    }
                    else if (motor_reset_task_time[MOTOR_SCAN_CAM] > 1000)
                    {
                        // debug_printf(LOG_TAG, "reset scan cam motor task is error\n");
                        SEND_REPLY_BUG(0x12);
                        motor_reset_state[MOTOR_SCAN_CAM] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    motor_reset_task_flag &= ~MOTOR_EVENT_RESET_SCAN_CAM;
                    break;
                }
            }
        }

        if (module_reset_task_flag)
        {
            if (module_reset_task_flag & MOTOR_EVENT_CAP_RESET)
            {
                module_reset_task_time[MODULE_CAP]++;
                switch (module_reset_state[MODULE_CAP])
                {
                case MODULE_RESET_CAP_MOTOR_STOP:
                {
                    motor_movement_ctrl(&motor_cap_lift, CCW, OFF, 0, OFF);
                    motor_movement_ctrl(&motor_cap_gripper, CCW, OFF, 0, OFF);
                    motor_movement_ctrl(&motor_cap_front_behind, CCW, OFF, 0, OFF);
                    module_reset_state[MODULE_CAP] = MODULE_RESET_CAP_GRIPPER_RELEASE;
                    break;
                }
                case MODULE_RESET_CAP_GRIPPER_RELEASE:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_GRIPPER_RELEASE);
                    module_reset_state[MODULE_CAP] = MODULE_RESET_CAP_LIFT_TOP;
                    break;
                }
                case MODULE_RESET_CAP_LIFT_TOP:
                {
                    if (!motor_cap_gripper.state_run)
                    {
                        motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_RELEASE, ON, SPR, OFF);
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_LIFT_TOP);
                        module_reset_state[MODULE_CAP] = MODULE_RESET_CAP_FORWARD_BACKWARD_BEHIND;
                    }
                    break;
                }
                case MODULE_RESET_CAP_FORWARD_BACKWARD_BEHIND:
                {
                    if (!motor_cap_lift.state_run)
                    {
                        motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_TOP, ON, SPR, OFF);
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_FRONT_BEHIND_BEHIND);
                        module_reset_state[MODULE_CAP] = MODULE_RESET_CAP_FORWARD_BACKWARD_BEHIND_ALITTLE;
                    }
                    break;
                }
                case MODULE_RESET_CAP_FORWARD_BACKWARD_BEHIND_ALITTLE:
                {
                    if (!motor_cap_front_behind.state_run)
                    {
                        motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_BEHIND, ON, SPR, OFF);
                        module_reset_state[MODULE_CAP] = MODULE_RESET_CAP_SEND_FINISHED;
                    }
                    break;
                }
                case MODULE_RESET_CAP_SEND_FINISHED:
                {
                    if (!motor_cap_front_behind.state_run)
                    {
                        module_reset_state[MODULE_CAP] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    module_reset_task_flag &= ~MOTOR_EVENT_CAP_RESET;
                    break;
                }
            }

            if (module_reset_task_flag & MOTOR_EVENT_SHAKE_RESET)
            {
                module_reset_task_time[MODULE_SHAKE]++;
                switch (module_reset_state[MODULE_SHAKE])
                {
                case MODULE_RESET_SHAKE_MOTOR_STOP:
                {
                    motor_movement_ctrl(&motor_shake_lift, CCW, OFF, 0, OFF);
                    motor_movement_ctrl(&motor_shake_front_behind, CCW, OFF, 0, OFF);
                    module_reset_state[MODULE_SHAKE] = MODULE_RESET_SHAKE_LIFT_TOP;
                    break;
                }
                case MODULE_RESET_SHAKE_LIFT_TOP:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                    module_reset_state[MODULE_SHAKE] = MODULE_RESET_SHAKE_FORWARD_BACKWARD_BEHIND;
                    break;
                }
                case MODULE_RESET_SHAKE_FORWARD_BACKWARD_BEHIND:
                {
                    if (!motor_shake_lift.state_run)
                    {
                        motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, ON, 7900, OFF);
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_FRONT_BEHIND_BEHIND);
                        module_reset_state[MODULE_SHAKE] = MODULE_RESET_SHAKE_FORWARD_BACKWARD_BEHIND_ALITTLE;
                    }
                    break;
                }
                case MODULE_RESET_SHAKE_FORWARD_BACKWARD_BEHIND_ALITTLE:
                {
                    if (!motor_shake_front_behind.state_run)
                    {
                        motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_BEHIND, ON, SPR, OFF);
                        module_reset_state[MODULE_SHAKE] = MODULE_RESET_SHAKE_SEND_FINISHED;
                    }
                    break;
                }
                case MODULE_RESET_SHAKE_SEND_FINISHED:
                {
                    if (!motor_shake_front_behind.state_run)
                    {

                        module_reset_state[MODULE_SHAKE] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    module_reset_task_flag &= ~MOTOR_EVENT_SHAKE_RESET;
                    break;
                }
            }
            if (module_reset_task_flag & MOTOR_EVENT_SCAN_RESET)
            {
                module_reset_task_time[MODULE_SCAN]++;
                switch (module_reset_state[MODULE_SCAN])
                {
                case MODULE_RESET_SCAN_MOTOR_STOP:
                {
                    motor_movement_ctrl(&motor_scan_cam, CCW, OFF, 0, OFF);
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                    module_reset_state[MODULE_SCAN] = MODULE_RESET_SCAN_CAM_FRONT;
                    break;
                }
                case MODULE_RESET_SCAN_CAM_FRONT:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_FRONT);
                    module_reset_state[MODULE_SCAN] = MODULE_RESET_SCAN_ROTATION_START;
                    break;
                }
                case MODULE_RESET_SCAN_ROTATION_START:
                {
                    if (motor_scan_cam.state_run == HOLD)
                    {
                        motor_movement_ctrl(&motor_scan_rotation, CCW, ON, 0.5 * SPR, OFF);
                        module_reset_state[MODULE_SCAN] = MODULE_RESET_SCAN_ROTATION_STOP;
                    }
                    break;
                }
                case MODULE_RESET_SCAN_ROTATION_STOP:
                {
                    if (!motor_scan_rotation.state_run)
                    {
                        module_reset_state[MODULE_SCAN] = MODULE_RESET_SCAN_CAM_BEHIND;
                    }
                    break;
                }
                case MODULE_RESET_SCAN_CAM_BEHIND:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                    module_reset_state[MODULE_SCAN] = MODULE_RESET_SCAN_SEND_FINISHED;
                    break;
                }
                case MODULE_RESET_SCAN_SEND_FINISHED:
                {
                    if (!motor_scan_cam.state_run && sensor_state_check(SENSOR_SCANCODE) == SENSOR_MOTOR_SCAN_CAM_CHECK)
                    {
                        module_reset_state[MODULE_SCAN] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    module_reset_task_flag &= ~MOTOR_EVENT_SCAN_RESET;
                    break;
                }
            }

            if (module_reset_task_flag & MOTOR_EVENT_SAMPLE_IN_RESET)
            {
                module_reset_task_time[MODULE_SAMPLE_IN]++;
                switch (module_reset_state[MODULE_SAMPLE_IN])
                {
                case MODULE_RESET_SAMPLE_IN_MOTOR_STOP:
                {
                    motor_movement_ctrl(&motor_sample_in, CCW, OFF, 0, OFF);
                    module_reset_state[MODULE_SAMPLE_IN] = MODULE_RESET_SAMPLE_IN_BEHIND;
                    break;
                }
                case MODULE_RESET_SAMPLE_IN_BEHIND:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_IN_BEHIND);
                    module_reset_state[MODULE_SAMPLE_IN] = MODULE_RESET_SAMPLE_IN_BEHIND_ALLTTLE;
                    break;
                }
                case MODULE_RESET_SAMPLE_IN_BEHIND_ALLTTLE:
                {
                    if (!motor_sample_in.state_run)
                    {
                        motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_BEHIND, ON, 500, OFF);
                        module_reset_state[MODULE_SAMPLE_IN] = MODULE_RESET_SAMPLE_IN_SEND_FINISHED;
                    }
                    break;
                }
                case MODULE_RESET_SAMPLE_IN_SEND_FINISHED:
                {
                    if (!motor_sample_in.state_run)
                    {

                        module_reset_state[MODULE_SAMPLE_IN] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    module_reset_task_flag &= ~MOTOR_EVENT_SAMPLE_IN_RESET;
                    break;
                }
            }

            if (module_reset_task_flag & MOTOR_EVENT_SAMPLE_OUT_RESET)
            {
                module_reset_task_time[MODULE_SAMPLE_OUT]++;
                switch (module_reset_state[MODULE_SAMPLE_OUT])
                {
                case MODULE_RESET_SAMPLE_OUT_MOTOR_STOP:
                {
                    motor_movement_ctrl(&motor_sample_out, CCW, OFF, 0, OFF);
                    module_reset_state[MODULE_SAMPLE_OUT] = MODULE_RESET_SAMPLE_OUT_FRONT;
                    break;
                }
                case MODULE_RESET_SAMPLE_OUT_FRONT:
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_OUT_FRONT);
                    module_reset_state[MODULE_SAMPLE_OUT] = MODULE_RESET_SAMPLE_OUT_FRONT_ALLTTLE;
                    break;
                }
                case MODULE_RESET_SAMPLE_OUT_FRONT_ALLTTLE:
                {
                    if (!motor_sample_out.state_run)
                    {
                        motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, ON, 300, OFF);
                        module_reset_state[MODULE_SAMPLE_OUT] = MODULE_RESET_SAMPLE_OUT_SEND_FINISHED;
                    }
                    break;
                }
                case MODULE_RESET_SAMPLE_OUT_SEND_FINISHED:
                {
                    if (!motor_sample_out.state_run)
                    {

                        module_reset_state[MODULE_SAMPLE_OUT] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    module_reset_task_flag &= ~MOTOR_EVENT_SAMPLE_OUT_RESET;
                    break;
                }
            }

            if (module_reset_task_flag & MOTOR_EVENT_HORIZONTAL_RESET)
            {
                module_reset_task_time[MODULE_HORIZONTAL]++;
                switch (module_reset_state[MODULE_HORIZONTAL])
                {
                case MODULE_RESET_HORIZONTAL_MOTOR_STOP:
                {
                    motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, OFF, 0, OFF);
                    module_reset_state[MODULE_HORIZONTAL] = MODULE_RESET_HORIZONTAL_LEFT;
                    break;
                }
                case MODULE_RESET_HORIZONTAL_LEFT:
                {
                    if (sensor_state_check(SENSOR_CROSS_RIGHT) == SENSOR_MOTOR_HORIZONTAL_RIGHT_CHECK)
                    {
                        motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_HORIZONTAL_LEFT, ON, SPR, OFF);
                    }
                    module_reset_state[MODULE_HORIZONTAL] = MODULE_RESET_HORIZONTAL_RIGHT;
                    break;
                }
                case MODULE_RESET_HORIZONTAL_RIGHT:
                {
                    if (!motor_horizontal.state_run)
                    {
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_RIGHT);
                        module_reset_state[MODULE_HORIZONTAL] = MODULE_RESET_HORIZONTAL_SEND_FINISHED;
                    }
                    break;
                }
                case MODULE_RESET_HORIZONTAL_SEND_FINISHED:
                {
                    if (!motor_horizontal.state_run)
                    {

                        module_reset_state[MODULE_HORIZONTAL] = MOTOR_RESET_NO_EVENT;
                    }
                    break;
                }
                default:
                    module_reset_task_flag &= ~MOTOR_EVENT_HORIZONTAL_RESET;
                    break;
                }
            }
        }
    }
}
/**********************************************************************************
 * @brief     Motor control thread initialization function
 * @author    xx
 * @date      2024-12-23
 * @return    int
 *********************************************************************************/
static int motor_thread_init(void)
{
    motor_position_control_event = rt_event_create("motor_position_control_event", RT_IPC_FLAG_FIFO);
    if (motor_position_control_event == RT_NULL)
    {
        // debug_printf(LOG_TAG, "Failed to create motor_position_control_event object.\n");
        return -1;
    }

    motor_position_control_thread_id = rt_thread_create("motor_position_control_thread",
                                                        motor_position_control_thread_entry, RT_NULL,
                                                        512,
                                                        8,
                                                        10);
    if (motor_position_control_thread_id != NULL)
    {
        rt_thread_startup(motor_position_control_thread_id);
    }
    else
    {
        return -1;
    }

    motor_reset_event = rt_event_create("motor_reset_event", RT_IPC_FLAG_FIFO);
    if (motor_reset_event == RT_NULL)
    {
        // debug_printf(LOG_TAG, "Failed to create motor_reset_event object.\n");
        return -1;
    }

    motor_reset_thread_id = rt_thread_create("motor_reset_thread",
                                             motor_reset_thread_entry, RT_NULL,
                                             512,
                                             9,
                                             10);
    if (motor_reset_thread_id != NULL)
    {
        rt_thread_startup(motor_reset_thread_id);
    }
    else
    {
        return -1;
    }
    return 0;
}
INIT_APP_EXPORT(motor_thread_init);

static int motor_sample(int argc, char *argv[])
{
    int event_number = atoi(argv[1]);

    switch (event_number)
    {
    case 1:
        motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_CLOSE, ON, 15000, OFF);
        break;
    case 2:
        motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_RELEASE, ON, 15000, OFF);
        break;
    case 3:
        rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
        break;
    case 4:
        rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SHAKE);
        break;
    case 5:
        rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_CAP);
        break;
    case 6:
        rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_OUT_FRONT);
        break;
    case 7:
        rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_FRONT);
        break;
    case 8:
        rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
        break;
    case 9:
        rt_event_send(motor_reset_event, MOTOR_EVENT_HORIZONTAL_RESET);
        break;
    case 10:
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_SAMPLE_OUT);
        break;
    case 11:
        rt_event_send(motor_reset_event, MOTOR_EVENT_RESET_SHAKE_LIFT);
        break;
    default:
        break;
    }
    return 0;
}

MSH_CMD_EXPORT(motor_sample, motor control sample);
