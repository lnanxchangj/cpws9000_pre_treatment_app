#include "process.h"
#include "motor.h"
#include "sensor.h"
#include "mj_3000.h"
#include "communication.h"

#define LOG_TAG "process:"

rt_event_t process_event;
static rt_thread_t process_thread_id = RT_NULL;
static process_state_t process_state = PROCESS_NO_RUN;
static state_t state = EMPTY;
static uint8_t shake_process_tube_check_scan_flag = 0;

void process_thread_entry(void *parameter)
{
    rt_uint32_t recv_event;
    rt_uint32_t time_cnt = 0;
    while (1)
    {
        if (rt_event_recv(process_event, 0xFFFFFFFF,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          10, &recv_event) == RT_EOK)
        {
            if (recv_event & PROCESS_EVENT_SAMPLE_IN)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_SAMPLE_IN\n");
                time_cnt = 0;
                process_state = PROCESS_SAMPLE_IN;
                state = SAMPLE_IN_EVENT_STOP_MOTOR;
            }
            else if (recv_event & PROCESS_EVENT_SAMPLE_OUT)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_SAMPLE_OUT\n");
                time_cnt = 0;
                process_state = PROCESS_SAMPLE_OUT;
                state = SAMPLE_OUT_EVENT_STOP_MOTOR;
            }
            else if (recv_event & PROCESS_EVENT_SCAN_CODE)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_SCAN_CODE\n");
                time_cnt = 0;
                extern uint8_t scan_mode;
                scan_mode = 1;
                process_state = PROCESS_SCAN_CODE;
                state = SCAN_CODE_EVENT_STOP_MOTOR;
            }
            else if (recv_event & PROCESS_EVENT_SHAKE_START)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_SHAKE_START\n");
                time_cnt = 0;
                process_state = PROCESS_SHAKE_START;
                state = SHAKE_EVENT_START_STOP_MOTOR;
            }
            else if (recv_event & PROCESS_EVENT_SHAKE_STOP)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_SHAKE_STOP\n");
                time_cnt = 0;
                process_state = PROCESS_SHAKE_STOP;
                state = SHAKE_EVENT_STOP_STOP_MOTOR;
            }
            else if (recv_event & PROCESS_EVENT_COVER_REMOVE)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_COVER_REMOVE\n");
                time_cnt = 0;
                process_state = PROCESS_COVER_REMOVE;
                state = COVER_REMOVE_EVENT_STOP_MOTOR;
            }
            else if (recv_event & PROCESS_EVENT_COVER_CLOSE)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_COVER_CLOSE\n");
                time_cnt = 0;
                process_state = PROCESS_COVER_CLOSE;
                state = COVER_CLOSE_EVENT_STOP_MOTOR;
            }
            else if (recv_event & RESET_EVENT_ALL)
            {
                debug_printf(LOG_TAG, "The current task is changed to RESET_EVENT_ALL\n");
                all_motor_stop();
                time_cnt = 0;
                process_state = RESET_ALL;
                state = RESET_ALL_EVENT_RESET_BUT_HORIZONTAL;
            }
            else if (recv_event & PROCESS_EVENT_SCAN_CODE_ALL)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_SCAN_CODE_ALL\n");
                time_cnt = 0;
                horizontal_par.current_tube_num = 1;
                extern uint8_t scan_mode;
                scan_mode = 8;
                process_state = PROCESS_SCAN_CODE_ALL;
                state = SCAN_CODE_ALL_EVENT_HORIZONTAL_SCAN;
            }
            else if (recv_event & PROCESS_EVENT_SLEEP)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_SLEEP\n");
                time_cnt = 0;
                all_motor_stop();
                process_state = PROCESS_NO_RUN;
            }
#if USE_SHAKE_TUBE_SENSOR
            else if (recv_event & PROCESS_EVENT_SHAKE_SENSOR_SCAN)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_SHAKE_SENSOR_SCAN\n");
                time_cnt = 0;
                process_state = PROCESS_SHAKE_SENSOR_SCAN;
                state = SHAKE_SENSOR_SCAN_EVENT_STOP_MOTOR;
            }
            else if (recv_event & PROCESS_EVENT_SHAKE_SENSOR_SCAN_ALL)
            {
                debug_printf(LOG_TAG, "The current task is changed to PROCESS_EVENT_SHAKE_SENSOR_SCAN_ALL\n");
                time_cnt = 0;
                horizontal_par.current_tube_num = 1;
                process_state = PROCESS_SHAKE_SENSOR_SCAN_ALL;
                state = SHAKE_SENSOR_SCAN_ALL_HORIZONTAL_SHAKE;
            }
#endif
        }

        time_cnt++;

        switch (process_state)
        {
        case PROCESS_SAMPLE_IN:
        {
            switch (state)
            {
            case SAMPLE_IN_EVENT_STOP_MOTOR:
            {
                motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_sample_in, CCW, OFF, 0, OFF);
                state = SAMPLE_IN_EVENT_HORIZONTAL_SAMPLE_IN;
                break;
            }

            case SAMPLE_IN_EVENT_HORIZONTAL_SAMPLE_IN:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_RIGHT);
                state = SAMPLE_IN_EVENT_SAMPLE_IN_FRONT;
                break;
            }

            case SAMPLE_IN_EVENT_SAMPLE_IN_FRONT:
            {
                if (!motor_horizontal.state_run)
                {
                    // if (sensor_state_check(SENSOR_CROSS_RIGHT) != SENSOR_MOTOR_HORIZONTAL_RIGHT_CHECK)
                    // {
                    //     debug_printf(LOG_TAG, "Executing horizontal motor moves right error...\n");
                    //     SEND_REPLY_BUG(0x19);
                    //     process_state = PROCESS_NO_RUN;
                    // }
                    // else
                    // {
                    // debug_printf(LOG_TAG, "Executing sample in front - horizontal motor on the right...\n");
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_IN_FRONT);
                    time_cnt = 0;
                    state = SAMPLE_IN_EVENT_SAMPLE_IN_FRONT_ALITTLE;
                    // }
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing horizontal motor moves right error...\n");
                    motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x19);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SAMPLE_IN_EVENT_SAMPLE_IN_FRONT_ALITTLE:
            {
                if (!motor_sample_in.state_run)
                {
                    // debug_printf(LOG_TAG, "Executing sample in front - sample_in motor on the front...\n");
                    // if (sensor_state_check(SENSOR_SAMPLE_IN_LIMIT) == SENSOR_MOTOR_SAMPLE_IN_LIMIT_CHECK || sensor_state_check(SENSOR_SAMPLE_IN_FRONT) == SENSOR_MOTOR_SAMPLE_IN_FRONT_CHECK)
                    // {
                    //     motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, ON, firmware_parameter.Step_Injection, OFF);
                    //     time_cnt = 0;
                    //     state = SAMPLE_IN_EVENT_SAMPLE_IN_BEHIND;
                    // }
                    // else
                    // {
                    //     debug_printf(LOG_TAG, "Executing sample_in motor moves error...1\n");
                    //     SEND_REPLY_BUG(0x10);
                    //     process_state = PROCESS_NO_RUN;
                    // }
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_FRONT, ON, firmware_parameter.Step_Injection, OFF);
                    time_cnt = 0;
                    state = SAMPLE_IN_EVENT_SAMPLE_IN_BEHIND;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing sample_in motor moves error...2\n");
                    motor_movement_ctrl(&motor_sample_in, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x10);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SAMPLE_IN_EVENT_SAMPLE_IN_BEHIND:
            {
                if (!motor_sample_in.state_run)
                {
                    // debug_printf(LOG_TAG, "Executing sample in fornt - sample_in motor on the front alittle...\n");
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_IN_BEHIND);
                    time_cnt = 0;
                    state = SAMPLE_IN_EVENT_SAMPLE_IN_BEHIND_ALITTLE;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing sample_in motor moves error...3\n");
                    motor_movement_ctrl(&motor_sample_in, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x10);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SAMPLE_IN_EVENT_SAMPLE_IN_BEHIND_ALITTLE:
            {
                if (!motor_sample_in.state_run)
                {
                    debug_printf(LOG_TAG, "Executing process sample in over\n");
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_BEHIND, ON, 300, OFF);
                    state = SAMPLE_IN_EVENT_SEND_FINISHED;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing sample_in motor moves error...5\n");
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_BEHIND, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x10);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SAMPLE_IN_EVENT_SEND_FINISHED:
            {
                if (!motor_sample_in.state_run)
                {
                    if (sensor_state_check(SENSOR_SAMPLE_IN_LIMIT) == SENSOR_MOTOR_SAMPLE_IN_LIMIT_UNCHECK)
                    {
                        SEND_REPLY_FINISH(0x02, 0x01, 0x00, 0x00, 0xff);
                    }
                    else
                    {
                        SEND_REPLY_FINISH(0x02, 0x03, 0x00, 0x00, 0xff);
                    }
                    process_state = PROCESS_NO_RUN;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing sample_in motor moves error...6\n");
                    motor_movement_ctrl(&motor_sample_in, DIR_MOTOR_SAMPLE_IN_BEHIND, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x10);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }
            default:
            {
                process_state = PROCESS_NO_RUN;
                debug_printf(LOG_TAG, "Sample in process completed or unknown state.\n");
                break;
            }
            }
            break;
        }

        case PROCESS_SAMPLE_OUT:
        {
            switch (state)
            {
            case SAMPLE_OUT_EVENT_STOP_MOTOR:
            {
                motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_sample_out, CCW, OFF, 0, OFF);
                state = SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT_FIRST;
                break;
            }
            case SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT_FIRST:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_OUT_FRONT);
                time_cnt = 0;
                state = SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT_FIRST_ALITTLE;
                break;
            }
            case SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT_FIRST_ALITTLE:
            {
                if (!motor_sample_out.state_run)
                {
                    motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, ON, 300, OFF);
                    time_cnt = 0;
                    state = SAMPLE_OUT_EVENT_HORIZONTAL_SAMPLE_OUT;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing sample_out motor moves error1...\n");
                    motor_movement_ctrl(&motor_sample_out, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x11);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }
            case SAMPLE_OUT_EVENT_HORIZONTAL_SAMPLE_OUT:
            {
                // debug_printf(LOG_TAG, "Executing horizontal sample out...\n");
                if (!motor_sample_out.state_run)
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_LEFT);
                    time_cnt = 0;
                    state = SAMPLE_OUT_EVENT_SAMPLE_OUT_PUSH_TUBE_RACK;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing sample_out motor moves error2...\n");
                    motor_movement_ctrl(&motor_sample_out, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x11);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SAMPLE_OUT_EVENT_SAMPLE_OUT_PUSH_TUBE_RACK:
            {
                if (!motor_horizontal.state_run)
                {
                    debug_printf(LOG_TAG, "Executing sample out push tube rack...\n");
                    // if (sensor_state_check(SENSOR_CROSS_LEFT) != SENSOR_MOTOR_HORIZONTAL_LEFT_CHECK)
                    // {
                    //     debug_printf(LOG_TAG, "Executing horizontal motor moves error1...\n");
                    //     SEND_REPLY_BUG(0x19);
                    //     process_state = PROCESS_NO_RUN;
                    // }
                    // else
                    // {
                    //     // debug_printf(LOG_TAG, "Executing sample out push tube rack...\n");
                    //     rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_OUT_BEHIND);
                    //     time_cnt = 0;
                    //     state = SAMPLE_OUT_EVENT_HORIZONTAL_RESET;
                    // }
                    debug_printf(LOG_TAG, "Executing sample out push tube rack...\n");
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_OUT_BEHIND);
                    time_cnt = 0;
                    state = SAMPLE_OUT_EVENT_HORIZONTAL_RESET;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing horizontal motor moves error2...\n");
                    motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_SAMPLE_OUT_BEHIND, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x19);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SAMPLE_OUT_EVENT_HORIZONTAL_RESET:
            {
                if (!motor_sample_out.state_run)
                {
                    // debug_printf(LOG_TAG, "Executing horizontal reset...\n");
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_RIGHT);
                    time_cnt = 0;
                    state = SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing sample_out motor moves error3...\n");
                    motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_BEHIND, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x11);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT:
            {
                if (!motor_horizontal.state_run)
                {
                    debug_printf(LOG_TAG, "Executing sample out front...\n");
                    // if (sensor_state_check(SENSOR_CROSS_RIGHT) != SENSOR_MOTOR_HORIZONTAL_RIGHT_CHECK)
                    // {
                    //     debug_printf(LOG_TAG, "Executing horizontal motor moves error3...\n");
                    //     SEND_REPLY_BUG(0x19);
                    //     process_state = PROCESS_NO_RUN;
                    // }
                    // else
                    // {
                    //     // debug_printf(LOG_TAG, "Executing sample out front...\n");
                    //     rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_OUT_FRONT);
                    //     time_cnt = 0;
                    //     state = SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT_ALITTLE;
                    // }
                    // debug_printf(LOG_TAG, "Executing sample out front...\n");
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SAMPLE_OUT_FRONT);
                    time_cnt = 0;
                    state = SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT_ALITTLE;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing horizontal motor moves error4...\n");
                    motor_movement_ctrl(&motor_horizontal, DIR_MOTOR_SAMPLE_OUT_BEHIND, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x19);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SAMPLE_OUT_EVENT_SAMPLE_OUT_FRONT_ALITTLE:
            {
                if (!motor_sample_out.state_run)
                {
                    debug_printf(LOG_TAG, "Executing sample out front alittle...\n");
                    // if (sensor_state_check(SENSOR_SAMPLE_OUT_FRONT) != SENSOR_MOTOR_SAMPLE_IN_FRONT_CHECK)
                    // {
                    //     debug_printf(LOG_TAG, "Executing sample_out motor moves error4...\n");
                    //     SEND_REPLY_BUG(0x11);
                    //     process_state = PROCESS_NO_RUN;
                    // }
                    // else
                    // {
                    //     // debug_printf(LOG_TAG, "Executing sample out front alittle...\n");
                    //     motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, ON, 300, OFF);
                    //     state = SAMPLE_OUT_EVENT_SEND_FINISHED;
                    // }
                    // debug_printf(LOG_TAG, "Executing sample out front alittle...\n");
                    motor_movement_ctrl(&motor_sample_out, DIR_MOTOR_SAMPLE_OUT_FRONT, ON, 300, OFF);
                    state = SAMPLE_OUT_EVENT_SEND_FINISHED;
                }
                break;
            }

            case SAMPLE_OUT_EVENT_SEND_FINISHED:
            {
                if (!motor_sample_out.state_run)
                {
                    debug_printf(LOG_TAG, "sample out: over...\n");
                    SEND_REPLY_FINISH(0x07, 0x00, 0x00, 0x00, 0xff);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }
            default:
                process_state = PROCESS_NO_RUN;
                debug_printf(LOG_TAG, "Sample out process completed or unknown state.\n");
                break;
            }
            break;
        }

        case PROCESS_SCAN_CODE:
        {
            switch (state)
            {
            case SCAN_CODE_EVENT_STOP_MOTOR:
            {
                motor_movement_ctrl(&motor_scan_cam, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                state = SCAN_CODE_EVENT_HORIZONTAL_SCAN_CODE;
                break;
            }
            case SCAN_CODE_EVENT_HORIZONTAL_SCAN_CODE:
            {
                // debug_printf(LOG_TAG, "Executing horizontal scan code...\n");
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SCAN);
                time_cnt = 0;
                state = SCAN_CODE_EVENT_CAM_FRONT;
                break;
            }

            case SCAN_CODE_EVENT_CAM_FRONT:
            {
                if (!motor_horizontal.state_run)
                {
                    // debug_printf(LOG_TAG, "Executing cam front...\n");
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.scan_count - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                        SEND_REPLY_BUG(0x19);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_FRONT);
                        time_cnt = 0;
                        state = SCAN_CODE_EVENT_ROTATION_START;
                    }
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                    SEND_REPLY_BUG(0x19);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SCAN_CODE_EVENT_ROTATION_START:
            {
                if (motor_scan_cam.state_run == HOLD)
                {
                    if (sensor_state_check(SENSOR_SCANCODE) == SENSOR_MOTOR_SCAN_CAM_CHECK)
                    {
                        debug_printf(LOG_TAG, "Executing scan_cam motor moves error...\n");
                        SEND_REPLY_BUG(0x12);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        // debug_printf(LOG_TAG, "Executing rotation and camera start...\n");
                        motor_movement_ctrl(&motor_scan_rotation, CCW, ON, 2 * SPR, OFF);
                        rt_event_send(camera_event, CAMERA_EVENT_SCAN_TUBE);
                        time_cnt = 0;
                        state = SCAN_CODE_EVENT_CAMERA_START;
                    }
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing scan_cam motor moves error...\n");
                    SEND_REPLY_BUG(0x12);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SCAN_CODE_EVENT_CAMERA_START:
            {
                if (camera_finish)
                {
                    // debug_printf(LOG_TAG, "Executing camera finish...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                    time_cnt = 0;
                    camera_finish = 0;
                    state = SCAN_CODE_EVENT_SCAN_RESET;
                }
                else if (time_cnt == 200)
                {
                    // debug_printf(LOG_TAG, "Executing camera scan code stop...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                }
                else if (time_cnt == 400)
                {
                    // debug_printf(LOG_TAG, "Executing rotation and camera start again...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, ON, 2 * SPR, OFF);
                }
                else if (time_cnt == 600)
                {
                    // debug_printf(LOG_TAG, "Executing camera can't scan code...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                    time_cnt = 0;
                    state = SCAN_CODE_EVENT_SCAN_RESET;
                }
                break;
            }

            case SCAN_CODE_EVENT_SCAN_RESET:
            {
                // debug_printf(LOG_TAG, "Executing sacn reset...\n");
                if (!motor_scan_cam.state_run && sensor_state_check(SENSOR_SCANCODE) == SENSOR_MOTOR_SCAN_CAM_CHECK)
                {
                    time_cnt = 0;
                    state = SCAN_CODE_EVENT_SCAN_SEND_CODE;
                }
                else if (time_cnt > 500)
                {
                    debug_printf(LOG_TAG, "Executing scan_cam motor moves error...\n");
                    SEND_REPLY_BUG(0x12);
                    state = SCAN_CODE_EVENT_SCAN_SEND_CODE;
                }
                break;
            }
            case SCAN_CODE_EVENT_SCAN_SEND_CODE:
            {
                send_can_frame(scan_code_buff);
                debug_printf(LOG_TAG, "scan code: over...\n");
                process_state = PROCESS_NO_RUN;
                break;
            }

            default:
            {
                process_state = PROCESS_NO_RUN;
                debug_printf(LOG_TAG, "Scan code process completed or unknown state.\n");
                break;
            }
            }
            break;
        }

        case PROCESS_SHAKE_START:
        {
            switch (state)
            {
            case SHAKE_EVENT_START_STOP_MOTOR:
            {
                motor_movement_ctrl(&motor_shake_lift, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_shake_front_behind, CCW, OFF, 0, OFF);
                state = SHAKE_EVENT_START_SHAKE_TOP;
                break;
            }
            case SHAKE_EVENT_START_SHAKE_TOP:
            {
                // debug_printf(LOG_TAG, "Shake start: Moving to top...\n");
                rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                state = SHAKE_EVENT_START_HORIZONTAL_SHAKE;
                break;
            }

            case SHAKE_EVENT_START_HORIZONTAL_SHAKE:
            {
                // debug_printf(LOG_TAG, "Shake start: Horizontal shake...\n");
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SHAKE);
                time_cnt = 0;
                state = SHAKE_EVENT_START_SHAKE_DOWN_TUBE;
                break;
            }

            case SHAKE_EVENT_START_SHAKE_DOWN_TUBE:
            {
                if (!motor_horizontal.state_run && !motor_shake_lift.state_run)
                {
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.shake_count - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        // debug_printf(LOG_TAG, ...\n");
                        SEND_REPLY_BUG(0x18);
                        process_state = PROCESS_NO_RUN;
                        break;
                    }
                    motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_DOWN, ON, firmware_parameter.Step_Shake_Lift_Get_Toss, OFF);
                    time_cnt = 0;
                    state = SHAKE_EVENT_START_SHAKE_TEST_TUBE;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing  motor moves error...\n");
                    if (motor_horizontal.state_run)
                    {
                        motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                        SEND_REPLY_BUG(0x18);
                    }
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SHAKE_EVENT_START_SHAKE_TEST_TUBE:
            {
#if USE_SHAKE_TUBE_SENSOR
                static uint8_t sensor_state = 0;
                static uint8_t state_cnt = 0;
                if (time_cnt > 20)
                {
                    if (sensor_state == sensor_state_check(SENSOR_SHAKE_TUBETEST))
                    {
                        state_cnt++;
                    }
                    else
                    {
                        sensor_state = sensor_state_check(SENSOR_SHAKE_TUBETEST);
                        state_cnt = 0;
                    }
                    if (state_cnt > 10)
                    {
                        // debug_printf(LOG_TAG, "Shake start: Shaking test tube...\n");
                        sensor_state = 0;
                        state_cnt = 0;
                        horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] = sensor_state_check(SENSOR_SHAKE_TUBETEST);
                        state = SHAKE_EVENT_START_SHAKE_FRONT;
                    }
                }
#else
                state = SHAKE_EVENT_START_SHAKE_FRONT;
#endif
                break;
            }

            case SHAKE_EVENT_START_SHAKE_FRONT:
            {
                if (!motor_shake_lift.state_run)
                {
                    if (sensor_state_check(SENSOR_SHAKE_LIFT) == SENSOR_MOTOR_SHAKE_LIFT_CHECK)
                    {
                        debug_printf(LOG_TAG, "Shake start: Shake lift error...\n");
                        SEND_REPLY_BUG(0x14);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        // debug_printf(LOG_TAG, "Shake start: Moving to front...\n");
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_FRONT_BEHIND_FRONT);
                        time_cnt = 0;
                        state = SHAKE_EVENT_START_SHAKE_TOP_AGAIN;
                    }
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Shake start: Shake lift error...\n");
                    SEND_REPLY_BUG(0x14);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SHAKE_EVENT_START_SHAKE_TOP_AGAIN:
            {
                if (!motor_shake_front_behind.state_run)
                {
#if USE_SHAKE_FRONT_SENSOR
                    if (sensor_state_check(SENSOR_SHAKE_FRONT) == SENSOR_MOTOR_SHAKE_F_B_FRONT_CHECK)
                    {
                        // debug_printf(LOG_TAG, "Shake start: Moving to top...\n");
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                        time_cnt = 0;
                        state = SHAKE_EVENT_START_SHAKE_TOP_ALITTLE;
                    }
                    else
                    {
                        debug_printf(LOG_TAG, "Shake start: Shake f_b error...\n");
                        SEND_REPLY_BUG(0x13);
                        process_state = PROCESS_NO_RUN;
                    }
#else
                    if (sensor_state_check(SENSOR_SHAKE_BEHIND) == SENSOR_MOTOR_SHAKE_F_B_BEHIND_CHECK)
                    {
                        debug_printf(LOG_TAG, "Shake start: Shake f_b error...\n");
                        SEND_REPLY_BUG(0x13);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        // debug_printf(LOG_TAG, "Shake start: Moving to top...\n");
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                        time_cnt = 0;
                        state = SHAKE_EVENT_START_SHAKE_TOP_ALITTLE;
                    }
#endif
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Shake start: Shake f_b error...\n");
                    SEND_REPLY_BUG(0x13);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SHAKE_EVENT_START_SHAKE_TOP_ALITTLE:
            {
                if (!motor_shake_lift.state_run)
                {
                    // debug_printf(LOG_TAG, "Shake start: Slight adjustment at top...\n");
                    if (sensor_state_check(SENSOR_SHAKE_LIFT) == SENSOR_MOTOR_SHAKE_LIFT_CHECK)
                    {
                        motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, ON, firmware_parameter.Step_Shake_Range, OFF);
                        time_cnt = 0;
                        state = SHAKE_EVENT_RUNNIG_DOWN;
                    }
                    else
                    {
                        debug_printf(LOG_TAG, "Shake start: Shake lift error...\n");
                        SEND_REPLY_BUG(0x14);
                        process_state = PROCESS_NO_RUN;
                    }
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Shake start: Shake lift error...\n");
                    SEND_REPLY_BUG(0x14);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SHAKE_EVENT_RUNNIG_DOWN:
            {
                if (time_cnt > 300)
                {
                    if (!motor_shake_lift.state_run)
                    {
                        // debug_printf(LOG_TAG, "Shake running: Continuous operation down...\n");
                        motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_DOWN, ON, firmware_parameter.Step_Shake_Range, OFF);
                        horizontal_par.shake_times--;
                        time_cnt = 0;
                        state = SHAKE_EVENT_RUNNIG_TOP;
                    }
                }
                break;
            }

            case SHAKE_EVENT_RUNNIG_TOP:
            {
                if (time_cnt > 300)
                {
                    if (!motor_shake_lift.state_run)
                    {
                        // debug_printf(LOG_TAG, "Shake running: Continuous operation top...\n");
                        if (horizontal_par.shake_times == 0)
                        {
                            debug_printf(LOG_TAG, "Shake start: over...\n");
                            SEND_REPLY_FINISH(0x04, 0x00, 0x00, 0x00, 0xff);
                            process_state = PROCESS_NO_RUN;
                        }
                        else
                        {
                            time_cnt = 0;
                            state = SHAKE_EVENT_RUNNIG_DOWN;
                        }
                        motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, ON, firmware_parameter.Step_Shake_Range, OFF);
                    }
                }
                break;
            }

            default:
                process_state = PROCESS_NO_RUN;
                debug_printf(LOG_TAG, "Unknown shake start event.\n");
                break;
            }
            break;
        }

        case PROCESS_SHAKE_STOP:
        {
            switch (state)
            {
            case SHAKE_EVENT_STOP_STOP_MOTOR:
            {
                motor_movement_ctrl(&motor_shake_lift, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_shake_front_behind, CCW, OFF, 0, OFF);
                horizontal_par.shake_times = 0;
                state = SHAKE_EVENT_STOP_SHAKE_TOP;
                break;
            }
            case SHAKE_EVENT_STOP_SHAKE_TOP:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                state = SHAKE_EVENT_STOP_HORIZONTAL_SHAKE;
                break;
            }

            case SHAKE_EVENT_STOP_HORIZONTAL_SHAKE:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SHAKE);
                time_cnt = 0;
                state = SHAKE_EVENT_STOP_SHAKE_DOWN_TUBE;
                break;
            }

            case SHAKE_EVENT_STOP_SHAKE_DOWN_TUBE:
            {
                if (!motor_horizontal.state_run && !motor_shake_lift.state_run)
                {
                    // debug_printf(LOG_TAG, "Shake stop: Stopping shake down tube...\n");
                    motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_DOWN, ON, firmware_parameter.Step_Shake_Lift_Get_Toss, OFF);
                    state = SHAKE_EVENT_STOP_SHAKE_BEHIND;
                }
                break;
            }

            case SHAKE_EVENT_STOP_SHAKE_BEHIND:
            {
                if (!motor_shake_lift.state_run)
                {
                    // debug_printf(LOG_TAG, "Shake stop: Moving behind...\n");
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_FRONT_BEHIND_BEHIND);
                    state = SHAKE_EVENT_STOP_SHAKE_BEHIND_ALITTLE;
                }
                break;
            }

            case SHAKE_EVENT_STOP_SHAKE_BEHIND_ALITTLE:
            {
                if (!motor_shake_front_behind.state_run)
                {
                    // debug_printf(LOG_TAG, "Shake stop: Slight adjustment behind...\n");
                    motor_movement_ctrl(&motor_shake_front_behind, DIR_MOTOR_SHAKE_F_B_BEHIND, ON, SPR, OFF);
                    time_cnt = 0;
                    state = SHAKE_EVENT_STOP_SHAKE_TEST_TUBE;
                }
                break;
            }

            case SHAKE_EVENT_STOP_SHAKE_TEST_TUBE:
            {
#if USE_SHAKE_TUBE_SENSOR
                static uint8_t sensor_state = 0;
                static uint8_t state_cnt = 0;
                if (time_cnt > 20)
                {
                    if (sensor_state == sensor_state_check(SENSOR_SHAKE_TUBETEST))
                    {
                        state_cnt++;
                    }
                    else
                    {
                        sensor_state = sensor_state_check(SENSOR_SHAKE_TUBETEST);
                        state_cnt = 0;
                    }
                    if (state_cnt > 10)
                    {
                        if (horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] == sensor_state)
                        {
                            rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                            // debug_printf(LOG_TAG, "Shake stop: Stopping test tube shake...\n");
                            state = SHAKE_EVENT_STOP_SHAKE_SEND_CODE;
                        }
                        else
                        {
                            // debug_printf(LOG_TAG, "Shake stop: tube error scan tube again...\n");
                            state = SHAKE_EVENT_STOP_HORIZONTAL_SCAN;
                        }
                        sensor_state = 0;
                        state_cnt = 0;
                    }
                }
#else
                rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                // debug_printf(LOG_TAG, "Shake stop: Stopping test tube shake...\n");
                state = SHAKE_EVENT_STOP_SHAKE_SEND_CODE;
#endif
                break;
            }
#if USE_SHAKE_TUBE_SENSOR
            case SHAKE_EVENT_STOP_HORIZONTAL_SCAN:
            {
                // debug_printf(LOG_TAG, "Shake stop: Horizontal scan complete...\n");
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SCAN);
                state = SHAKE_EVENT_STOP_SHAKE_CAM_FRONT;
                break;
            }

            case SHAKE_EVENT_STOP_SHAKE_CAM_FRONT:
            {
                if (!motor_horizontal.state_run)
                {
                    // debug_printf(LOG_TAG, "Shake stop: Camera front position...\n");
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_FRONT);
                    state = SHAKE_EVENT_STOP_SHAKE_ROTATION_START;
                }
                break;
            }

            case SHAKE_EVENT_STOP_SHAKE_ROTATION_START:
            {
                if (motor_scan_cam.state_run == HOLD)
                {
                    // debug_printf(LOG_TAG, "Shake stop: Rotation start...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CW, ON, 2.0f * SPR, OFF);
                    rt_event_send(camera_event, CAMERA_EVENT_SCAN_TUBE);
                    time_cnt = 0;
                    state = SHAKE_EVENT_STOP_SHAKE_SCAN_RESET;
                }
                break;
            }

            case SHAKE_EVENT_STOP_SHAKE_SCAN_RESET:
            {
                // if (!motor_scan_rotation.state_run)
                // {
                //     // debug_printf(LOG_TAG, "Shake stop: Scan reset...\n");
                //     rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                //     state = SHAKE_EVENT_STOP_HORIZONTAL_SHAKE_AGAIN;
                // }

                if (camera_finish)
                {
                    // debug_printf(LOG_TAG, "Executing camera finish...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                    time_cnt = 0;
                    camera_finish = 0;
                    shake_process_tube_check_scan_flag = 1;
                    state = SHAKE_EVENT_STOP_HORIZONTAL_SHAKE_AGAIN;
                }
                else if (time_cnt == 200)
                {
                    // debug_printf(LOG_TAG, "Executing camera scan code stop...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                }
                else if (time_cnt == 400)
                {
                    // debug_printf(LOG_TAG, "Executing rotation and camera start again...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, ON, 2 * SPR, OFF);
                }
                else if (time_cnt == 600)
                {
                    // debug_printf(LOG_TAG, "Executing camera can't scan code...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                    time_cnt = 0;
                    shake_process_tube_check_scan_flag = 0;
                    state = SHAKE_EVENT_STOP_HORIZONTAL_SHAKE_AGAIN;
                }
                break;
            }

            case SHAKE_EVENT_STOP_HORIZONTAL_SHAKE_AGAIN:
            {
                if (!motor_scan_cam.state_run)
                {
                    // debug_printf(LOG_TAG, "Shake stop: Horizontal shake again...\n");
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SHAKE);
                    time_cnt = 0;
                    state = SHAKE_EVENT_STOP_SHAKE_TEST_TUBE_AGAIN;
                }
                break;
            }

            case SHAKE_EVENT_STOP_SHAKE_TEST_TUBE_AGAIN:
            {
                if (!motor_horizontal.state_run)
                {
                    static uint8_t sensor_state = 0;
                    static uint8_t state_cnt = 0;
                    if (time_cnt > 20)
                    {
                        if (sensor_state == sensor_state_check(SENSOR_SHAKE_TUBETEST))
                        {
                            state_cnt++;
                        }
                        else
                        {
                            sensor_state = sensor_state_check(SENSOR_SHAKE_TUBETEST);
                            state_cnt = 0;
                        }
                        if (state_cnt > 10)
                        {
                            if (horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] == sensor_state && shake_process_tube_check_scan_flag)
                            {
                                shake_process_tube_check_scan_flag = 0;
                                rt_event_send(motor_position_control_event, MOTOR_EVENT_SHAKE_LIFT_TOP);
                                // debug_printf(LOG_TAG, "Shake stop: Tube is exist shake is over...\n");
                                state = SHAKE_EVENT_STOP_SHAKE_SEND_CODE;
                            }
                            else
                            {
                                debug_printf(LOG_TAG, "Shake stop: Tube is not exist shake is over...\n");
                                SEND_REPLY_BUG(0x25);
                                process_state = PROCESS_NO_RUN;
                            }
                            sensor_state = 0;
                            state_cnt = 0;
                        }
                    }
                }
                break;
            }
#endif
            case SHAKE_EVENT_STOP_SHAKE_SEND_CODE:
            {
                if (!motor_shake_lift.state_run)
                {
                    motor_movement_ctrl(&motor_shake_lift, DIR_MOTOR_SHAKE_LIFT_TOP, ON, 7900, OFF);
                    SEND_REPLY_FINISH(0x09, 0x00, 0x00, 0x00, 0xFF);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }
            default:
                process_state = PROCESS_NO_RUN;
                debug_printf(LOG_TAG, "Unknown shake stop event.\n");
                break;
            }
            break;
        }

        case PROCESS_COVER_REMOVE:
        {
            switch (state)
            {
            case COVER_REMOVE_EVENT_STOP_MOTOR:
            {
                motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_cap_front_behind, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_cap_gripper, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_cap_lift, CCW, OFF, 0, OFF);
                state = COVER_REMOVE_EVENT_HORIZONTAL_COVER;
                break;
            }
            case COVER_REMOVE_EVENT_HORIZONTAL_COVER:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_CAP);
                time_cnt = 0;
                state = COVER_REMOVE_EVENT_GRIPPER_OPEN;
                break;
            }

            case COVER_REMOVE_EVENT_GRIPPER_OPEN:
            {
                if (!motor_horizontal.state_run)
                {
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.cap_count - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        SEND_REPLY_BUG(0x19);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_GRIPPER_RELEASE);
                        time_cnt = 0;
                        state = COVER_REMOVE_EVENT_FRONT;
                    }
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x19);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_REMOVE_EVENT_FRONT:
            {
                if (!motor_cap_gripper.state_run)
                {
                    motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_RELEASE, ON, SPR, OFF);
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_FRONT_BEHIND_FRONT);
                    time_cnt = 0;
                    state = COVER_REMOVE_EVENT_DOWN;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_gripper, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x17);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_REMOVE_EVENT_DOWN:
            {
                if (!motor_cap_front_behind.state_run)
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_LIFT_DOWN_GET_LID);
                    time_cnt = 0;
                    state = COVER_REMOVE_EVENT_GRIPPER_CLOSE;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_front_behind, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x15);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_REMOVE_EVENT_GRIPPER_CLOSE:
            {
                if (!motor_cap_lift.state_run)
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_GRIPPER_CLAMP);
                    time_cnt = 0;
                    state = COVER_REMOVE_EVENT_TOP;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_lift, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x16);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_REMOVE_EVENT_TOP:
            {
                if (motor_cap_gripper.state_run == HOLD)
                {
                    if (sensor_state_check(SENSOR_CAP_CLAMPING) == SENSOR_MOTOR_CAP_GRIPPER_CHECK)
                    {
                        SEND_REPLY_BUG(0x17);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_LIFT_TOP);
                        time_cnt = 0;
                        state = COVER_REMOVE_EVENT_TOP_ALITTLE;
                    }
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_gripper, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x17);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_REMOVE_EVENT_TOP_ALITTLE:
            {
                if (!motor_cap_lift.state_run)
                {
                    motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_TOP, ON, SPR, OFF);
                    state = COVER_REMOVE_EVENT_BEHIND;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_lift, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x16);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_REMOVE_EVENT_BEHIND:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_FRONT_BEHIND_BEHIND);
                state = COVER_REMOVE_EVENT_BEHIND_ALITTLE;
                break;
            }

            case COVER_REMOVE_EVENT_BEHIND_ALITTLE:
            {
                if (!motor_cap_front_behind.state_run)
                {
                    motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_BEHIND, ON, SPR, OFF);
                    time_cnt = 0;
                    state = COVER_REMOVE_EVENT_HORIZONTAL_TAKE_SAMPLE;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_front_behind, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x15);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_REMOVE_EVENT_HORIZONTAL_TAKE_SAMPLE:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_INTAKE);
                state = COVER_REMOVE_EVENT_OVER;
                break;
            }
            case COVER_REMOVE_EVENT_OVER:
            {
                if (!motor_horizontal.state_run)
                {
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.cap_count - 6750 - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        SEND_REPLY_BUG(0x19);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        SEND_REPLY_FINISH(0x05, horizontal_par.current_tube_num, 0x00, 0x00, 0xff);
                        process_state = PROCESS_NO_RUN;
                    }
                }
                break;
            }
            default:
                process_state = PROCESS_NO_RUN;
                debug_printf(LOG_TAG, "Unknown cover remove event.\n");
                break;
            }
            break;
        }

        case PROCESS_COVER_CLOSE:
        {
            switch (state)
            {
            case COVER_CLOSE_EVENT_STOP_MOTOR:
            {
                motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_cap_front_behind, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_cap_gripper, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_cap_lift, CCW, OFF, 0, OFF);
                state = COVER_CLOSE_EVENT_HORIZONTAL_COVER;
                break;
            }
            case COVER_CLOSE_EVENT_HORIZONTAL_COVER:
            {
                // rt_event_send(motor_event, MOTOR_EVENT_CAP_LIFT_TOP);
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_CAP);
                time_cnt = 0;
                state = COVER_CLOSE_EVENT_FRONT;
                break;
            }

            case COVER_CLOSE_EVENT_FRONT:
            {
                if (!motor_horizontal.state_run)
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_FRONT_BEHIND_FRONT);
                    time_cnt = 0;
                    state = COVER_CLOSE_EVENT_DOWN;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x18);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_CLOSE_EVENT_DOWN:
            {
                if (!motor_cap_front_behind.state_run)
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_LIFT_DOWN_CLOSE_LID);
                    time_cnt = 0;
                    state = COVER_CLOSE_EVENT_TOP_ALITTLE;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_front_behind, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x15);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_CLOSE_EVENT_TOP_ALITTLE:
            {
                if (!motor_cap_lift.state_run)
                {
                    motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_TOP, ON, 0.5f * SPR, OFF);
                    time_cnt = 0;
                    state = COVER_CLOSE_EVENT_GRIPPER_OPEN;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_lift, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x16);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_CLOSE_EVENT_GRIPPER_OPEN:
            {
                if (!motor_cap_lift.state_run)
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_GRIPPER_RELEASE);
                    time_cnt = 0;
                    state = COVER_CLOSE_EVENT_TOP;
                }
                break;
            }

            case COVER_CLOSE_EVENT_TOP:
            {
                if (!motor_cap_gripper.state_run)
                {
                    motor_movement_ctrl(&motor_cap_gripper, DIR_MOTOR_CAP_GRIPPER_RELEASE, ON, SPR, OFF);
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_LIFT_TOP);
                    time_cnt = 0;
                    state = COVER_CLOSE_EVENT_BEHIND;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_gripper, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x17);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_CLOSE_EVENT_BEHIND:
            {
                if (!motor_cap_lift.state_run)
                {
                    motor_movement_ctrl(&motor_cap_lift, DIR_MOTOR_CAP_LIFT_TOP, ON, SPR, OFF);
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_CAP_FRONT_BEHIND_BEHIND);
                    time_cnt = 0;
                    state = COVER_CLOSE_EVENT_BEHIND_ALLITE;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_lift, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x16);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case COVER_CLOSE_EVENT_BEHIND_ALLITE:
            {
                if (!motor_cap_front_behind.state_run)
                {
                    motor_movement_ctrl(&motor_cap_front_behind, DIR_MOTOR_CAP_F_B_BEHIND, ON, SPR, OFF);
                    state = COVER_CLOSE_EVENT_SEND_FINISHED;
                }
                break;
            }
            case COVER_CLOSE_EVENT_SEND_FINISHED:
            {
                if (!motor_cap_front_behind.state_run)
                {
                    SEND_REPLY_FINISH(0x06, 0x00, 0x00, 0x00, 0xff);
                    process_state = PROCESS_NO_RUN;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_cap_front_behind, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x15);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }
            default:
                process_state = PROCESS_NO_RUN;
                debug_printf(LOG_TAG, "Unknown cover close event.\n");
                break;
            }
            break;
        }

        case RESET_ALL:
        {
            switch (state)
            {
            case RESET_ALL_EVENT_RESET_BUT_HORIZONTAL:
            {
                rt_event_send(motor_reset_event, MOTOR_EVENT_CAP_RESET);
                rt_event_send(motor_reset_event, MOTOR_EVENT_SAMPLE_OUT_RESET);
                rt_event_send(motor_reset_event, MOTOR_EVENT_SAMPLE_IN_RESET);
                rt_event_send(motor_reset_event, MOTOR_EVENT_SHAKE_RESET);
                time_cnt = 0;
                state = RESET_ALL_EVENT_RESET_HORIZZONTAL;
                break;
            }
            case RESET_ALL_EVENT_RESET_HORIZZONTAL:
            {
                if ((time_cnt > 500 && ((sensor_state_check(SENSOR_CAP_FRONT) == SENSOR_MOTOR_CAP_F_B_CHECK) && (sensor_state_check(SENSOR_SHAKE_LIFT) == SENSOR_MOTOR_SHAKE_LIFT_CHECK))) ||
                    (sensor_state_check(SENSOR_CAP_FRONT) == SENSOR_MOTOR_CAP_F_B_CHECK) && (sensor_state_check(SENSOR_SHAKE_LIFT) == SENSOR_MOTOR_SHAKE_LIFT_CHECK) && (sensor_state_check(SENSOR_CAP_LIFT) == SENSOR_MOTOR_CAP_LIFT_CHECK))
                {
                    // debug_printf(LOG_TAG, "reset motor horizontal\n");
                    time_cnt = 0;
                    rt_event_send(motor_reset_event, MOTOR_EVENT_HORIZONTAL_RESET);
                    state = RESET_ALL_EVENT_RESET_SCAN;
                }
                else if (time_cnt > 1000)
                {
                    rt_event_send(motor_reset_event, MOTOR_EVENT_HORIZONTAL_RESET);
                    SEND_REPLY_BUG(0x19);
                    time_cnt = 0;
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case RESET_ALL_EVENT_RESET_SCAN:
            {
                if (time_cnt > 100 && !motor_horizontal.state_run)
                {
                    time_cnt = 0;
                    rt_event_send(motor_reset_event, MOTOR_EVENT_SCAN_RESET);
                    state = RESET_ALL_EVENT_CHECK_STATE;
                }
                else if (time_cnt > 1000)
                {
                    motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                    SEND_REPLY_BUG(0x19);
                    process_state = PROCESS_NO_RUN;
                }
            }
            case RESET_ALL_EVENT_CHECK_STATE:
            {
                if (!motor_horizontal.state_run && sensor_state_check(SENSOR_CROSS_RIGHT) == SENSOR_MOTOR_HORIZONTAL_RIGHT_CHECK && !motor_scan_cam.state_run)
                {
                    debug_printf(LOG_TAG, "reset motor over\n");
                    SEND_REPLY_FINISH(0x01, 0x00, 0x00, 0x00, 0xff);
                    process_state = PROCESS_NO_RUN;
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "reset horizontal motor over time\n");
                    // SEND_REPLY_BUG(0x19);
                    SEND_REPLY_FINISH(0x01, 0x00, 0x00, 0x00, 0xff);
                    process_state = PROCESS_NO_RUN;
                }
            }
            default:
                break;
            }
            break;
        }

        case PROCESS_SCAN_CODE_ALL:
        {
            switch (state)
            {
            case SCAN_CODE_ALL_EVENT_HORIZONTAL_SCAN:
            {
                if (time_cnt > 10)
                {
                    // debug_printf(LOG_TAG, "Executing horizontal motor moves ...\n");
                    if (horizontal_par.current_tube_num <= 8)
                    {
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SCAN);
                        state = SCAN_CODE_ALL_EVENT_CAM_FRONT;
                    }
                    else
                    {
                        SEND_REPLY_FINISH(0x0B, 0xFF, 0x00, 0x00, 0x00);
                        horizontal_par.current_tube_num = 1;
                        process_state = PROCESS_NO_RUN;
                    }
                }
                break;
            }
            case SCAN_CODE_ALL_EVENT_CAM_FRONT:
            {
                if (!motor_horizontal.state_run)
                {
                    // debug_printf(LOG_TAG, "Executing scan cam motor moves ...\n");
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.scan_count - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                        SEND_REPLY_BUG(0x19);
                        process_state = PROCESS_NO_RUN;
                        break;
                    }
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_FRONT);
                    state = SCAN_CODE_ALL_EVENT_ROTATION_START;
                }
                break;
            }
            case SCAN_CODE_ALL_EVENT_ROTATION_START:
            {
                if (motor_scan_cam.state_run == HOLD)
                {
                    // debug_printf(LOG_TAG, "Executing rotation and camera start...\n");
                    if (sensor_state_check(SENSOR_SCANCODE) == SENSOR_MOTOR_SCAN_CAM_CHECK)
                    {
                        debug_printf(LOG_TAG, "Executing scan_cam motor moves error...\n");
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                        SEND_REPLY_BUG(0x12);
                        process_state = PROCESS_NO_RUN;
                        break;
                    }
                    motor_movement_ctrl(&motor_scan_rotation, CCW, ON, 2 * SPR, OFF);
                    rt_event_send(camera_event, CAMERA_EVENT_SCAN_TUBE);
                    time_cnt = 0;
                    state = SCAN_CODE_ALL_EVENT_CAMERA_START;
                }
                break;
            }
            case SCAN_CODE_ALL_EVENT_CAMERA_START:
            {
                if (camera_finish)
                {
                    // debug_printf(LOG_TAG, "Executing camera finish...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CW, OFF, 0, OFF);
                    state = SCAN_CODE_ALL_EVENT_SCAN_RESET;
                    camera_finish = 0;
                    time_cnt = 0;
                }
                else if (time_cnt == 200)
                {
                    debug_printf(LOG_TAG, "Executing camera scan code stop...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                }
                else if (time_cnt == 400)
                {
                    debug_printf(LOG_TAG, "Executing rotation and camera start again...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, ON, 2 * SPR, OFF);
                }
                else if (time_cnt >= 600)
                {
                    debug_printf(LOG_TAG, "Executing camera can't scan code...\n");
                    motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                    time_cnt = 0;
                    state = SCAN_CODE_ALL_EVENT_SCAN_RESET;
                }
                break;
            }
            case SCAN_CODE_ALL_EVENT_SCAN_RESET:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                time_cnt = 0;
                state = SCAN_CODE_ALL_EVENT_SCAN_SEND_CODE;
            }
            case SCAN_CODE_ALL_EVENT_SCAN_SEND_CODE:
            {
                if (!motor_scan_cam.state_run)
                {
                    send_can_frame(scan_code_buff);
                    horizontal_par.current_tube_num++;
                    time_cnt = 0;
                    state = SCAN_CODE_ALL_EVENT_HORIZONTAL_SCAN;
                }
            }
            default:
                break;
            }
            break;
        }
#if USE_SHAKE_TUBE_SENSOR
        case PROCESS_SHAKE_SENSOR_SCAN:
        {
            switch (state)
            {
            case SHAKE_SENSOR_SCAN_EVENT_STOP_MOTOR:
            {
                motor_movement_ctrl(&motor_scan_cam, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_scan_rotation, CCW, OFF, 0, OFF);
                motor_movement_ctrl(&motor_horizontal, CCW, OFF, 0, OFF);
                state = SHAKE_SENSOR_SCAN_EVENT_HORIZONTAL_SHAKE;
                break;
            }
            case SHAKE_SENSOR_SCAN_EVENT_HORIZONTAL_SHAKE:
            {
                rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SHAKE);
                time_cnt = 0;
                state = SHAKE_SENSOR_SCAN_EVENT_SENSOR_TUBE;
                break;
            }

            case SHAKE_SENSOR_SCAN_EVENT_SENSOR_TUBE:
            {
                if (!motor_horizontal.state_run)
                {
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.shake_count - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                        SEND_REPLY_BUG(0x19);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] = sensor_state_check(SENSOR_SHAKE_TUBETEST);
                        if (horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] == SENSOR_MOTOR_SHAKE_TUBETEST_CHECK)
                        {
                            time_cnt = 0;
                            state = SHAKE_SENSOR_SCAN_EVENT_SEND_CODE;
                        }
                        else
                        {
                            time_cnt = 0;
                            rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SCAN);
                            state = SHAKE_SENSOR_SCAN_EVENT_HORIZONTAL_SCANCODE;
                        }
                    }
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                    SEND_REPLY_BUG(0x19);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SHAKE_SENSOR_SCAN_EVENT_HORIZONTAL_SCANCODE:
            {
                if (!motor_horizontal.state_run)
                {
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.scan_count - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                        SEND_REPLY_BUG(0x19);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_FRONT);
                        time_cnt = 0;
                        state = SHAKE_SENSOR_SCAN_EVENT_CAM_FRONT;
                    }
                }
                break;
            }

            case SHAKE_SENSOR_SCAN_EVENT_CAM_FRONT:
            {
                if (motor_scan_cam.state_run == HOLD)
                {
                    if (sensor_state_check(SENSOR_SCANCODE) == SENSOR_MOTOR_SCAN_CAM_CHECK)
                    {
                        debug_printf(LOG_TAG, "Executing scan_cam motor moves error...\n");
                        SEND_REPLY_BUG(0x12);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        motor_movement_ctrl(&motor_scan_rotation, CCW, ON, 0.3f * SPR, OFF);
                        time_cnt = 0;
                        state = SHAKE_SENSOR_SCAN_EVENT_ROTATION_START;
                    }
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing scan_cam motor moves error...\n");
                    SEND_REPLY_BUG(0x12);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }

            case SHAKE_SENSOR_SCAN_EVENT_ROTATION_START:
            {
                if (!motor_scan_rotation.state_run)
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_SCAN_CAM_BEHIND);
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SHAKE);
                    time_cnt = 0;
                    state = SHAKE_SENSOR_SCAN_EVENT_HORIZONTAL_SHAKE_AGAIN;
                }
                break;
            }
            case SHAKE_SENSOR_SCAN_EVENT_HORIZONTAL_SHAKE_AGAIN:
            {
                if (!motor_horizontal.state_run)
                {
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.shake_count - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                        SEND_REPLY_BUG(0x19);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        if (horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] != sensor_state_check(SENSOR_SHAKE_TUBETEST))
                        {
                            horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] = 1;
                            time_cnt = 0;
                            state = SHAKE_SENSOR_SCAN_EVENT_SEND_CODE;
                        }
                        else
                        {
                            horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] = 0;
                            time_cnt = 0;
                            state = SHAKE_SENSOR_SCAN_EVENT_SEND_CODE;
                        }
                    }
                }
                else if (time_cnt > 1000)
                {
                    debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                    SEND_REPLY_BUG(0x19);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }
            case SHAKE_SENSOR_SCAN_EVENT_SEND_CODE:
            {
                send_tube_state(horizontal_par.tube_exist[horizontal_par.current_tube_num - 1]);
                process_state = PROCESS_NO_RUN;
                break;
            }

            default:
            {
                process_state = PROCESS_NO_RUN;
                debug_printf(LOG_TAG, "Scan code process completed or unknown state.\n");
                break;
            }
            }
            break;
        }

        case PROCESS_SHAKE_SENSOR_SCAN_ALL:
        {
            switch (state)
            {
            case SHAKE_SENSOR_SCAN_ALL_HORIZONTAL_SHAKE:
            {
                if (horizontal_par.current_tube_num <= 8)
                {
                    rt_event_send(motor_position_control_event, MOTOR_EVENT_HORIZONTAL_SHAKE);
                    state = SHAKE_SENSOR_SCAN_ALL_TUBE_TEST;
                }
                else
                {
                    horizontal_par.current_tube_num = 1;
                    // debug_printf(LOG_TAG, "%d %d %d %d %d %d %d %d\n", horizontal_par.tube_exist[0], horizontal_par.tube_exist[1], horizontal_par.tube_exist[2], horizontal_par.tube_exist[3], horizontal_par.tube_exist[4], horizontal_par.tube_exist[5], horizontal_par.tube_exist[6], horizontal_par.tube_exist[7]);
                    send_tube_state_all(horizontal_par.tube_exist);
                    process_state = PROCESS_NO_RUN;
                }
                break;
            }
            case SHAKE_SENSOR_SCAN_ALL_TUBE_TEST:
            {
                if (!motor_horizontal.state_run)
                {
                    horizontal_par.encoder.current_position = __HAL_TIM_GET_COUNTER(&htim8) + (horizontal_par.encoder.overflow_count * (int32_t)65536);
                    if (abs(horizontal_par.shake_count - horizontal_par.encoder.current_position + abs((horizontal_par.current_tube_num - 1) * ENCODER_TUBE_PITCH * 95.25f)) > 150)
                    {
                        debug_printf(LOG_TAG, "Executing horizontal motor moves error...\n");
                        SEND_REPLY_BUG(0x19);
                        process_state = PROCESS_NO_RUN;
                    }
                    else
                    {
                        rt_thread_mdelay(500);
                        horizontal_par.tube_exist[horizontal_par.current_tube_num - 1] = sensor_state_check(SENSOR_SHAKE_TUBETEST);
                        time_cnt = 0;
                        horizontal_par.current_tube_num++;
                        state = SHAKE_SENSOR_SCAN_ALL_HORIZONTAL_SHAKE;
                    }
                }
            }

            default:
                break;
            }
            break;
        }
#endif
        default:
            break;
        }
    }
}

static int process_thread_init(void)
{
    process_event = rt_event_create("process_event", RT_IPC_FLAG_FIFO);
    if (process_event == RT_NULL)
    {
        debug_printf(LOG_TAG, "Failed to create event object.\n");
        return -1;
    }

    process_thread_id = rt_thread_create("process_event",
                                         process_thread_entry,
                                         RT_NULL,
                                         1024,
                                         7,
                                         10);
    if (process_thread_id != RT_NULL)
    {
        rt_thread_startup(process_thread_id);
    }
    else
    {
        debug_printf(LOG_TAG, "Failed to create thread.\n");
        return -1;
    }

    return 0;
}
INIT_APP_EXPORT(process_thread_init);

static int process_sample(int arg, char *argv[])
{
    int event_number = atoi(argv[1]);

    switch (event_number)
    {
    case 1:
        rt_event_send(process_event, PROCESS_EVENT_SAMPLE_IN);
        break;
    case 2:
        rt_event_send(process_event, PROCESS_EVENT_SAMPLE_OUT);
        break;
    case 3:
        rt_event_send(process_event, PROCESS_EVENT_SCAN_CODE);
        break;
    case 4:
        horizontal_par.shake_times = 3;
        rt_event_send(process_event, PROCESS_EVENT_SHAKE_START);
        break;
    case 5:
        rt_event_send(motor_reset_event, MOTOR_EVENT_SCAN_RESET);
        break;
    case 6:
        rt_event_send(process_event, PROCESS_EVENT_SHAKE_STOP);
        break;
    case 7:
        rt_event_send(process_event, PROCESS_EVENT_COVER_REMOVE);
        break;
    case 8:
        rt_event_send(process_event, PROCESS_EVENT_COVER_CLOSE);
        break;
    case 9:
        rt_event_send(process_event, RESET_EVENT_ALL);
        break;
    case 10:
        rt_event_send(process_event, PROCESS_EVENT_SCAN_CODE_ALL);
        break;
    case 11:
        rt_event_send(process_event, PROCESS_EVENT_SLEEP);
        break;
#if USE_SHAKE_TUBE_SENSOR
    case 12:
        rt_event_send(process_event, PROCESS_EVENT_SHAKE_SENSOR_SCAN_ALL);
        break;

#endif
    default:
        break;
    }

    return 0;
}

MSH_CMD_EXPORT(process_sample, 1);
