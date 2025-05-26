#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "main.h"
#include "tim.h"

#define ENCODER_SCAN_COUNT                          (5600)
#define ENCODER_SHAKE_COUNT                         (10760)
#define ENCODER_CAP_COUNT                           (18200)
#define ENCODER_SCAN_COUNT_8                        (18932)
#define ENCODER_TUBE_PITCH                          (20U)
#define TIME_MOTOR_SENSOR_OVER_TIME (1000U)
/********************************************************* motor_move_sensor_event ***************************************************/
#define MOTOR_EVENT_SAMPLE_IN_FRONT                 (1 << 0)
#define MOTOR_EVENT_SAMPLE_IN_BEHIND                (1 << 1)
#define MOTOR_EVENT_SAMPLE_OUT_FRONT                (1 << 2)
#define MOTOR_EVENT_SAMPLE_OUT_BEHIND               (1 << 3)
#define MOTOR_EVENT_SCAN_CAM_FRONT                  (1 << 4)
#define MOTOR_EVENT_SCAN_CAM_BEHIND                 (1 << 5)
#define MOTOR_EVENT_SHAKE_LIFT_TOP                  (1 << 6)
#define MOTOR_EVENT_SHAKE_LIFT_DOWN                 (1 << 7)
#define MOTOR_EVENT_SHAKE_FRONT_BEHIND_FRONT        (1 << 8)
#define MOTOR_EVENT_SHAKE_FRONT_BEHIND_BEHIND       (1 << 9)
#define MOTOR_EVENT_CAP_GRIPPER_RELEASE             (1 << 10)
#define MOTOR_EVENT_CAP_GRIPPER_CLAMP               (1 << 11)
#define MOTOR_EVENT_CAP_LIFT_TOP                    (1 << 12)
#define MOTOR_EVENT_CAP_LIFT_DOWN_GET_LID           (1 << 13)
#define MOTOR_EVENT_CAP_LIFT_DOWN_CLOSE_LID         (1 << 14)
#define MOTOR_EVENT_CAP_FRONT_BEHIND_FRONT          (1 << 15)
#define MOTOR_EVENT_CAP_FRONT_BEHIND_BEHIND         (1 << 16)
#define MOTOR_EVENT_HORIZONTAL_LEFT                 (1 << 17)
#define MOTOR_EVENT_HORIZONTAL_RIGHT                (1 << 18)
#define MOTOR_EVENT_HORIZONTAL_SCAN                 (1 << 19)
#define MOTOR_EVENT_HORIZONTAL_SHAKE                (1 << 20)
#define MOTOR_EVENT_HORIZONTAL_CAP                  (1 << 21)
#define MOTOR_EVENT_HORIZONTAL_INTAKE               (1 << 22)
/********************************************************* motor_move_sensor_event ***************************************************/

/********************************************************* motor_reset_event ***************************************************/
#define MOTOR_EVENT_RESET_SAMPLE_IN                 (1 << 0)
#define MOTOR_EVENT_RESET_SAMPLE_OUT                (1 << 1)
#define MOTOR_EVENT_RESET_SHAKE_FORWARD_BACKWARD    (1 << 2)
#define MOTOR_EVENT_RESET_SHAKE_LIFT                (1 << 3)
#define MOTOR_EVENT_RESET_CAP_FRONT_BEHIND          (1 << 4)
#define MOTOR_EVENT_RESET_CAP_LIFT                  (1 << 5)
#define MOTOR_EVENT_RESET_CAP_GRIPPER               (1 << 6)
#define MOTOR_EVENT_RESET_HORIZONTAL                (1 << 7)
#define MOTOR_EVENT_RESET_SCAN_CAM                  (1 << 8)
#define MOTOR_EVENT_RESET_SHAKE_LIFT_SENSOR         (1 << 15)

#define MOTOR_EVENT_CAP_RESET                       (1 << 9)
#define MOTOR_EVENT_SHAKE_RESET                     (1 << 10)
#define MOTOR_EVENT_SCAN_RESET                      (1 << 11)
#define MOTOR_EVENT_SAMPLE_IN_RESET                 (1 << 12)
#define MOTOR_EVENT_SAMPLE_OUT_RESET                (1 << 13)
#define MOTOR_EVENT_HORIZONTAL_RESET                (1 << 14)
/********************************************************* motor_reset_event ***************************************************/
enum MOTOR_NUM
{
    MOTOR_SAMPLE_IN,
    MOTOR_SAMPLE_OUT,
    MOTOR_SCAN_ROTATION,
    MOTOR_SCAN_CAM,
    MOTOR_SHAKE_LIFT,
    MOTOR_SHAKE_FRONT_BEHIND,
    MOTOR_CAP_GRIPPER,
    MOTOR_CAP_LIFT,
    MOTOR_CAP_FRONT_BEHIND,
    MOTOR_HORIZONTAL,

    MOTOR_COUNT
};

enum MODULE_NUM
{
    MODULE_SAMPLE_IN,
    MODULE_SAMPLE_OUT,
    MODULE_SCAN,
    MODULE_SHAKE,
    MODULE_CAP,
    MODULE_HORIZONTAL,

    MODULE_COUNT
};

#define MODULE_QUANTITY MODULE_COUNT
#define MOTOR_QUANTITY MOTOR_COUNT

enum MOTOR_RESET_TASK_STATE 
{
    MOTOR_RESET_NO_EVENT,

    MOTOR_RESET_SAMPLE_IN_BEHIND,
    MOTOR_RESET_SAMPLE_IN_BEHIND_ALLTTLE,
    MOTOR_RESET_SAMPLE_IN_SEND_CODE,

    MOTOR_RESET_SAMPLE_OUT_FRONT,
    MOTOR_RESET_SAMPLE_OUT_FRONT_ALLTTLE,
    MOTOR_RESET_SAMPLE_OUT_SEND_CODE,

    MOTOR_RESET_SHAKE_BEHIND,
    MOTOR_RESET_SHAKE_BEHIND_ALLTTLE,
    MOTOR_RESET_SHAKE_BEHIND_SEND_CODE,

    MOTOR_RESET_SHAKE_TOP,
    MOTOR_RESET_SHAKE_TOP_ALLTTLE,
    MOTOR_RESET_SHAKE_SEND_CODE,

    MOTOR_RESET_SHAKE_TOP_SENSOR,
    MOTOR_RESET_SHAKE_TOP_SENSOR_SEND_CODE,

    MOTOR_RESET_CAP_BEHIND,
    MOTOR_RESET_CAP_BEHIND_ALLTTLE,
    MOTOR_RESET_CAP_BEHIND_SEND_CODE,

    MOTOR_RESET_CAP_TOP,
    MOTOR_RESET_CAP_TOP_ALLTTLE,
    MOTOR_RESET_CAP_TOP_SEND_CODE,

    MOTOR_RESET_CAP_GRIPPER_RELEASE,
    MOTOR_RESET_CAP_GRIPPER_RELEASE_ALLTTLE,
    MOTOR_RESET_CAP_GRIPPER_RELEASE_SEND_CODE,

    MOTOR_RESET_HORIZONTAL_LEFT,
    MOTOR_RESET_HORIZONTAL_RIGHT,
    MOTOR_RESET_HORIZONTAL_SEND_CODE,

    MOTOR_RESET_SCAN_CAM_FRONT,
    MOTOR_RESET_SCAN_CAM_BEHIND,
    MOTOR_RESET_SCAN_CAM_SEND_CODE,

    MODULE_RESET_CAP_MOTOR_STOP,
    MODULE_RESET_CAP_GRIPPER_RELEASE,
    MODULE_RESET_CAP_LIFT_TOP,
    MODULE_RESET_CAP_FORWARD_BACKWARD_BEHIND,
    MODULE_RESET_CAP_FORWARD_BACKWARD_BEHIND_ALITTLE,
    MODULE_RESET_CAP_SEND_FINISHED,

    MODULE_RESET_SHAKE_MOTOR_STOP,
    MODULE_RESET_SHAKE_LIFT_TOP,
    MODULE_RESET_SHAKE_FORWARD_BACKWARD_BEHIND,
    MODULE_RESET_SHAKE_FORWARD_BACKWARD_BEHIND_ALITTLE,
    MODULE_RESET_SHAKE_SEND_FINISHED,

    MODULE_RESET_SCAN_MOTOR_STOP,
    MODULE_RESET_SCAN_CAM_FRONT,
    MODULE_RESET_SCAN_ROTATION_START,
    MODULE_RESET_SCAN_ROTATION_STOP,
    MODULE_RESET_SCAN_CAM_BEHIND,
    MODULE_RESET_SCAN_SEND_FINISHED,

    MODULE_RESET_SAMPLE_IN_MOTOR_STOP,
    MODULE_RESET_SAMPLE_IN_BEHIND,
    MODULE_RESET_SAMPLE_IN_BEHIND_ALLTTLE,    
    MODULE_RESET_SAMPLE_IN_SEND_FINISHED,

    MODULE_RESET_SAMPLE_OUT_MOTOR_STOP,
    MODULE_RESET_SAMPLE_OUT_FRONT,
    MODULE_RESET_SAMPLE_OUT_FRONT_ALLTTLE,    
    MODULE_RESET_SAMPLE_OUT_SEND_FINISHED,

    MODULE_RESET_HORIZONTAL_MOTOR_STOP,
    MODULE_RESET_HORIZONTAL_LEFT,
    MODULE_RESET_HORIZONTAL_RIGHT,
    MODULE_RESET_HORIZONTAL_SEND_FINISHED,
};

/********************************************************* motor speed ctrl par ***************************************************/
typedef struct
{
    GPIO_TypeDef *group_step;
    uint16_t pin_step;
    GPIO_TypeDef *group_dir;
    uint16_t pin_dir;
    GPIO_TypeDef *group_en;
    uint16_t pin_en;
    TIM_HandleTypeDef *timer;
    uint32_t pwm_channel;
    uint8_t motor_num;

    uint8_t state_tim;    // pulse generation status
    uint8_t state_dir;    // motor rotation direction
    uint8_t state_run;    // motor motion status
    uint8_t state_en;     // motor enable status
    uint8_t state_error;  // motor error status

    uint8_t pulse_cnt;      // one pulse flag
    int32_t step_req;       // required step length
    uint32_t step_count;    // total movement step counter

    uint16_t speed;         // maximum speed
    uint16_t accel;         // acceleration
    uint16_t decel;         // deceleration
    uint16_t reversal;      // reversal delay
    uint16_t keep_torque;

    uint32_t max_s_lim;     // the number of steps required to accelerate to the maximum speed
    int32_t accel_lim;      // number of steps before deceleration starts
    int32_t decel_val;      // deceleration step
    int32_t new_step_delay; // the next pulse cycle (time interval) is the acceleration at startup
    int32_t new_rest;       // record the remainder in new_step_delay to improve the accuracy of the next calculation
    int32_t accel_count;    // acceleration phase count value
    uint32_t decel_start;   // start deceleration position
    int32_t min_delay;      // minimum delay
    uint16_t new_ccr;
    uint32_t tim_count;
    uint16_t last_accel_delay;
} motor_t;

#define ENCODER_TIMER &htim8
#define ENCODER_ERROR_RANGE 100 // encoder error max range

typedef struct
{
    int32_t current_position;    // Current encoder position
    uint32_t last_position;      // Last encoder position
    int32_t position_difference; // The difference between the current position and the last position encoder
    int16_t overflow_count;      // Encoder over-limit count
    uint16_t error_count;        // Error Count
    uint16_t error_limit;        // Error Count limit
} Encoder_t;

typedef struct
{
    Encoder_t encoder;
    uint32_t scan_count;
    uint32_t shake_count;
    uint8_t shake_times;
    uint32_t cap_count;
    uint32_t scan_count_8; 
    uint32_t step_count;
    uint8_t current_tube_num;
    uint8_t tube_exist[8];
} Horizontal_Par_t;

typedef struct
{
    uint32_t Step_Injection;             // Compensation parameter for the injection motor to continue moving after touching the front sensor
    uint32_t Step_Extraction;            // The distance that the sample motor pushes out the test tube rack
    uint32_t Step_Shake_Range;           // Shake Amplitude
    uint32_t Step_Shake_Lift_Get_Toss;   // Shake and lift motor to drop and grab test tube distance
    uint32_t Step_Shake_Inside_Get_Toss; // Shake the motor forward and backward to grab the test tube distance
    uint32_t Step_Uncap_Inside_Get_Lid;  // Distance of motor moving forward when removing cover
    uint32_t Step_Uncap_Lift_Get_Lid;    // Distance of cap removal lifting motor descending
    uint32_t Step_Uncap_Lift_Close_Lid;  // Distance of cover lifting motor descending to close cover
    uint32_t Step_Uncap_Close_Gripper;   // Capping jaw motor clamping step parameters
    uint16_t Step_Shake_Lift_Top_Add;
} Firmware_parameter_t;



/********************************************************* motor speed ctrl par ***************************************************/
/********************************************************* motor speed ctrl par ***************************************************/
#define TIM_FREQ 168000000U      // frequency
#define MAX_STEP_ANGLE 0.225     // Step Angle 1.8°
#define PAI 3.1415926            // π
#define FSPR 200                 // Stepper motor single turn steps
#define MICRO_STEP 32            // Stepper motor driver subdivision number
#define T1_FREQ (TIM_FREQ / 168) // Timer frequency
#define SPR (FSPR * MICRO_STEP)  // Number of steps per motor rotation

#define ALPHA ((float)(2 * PAI / SPR))
#define A_T_x10 ((float)(10 * ALPHA * T1_FREQ))
#define T1_FREQ_148 ((float)((T1_FREQ * 0.69) / 10))
#define A_SQ ((float)(2 * 100000 * ALPHA))
#define A_x200 ((float)(200 * ALPHA)) // 2*10*10*a/10

#define SPEED_MAX (150U)   // maximum speed 0.1rad/sec  93.75RPM
#define SPEED_ACCEL (100U) // acceleration 0.1rad/sec^2
#define SPEED_DECEL (150U) // deceleration 0.1rad/sec^2
#define REVERSAL_DELAY 500

enum STA
{
    STOP = 0,
    ACCEL,
    DECEL,
    RUNNING,
    HOLD,
    REVERSAL,
    TEST
};
/********************************************************* motor speed ctrl par ***************************************************/

/********************************************************* motor flag define ******************************************************/
#define DIR_MOTOR_SAMPLE_IN_FRONT                   CW
#define DIR_MOTOR_SAMPLE_IN_BEHIND                  CCW
#define DIR_MOTOR_SAMPLE_OUT_FRONT                  CCW
#define DIR_MOTOR_SAMPLE_OUT_BEHIND                 CW
#define DIR_MOTOR_SCAN_CAM_BEHIND                   CW
#define DIR_MOTOR_SCAN_CAM_FRONT                    CCW
#define DIR_MOTOR_SCAN_ROTATION_CCW                 CCW
#define DIR_MOTOR_SCAN_ROTATION_CW                  CW
#define DIR_MOTOR_SHAKE_LIFT_TOP                    CCW
#define DIR_MOTOR_SHAKE_LIFT_DOWN                   CW
#define DIR_MOTOR_SHAKE_F_B_FRONT                   CW
#define DIR_MOTOR_SHAKE_F_B_BEHIND                  CCW
#define DIR_MOTOR_CAP_LIFT_DOWN                     CW
#define DIR_MOTOR_CAP_LIFT_TOP                      CCW
#define DIR_MOTOR_CAP_F_B_FRONT                     CW
#define DIR_MOTOR_CAP_F_B_BEHIND                    CCW
#define DIR_MOTOR_CAP_GRIPPER_CLOSE                 CW
#define DIR_MOTOR_CAP_GRIPPER_RELEASE               CCW 
#define DIR_MOTOR_HORIZONTAL_LEFT                   CCW
#define DIR_MOTOR_HORIZONTAL_RIGHT                  CW

#define SENSOR_MOTOR_SAMPLE_IN_FRONT_CHECK          CHECK
#define SENSOR_MOTOR_SAMPLE_IN_FRONT_UNCHECK        UNCHECK
#define SENSOR_MOTOR_SAMPLE_IN_BEHIND_CHECK         CHECK
#define SENSOR_MOTOR_SAMPLE_IN_BEHIND_UNCHECK       UNCHECK
#define SENSOR_MOTOR_SAMPLE_IN_LIMIT_CHECK          UNCHECK
#define SENSOR_MOTOR_SAMPLE_IN_LIMIT_UNCHECK        CHECK
#define SENSOR_MOTOR_SAMPLE_OUT_FRONT_CHECK         CHECK
#define SENSOR_MOTOR_SAMPLE_OUT_FRONT_UNCHECK       UNCHECK
#define SENSOR_MOTOR_SCAN_CAM_CHECK                 CHECK
#define SENSOR_MOTOR_SCAN_CAM_UNCHECK               UNCHECK
#define SENSOR_MOTOR_SHAKE_LIFT_CHECK               CHECK
#define SENSOR_MOTOR_SHAKE_LIFT_UNCHECK             UNCHECK
#define SENSOR_MOTOR_SHAKE_F_B_FRONT_CHECK          CHECK
#define SENSOR_MOTOR_SHAKE_F_B_FRONT_UNCHECK        UNCHECK
#define SENSOR_MOTOR_SHAKE_F_B_BEHIND_CHECK         CHECK
#define SENSOR_MOTOR_SHAKE_F_B_BEHIND_UNCHECK       UNCHECK
#define SENSOR_MOTOR_CAP_LIFT_CHECK                 CHECK
#define SENSOR_MOTOR_CAP_LIFT_UNCHECK               UNCHECK
#define SENSOR_MOTOR_CAP_F_B_CHECK                  CHECK
#define SENSOR_MOTOR_CAP_F_B_UNCHECK                UNCHECK
#define SENSOR_MOTOR_CAP_GRIPPER_CHECK              CHECK
#define SENSOR_MOTOR_CAP_GRIPPER_UNCHECK            UNCHECK
#define SENSOR_MOTOR_HORIZONTAL_LEFT_CHECK          CHECK
#define SENSOR_MOTOR_HORIZONTAL_LEFT_UNCHECK        UNCHECK
#define SENSOR_MOTOR_HORIZONTAL_RIGHT_CHECK         CHECK
#define SENSOR_MOTOR_HORIZONTAL_RIGHT_UNCHECK       UNCHECK
/********************************************************* motor flag define ******************************************************/

/********************************************************* motor sample_in ********************************************************/
#define MOTOR_SAMPLE_IN_DIR_GROUP GPIOC
#define MOTOR_SAMPLE_IN_DIR_PIN GPIO_PIN_9

#define MOTOR_SAMPLE_IN_STEP_GROUP GPIOB
#define MOTOR_SAMPLE_IN_STEP_PIN GPIO_PIN_3

#define MOTOR_SAMPLE_IN_EN_GROUP GPIOA
#define MOTOR_SAMPLE_IN_EN_PIN GPIO_PIN_8

#define MOTOR_SAMPLE_IN_AT_GROUP GPIOC
#define MOTOR_SAMPLE_IN_AT_PIN GPIO_PIN_8

#define MOTOR_SAMPLE_IN_INSPECT_GROUP GPIOG
#define MOTOR_SAMPLE_IN_INSPECT_PIN GPIO_PIN_7

#define MOTOR_SAMPLE_IN_TIM &htim2
#define MOTOR_SAMPLE_IN_TIM_CH CH_2
/********************************************************* motor sample_in *********************************************************/

/********************************************************* motor scan_rotation *****************************************************/
#define MOTOR_SCAN_ROTATION_DIR_GROUP GPIOB
#define MOTOR_SCAN_ROTATION_DIR_PIN GPIO_PIN_6

#define MOTOR_SCAN_ROTATION_STEP_GROUP GPIOB
#define MOTOR_SCAN_ROTATION_STEP_PIN GPIO_PIN_8

#define MOTOR_SCAN_ROTATION_EN_GROUP GPIOB
#define MOTOR_SCAN_ROTATION_EN_PIN GPIO_PIN_7

#define MOTOR_SCAN_ROTATION_AT_GROUP GPIOB
#define MOTOR_SCAN_ROTATION_AT_PIN GPIO_PIN_5

#define MOTOR_SCAN_ROTATION_INSPECT_GROUP GPIOB
#define MOTOR_SCAN_ROTATION_INSPECT_PIN GPIO_PIN_4

#define MOTOR_SCAN_ROTATION_TIM &htim10
#define MOTOR_SCAN_ROTATION_TIM_CH CH_1
/********************************************************* motor scan_rotation *****************************************************/

/********************************************************* motor scan_cam **********************************************************/
#define MOTOR_SCAN_CAM_DIR_GROUP GPIOE
#define MOTOR_SCAN_CAM_DIR_PIN GPIO_PIN_4

#define MOTOR_SCAN_CAM_STEP_GROUP GPIOE
#define MOTOR_SCAN_CAM_STEP_PIN GPIO_PIN_6

#define MOTOR_SCAN_CAM_EN_GROUP GPIOE
#define MOTOR_SCAN_CAM_EN_PIN GPIO_PIN_5

#define MOTOR_SCAN_CAM_AT_GROUP GPIOE
#define MOTOR_SCAN_CAM_AT_PIN GPIO_PIN_3

#define MOTOR_SCAN_CAM_INSPECT_GROUP GPIOE
#define MOTOR_SCAN_CAM_INSPECT_PIN GPIO_PIN_2

#define MOTOR_SCAN_CAM_TIM &htim9
#define MOTOR_SCAN_CAM_TIM_CH CH_2
/********************************************************* motor scan_cam ***********************************************************/

/********************************************************* motor shake_lift *********************************************************/
#define MOTOR_SHAKE_LIFT_DIR_GROUP GPIOD
#define MOTOR_SHAKE_LIFT_DIR_PIN GPIO_PIN_11

#define MOTOR_SHAKE_LIFT_STEP_GROUP GPIOD
#define MOTOR_SHAKE_LIFT_STEP_PIN GPIO_PIN_14

#define MOTOR_SHAKE_LIFT_EN_GROUP GPIOD
#define MOTOR_SHAKE_LIFT_EN_PIN GPIO_PIN_10

#define MOTOR_SHAKE_LIFT_AT_GROUP GPIOD
#define MOTOR_SHAKE_LIFT_AT_PIN GPIO_PIN_12

#define MOTOR_SHAKE_LIFT_INSPECT_GROUP GPIOD
#define MOTOR_SHAKE_LIFT_INSPECT_PIN GPIO_PIN_13

#define MOTOR_SHAKE_LIFT_TIM &htim4
#define MOTOR_SHAKE_LIFT_TIM_CH CH_3
/********************************************************* motor shake_lift **********************************************************/

/********************************************************* motor shake_front_behind **************************************************/
#define MOTOR_SHAKE_FRONT_BEHIND_DIR_GROUP GPIOB
#define MOTOR_SHAKE_FRONT_BEHIND_DIR_PIN GPIO_PIN_12

#define MOTOR_SHAKE_FRONT_BEHIND_STEP_GROUP GPIOB
#define MOTOR_SHAKE_FRONT_BEHIND_STEP_PIN GPIO_PIN_15

#define MOTOR_SHAKE_FRONT_BEHIND_EN_GROUP GPIOB
#define MOTOR_SHAKE_FRONT_BEHIND_EN_PIN GPIO_PIN_11

#define MOTOR_SHAKE_FRONT_BEHIND_AT_GROUP GPIOB
#define MOTOR_SHAKE_FRONT_BEHIND_AT_PIN GPIO_PIN_13

#define MOTOR_SHAKE_FRONT_BEHIND_INSPECT_GROUP GPIOB
#define MOTOR_SHAKE_FRONT_BEHIND_INSPECT_PIN GPIO_PIN_14

#define MOTOR_SHAKE_FRONT_BEHIND_TIM &htim12
#define MOTOR_SHAKE_FRONT_BEHIND_TIM_CH CH_2
/********************************************************* motor shake_front_behind **************************************************/

/********************************************************* motor cap_gripper *********************************************************/
#define MOTOR_CAP_GRIPPER_DIR_GROUP GPIOE
#define MOTOR_CAP_GRIPPER_DIR_PIN GPIO_PIN_11

#define MOTOR_CAP_GRIPPER_STEP_GROUP GPIOE
#define MOTOR_CAP_GRIPPER_STEP_PIN GPIO_PIN_14

#define MOTOR_CAP_GRIPPER_EN_GROUP GPIOE
#define MOTOR_CAP_GRIPPER_EN_PIN GPIO_PIN_10

#define MOTOR_CAP_GRIPPER_AT_GROUP GPIOE
#define MOTOR_CAP_GRIPPER_AT_PIN GPIO_PIN_12

#define MOTOR_CAP_GRIPPER_INSPECT_GROUP GPIOE
#define MOTOR_CAP_GRIPPER_INSPECT_PIN GPIO_PIN_13

#define MOTOR_CAP_GRIPPER_TIM &htim1
#define MOTOR_CAP_GRIPPER_TIM_CH CH_4
/********************************************************* motor cap_gripper *********************************************************/

/********************************************************* motor cap_lift ************************************************************/
#define MOTOR_CAP_LIFT_DIR_GROUP GPIOF
#define MOTOR_CAP_LIFT_DIR_PIN GPIO_PIN_11

#define MOTOR_CAP_LIFT_STEP_GROUP GPIOB
#define MOTOR_CAP_LIFT_STEP_PIN GPIO_PIN_0

#define MOTOR_CAP_LIFT_EN_GROUP GPIOB
#define MOTOR_CAP_LIFT_EN_PIN GPIO_PIN_1

#define MOTOR_CAP_LIFT_AT_GROUP GPIOF
#define MOTOR_CAP_LIFT_AT_PIN GPIO_PIN_12

#define MOTOR_CAP_LIFT_INSPECT_GROUP GPIOF
#define MOTOR_CAP_LIFT_INSPECT_PIN GPIO_PIN_14

#define MOTOR_CAP_LIFT_TIM &htim3
#define MOTOR_CAP_LIFT_TIM_CH CH_3
/********************************************************* motor cap_lift *************************************************************/

/********************************************************* motor cap_front_behind *****************************************************/
#define MOTOR_CAP_FRONT_BEHIND_DIR_GROUP GPIOA
#define MOTOR_CAP_FRONT_BEHIND_DIR_PIN GPIO_PIN_7

#define MOTOR_CAP_FRONT_BEHIND_STEP_GROUP GPIOA
#define MOTOR_CAP_FRONT_BEHIND_STEP_PIN GPIO_PIN_6

#define MOTOR_CAP_FRONT_BEHIND_EN_GROUP GPIOA
#define MOTOR_CAP_FRONT_BEHIND_EN_PIN GPIO_PIN_5

#define MOTOR_CAP_FRONT_BEHIND_AT_GROUP GPIOC
#define MOTOR_CAP_FRONT_BEHIND_AT_PIN GPIO_PIN_4

#define MOTOR_CAP_FRONT_BEHIND_INSPECT_GROUP GPIOC
#define MOTOR_CAP_FRONT_BEHIND_INSPECT_PIN GPIO_PIN_5

#define MOTOR_CAP_FRONT_BEHIND_TIM &htim13
#define MOTOR_CAP_FRONT_BEHIND_TIM_CH CH_1
/********************************************************* motor cap_front_behind ******************************************************/

/********************************************************* motor horizontal ************************************************************/
#define MOTOR_HORIZONTAL_DIR_GROUP GPIOA
#define MOTOR_HORIZONTAL_DIR_PIN GPIO_PIN_2

#define MOTOR_HORIZONTAL_STEP_GROUP GPIOA
#define MOTOR_HORIZONTAL_STEP_PIN GPIO_PIN_0

#define MOTOR_HORIZONTAL_EN_GROUP GPIOA
#define MOTOR_HORIZONTAL_EN_PIN GPIO_PIN_1

#define MOTOR_HORIZONTAL_AT_GROUP GPIOA
#define MOTOR_HORIZONTAL_AT_PIN GPIO_PIN_3

#define MOTOR_HORIZONTAL_INSPECT_GROUP GPIOA
#define MOTOR_HORIZONTAL_INSPECT_PIN GPIO_PIN_4

#define MOTOR_HORIZONTAL_TIM &htim5
#define MOTOR_HORIZONTAL_TIM_CH CH_1
/********************************************************* motor horizontal ************************************************************/

/********************************************************* motor sample_out ************************************************************/
#define MOTOR_SAMPLE_OUT_DIR_GROUP GPIOF
#define MOTOR_SAMPLE_OUT_DIR_PIN GPIO_PIN_8

#define MOTOR_SAMPLE_OUT_STEP_GROUP GPIOF
#define MOTOR_SAMPLE_OUT_STEP_PIN GPIO_PIN_7

#define MOTOR_SAMPLE_OUT_EN_GROUP GPIOF
#define MOTOR_SAMPLE_OUT_EN_PIN GPIO_PIN_6

#define MOTOR_SAMPLE_OUT_AT_GROUP GPIOC
#define MOTOR_SAMPLE_OUT_AT_PIN GPIO_PIN_0

#define MOTOR_SAMPLE_OUT_INSPECT_GROUP GPIOC
#define MOTOR_SAMPLE_OUT_INSPECT_PIN GPIO_PIN_2

#define MOTOR_SAMPLE_OUT_TIM &htim11
#define MOTOR_SAMPLE_OUT_TIM_CH CH_1
/********************************************************* motor sample_out *************************************************************/
void all_motor_stop(void);
void motor_movement_ctrl(motor_t *motor_t, DIR dir, EN_STATE state, uint32_t step, uint8_t keep_torque);
/********************************************************* extern variable declarations *******************************************/
extern Firmware_parameter_t firmware_parameter;
extern Horizontal_Par_t horizontal_par;
extern motor_t motor_sample_in;
extern motor_t motor_sample_out;
extern motor_t motor_scan_rotation;
extern motor_t motor_scan_cam;
extern motor_t motor_shake_lift;
extern motor_t motor_shake_front_behind;
extern motor_t motor_cap_gripper;
extern motor_t motor_cap_lift;
extern motor_t motor_cap_front_behind;
extern motor_t motor_horizontal;
extern rt_event_t motor_reset_event;
extern rt_event_t motor_position_control_event;
/********************************************************* extern variable declarations *******************************************/

/********************************************************* declare the function ***************************************************/
// uint8_t motor_timer_ctrl(motor_t *motor, EN_STATE state);
// uint8_t motor_dir_ctrl(motor_t *motor, DIR dir);
// uint8_t motor_en_ctrl(motor_t *motor, EN_STATE en);
/********************************************************* declare the function ***************************************************/
#endif
