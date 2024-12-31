#ifndef __SENSOR_H__
#define __SENSOR_H__

#include "main.h"

typedef enum
{
    SENSOR_SAMPLE_IN_FRONT,
    SENSOR_SAMPLE_IN_BEHIND,
    SENSOR_SAMPLE_IN_LIMIT,
    SENSOR_SCANCODE,
    SENSOR_SHAKE_LIFT,
    SENSOR_SHAKE_FRONT,
    SENSOR_SHAKE_BEHIND,
    SENSOR_SHAKE_TUBETEST,
    SENSOR_CAP_CLAMPING,
    SENSOR_CAP_LIFT,
    SENSOR_CAP_FRONT,
    SENSOR_SAMPLE_OUT_FRONT,
    SENSOR_SAMPLE_OUT_BEHIND,
    SENSOR_SAMPLE_OUT_LIMIT,
    SENSOR_CROSS_RIGHT,
    SENSOR_CROSS_LEFT,

    SENSOR_COUNT
}SENSOR_LIST;

#define SENSOR_QUANTITY SENSOR_COUNT 

GPIO_PinState sensor_state_check(SENSOR_LIST sensor);

/********************************************************* sample_in module sensor *********************************************************/
#define SENSOR_SAMPLE_IN_FRONT_GROUP              GPIOG
#define SENSOR_SAMPLE_IN_FRONT_PIN                GPIO_PIN_15

#define SENSOR_SAMPLE_IN_BEHIND_GROUP             GPIOG
#define SENSOR_SAMPLE_IN_BEHIND_PIN               GPIO_PIN_14

#define SENSOR_SAMPLE_IN_LIMIT_GROUP              GPIOD
#define SENSOR_SAMPLE_IN_LIMIT_PIN                GPIO_PIN_7
/********************************************************* sample_in module sensor *********************************************************/

/********************************************************* scan module sensor *********************************************************/
#define SENSOR_SCANCODE_GROUP                     GPIOD
#define SENSOR_SCANCODE_PIN                       GPIO_PIN_6
/********************************************************* scan module sensor *********************************************************/

/********************************************************* shake module sensor *********************************************************/
#define SENSOR_SHAKE_LIFT_GROUP                   GPIOG
#define SENSOR_SHAKE_LIFT_PIN                     GPIO_PIN_1

#define SENSOR_SHAKE_FRONT_GROUP                  GPIOG
#define SENSOR_SHAKE_FRONT_PIN                    GPIO_PIN_0

#define SENSOR_SHAKE_BEHIND_GROUP                 GPIOG
#define SENSOR_SHAKE_BEHIND_PIN                   GPIO_PIN_2

#define SENSOR_SHAKE_TUBETEST_GROUP               GPIOG
#define SENSOR_SHAKE_TUBETEST_PIN                 GPIO_PIN_8
/********************************************************* shake module sensor **********************************************************/

/********************************************************* clamp module sensor **********************************************************/
#define SENSOR_CAP_CLAMPING_GROUP                 GPIOD
#define SENSOR_CAP_CLAMPING_PIN                   GPIO_PIN_3

#define SENSOR_CAP_LIFT_GROUP                     GPIOD
#define SENSOR_CAP_LIFT_PIN                       GPIO_PIN_4

#define SENSOR_CAP_FRONT_GROUP                    GPIOD
#define SENSOR_CAP_FRONT_PIN                      GPIO_PIN_5
/********************************************************* clamp module sensor **********************************************************/

/********************************************************* sample_out module sensor **********************************************************/
#define SENSOR_SAMPLE_OUT_FRONT_GROUP             GPIOG
#define SENSOR_SAMPLE_OUT_FRONT_PIN               GPIO_PIN_12

#define SENSOR_SAMPLE_OUT_BEHIND_GROUP            GPIOG
#define SENSOR_SAMPLE_OUT_BEHIND_PIN              GPIO_PIN_11

#define SENSOR_SAMPLE_OUT_LIMIT_GROUP             GPIOG
#define SENSOR_SAMPLE_OUT_LIMIT_PIN               GPIO_PIN_9
/********************************************************* sample_out module sensor **********************************************************/

/********************************************************* horizontal module sensor **********************************************************/
#define SENSOR_CROSS_RIGHT_GROUP                  GPIOG
#define SENSOR_CROSS_RIGHT_PIN                    GPIO_PIN_13

#define SENSOR_CROSS_LEFT_GROUP                   GPIOG
#define SENSOR_CROSS_LEFT_PIN                     GPIO_PIN_10
/********************************************************* horizontal module sensor **********************************************************/

#endif
