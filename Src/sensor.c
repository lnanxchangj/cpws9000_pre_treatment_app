#include "sensor.h"

typedef struct {
    GPIO_TypeDef *group;
    uint16_t pin;
} sensor_pin_map_t;

static const sensor_pin_map_t sensor_pin_map[SENSOR_COUNT] = {
    [SENSOR_SAMPLE_IN_FRONT]  = { SENSOR_SAMPLE_IN_FRONT_GROUP,  SENSOR_SAMPLE_IN_FRONT_PIN },
    [SENSOR_SAMPLE_IN_BEHIND] = { SENSOR_SAMPLE_IN_BEHIND_GROUP, SENSOR_SAMPLE_IN_BEHIND_PIN },
    [SENSOR_SAMPLE_IN_LIMIT]  = { SENSOR_SAMPLE_IN_LIMIT_GROUP,  SENSOR_SAMPLE_IN_LIMIT_PIN },
    [SENSOR_SCANCODE]         = { SENSOR_SCANCODE_GROUP,          SENSOR_SCANCODE_PIN },
    [SENSOR_SHAKE_LIFT]       = { SENSOR_SHAKE_LIFT_GROUP,       SENSOR_SHAKE_LIFT_PIN },
    [SENSOR_SHAKE_FRONT]      = { SENSOR_SHAKE_FRONT_GROUP,      SENSOR_SHAKE_FRONT_PIN },
    [SENSOR_SHAKE_BEHIND]     = { SENSOR_SHAKE_BEHIND_GROUP,     SENSOR_SHAKE_BEHIND_PIN },
    [SENSOR_SHAKE_TUBETEST]   = { SENSOR_SHAKE_TUBETEST_GROUP,   SENSOR_SHAKE_TUBETEST_PIN },
    [SENSOR_CAP_CLAMPING]     = { SENSOR_CAP_CLAMPING_GROUP,     SENSOR_CAP_CLAMPING_PIN },
    [SENSOR_CAP_LIFT]         = { SENSOR_CAP_LIFT_GROUP,         SENSOR_CAP_LIFT_PIN },
    [SENSOR_CAP_FRONT]        = { SENSOR_CAP_FRONT_GROUP,        SENSOR_CAP_FRONT_PIN },
    [SENSOR_SAMPLE_OUT_FRONT] = { SENSOR_SAMPLE_OUT_FRONT_GROUP, SENSOR_SAMPLE_OUT_FRONT_PIN },
    [SENSOR_SAMPLE_OUT_BEHIND]= { SENSOR_SAMPLE_OUT_BEHIND_GROUP,SENSOR_SAMPLE_OUT_BEHIND_PIN },
    [SENSOR_SAMPLE_OUT_LIMIT] = { SENSOR_SAMPLE_OUT_LIMIT_GROUP, SENSOR_SAMPLE_OUT_LIMIT_PIN },
    [SENSOR_CROSS_RIGHT]      = { SENSOR_CROSS_RIGHT_GROUP,      SENSOR_CROSS_RIGHT_PIN },
    [SENSOR_CROSS_LEFT]       = { SENSOR_CROSS_LEFT_GROUP,       SENSOR_CROSS_LEFT_PIN },
};

/**********************************************************************************
 * @brief     Check sensor status
 * @author    xx
 * @date      2024-12-23
 * @param     sensor - enum SENSOR_LIST
 * @return    GPIO_PinState
 *********************************************************************************/
GPIO_PinState sensor_state_check(SENSOR_LIST sensor)
{
    if (sensor >= SENSOR_COUNT)
        return GPIO_PIN_RESET;

    return HAL_GPIO_ReadPin(sensor_pin_map[sensor].group, sensor_pin_map[sensor].pin);
}
