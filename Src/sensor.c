#include "sensor.h"

/**********************************************************************************
 * @brief     Check sensor status
 * @author    xx
 * @date      2024-12-23
 * @param     sensor - enum SENSOR_LIST
 * @return    uint8_t
 *********************************************************************************/
GPIO_PinState sensor_state_check(SENSOR_LIST sensor)
{
    GPIO_TypeDef *GPIOx;
    uint16_t GPIO_Pin;
    switch (sensor)
    {
    case SENSOR_SAMPLE_IN_FRONT:
        GPIOx = SENSOR_SAMPLE_IN_FRONT_GROUP;
        GPIO_Pin = SENSOR_SAMPLE_IN_FRONT_PIN;
        break;
    case SENSOR_SAMPLE_IN_BEHIND:
        GPIOx = SENSOR_SAMPLE_IN_BEHIND_GROUP;
        GPIO_Pin = SENSOR_SAMPLE_IN_BEHIND_PIN;
        break;
    case SENSOR_SAMPLE_IN_LIMIT:
        GPIOx = SENSOR_SAMPLE_IN_LIMIT_GROUP;
        GPIO_Pin = SENSOR_SAMPLE_IN_LIMIT_PIN;
        break;
    case SENSOR_SCANCODE:
        GPIOx = SENSOR_SCANCODE_GROUP;
        GPIO_Pin = SENSOR_SCANCODE_PIN;
        break;
    case SENSOR_SHAKE_LIFT:
        GPIOx = SENSOR_SHAKE_LIFT_GROUP;
        GPIO_Pin = SENSOR_SHAKE_LIFT_PIN;
        break;
    case SENSOR_SHAKE_FRONT:
        GPIOx = SENSOR_SHAKE_FRONT_GROUP;
        GPIO_Pin = SENSOR_SHAKE_FRONT_PIN;
        break;
    case SENSOR_SHAKE_BEHIND:
        GPIOx = SENSOR_SHAKE_BEHIND_GROUP;
        GPIO_Pin = SENSOR_SHAKE_BEHIND_PIN;
        break;
    case SENSOR_SHAKE_TUBETEST:
        GPIOx = SENSOR_SHAKE_TUBETEST_GROUP;
        GPIO_Pin = SENSOR_SHAKE_TUBETEST_PIN;
        break;
    case SENSOR_CAP_CLAMPING:
        GPIOx = SENSOR_CAP_CLAMPING_GROUP;
        GPIO_Pin = SENSOR_CAP_CLAMPING_PIN;
        break;
    case SENSOR_CAP_LIFT:
        GPIOx = SENSOR_CAP_LIFT_GROUP;
        GPIO_Pin = SENSOR_CAP_LIFT_PIN;
        break;
    case SENSOR_CAP_FRONT:
        GPIOx = SENSOR_CAP_FRONT_GROUP;
        GPIO_Pin = SENSOR_CAP_FRONT_PIN;
        break;
    case SENSOR_SAMPLE_OUT_FRONT:
        GPIOx = SENSOR_SAMPLE_OUT_FRONT_GROUP;
        GPIO_Pin = SENSOR_SAMPLE_OUT_FRONT_PIN;
        break;
    case SENSOR_SAMPLE_OUT_BEHIND:
        GPIOx = SENSOR_SAMPLE_OUT_BEHIND_GROUP;
        GPIO_Pin = SENSOR_SAMPLE_OUT_BEHIND_PIN;
        break;
    case SENSOR_SAMPLE_OUT_LIMIT:
        GPIOx = SENSOR_SAMPLE_OUT_LIMIT_GROUP;
        GPIO_Pin = SENSOR_SAMPLE_OUT_LIMIT_PIN;
        break;
    case SENSOR_CROSS_RIGHT:
        GPIOx = SENSOR_CROSS_RIGHT_GROUP;
        GPIO_Pin = SENSOR_CROSS_RIGHT_PIN;
        break;
    case SENSOR_CROSS_LEFT:
        GPIOx = SENSOR_CROSS_LEFT_GROUP;
        GPIO_Pin = SENSOR_CROSS_LEFT_PIN;
        break;
    default:
        return GPIO_PIN_RESET;
    }

    return HAL_GPIO_ReadPin(GPIOx, GPIO_Pin);
}
 
