#ifndef __COMMUNICATION_H
#define __COMMUNICATION_H

#include "main.h"

// Communication task
#define COMMUNICATION_THREAD_NAME "communication"
#define COMMUNICATION_STACK_SIZE 512
#define COMMUNICATION_PRIORITY 7
#define COMMUNICATION_TIMESLICE 5

#define CAN_MSG_BUFFER_SIZE 8    // Receive buffer size
#define CAN_ID 0x04              // Preprocessing CAN ID
#define MASTER_CONTROL_HEAD 0x01 // Main control board CAN ID
#define PRETREATMENT_HEAD 0x04   // Preprocessing board CAN ID

#define SOFTWARE_VERSION_DATA {0x04, 0x01, 0x62, 0x11, SOFTWARE_VERSION[0] - '0', SOFTWARE_VERSION[2] - '0', SOFTWARE_VERSION[4] - '0', SOFTWARE_VERSION[6] - '0'}

/* Parsing of commands sent by the host computer */
typedef enum
{
    T_RESET_ALL,        // 复位
    T_SAMPLE_IN,        // 进样
    T_SCAN_CODE_ONE,    // 扫码一个
    T_SCAN_CODE_ALL,    // 扫码一排
    T_SHAKE_START,      // 摇匀开始
    T_SHAKE_STOP,       // 摇匀结束
    T_COVER_REMOVE,     // 拔盖
    T_COVER_CLOSE,      // 合盖
    T_SAMPLE_OUT,       // 出样
    T_RESET_HORIZONTAL, // 横向电机复位
    T_TUBE_REPLACE,     // 放回试管
    T_REQUEST_STATE,    // 请求当前状态
    T_RESET_NOT,        // 复位未复位部位
    T_VERSION,          // 版本号
    T_BOOTLOADER,
    T_BEEP,             // 蜂鸣器报警
    T_BEEP_ONCE,        // 蜂鸣器响一次
    T_RESET_SUCCESS,    // 询问预处理复位是否成功
    T_CAN_UPDATE,       // 进入Bootloader程序
    T_SLEEP,            // 停止
    T_SHAKE_SENSOR_SCAN,
    T_SHAKE_SENSOR_SCAN_ALL,


    P_SCAN_HEAD_GET,         // 获取头部扫码位置
    P_SCAN_TAIL_GET,         // 获取尾部扫码位置
    P_SHAKE_GET,             // 获取摇匀位置
    P_CAP_GET,               // 获取拔盖位置
    P_SCAN_HEAD_SET,         // 设置头部扫码位置
    P_SCAN_TAIL_SET,         // 设置尾部扫码位置
    P_SHAKE_SET,             // 设置摇匀位置
    P_CAP_SET,               // 设置拔盖位置
    P_INJECTION_ADD,         // 设置进样触碰到传感器后继续运动的补偿值
    P_EXTRACTION_ADD,        // 设置出样触碰到传感器后继续运动的补偿值
    P_SHAKE_Range,           // 设置摇匀幅度
    P_SHAKE_LIFT_GET_TOSS,   // 设置摇匀升降电机下降放回采血管距离
    P_SHAKE_INSIDE_GET_TOSS, // 设置摇匀进退电机前进到夹取采血管距离  新批次添加传感器不用
    P_UNCAPP_INSIDE_GET_LID, // 设置拔盖进退电机前进距离
    P_UNCAPP_LIFT_GET_LID,   // 设置拔盖升降电机拔盖下降距离
    P_UNCAPP_LIFT_CLOSE_LID, // 设置拔盖升降电机合盖下降距离
    P_UNCAPP_CLOSE_GRIPPER,  // 设置拔盖夹爪电机夹紧步数

    A_MOTOR_INJECTION,              // 进样电机控制
    A_MOTOR_HORIZONTAL,             // 横向电机控制
    A_MOTOR_SCAN_CAM,               // 扫码凸轮电机控制
    A_MOTOR_SCAN_ROTATION,          // 扫码旋转电机控制
    A_MOTOR_SHAKE_FORWARD_BACKWARD, // 摇匀进退电机控制
    A_MOTOR_SHAKE_LIFT,             // 摇匀升降电机控制
    A_MOTOR_CAP_FORWARD_BACKWARD,   // 拔盖进退电机控制
    A_MOTOR_CAP_LIFT,               // 拔盖升降电机控制
    A_MOTOR_CAP_GRIPPER,            // 拔盖夹爪电机控制
    A_MOTOR_EXTRACTION,             // 出样电机控制
    A_SCAN,                         // 扫码头控制

    A_RESET_INJECTION,              // 进样电机复位
    A_RESET_SCAN_CAM,               // 扫码凸轮电机复位
    A_RESET_SCAN_ROTATION,          // 扫码旋转电机复位 不需要 可转一圈
    A_RESET_SHAKE_FORWARD_BACKWARD, // 摇匀进退电机复位
    A_RESET_SHAKE_LIFT,             // 摇匀升降电机复位
    A_RESET_CAP_FORWARD_BACKWARD,   // 拔盖进退电机复位
    A_RESET_CAP_LIFT,               // 拔盖升降电机复位
    A_RESET_CAP_GRIPPER,            // 拔盖夹爪电机复位
    A_RESET_EXTRACTION,             // 出样电机复位
    A_RESET_HORIZONTAL,             // 横向电机复位
    A_RESET_SHAKE_LIFT_SENSOR,      

    T_NO_INSTRUCTION
} communication_instruction;

struct communication_obj
{
    rt_mq_t communication_message_queue;                   // Data
    rt_mutex_t communication_send_mutex;                   // Send lock
    communication_instruction communication_instruction_t; // Command state machine flag
};
void send_tube_state(uint8_t tube_state);
void send_tube_state_all(uint8_t *tube_state);
int send_can_message(struct communication_obj *communication_obj_send, uint8_t *pData, uint16_t Size);
void send_can_frame(const rt_uint8_t *uart_buffer);
void reply_master_control(uint8_t num3, uint8_t num4, uint8_t num5, uint8_t num6, uint8_t num7, uint8_t num8);
#define SEND_REPLY_IMMEDIATELY(byte3, byte4, byte5, byte6, byte7) reply_master_control(0x61, byte3, byte4, byte5, byte6, byte7)
#define SEND_REPLY_FINISH(byte3, byte4, byte5, byte6, byte7) reply_master_control(0x62, byte3, byte4, byte5, byte6, byte7)
#define SEND_REPLY_BUG(byte) reply_master_control(0x70, byte, 0xff, 0x00, 0x00, 0x00)

#endif
