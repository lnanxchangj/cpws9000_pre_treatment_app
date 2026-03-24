#ifndef BOOT_H
#define BOOT_H

#include "can.h"
#include "usart.h"

#define BOOT_COM_RS232_ENABLE            (1)
#define BOOT_COM_CAN_ENABLE              (1)

#define BOOT_COM_CAN_RX_MSG_ID           (0x66A | 0x80000000)
#define RTC_BKP_DR0_ADDR                 (0x40002850)
#define UPGRADE_FLAG_VALUE               (0xDEADBEEF)

// 设备信息存储地址
#define DEVICE_INFO_ADDR                (0x0801FF00)

/** \brief 板子型号 */
typedef enum {
    BOARD_TYPE_UNKNOWN    = 0x00,
    BOARD_TYPE_MASTER     = 0x01,  /* 主控板 */
    BOARD_TYPE_ARM        = 0x02,  /* 机械臂 */
    BOARD_TYPE_TEST       = 0x03,  /* 测试板 */
    BOARD_TYPE_PREPROCESS = 0x04,  /* 预处理板 */
    BOARD_TYPE_TEMPCTRL   = 0x05,  /* 温控板 */
    BOARD_TYPE_COOLING    = 0x06,  /* 制冷板 */
} BoardType;


#define BOARD_TYPE BOARD_TYPE_PREPROCESS

// 固件版本
#define FW_VERSION_MAJOR    1
#define FW_VERSION_MINOR    1
#define FW_VERSION_REVISION 1
#define FW_VERSION_BUILD    3

#define DRIVE_NAME "CWPS_9000_TEST_MODULE"

#ifdef __cplusplus
extern "C" {
#endif

/** \brief 检测升级激活请求 (主循环中周期性调用) */
void BootComCheckActivationRequest(void);

/** \brief 请求进入 Bootloader 升级模式 (设置RTC标志位后软复位) */
void RequestEnterBootloaderMode(void);

/** \brief 初始化设备信息 (首次启动时写入到Flash) */
void DeviceInfo_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* BOOT_H */

/*********************************** end of boot.h *************************************/
