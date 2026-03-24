#include "boot.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_pwr.h"

/** \brief UART接收超时 (ms), 从收到第一个字节开始计时 */
#define RS232_CTO_RX_PACKET_TIMEOUT_MS (100u)

/** \brief 串口 CTO 最大数据长度 (不含长度字节和校验字节) */
#define RS232_CTO_RX_MAX_DATA (129u)

///**************************************************************************************
// ** \brief     Reads a value from RTC Backup Register 0.
// ** \return    The 32-bit value stored in RTC_BKP_DR0.
// **
// ****************************************************************************************/
//static uint32_t RTC_BKP_DR0_Read(void)
//{
//    return *(volatile uint32_t *)RTC_BKP_DR0_ADDR;
//} /*** end of RTC_BKP_DR0_Read ***/

/**************************************************************************************
 ** \brief     Writes a value to RTC Backup Register 0.
 ** \param     value   The 32-bit value to write.
 ** \return    none.
 **
 ****************************************************************************************/
static void RTC_BKP_DR0_Write(uint32_t value)
{
    *(volatile uint32_t *)RTC_BKP_DR0_ADDR = value;
} /*** end of RTC_BKP_DR0_Write ***/

/**************************************************************************************
 ** \brief     Enables access to RTC Backup registers.
 ** \details   Must be called before reading/writing RTC_BKP registers.
 ** \return    none.
 **
 ****************************************************************************************/
static void EnableBackupAccess(void)
{
    /* Enable PWR clock */
    __HAL_RCC_PWR_CLK_ENABLE();

    /* Enable backup domain access by setting DBP bit in PWR_CR */
    PWR->CR |= PWR_CR_DBP;

    /* Enable RTC clock */
    __HAL_RCC_RTC_ENABLE();
} /*** end of EnableBackupAccess ***/

/**************************************************************************************
 ** \brief     Erases a flash sector.
 ** \details   Unlocks flash, erases the specified sector, locks again.
 ** \param     sector   Flash sector number (e.g., FLASH_SECTOR_4)
 ** \return    0=success, 1=failure
 **
 ****************************************************************************************/
static uint8_t Flash_EraseSector(uint32_t sector)
{
    FLASH_EraseInitTypeDef eraseInit;
    uint32_t sectorError = 0;

    HAL_FLASH_Unlock();

    /* Clear any previous error flags */
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    eraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
    eraseInit.Sector = sector;
    eraseInit.NbSectors = 1;
    eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    if (HAL_FLASHEx_Erase(&eraseInit, &sectorError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 1; /* failure */
    }

    HAL_FLASH_Lock();
    return 0; /* success */
} /*** end of Flash_EraseSector ***/

/************************************************************************************
** \brief     Writes a 32-bit word to Flash memory.
** \details   This function unlocks the flash, writes a single word, and locks it again.
** \param     addr   Flash address to write to (must be word-aligned).
** \param     value  The 32-bit value to write.
** \return    none.
****************************************************************************************/
static void Flash_WriteWord(uint32_t addr, uint32_t value)
{
    HAL_FLASH_Unlock();

    /* Wait for previous flash operation to complete */
    while (__HAL_FLASH_GET_FLAG(FLASH_FLAG_BSY))
    {
    }

    /* Clear any previous error flags */
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR);

    /* Program the word */
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, value);

    /* Wait for operation to complete */
    while (__HAL_FLASH_GET_FLAG(FLASH_FLAG_BSY))
    {
    }

    HAL_FLASH_Lock();
} /*** end of Flash_WriteWord ***/

/****************************************************************************************
 *   P U B L I C   F U N C T I O N S
 ****************************************************************************************/
#if (BOOT_COM_RS232_ENABLE > 0)
static unsigned char Rs232ReceiveByte(unsigned char *data)
{
    if (HAL_UART_Receive(&huart4, data, 1, 0) == HAL_OK)
    {
        return 1;
    }
    return 0;
}
#endif

/**
 * @brief      检测升级激活请求（仅处理RS232，CAN由中断处理）
 * @note       CAN使用中断方式，无需轮询。此函数仅处理RS232的轮询检测。
 */
void BootComCheckActivationRequest(void)
{
#if (BOOT_COM_RS232_ENABLE > 0)
    static unsigned char xcpCtoReqPacket[RS232_CTO_RX_MAX_DATA + 1];
    static unsigned char xcpCtoRxLength;
    static unsigned char xcpCtoRxInProgress = 0;
    static unsigned long xcpCtoRxStartTime = 0;

    if (xcpCtoRxInProgress == 0)
    {
        /* 等待接收第一个字节 (长度字段) */
        if (Rs232ReceiveByte(&xcpCtoReqPacket[0]) == 1)
        {
            if ((xcpCtoReqPacket[0] > 0) &&
                (xcpCtoReqPacket[0] <= RS232_CTO_RX_MAX_DATA))
            {
                xcpCtoRxStartTime = HAL_GetTick();
                xcpCtoRxInProgress = 1;
                xcpCtoRxLength = 0;
            }
        }
    }
    else
    {
        /* 接收后续数据字节 */
        if (Rs232ReceiveByte(&xcpCtoReqPacket[xcpCtoRxLength + 1]) == 1)
        {
            xcpCtoRxLength++;

            /* 检查是否接收完整 */
            if (xcpCtoRxLength == xcpCtoReqPacket[0])
            {
                xcpCtoRxInProgress = 0;

                /* 判断是否为 XCP CONNECT: 命令码=0xFF, 数据长度=2 */
                if ((xcpCtoReqPacket[1] == 0xFF) && (xcpCtoRxLength == 2))
                {
                    RequestEnterBootloaderMode();
                }
            }
        }
        else
        {
            /* 接收超时, 放弃当前包 */
            if ((HAL_GetTick() - xcpCtoRxStartTime) > RS232_CTO_RX_PACKET_TIMEOUT_MS)
            {
                xcpCtoRxInProgress = 0;
            }
        }
    }
#endif
}

/**
 * @brief      请求进入 Bootloader 升级模式
 * @details    设置RTC标志位后软复位。复位后Bootloader检测到标志位会停留等待升级。
 * @note       此函数不返回 - 触发系统复位
 */
void RequestEnterBootloaderMode(void)
{
    /* Enable backup domain access */
    EnableBackupAccess();

    /* Set the upgrade flag in RTC Backup Register 0 */
    RTC_BKP_DR0_Write(UPGRADE_FLAG_VALUE);

    /* Trigger software reset - Bootloader will detect flag and stay in upgrade mode */
    NVIC_SystemReset();
}

/**
 * @brief      初始化设备信息
 * @details    检测设备信息区域，如果内容与预设值不一致则重新写入
 * @note       设备信息存储在Sector 4 (0x0801FF00)，与APP存储区域(Sector 5+)分开
 */
void DeviceInfo_Init(void)
{
    volatile uint32_t *pDeviceInfo = (volatile uint32_t *)DEVICE_INFO_ADDR;

    /* 计算期望值 */
    const uint32_t expectBoardType = (uint32_t)BOARD_TYPE;
    const uint32_t expectFwVersion = (FW_VERSION_MAJOR << 24) | (FW_VERSION_MINOR << 16) | (FW_VERSION_REVISION << 8) | FW_VERSION_BUILD;

    /* 检查是否需要写入（任意一项不一致则重新写入） */
    uint8_t needWrite = 0;
    if (pDeviceInfo[0] != expectBoardType)
        needWrite = 1;
    if (pDeviceInfo[1] != expectFwVersion)
        needWrite = 1;

    if (needWrite)
    {
        /* 需要擦除并重新写入 - 先擦除整个扇区 */
        Flash_EraseSector(FLASH_SECTOR_4);

        /* 写入板子型号 */
        Flash_WriteWord(DEVICE_INFO_ADDR + 0x00, expectBoardType);

        /* 写入固件版本 */
        Flash_WriteWord(DEVICE_INFO_ADDR + 0x04, expectFwVersion);

        /* 写入芯片UID作为序列号 (STM32F4 UID位于0x1FFF7A10) */
        uint32_t *uid = (uint32_t *)0x1FFF7A10;
        uint8_t serial[16];
        /* UID是96位(12字节)，取前12字节作为序列号 */
        serial[0] = (uid[0] >> 0) & 0xFF;
        serial[1] = (uid[0] >> 8) & 0xFF;
        serial[2] = (uid[0] >> 16) & 0xFF;
        serial[3] = (uid[0] >> 24) & 0xFF;
        serial[4] = (uid[1] >> 0) & 0xFF;
        serial[5] = (uid[1] >> 8) & 0xFF;
        serial[6] = (uid[1] >> 16) & 0xFF;
        serial[7] = (uid[1] >> 24) & 0xFF;
        serial[8] = (uid[2] >> 0) & 0xFF;
        serial[9] = (uid[2] >> 8) & 0xFF;
        serial[10] = (uid[2] >> 16) & 0xFF;
        serial[11] = (uid[2] >> 24) & 0xFF;
        serial[12] = 0;
        serial[13] = 0;
        serial[14] = 0;
        serial[15] = 0;

        /* 写入序列号 (分4次写入，每次4字节) */
        uint32_t *pSerial = (uint32_t *)serial;
        Flash_WriteWord(DEVICE_INFO_ADDR + 0x08, pSerial[0]);
        Flash_WriteWord(DEVICE_INFO_ADDR + 0x0C, pSerial[1]);
        Flash_WriteWord(DEVICE_INFO_ADDR + 0x10, pSerial[2]);
        Flash_WriteWord(DEVICE_INFO_ADDR + 0x14, pSerial[3]);

        /* 写入设备名称 (不定长字符串，从0x18开始) */
        /* 自动检测长度并写入，按4字节对齐 */
        char deviceName[] = DRIVE_NAME;
        uint8_t nameLen = sizeof(deviceName); /* 包括结尾null */
        uint32_t nameAddr = DEVICE_INFO_ADDR + 0x18;
        uint8_t i = 0;
        /* 按4字节写入，直到剩余字节不足4字节 */
        while (nameLen >= 4)
        {
            Flash_WriteWord(nameAddr, *(uint32_t *)(deviceName + i));
            nameAddr += 4;
            i += 4;
            nameLen -= 4;
        }
        /* 处理剩余字节 (1-3字节)，用0填充到4字节 */
        if (nameLen > 0)
        {
            uint32_t lastWord = 0;
            for (uint8_t j = 0; j < nameLen; j++)
            {
                lastWord |= ((uint32_t)deviceName[i + j]) << (8 * j);
            }
            Flash_WriteWord(nameAddr, lastWord);
        }
    }
}
/*********************************** end of boot.c *************************************/
