#include "24cxx.h"

#define AT24CXX_ADDR 0xA0 // AT24CXX I2C地址（7位地址左移1位）

// 写1字节
void AT24CXX_WriteOneByte(uint16_t WriteAddr, uint8_t DataToWrite)
{
	uint8_t data[2];
	data[0] = WriteAddr & 0xFF;
	data[1] = DataToWrite;

	if (EE_TYPE > AT24C16)
	{
		uint8_t high_addr = WriteAddr >> 8;
		HAL_I2C_Mem_Write(&hi2c2, AT24CXX_ADDR, high_addr, I2C_MEMADD_SIZE_8BIT, &data[1], 1, 100);
	}
	else
	{
		HAL_I2C_Mem_Write(&hi2c2, AT24CXX_ADDR | ((WriteAddr / 256) << 1), WriteAddr % 256, I2C_MEMADD_SIZE_8BIT, &DataToWrite, 1, 100);
	}

	HAL_Delay(10);
}

// 读1字节
uint8_t AT24CXX_ReadOneByte(uint16_t ReadAddr)
{
	uint8_t res = 0;

	if (EE_TYPE > AT24C16)
	{
		uint8_t high_addr = ReadAddr >> 8;
		HAL_I2C_Mem_Read(&hi2c2, AT24CXX_ADDR, high_addr, I2C_MEMADD_SIZE_8BIT, &res, 1, 100);
	}
	else
	{
		HAL_I2C_Mem_Read(&hi2c2, AT24CXX_ADDR | ((ReadAddr / 256) << 1), ReadAddr % 256, I2C_MEMADD_SIZE_8BIT, &res, 1, 100);
	}

	return res;
}

// 写长度为 Len 的数据（2字节、4字节）
void AT24CXX_WriteLenByte(uint16_t WriteAddr, uint32_t DataToWrite, uint8_t Len)
{
	for (uint8_t i = 0; i < Len; i++)
	{
		AT24CXX_WriteOneByte(WriteAddr + i, (DataToWrite >> (8 * i)) & 0xFF);
	}
}

// 读长度为 Len 的数据（2字节、4字节）
uint32_t AT24CXX_ReadLenByte(uint16_t ReadAddr, uint8_t Len)
{
	uint32_t temp = 0;
	for (uint8_t i = 0; i < Len; i++)
	{
		temp <<= 8;
		temp += AT24CXX_ReadOneByte(ReadAddr + Len - i - 1);
	}
	return temp;
}

// 检查AT24CXX是否正常
uint8_t AT24CXX_Check(void)
{
	uint8_t temp = AT24CXX_ReadOneByte(255);
	if (temp == 0x55)
		return 0;
	AT24CXX_WriteOneByte(255, 0x55);
	temp = AT24CXX_ReadOneByte(255);
	return temp == 0x55 ? 0 : 1;
}

// 连续读多个字节
void AT24CXX_Read(uint16_t ReadAddr, uint8_t *pBuffer, uint16_t NumToRead)
{
	while (NumToRead--)
	{
		*pBuffer++ = AT24CXX_ReadOneByte(ReadAddr++);
	}
}

// 连续写多个字节
void AT24CXX_Write(uint16_t WriteAddr, uint8_t *pBuffer, uint16_t NumToWrite)
{
	while (NumToWrite--)
	{
		AT24CXX_WriteOneByte(WriteAddr++, *pBuffer++);
	}
}

static int AT24CXX_sample(void)
{
    rt_kprintf("Checking AT24C02...\n");
    if (AT24CXX_Check() != 0)
    {
        rt_kprintf("AT24C02 check failed!\n");
        return -1;
    }
    rt_kprintf("AT24C02 check OK.\n");

    // uint8_t test_data = 0x5A;     // 要写入的数据
    uint8_t read_data = 0x00;     // 读取出来的数据
    uint16_t addr = 0x10;         // 测试的地址

    // rt_kprintf("Writing 0x%02X to address 0x%02X...\n", test_data, addr);
    // AT24CXX_WriteOneByte(addr, test_data);

    // rt_kprintf("Reading from address 0x%02X...\n", addr);
    read_data = AT24CXX_ReadOneByte(addr);
    rt_kprintf("Read data: 0x%02X\n", read_data);

    // if (read_data == test_data)
    // {
    //     rt_kprintf("AT24C02 test PASS.\n");
        return 0;
    // }
    // else
    // {
    //     rt_kprintf("AT24C02 test FAIL.\n");
    //     return -2;
    // }
}
MSH_CMD_EXPORT(AT24CXX_sample, Test AT24C02 read and write);
