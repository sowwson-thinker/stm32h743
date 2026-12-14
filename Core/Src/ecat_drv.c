#include "ecat_drv.h"
#include "spi.h"
#include "gpio.h"

volatile uint32_t spi_err = 0;   /* ???? */

uint8_t ECAT_SPI_Byte(uint8_t tx)
{
    uint8_t rx = 0;
    if (HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 10) != HAL_OK) {
        spi_err++;
    }
    return rx;
}

/* 2 ?????,????? */
static void ECAT_Addressing(uint16_t addr, uint8_t cmd)
{
    uint16_t header = (uint16_t)((addr << 3) | cmd);
    SELECT_SPI;
    ECAT_SPI_Byte((uint8_t)(header >> 8));
    ECAT_SPI_Byte((uint8_t)(header & 0xFF));
}

void ECAT_ReadReg(uint16_t addr, uint8_t *buf, uint16_t len)
{
    while (len-- > 0) {
        ECAT_Addressing(addr, ECAT_CMD_RD);
        *buf++ = ECAT_SPI_Byte(0xFF);   /* ??,???? DI ??? 1 */
        DESELECT_SPI;
        addr++;
    }
}

void ECAT_WriteReg(uint16_t addr, uint8_t *buf, uint16_t len)
{
    while (len-- > 0) {
        ECAT_Addressing(addr, ECAT_CMD_WR);
        ECAT_SPI_Byte(*buf++);
        DESELECT_SPI;
        addr++;
    }
}

/* ???:? 0 = ????,? 1 = ?? */
void ECAT_ResetSequence(void)
{
    HAL_GPIO_WritePin(ECAT_RESET_GPIO_Port, ECAT_RESET_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(ECAT_RESET_GPIO_Port, ECAT_RESET_Pin, GPIO_PIN_SET);
    HAL_Delay(50);   /* ????? EEPROM;??? EEPROMLOAD ???????? */
}