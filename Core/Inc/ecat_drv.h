#ifndef __ECAT_DRV_H
#define __ECAT_DRV_H

#include "main.h"

#define ECAT_CMD_RD   0x02
#define ECAT_CMD_WR   0x04

void    ECAT_ResetSequence(void);
uint8_t ECAT_SPI_Byte(uint8_t tx);
void    ECAT_ReadReg (uint16_t addr, uint8_t *buf, uint16_t len);
void    ECAT_WriteReg(uint16_t addr, uint8_t *buf, uint16_t len);

/* ???????????(? 3 ???) */
#define SELECT_SPI    HAL_GPIO_WritePin(ECAT_CS_GPIO_Port, ECAT_CS_Pin, GPIO_PIN_RESET)
#define DESELECT_SPI  HAL_GPIO_WritePin(ECAT_CS_GPIO_Port, ECAT_CS_Pin, GPIO_PIN_SET)
#define WR_CMD        ECAT_SPI_Byte

#endif