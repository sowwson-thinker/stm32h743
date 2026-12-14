#ifndef APP_IO_H
#define APP_IO_H

#include <stdint.h>

void APP_IO_Init(void);
uint8_t APP_IO_ReadDigitalInputs(void);
void APP_IO_WriteDigitalOutputs(uint8_t outputs);

#endif
