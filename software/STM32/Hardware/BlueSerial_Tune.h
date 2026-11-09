#ifndef __BLUESERIAL_TUNE_H
#define __BLUESERIAL_TUNE_H

#include "stm32f10x.h"
#include <stdint.h>

#define BLUE_TUNE_RX_BUFFER_SIZE  100U

extern char BlueTune_RxPacket[BLUE_TUNE_RX_BUFFER_SIZE];
extern volatile uint8_t BlueTune_RxFlag;

void BlueTune_Init(void);
void BlueTune_SendByte(uint8_t byte);
void BlueTune_SendArray(uint8_t *array, uint16_t length);
void BlueTune_SendString(char *string);
void BlueTune_SendNumber(uint32_t number, uint8_t length);
void BlueTune_Printf(char *format, ...);
uint8_t BlueTune_GetLatestPacket(char *destination, uint16_t destination_size);

#endif
