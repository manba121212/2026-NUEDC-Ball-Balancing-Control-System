#include "stm32f10x.h"
#include "BlueSerial_Tune.h"

#include <stdarg.h>
#include <stdio.h>


char BlueTune_RxPacket[BLUE_TUNE_RX_BUFFER_SIZE];
volatile uint8_t BlueTune_RxFlag = 0U;


void BlueTune_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Pin = GPIO_Pin_11;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    usart.USART_BaudRate = 115200;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_WordLength = USART_WordLength_8b;
    USART_Init(USART3, &usart);
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic.NVIC_IRQChannel = USART3_IRQn;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    nvic.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic.NVIC_IRQChannelSubPriority = 2U;
    NVIC_Init(&nvic);

    USART_Cmd(USART3, ENABLE);
}


void BlueTune_SendByte(uint8_t byte)
{
    USART_SendData(USART3, byte);
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET) {
    }
}


void BlueTune_SendArray(uint8_t *array, uint16_t length)
{
    uint16_t i;

    for (i = 0U; i < length; i++) {
        BlueTune_SendByte(array[i]);
    }
}


void BlueTune_SendString(char *string)
{
    uint16_t i;

    for (i = 0U; string[i] != '\0'; i++) {
        BlueTune_SendByte((uint8_t)string[i]);
    }
}


static uint32_t BlueTune_Pow(uint32_t x, uint32_t y)
{
    uint32_t result = 1U;

    while (y > 0U) {
        result *= x;
        y--;
    }
    return result;
}


void BlueTune_SendNumber(uint32_t number, uint8_t length)
{
    uint8_t i;

    for (i = 0U; i < length; i++) {
        BlueTune_SendByte((uint8_t)(
            number / BlueTune_Pow(10U, length - i - 1U) % 10U + '0'));
    }
}


void BlueTune_Printf(char *format, ...)
{
    char string[100];
    va_list args;

    va_start(args, format);
    vsprintf(string, format, args);
    va_end(args);
    BlueTune_SendString(string);
}


uint8_t BlueTune_GetLatestPacket(char *destination, uint16_t destination_size)
{
    uint16_t i = 0U;

    if (destination == 0 || destination_size == 0U) {
        return 0U;
    }

    __disable_irq();
    if (BlueTune_RxFlag == 0U) {
        __enable_irq();
        return 0U;
    }

    while (i + 1U < destination_size && BlueTune_RxPacket[i] != '\0') {
        destination[i] = BlueTune_RxPacket[i];
        i++;
    }
    destination[i] = '\0';
    BlueTune_RxFlag = 0U;
    __enable_irq();

    return 1U;
}


void USART3_IRQHandler(void)
{
    static char working_packet[BLUE_TUNE_RX_BUFFER_SIZE];
    static uint8_t receive_state = 0U;
    static uint16_t write_index = 0U;
    uint8_t received_byte;

    if (USART_GetITStatus(USART3, USART_IT_RXNE) == RESET) {
        return;
    }

    received_byte = (uint8_t)USART_ReceiveData(USART3);

    if (received_byte == '[') {
        receive_state = 1U;
        write_index = 0U;
    } else if (receive_state != 0U) {
        if (received_byte == ']') {
            uint16_t i;

            working_packet[write_index] = '\0';
            for (i = 0U; i <= write_index; i++) {
                BlueTune_RxPacket[i] = working_packet[i];
            }
            BlueTune_RxFlag = 1U;
            receive_state = 0U;
            write_index = 0U;
        } else if (write_index + 1U < BLUE_TUNE_RX_BUFFER_SIZE) {
            working_packet[write_index] = (char)received_byte;
            write_index++;
        } else {
            receive_state = 0U;
            write_index = 0U;
        }
    }

    USART_ClearITPendingBit(USART3, USART_IT_RXNE);
}
