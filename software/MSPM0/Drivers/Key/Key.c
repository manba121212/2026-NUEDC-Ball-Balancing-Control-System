

// /*
// *状态标志位分布：（后续使用位运算设置指定位）
// *            7        6      5       4        3       2      1     0
// *Key_Flag          REPEAT   LONG   DOUBLE   SINGLE   UP   DOWN   HOLD
// *           0x80    0x40   0x20     0x10    0x08    0x04   0x02   0x01
// */

// /*
// *状态说明：其他事件没有异议，但是关于“REPEAT”重复按下的定义是
// *在长按之后，每隔一段事件，重复按下按键才会触发
// */
// /*
// *对于多按键，可以使用数组的方式来巧妙存储状态
// */



#include "Key.h"

#define KEY_PRESSED				1
#define KEY_UNPRESSED			0

#define KEY_TIME_DOUBLE			200           //实测，200ms的双击还是需要比较快的手速的
#define KEY_TIME_LONG			2000          //实测，这个2s的长按，感觉时间不止两秒
#define KEY_TIME_REPEAT			100           //长按时间到之后，还一直按着不松手触发repeat事件

uint8_t Key_Flag[KEY_COUNT]={0};

void Key_Init(void)
{
/*
按键的初始化由CCS的syscfg完成
按键端口以及引脚的宏定义在Key.h文件中
只需要修改引脚宏定义与按键数量即可
*/
}

uint8_t Key_GetState(uint8_t n)
{
	if (n == KEY_1)
	{
		if (DL_GPIO_readPins(my_KEY_1_PORT, my_KEY_1_PIN) == 0)
		{
			return KEY_PRESSED;
		}
	}
	else if (n == KEY_2)
	{
		if (DL_GPIO_readPins(my_KEY_2_PORT, my_KEY_2_PIN) == 0)
		{
			return KEY_PRESSED;
		}
	}
	else if (n == KEY_3)
	{
		if (DL_GPIO_readPins(my_KEY_3_PORT, my_KEY_3_PIN) == 0)
		{
			return KEY_PRESSED;
		}
	}
	return KEY_UNPRESSED;
}

uint8_t Key_Check(uint8_t n, uint8_t Flag)
{
	if (Key_Flag[n] & Flag)
	{
		if (Flag != KEY_HOLD)
		{
			Key_Flag[n] &= ~Flag;
		}
		return 1;
	}
	return 0;
}

void Key_Tick(void)
{
	static uint8_t Count, i;
	static uint8_t CurrState[KEY_COUNT], PrevState[KEY_COUNT];
	static uint8_t S[KEY_COUNT];
	static uint16_t Time[KEY_COUNT];
	
	for (i = 0; i < KEY_COUNT; i ++)
	{
		if (Time[i] > 0)
		{
			Time[i] --;
		}
	}
	
	Count ++;
	if (Count >= 20)
	{
		Count = 0;
		
		for (i = 0; i < KEY_COUNT; i ++)
		{
			PrevState[i] = CurrState[i];
			CurrState[i] = Key_GetState(i);
			
			if (CurrState[i] == KEY_PRESSED)
			{
				Key_Flag[i] |= KEY_HOLD;
			}
			else
			{
				Key_Flag[i] &= ~KEY_HOLD;
			}
			
			if (CurrState[i] == KEY_PRESSED && PrevState[i] == KEY_UNPRESSED)
			{
				Key_Flag[i] |= KEY_DOWN;
			}
			
			if (CurrState[i] == KEY_UNPRESSED && PrevState[i] == KEY_PRESSED)
			{
				Key_Flag[i] |= KEY_UP;
			}
			
			if (S[i] == 0)
			{
				if (CurrState[i] == KEY_PRESSED)
				{
					Time[i] = KEY_TIME_LONG;
					S[i] = 1;
				}
			}
			else if (S[i] == 1)
			{
				if (CurrState[i] == KEY_UNPRESSED)
				{
					Time[i] = KEY_TIME_DOUBLE;
					S[i] = 2;
				}
				else if (Time[i] == 0)
				{
					Time[i] = KEY_TIME_REPEAT;
					Key_Flag[i] |= KEY_LONG;
					S[i] = 4;
				}
			}
			else if (S[i] == 2)
			{
				if (CurrState[i] == KEY_PRESSED)
				{
					Key_Flag[i] |= KEY_DOUBLE;
					S[i] = 3;
				}
				else if (Time[i] == 0)
				{
					Key_Flag[i] |= KEY_SINGLE;
					S[i] = 0;
				}
			}
			else if (S[i] == 3)
			{
				if (CurrState[i] == KEY_UNPRESSED)
				{
					S[i] = 0;
				}
			}
			else if (S[i] == 4)
			{
				if (CurrState[i] == KEY_UNPRESSED)
				{
					S[i] = 0;
				}
				else if (Time[i] == 0)
				{
					Time[i] = KEY_TIME_REPEAT;
					Key_Flag[i] |= KEY_REPEAT;
					S[i] = 4;
				}
			}
		}
	}
}
