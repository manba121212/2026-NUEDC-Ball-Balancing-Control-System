// /*
// **************Key按键使用例子
// */
// if(Key_Check(0, KEY_LONG)){
//     写入逻辑业务代码
//}
// if(Key_Check(1, KEY_REPEAT)){
//      写入逻辑业务代码
// }


#ifndef __KEY_H
#define __KEY_H

#include "ti_msp_dl_config.h"

/*按键宏定义*/
#define my_KEY_1_PORT            GPIO_Key_PORT      
#define my_KEY_2_PORT            GPIO_Key_PORT    
#define my_KEY_3_PORT            GPIO_Key_PORT    

#define my_KEY_1_PIN              GPIO_Key_PIN_Key1_PIN          
#define my_KEY_2_PIN              GPIO_Key_PIN_Key2_PIN      
#define my_KEY_3_PIN              GPIO_Key_PIN_Key3_PIN      


#define KEY_COUNT				3

#define KEY_1					0
#define KEY_2					1
#define KEY_3					2


#define KEY_HOLD				0x01
#define KEY_DOWN				0x02
#define KEY_UP					0x04
#define KEY_SINGLE				0x08
#define KEY_DOUBLE				0x10
#define KEY_LONG				0x20
#define KEY_REPEAT				0x40

void Key_Init(void);
uint8_t Key_Check(uint8_t n, uint8_t Flag);
void Key_Tick(void);

#endif
