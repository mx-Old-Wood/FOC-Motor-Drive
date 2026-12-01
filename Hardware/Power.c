#include "stm32f4xx.h"                  // Device header
#include "Power.h"

void PowerHold_Init(void)
{
	RCC_AHB1PeriphClockCmd(POWER_GPIO_RCC, ENABLE); 

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Pin = POWER_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_Init(POWER_PORT, &GPIO_InitStructure);
}

void PowerHold_Set(Power_State state)
{
    switch (state)
    {
        case OFF:
            GPIO_ResetBits(POWER_PORT, POWER_PIN);
            break;
        case ON:
            GPIO_SetBits(POWER_PORT, POWER_PIN);
            break;
        default:
            break;
    }
}
