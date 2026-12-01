#ifndef __POWER_H__
#define __POWER_H__

#define POWER_GPIO_RCC  RCC_AHB1Periph_GPIOB            // 电源保持引脚使用的GPIO时钟
#define POWER_PORT      GPIOB                           // 电源保持引脚使用的GPIO端口
#define POWER_PIN       GPIO_Pin_10                     // 电源保持引脚

typedef enum
{
    OFF = 0,                                            // 电源关闭
    ON                                                  // 电源开启
} Power_State;

void PowerHold_Init(void);
void PowerHold_Set(Power_State state);

#endif
