#include "MotorConfig.h"
#include "stm32f4xx.h"                  // Device header
#include "Encoder.h"

/**
  *  @brief		初始化编码器GPIO与定时器
  *  @param		无
  *  @retval	无
  *  @memo		使用编码器接口四倍频计数
  **/

void Encoder_Init(void)
{
    RCC_AHB1PeriphClockCmd(ENCODER_GPIO_RCC, ENABLE);                                       // 使能编码器GPIO时钟
    RCC_APB1PeriphClockCmd(ENCODER_TIM_RCC, ENABLE);                                        // 使能编码器定时器时钟

    GPIO_PinAFConfig(ENCODER_GPIO_PORT, ENCODER_A_PINSOURCE, ENCODER_GPIO_AF);              // A相引脚复用映射到定时器
    GPIO_PinAFConfig(ENCODER_GPIO_PORT, ENCODER_B_PINSOURCE, ENCODER_GPIO_AF);              // B相引脚复用映射到定时器

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = ENCODER_PIN_A | ENCODER_PIN_B;                            // A/B两相引脚
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;                                            // 复用功能模式，引脚交由定时器接管
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;                                        // 无上下拉（开集输出编码器需改为上拉）
    GPIO_Init(ENCODER_GPIO_PORT, &GPIO_InitStructure);                                      // 按上述配置初始化GPIO

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);                                     // 用默认值填充时基结构体
    TIM_TimeBaseInitStructure.TIM_Period = ENCODER_TIM_ARR;                                 // 16位计数器满量程65535
    TIM_TimeBaseInit(ENCODER_TIM, &TIM_TimeBaseInitStructure);                              // 初始化时基（编码器模式下预分频/计数模式不生效）

    TIM_ICInitTypeDef TIM_ICInitStructure;
    TIM_ICStructInit(&TIM_ICInitStructure);                                                 // 用默认值填充输入捕获结构体
    TIM_ICInitStructure.TIM_ICFilter = ENCODER_IC_FILTER;                                   // 输入数字滤波，7档最强，用于滤除毛刺

    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;                                        // 配置CH1（对应A相PA6）
    TIM_ICInit(ENCODER_TIM, &TIM_ICInitStructure);                                          // 写入CH1输入配置，滤波在此生效

    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;                                        // 配置CH2（对应B相PA7）
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Falling;                            // 极性（最终被下方编码器配置覆盖，保持一致即可）
    TIM_ICInit(ENCODER_TIM, &TIM_ICInitStructure);                                          // 写入CH2输入配置

    TIM_EncoderInterfaceConfig(ENCODER_TIM, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Falling);  // 编码器接口：TI1+TI2四倍频，边沿极性
    TIM_SetCounter(ENCODER_TIM, 0);                                                         // 计数清零，作为角度参考零点
    TIM_Cmd(ENCODER_TIM, ENABLE);                                                           // 启动编码器定时器计数
}

/**
  *  @brief		获取编码器原始计数
  *  @param		无
  *  @retval	定时器原始计数值
  *  @memo		无
  **/

uint16_t Encoder_GetRawCount(void)
{
    return (uint16_t)TIM_GetCounter(ENCODER_TIM);
}

/**
  *  @brief		获取方向修正后的编码器计数
  *  @param		无
  *  @retval	编码器计数值
  *  @memo		方向由ENCODER_DIRECTION决定
  **/

uint16_t Encoder_GetCount(void)
{
    const uint16_t raw = Encoder_GetRawCount();
    return (ENCODER_DIRECTION < 0) ? (uint16_t)(0U - raw) : raw;
}
