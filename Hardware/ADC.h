#ifndef __ADC_H__
#define __ADC_H__

#define ADC_USED            ADC1                        // ADC使用的ADC
#define ADC_USED_RCC        RCC_APB2Periph_ADC1         // ADC使用的ADC时钟
#define ADC_RESOLUTION      ADC_Resolution_12b          // ADC使用的分辨率位数
#define ADC_IU_CHANNEL      ADC_Channel_15              // I_U通道为15
#define ADC_TEMP_CHANNEL    ADC_Channel_14              // 温度通道为14
#define ADC_UBUS_CHANNEL    ADC_Channel_10              // 母线电压通道为10
#define ADC_IW_CHANNEL      ADC_Channel_9               // W相电流通道为9
#define ADC_POT_CHANNEL     ADC_Channel_4               // 电位器通道为4

typedef enum
{
    I_U = 0,                                            // U相电流
    Temp,                                               // 温度
    Ubus,                                               // 母线电压
    I_W,                                                // W相电流
    POT,                                                // 电位器
    ADC_CHANNEL_COUNT                                   // 通道总数
} ADC_CHANNEL_ID;

typedef struct
{
    uint16_t raw_u;                                     // U相电流原始ADC值(0~4095),未经校准换算
    uint16_t raw_w;                                     // W相电流原始ADC值(0~4095),未经校准换算
    uint32_t sequence;                                  // 采样序号,每次注入转换完成自增,用于检测新样本
} ADC_CURRENT_SAMPLE;

typedef struct
{
    uint32_t GPIO_RCC;
    GPIO_TypeDef *GPIO_Port;
    uint32_t GPIO_Pin;
} ADC_GPIO;

static const ADC_GPIO ADC_GPIO_List[ADC_CHANNEL_COUNT] =
    {
        [I_U] = {RCC_AHB1Periph_GPIOC, GPIOC, GPIO_Pin_5},
        [Temp] = {RCC_AHB1Periph_GPIOC, GPIOC, GPIO_Pin_4},
        [Ubus] = {RCC_AHB1Periph_GPIOC, GPIOC, GPIO_Pin_0},
        [I_W] = {RCC_AHB1Periph_GPIOB, GPIOB, GPIO_Pin_1},
        [POT] = {RCC_AHB1Periph_GPIOA, GPIOA, GPIO_Pin_4},
};

typedef void(*ADC_CURRENT_CALLBACK)(const ADC_CURRENT_SAMPLE *sample);

void AD_Init(void);
int16_t AD_GetValue(ADC_CHANNEL_ID channel);
ADC_CURRENT_SAMPLE AD_GetCurrentSample(void);
void AD_SetCurrentCallback(ADC_CURRENT_CALLBACK callback);

#endif
