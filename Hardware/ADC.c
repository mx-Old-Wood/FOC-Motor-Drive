#include "stm32f4xx.h" // Device header
#include "Delay.h"
#include "ADC.h"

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

static volatile uint16_t AD_Value[ADC_CHANNEL_COUNT];
static volatile ADC_CURRENT_SAMPLE AD_CurrentSample;
static ADC_CURRENT_CALLBACK volatile current_callback;

/**
  *  @brief		初始化ADC规则组DMA
  *  @param		无
  *  @retval	无
  *  @memo		仅由AD_Init调用
  **/

static void AD_DMAInit(void)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);

    DMA_InitTypeDef DMA_InitStructure;
    DMA_StructInit(&DMA_InitStructure);
    DMA_InitStructure.DMA_Channel = DMA_Channel_0;                                      // DMA2数据流0的请求通道选择,此处为通道0
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&ADC_USED -> DR;               // 外设站点基地址(32位地址),指向ADC数据寄存器
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;         // 外设站点数据宽度,当前以半字(16位)进行传输
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;                    // 外设站点地址是否自增,此处不自增,始终读取ADC数据寄存器
    DMA_InitStructure.DMA_Memory0BaseAddr  = (uint32_t)AD_Value;                        // 存储器0站点基地址,指向ADC采样缓冲区
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;                 // 存储器站点数据宽度,当前以半字(16位)进行传输
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;                             // 存储器站点地址是否自增,此处使用地址自增
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;                             // 指定传输方向,此处由外设传输到存储器
    DMA_InitStructure.DMA_BufferSize = ADC_CHANNEL_COUNT;                               // 传输数据单元数量,此处为ADC通道数(单位为半字)
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;                                     // 传输模式,此处为循环模式,搬完一组后从缓冲区开头重新写入
    DMA_InitStructure.DMA_Priority = DMA_Priority_High;                                 // DMA数据流软件优先级,此处为高优先级

    DMA_Init(DMA2_Stream0, &DMA_InitStructure);
    DMA_Cmd(DMA2_Stream0, ENABLE);
}

/**
  *  @brief		初始化ADC2注入组母线采样
  *  @param		无
  *  @retval	无
  *  @memo		与ADC1注入组同步触发
  **/

static void AD_InitBusInjected(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC2, ENABLE);
    RCC_APB2PeriphClockLPModeCmd(RCC_APB2Periph_ADC2, ENABLE);

    ADC_InitTypeDef ADC_InitStructure;
    ADC_StructInit(&ADC_InitStructure);
    ADC_InitStructure.ADC_Resolution = ADC_RESOLUTION;
    ADC_InitStructure.ADC_ScanConvMode = ENABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;
    ADC_Init(ADC2, &ADC_InitStructure);

    ADC_InjectedSequencerLengthConfig(ADC2, 2);                                     // 注入序列长度 = 2,即每次触发转换 2 个通道
    ADC_InjectedChannelConfig(ADC2, ADC_UBUS_CHANNEL, 1, ADC_SampleTime_84Cycles);  // 注入第1位:母线电压(通道10)
    ADC_InjectedChannelConfig(ADC2, ADC_UBUS_CHANNEL, 2, ADC_SampleTime_84Cycles);  // 注入第2位:母线电压(通道10)
    ADC_ExternalTrigInjectedConvConfig(ADC2, ADC_ExternalTrigInjecConv_T1_TRGO);    // 注入转换外部触发源选TIM1的TRGO(由PWM的CH4/OC4REF产生)
    ADC_ClearFlag(ADC2, ADC_FLAG_JEOC | ADC_FLAG_JSTRT | ADC_FLAG_OVR);
    ADC_ExternalTrigInjectedConvEdgeConfig(ADC2, ADC_ExternalTrigInjecConvEdge_Rising);
    ADC_Cmd(ADC2, ENABLE);
}

/**
  *  @brief		初始化ADC、DMA与采样中断
  *  @param		无
  *  @retval	无
  *  @memo		采样结果由ADC中断回调输出
  **/

void AD_Init(void)
{
    uint32_t GPIO_Rcc = 0;
    for (uint8_t i = 0; i < ADC_CHANNEL_COUNT; i++)
        GPIO_Rcc |= ADC_GPIO_List[i].GPIO_RCC;
    RCC_AHB1PeriphClockCmd(GPIO_Rcc, ENABLE);
    RCC_APB2PeriphClockCmd(ADC_USED_RCC, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    for (uint8_t i = 0; i < ADC_CHANNEL_COUNT; i++)
    {
        GPIO_InitStructure.GPIO_Pin = ADC_GPIO_List[i].GPIO_Pin;
        GPIO_Init(ADC_GPIO_List[i].GPIO_Port, &GPIO_InitStructure);
    }

    ADC_CommonInitTypeDef ADC_CommonInitStructure;
    ADC_CommonInitStructure.ADC_Mode = ADC_Mode_Independent;                        	// 独立模式
    ADC_CommonInitStructure.ADC_Prescaler = ADC_Prescaler_Div4;                     	// 4分频
    ADC_CommonInitStructure.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled;         	// 禁用多ADC模式的DMA访问,不影响ADC1独立模式的DMA请求
    ADC_CommonInitStructure.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;    	// 5个采样延迟
    ADC_CommonInit(&ADC_CommonInitStructure);

    ADC_InitTypeDef ADC_InitStructure;
    ADC_InitStructure.ADC_Resolution = ADC_RESOLUTION;                          	    // 12位分辨率
    ADC_InitStructure.ADC_ScanConvMode = ENABLE;                                    	// 启用扫描转换模式
    ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;                             	    // 启用连续转换模式
    ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;     	// 无外部触发转换
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_T1_CC1;           	// 选择TIM1_CC1作为外部触发源,触发边沿为None时不生效
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;                          	// 右对齐数据
    ADC_InitStructure.ADC_NbrOfConversion = ADC_CHANNEL_COUNT;                      	// 规则组转换通道数量
    AD_DMAInit();
    ADC_Init(ADC_USED, &ADC_InitStructure);

    ADC_RegularChannelConfig(ADC_USED, ADC_IU_CHANNEL, 1, ADC_SampleTime_56Cycles); 	// 配置I_U为规则组第1位,采样时间为56个周期
    ADC_RegularChannelConfig(ADC_USED, ADC_TEMP_CHANNEL, 2, ADC_SampleTime_84Cycles); 	// 配置Temp为规则组第2位,采样时间为84个周期
    ADC_RegularChannelConfig(ADC_USED, ADC_UBUS_CHANNEL, 3, ADC_SampleTime_84Cycles); 	// 配置Ubus为规则组第3位,采样时间为84个周期
    ADC_RegularChannelConfig(ADC_USED, ADC_IW_CHANNEL, 4, ADC_SampleTime_56Cycles); 	// 配置I_W为规则组第4位,采样时间为56个周期
    ADC_RegularChannelConfig(ADC_USED, ADC_POT_CHANNEL, 5, ADC_SampleTime_84Cycles); 	// 配置POT为规则组第5位,采样时间为84个周期

    ADC_InjectedSequencerLengthConfig(ADC_USED, 4);                                     // 注入序列长度 = 4,即每次触发转换 4 个通道
    ADC_InjectedChannelConfig(ADC_USED, ADC_IU_CHANNEL, 1, ADC_SampleTime_56Cycles);    // 注入第1位:U相电流(通道15)
    ADC_InjectedChannelConfig(ADC_USED, ADC_IW_CHANNEL, 2, ADC_SampleTime_56Cycles);    // 注入第2位:W相电流(通道9)
    ADC_InjectedChannelConfig(ADC_USED, ADC_IU_CHANNEL, 3, ADC_SampleTime_56Cycles);    // 注入第3位:U相电流(通道15)
    ADC_InjectedChannelConfig(ADC_USED, ADC_IW_CHANNEL, 4, ADC_SampleTime_56Cycles);    // 注入第4位:W相电流(通道9)
    ADC_ExternalTrigInjectedConvConfig(ADC_USED, ADC_ExternalTrigInjecConv_T1_TRGO);    // 注入转换外部触发源选TIM1的TRGO(由PWM的CH4/OC4REF产生)

    ADC_ClearITPendingBit(ADC_USED, ADC_IT_JEOC);                                       // 清JEOC挂起标志,避免使能前误触发
    NVIC_ClearPendingIRQ(ADC_IRQn);                                                     // 清NVIC挂起
    NVIC_SetPriority(ADC_IRQn, 0);                                                      // 设为最高优先级(相电流采样时刻决定换相精度)
    ADC_ITConfig(ADC_USED, ADC_IT_JEOC, ENABLE);                                        // 使能注入转换完成中断
    NVIC_EnableIRQ(ADC_IRQn);                                                           // 打开NVIC中的ADC中断
    ADC_ExternalTrigInjectedConvEdgeConfig(ADC_USED, ADC_ExternalTrigInjecConvEdge_Rising);  // 注入触发用上升沿

    ADC_DMACmd(ADC_USED, ENABLE);
    ADC_DMARequestAfterLastTransferCmd(ADC_USED, ENABLE);
    ADC_Cmd(ADC_USED, ENABLE);
    AD_InitBusInjected();
    Delay_us(10);
    ADC_SoftwareStartConv(ADC_USED);
}

/**
  *  @brief		获取规则组通道ADC值
  *  @param		channel: ADC通道编号
  *  @retval	对应通道ADC值,越界返回-1
  *  @memo		无
  **/

int16_t AD_GetValue(ADC_CHANNEL_ID channel)
{
    if ((uint32_t)channel >= (uint32_t)ADC_CHANNEL_COUNT)
        return -1;

    return (uint16_t)AD_Value[channel];
}

/**
  *  @brief		获取最近一次注入采样快照
  *  @param		无
  *  @retval	ADC采样快照
  *  @memo		关中断拷贝,可在主循环调用
  **/

ADC_CURRENT_SAMPLE AD_GetCurrentSample(void)
{
    const uint32_t primask = __get_PRIMASK();                                           // 保存当前PRIMASK中断屏蔽状态

    __disable_irq();                                                                    // 关中断,保证下面的结构体拷贝不被ISR打断
    const ADC_CURRENT_SAMPLE sample = AD_CurrentSample;                                 // 整体拷贝一份一致的采样快照
    __set_PRIMASK(primask);                                                             // 恢复调用前的中断状态

    return sample;
}

/**
  *  @brief		设置ADC采样完成回调
  *  @param		callback: 回调函数指针
  *  @retval	无
  *  @memo		在ADC中断中调用回调
  **/

void AD_SetCurrentCallback(ADC_CURRENT_CALLBACK callback)
{
    __DMB();
    current_callback = callback;
}

/**
  *  @brief		ADC注入转换完成中断
  *  @param		无
  *  @retval	无
  *  @memo		由TIM1_TRGO触发,优先级最高
  **/

void ADC_IRQHandler(void)
{
    if (ADC_GetITStatus(ADC_USED, ADC_IT_JEOC) == RESET)
        return;

    ADC_ClearITPendingBit(ADC_USED, ADC_IT_JEOC);                                       // 清JEOC挂起标志,避免中断反复触发
    ADC_CURRENT_SAMPLE sample;
    sample.u1 = (uint16_t)ADC_USED -> JDR1;
    sample.w1 = (uint16_t)ADC_USED -> JDR2;
    sample.u2 = (uint16_t)ADC_USED -> JDR3;
    sample.w2 = (uint16_t)ADC_USED -> JDR4;

    // ADC2 需 192 个 ADC 时钟，ADC1 需 272 个。先取标志，再读 JDR。
    const uint32_t bus_sr = ADC2->SR;
    sample.vbus1 = (uint16_t)ADC2->JDR1;
    sample.vbus2 = (uint16_t)ADC2->JDR2;
    ADC_ClearFlag(ADC2, ADC_FLAG_JEOC | ADC_FLAG_JSTRT | ADC_FLAG_OVR);
    sample.vbus_ready = (bus_sr & (ADC_SR_JEOC | ADC_SR_OVR)) == ADC_SR_JEOC &&
                        (ADC2->SR & ADC_SR_JEOC) == 0U;

    sample.raw_u = (uint16_t)((sample.u1 + sample.u2 + 1U) / 2U);                       // 读取注入通道1:U相电流原始值
    sample.raw_w = (uint16_t)((sample.w1 + sample.w2 + 1U) / 2U);                       // 读取注入通道2:W相电流原始值
    sample.sequence = AD_CurrentSample.sequence + 1U;                                   // 采样序号自增,用于检测新样本
    AD_CurrentSample = sample;

    const ADC_CURRENT_CALLBACK callback = current_callback;
    if (callback != 0)
    {
        callback(&sample);
    }
}
