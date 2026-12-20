#include "stm32f4xx.h"                  // Device header
#include "Key.h"

static KEYS Key[KEY_COUNT];                             //按键结构体数组
typedef struct
{
    uint32_t GPIO_RCC;
    GPIO_TypeDef *GPIO_Port;
    uint32_t GPIO_Pin;
} Key_GPIO;

static const Key_GPIO Key_GPIO_List[KEY_COUNT] = 
{
    [KEY1] = {RCC_AHB1Periph_GPIOB, GPIOB, GPIO_Pin_12},
    [KEY2] = {RCC_AHB1Periph_GPIOB, GPIOB, GPIO_Pin_13},
    [KEY3] = {RCC_AHB1Periph_GPIOB, GPIOB, GPIO_Pin_14},
    [KEY_POWER] = {RCC_AHB1Periph_GPIOB, GPIOB, GPIO_Pin_11},
};

/**
  *  @brief		初始化按键GPIO与扫描定时器
  *  @param		无
  *  @retval	无
  *  @memo		使用TIM2提供扫描时基
  **/

void Key_Init(void)
{
    uint32_t GPIO_Rcc = 0;
    for (uint8_t i = 0; i < KEY_COUNT; i++)
        GPIO_Rcc |= Key_GPIO_List[i].GPIO_RCC;
    RCC_AHB1PeriphClockCmd(GPIO_Rcc, ENABLE);
    RCC_APB1PeriphClockCmd(KEY_TIM_RCC, ENABLE);
    
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;

    for (uint8_t i = 0; i < KEY_COUNT; i++)
    {
        GPIO_InitStructure.GPIO_Pin = Key_GPIO_List[i].GPIO_Pin;
        GPIO_Init(Key_GPIO_List[i].GPIO_Port, &GPIO_InitStructure);
    }

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;                  //定义Timer2对应结构体
    TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);                 //用默认值填充时基结构体
    TIM_TimeBaseInitStructure.TIM_Period = KEY_TIM_PERIOD - 1;          //ARR重装器的重装值(自动重装载寄存器),即定时器计数的周期(定时器重装值)计数到多少定时器重装,取值为0~65535
    TIM_TimeBaseInitStructure.TIM_Prescaler = KEY_TIM_PRESCALER - 1;    //PSC预分频器的值,即将晶振频率分减(输入频率=晶振频率/PSC的值),取值为0~65535
    TIM_TimeBaseInit(KEY_TIM, &TIM_TimeBaseInitStructure);              //初始化Timer2

	TIM_ClearFlag(KEY_TIM, TIM_FLAG_Update);                            //清除更新中断标志位,避免刚初始化完成就进入中断的问题
	TIM_ITConfig(KEY_TIM, TIM_IT_Update, ENABLE);                       //启动更新中断到NVIC通路(打开定时器中断)

	NVIC_InitTypeDef NVIC_InitStructure;                                //定义NVIC结构体
	NVIC_InitStructure.NVIC_IRQChannel = KEY_TIM_IRQn;                  //启用中断通道2
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;                     //指定中断通道是使能还是失能
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;           //指定抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;                  //指定响应优先级
	NVIC_Init(&NVIC_InitStructure);                                     //初始化NIVC

    Key_Clear();
    TIM_Cmd(KEY_TIM, ENABLE);
}

/**
  *  @brief		读取按键当前状态
  *  @param		KeyIdx: 按键编号
  *  @retval	KEY_PRESSED或KEY_RELEASE,越界返回0
  *  @memo		无
  **/

uint8_t Key_GetState(uint8_t KeyIdx)
{
    if (KeyIdx >= KEY_COUNT)
        return 0;
    if (GPIO_ReadInputDataBit(Key_GPIO_List[KeyIdx].GPIO_Port, Key_GPIO_List[KeyIdx].GPIO_Pin) == 0)
        return KEY_PRESSED;

    return KEY_RELEASE;
}

/**
  *  @brief		检查并清除按键事件标志
  *  @param		KeyIdx: 按键编号, Flag: 事件标志
  *  @retval	1=事件发生, 0=未发生
  *  @memo		KEY_HOLD标志不清除
  **/

uint8_t Key_Check(uint8_t KeyIdx, uint8_t Flag)
{
    uint8_t result = 0;

    if (KeyIdx >= KEY_COUNT)
        return 0;

    if (Key[KeyIdx].KeyFlag & Flag)
    {
        result = 1;
        if (Flag != KEY_HOLD)
            Key[KeyIdx].KeyFlag &= (uint8_t)~Flag;
    }
    return result;
}

/**
  *  @brief		原子读取并清除全部按键事件
  *  @param		KeyIdx: 按键编号
  *  @retval	本次事件标志位掩码
  *  @memo		避免逐位查询漏事件
  **/

uint8_t Key_TakeEvent(uint8_t KeyIdx)
{
    if (KeyIdx >= KEY_COUNT)
        return 0U;

    const uint8_t flags = Key[KeyIdx].KeyFlag & (KEY_SINGLE | KEY_DOUBLE | KEY_LONG | KEY_REPEAT);
    if (flags != 0U)
        Key[KeyIdx].KeyFlag &= (uint8_t)~flags;

    return flags;
}

/**
  *  @brief		清除所有按键事件标志
  *  @param		无
  *  @retval	无
  *  @memo		不清除按键状态机
  **/

void Key_Clear(void)
{
    for (uint8_t i = 0; i < KEY_COUNT; i++)
    {
        Key[i].KeyFlag &= ~0xFF;
    }
}

/**
  *  @brief		按键扫描与消抖状态机
  *  @param		无
  *  @retval	无
  *  @memo		由TIM2更新中断调用
  **/

void Key_Tick(void)
{
    uint8_t i;
    static uint8_t Count;

    for (i = 0; i < KEY_COUNT; i++)
    {
        if(Key[i].KeyTime)
            Key[i].KeyTime--;
    }

    Count++;
    if (Count >= KEY_SCAN_TIME)
    {
        Count = 0;
        for (i = 0; i < KEY_COUNT; i++)
        {
            Key[i].CurrState = Key_GetState(i);
            switch (Key[i].KeyState)
            {
                case 0:
                    if (Key[i].CurrState == KEY_PRESSED)
                    {
                        Key[i].KeyTime = KEY_TIME_LONG;
                        Key[i].KeyFlag |= KEY_HOLD;
                        Key[i].KeyFlag |= KEY_DOWN;
                        Key[i].KeyState = 1;
                    }
                    else
                        Key[i].KeyFlag &= ~KEY_HOLD;
                    break;
                case 1:
                    if (Key[i].CurrState == KEY_RELEASE)
                    {
                        Key[i].KeyTime = KEY_TIME_DOUBLE;
                        Key[i].KeyFlag &= ~KEY_HOLD;
                        Key[i].KeyFlag |= KEY_UP;
                        Key[i].KeyState = 2;
                    }
                    else if (Key[i].KeyTime == 0)
                    {
                        Key[i].KeyTime = KEY_TIME_REPEAT;
                        Key[i].KeyFlag |= KEY_LONG;
                        Key[i].KeyState = 4;
                    }
                    break;
                case 2:
                    if (Key[i].CurrState == KEY_PRESSED)
                    {
                        Key[i].KeyFlag |= KEY_HOLD;
                        Key[i].KeyFlag |= KEY_DOWN;
                        Key[i].KeyFlag |= KEY_DOUBLE;
                        Key[i].KeyState = 3;
                    }
                    else if (Key[i].KeyTime == 0)
                    {
                        Key[i].KeyFlag &= ~KEY_HOLD;
                        Key[i].KeyFlag |= KEY_SINGLE;
                        Key[i].KeyState = 0;
                    }
                    break;
                case 3:
                    if (Key[i].CurrState == KEY_RELEASE)
                    {
                        Key[i].KeyFlag &= ~KEY_HOLD;
                        Key[i].KeyFlag |= KEY_UP;
                        Key[i].KeyState = 0;
                    }
                    break;
                case 4:
                    if (Key[i].CurrState == KEY_RELEASE)
                    {
                        Key[i].KeyFlag &= ~KEY_HOLD;
                        Key[i].KeyFlag |= KEY_UP;
                        Key[i].KeyState = 0;
                        Key[i].Acc = 0;
                    }
                    else if (Key[i].KeyTime == 0)
                    {
                        Key[i].KeyTime = KEY_TIME_REPEAT - Key[i].Acc * KEY_SCAN_TIME;
                        Key[i].KeyFlag |= KEY_REPEAT;
                        Key[i].Acc++;
                        Key[i].Acc %= 4;
                    }
                    break;
                default:
                    break;
            }        
        }

    }
}

/**
  *  @brief		TIM2按键扫描中断入口
  *  @param		无
  *  @retval	无
  *  @memo		清除更新标志后执行扫描
  **/

void KEY_ISR(void)
{
    if (TIM_GetITStatus(KEY_TIM, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(KEY_TIM, TIM_IT_Update);
        Key_Tick();
    }
}
