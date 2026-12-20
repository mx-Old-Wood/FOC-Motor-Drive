#include "Filtering.h"

/**
  *  @brief		初始化滑动均值滤波器
  *  @param		filter: 滤波器指针, initial_value: 初始值
  *  @retval	无
  *  @memo		初始值填满整个缓冲区
  **/

void MovingAverage_Init(MovingAverageFilter* filter, float initial_value)
{
	filter -> Index = 0;
	filter -> Sum = initial_value * MOVING_AVERAGE_SIZE;
	
    for(uint8_t i = 0; i < MOVING_AVERAGE_SIZE; i++)
        filter -> Buffer[i] = initial_value;
}

/**
  *  @brief		更新滑动均值滤波
  *  @param		filter: 滤波器指针, new_value: 新采样值
  *  @retval	滤波后的均值
  *  @memo		内部使用环形缓冲
  **/

float MovingAverage_Update(MovingAverageFilter* filter, float new_value)
{
	filter -> Sum = filter -> Sum - filter -> Buffer[filter -> Index] + new_value;
	//减去先前值(最早数据),增加新值(当前更新的数据)
	filter -> Buffer[filter -> Index] = new_value;
	filter -> Index = (filter -> Index + 1) % MOVING_AVERAGE_SIZE;
	//更新缓冲区
	return (float)(filter -> Sum / MOVING_AVERAGE_SIZE);		//返回滤波值
}

/**
  *  @brief		一阶低通滤波更新
  *  @param		previous: 上次滤波值, new_value: 新采样值, alpha: 新值权重
  *  @retval	滤波后的值
  *  @memo		alpha为1时直接返回新值
  **/

float LowPass_Update(float previous, float new_value, float alpha)
{
	if (alpha == 1.0f)
		return new_value;
	return alpha * new_value + (1.0f - alpha) * previous;
}
