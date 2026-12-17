#include "Filtering.h"

void MovingAverage_Init(MovingAverageFilter* filter, float initial_value)
{
	filter -> Index = 0;
	filter -> Sum = initial_value * MOVING_AVERAGE_SIZE;
	
    for(uint8_t i = 0; i < MOVING_AVERAGE_SIZE; i++)
        filter -> Buffer[i] = initial_value;
}

float MovingAverage_Update(MovingAverageFilter* filter, float new_value)
{
	filter -> Sum = filter -> Sum - filter -> Buffer[filter -> Index] + new_value;
	//减去先前值(最早数据),增加新值(当前更新的数据)
	filter -> Buffer[filter -> Index] = new_value;
	filter -> Index = (filter -> Index + 1) % MOVING_AVERAGE_SIZE;
	//更新缓冲区
	return (float)(filter -> Sum / MOVING_AVERAGE_SIZE);		//返回滤波值
}

float LowPass_Update(float previous, float new_value, float alpha)
{
	if (alpha == 1.0f)
		return new_value;
	return alpha * new_value + (1.0f - alpha) * previous;
}
