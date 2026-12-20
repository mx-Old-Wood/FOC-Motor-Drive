#ifndef __FILTERING_H_
#define __FILTERING_H_

#include <stdint.h>

#define MOVING_AVERAGE_SIZE         (20)                // 滑动均值滤波窗口大小

typedef struct 
{
    float Buffer[MOVING_AVERAGE_SIZE];		            //数据缓冲区
    uint8_t Index;							            //数组索引
    float Sum;							                //缓冲区数据之和
} MovingAverageFilter;						            //滑动均值滤波结构体

void MovingAverage_Init(MovingAverageFilter* filter, float initial_value);
float MovingAverage_Update(MovingAverageFilter* filter, float new_value);
float LowPass_Update(float previous, float new_value, float alpha);

#endif
