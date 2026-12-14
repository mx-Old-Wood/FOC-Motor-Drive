#ifndef __MOTORAPP_H__
#define __MOTORAPP_H__

#include "FocControl.h"
#include "Delay.h"
#include "ADC.h"
#include "LED.h"
#include "PWM.h"

typedef struct 
{
    uint16_t count;
    float vbus;
    float iu;
    float iw
    float i_peak;
};


#endif
