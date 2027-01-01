#ifndef __USER_LIB_H__
#define __USER_LIB_H__

#include <stdio.h>

#define val_limit(val, min, max)\
if(val<=min)\
{\
	val = min;\
}\
else if(val>=max)\
{\
	val = max;\
}\

//死区设置 小于一定范围的值置零
#define deadline_limit(input, output, dealine)           \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (output);                         \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }                                  

		
#endif
    
