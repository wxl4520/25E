#ifndef __Grayscale_H__
#define __Grayscale_H__

#include "mytask.h"

#define RANDOM_BLACK   H[1] == 0||H[2] == 0||H[3] == 0||H[4] == 0||H[5]== 0||H[6]==0
#define ALLWHITE	   H[1] == 1&&H[2] == 1&&H[3] == 1&&H[4] == 1&&H[5]== 1&&H[6]==1
#define ALLBLACK       H[1] == 0&&H[2] == 0&&H[3] == 0&&H[4] == 0&&H[5]== 0&&H[6]==0

/* 外部声明 */
extern volatile uint8_t H[8];
/* 模块函数 */

void GrayState(void);
void Gray_forward(void);
void Gray_forwardslow(void);
// void Gray_forwardFast(void);
// void Gray_forwardslow(void);
uint8_t HD_Getnumber(void);

#endif
