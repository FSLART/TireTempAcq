#ifndef RN4871_H
#define RN4871_H

#include <stdint.h>

#ifndef RN4871_NAME
#define RN4871_NAME "Tire01"
#endif

void RN4871_Init(void);
void RN4871_Tick(void);
void RN4871_Publish(uint32_t sequence, float ambient, float object, const float *pixels);

#endif
