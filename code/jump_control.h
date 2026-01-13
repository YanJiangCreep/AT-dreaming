#ifndef JUMP_CONTROL_H_
#define JUMP_CONTROL_H_
#include "zf_common_typedef.h"

typedef void (*HandlerFunc)(int value);
typedef struct {
    int16_t min, max;
    HandlerFunc handler;
} jump_control_struct;

void dynamic_jump_control(void);

#endif
