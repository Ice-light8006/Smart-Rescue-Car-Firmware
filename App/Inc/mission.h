#ifndef MISSION_H
#define MISSION_H

#include <stdint.h>

typedef enum
{
    SEARCH,    // 寻找物块
    ALIGN,     // 对准物块
    APPROACH,  // 靠近物块
    CHECK,     // 检查是否混入杂物
    TRANSPORT, // 将物块推向本队安全区
    RELEASE    // 释放物块
}MissionState_t;

void Mission_Update(void);

#endif
