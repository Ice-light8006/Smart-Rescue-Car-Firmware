#include "mission.h"
#include "App_Usart.h"
#include "chassis.h"

static uint8_t state = SEARCH;
static Cube_Pos cube;

static void Search_Update()
{
    cube = Usart_GetCube();
    if(cube.x>0 && cube.y>0)
    {
        state = APPROACH;
        return;
    }
    Chassis_Stop();
    Chassis_Rotate(90);
    Chassis_Rotate
}

void Mission_Init(void)
{
    cube = (Cube_Pos){-1,-1};
}

void Mission_Update(void)
{
    switch (state)
    {
        case SEARCH:
            Search_Update();
            break;

        case ALIGN:
            Align_Update();
            break;

        case APPROACH:
            Approach_Update();
            break;

        case CHECK:
            Check_Update();
            break;

        case TRANSPORT:
            Transport_Update();
            break;

        case RELEASE:
            Release_Update();
            break;
    }
}
