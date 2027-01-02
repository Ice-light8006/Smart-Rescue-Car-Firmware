#include "protocol.h"
#include <stdint.h>
#include <stdio.h>

Cube_Pos ParseCubePos(const char* str)
{
    int x,y;
    char end;
    if(sscanf(str,"$A,%d,%d%c",&x,&y,&end)!=3 || end!='#')
    {
        return (Cube_Pos){-1,-1};
    }
    return (Cube_Pos){x,y};
}
