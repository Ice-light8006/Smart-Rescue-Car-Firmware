#ifndef PROTOCOL_H
#define PROTOCOL_H

typedef struct 
{
    int x;
    int y;
}Cube_Pos;

Cube_Pos ParseCubePos(const char* str); 

#endif
