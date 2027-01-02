#ifndef CUBE_GOAL_H
#define CUBE_GOAL_H

#include <math.h>
#include <stddef.h>
#include "gimbal.h"
#include "location.h"
#include "protocol.h"
#include "servo.h"
#include "utils.h"

/* 估算初值，需用实际输出画面标定。暂按 GC2093 对角 70°、等比例无裁剪。
 * fx = fy = hypot(800,480) / (2*tan(35°))，单位为像素。 */
#define CUBE_FX_PX          666.2f
#define CUBE_FY_PX          666.2f
#define CUBE_CX_PX          (0.5f * IMAGE_WIDTH)
#define CUBE_CY_PX          (0.5f * IMAGE_HEIGHT)

/* 水平时光心位置，单位 mm。实车 K230 与装配中的相机不同，以下三项待测。
 * 假设 85 x 56 板沿用旧相机横向中线和主体下沿，CSI2 朝上、镜头朝前。
 * 右偏 = 102.017 - 96.751；前伸暂按旧前面再向前 8 mm，即 6.45 + 8。
 * 高于转轴 = 14.45 + 56 - 4.5，图中镜头距板顶约 4.5 mm，未标注。 */
#define CUBE_CAMERA_RIGHT_MM     5.27f
#define CUBE_LENS_FORWARD_MM    14.45f
#define CUBE_LENS_UP_MM         65.95f
#define CUBE_PITCH_SCALE         1.0f  /* 实际俯角变化量 / 指令角变化量 */

/* 双测距整车 CAD，车心取三轮轴线交点，底盘下表面离地约 51 mm。
 * 转轴前移 132.550 - 97.385，高度 91.973 + 51。
 * 闭合模型中，距前挡板和两爪内缘均为 37.71 mm 的点位于
 * 底盘 Z = 220.925，故相对车心前移 220.925 - 97.385 = 123.54。 */
#define CUBE_PIVOT_FORWARD_MM   35.165f
#define CUBE_PIVOT_HEIGHT_MM   143.0f
#define CUBE_GOAL_FORWARD_MM   123.54f

/* 输入为完整的 40 mm 绿方块检测框中心，像素向右、向下为正。
 * 在平地停车、云台停稳后用新帧调用。PWM 是指令角，不能反映舵机滞后。
 * 成功写入车心的全局目标位姿，车头对准方块。失败时保持 *goal 不变。
 * 只计算几何终点，未检查整车外廓、路径或障碍。 */
static inline BaseType_t Cube_GetGoal(Cube_Pos pixel, Odometry_t *goal)
{
    if (goal == NULL || pixel.x < 0 || pixel.x >= IMAGE_WIDTH ||
        pixel.y < 0 || pixel.y >= IMAGE_HEIGHT || htim1.Instance == NULL)
        return pdFALSE;

    const Odometry_t car = Location_Get();
    const float pulse = (float)__HAL_TIM_GET_COMPARE(&htim1, K230_SERVO);
    if (pulse < 500.0f || pulse > 2500.0f || !isfinite(car.yaw))
        return pdFALSE;

    /* 反解 servo.h 的 DegToPulse。向下俯视为正，水平指令为 -46°。 */
    const float servo = (pulse - (float)SERVO_RESET_PULSE) / 10.0f;
    const float pitch = (servo - GIMBAL_ANGLE_LEVEL) * CUBE_PITCH_SCALE * DEG_TO_RAD;
    const float s = sinf(pitch), c = cosf(pitch);
    const float cameraY = CUBE_PIVOT_FORWARD_MM + CUBE_LENS_FORWARD_MM * c
                        + CUBE_LENS_UP_MM * s;
    const float cameraH = CUBE_PIVOT_HEIGHT_MM + CUBE_LENS_UP_MM * c
                        - CUBE_LENS_FORWARD_MM * s;
    const float half = 20.0f;
    const float drop = cameraH - half;
    const float u = (pixel.x - CUBE_CX_PX) / CUBE_FX_PX;
    const float v = (pixel.y - CUBE_CY_PX) / CUBE_FY_PX;
    float rayU = u, rayV = v;
    float right = 0.0f, forward = 0.0f;

    /* 先与离地 20 mm 的平面求交。再投影八个顶点，用预测框与实测框
     * 的中心差修正射线。单个中心点无法给出方块朝向，暂按边平行车轴。 */
    for (int i = 0; i < 5; ++i)
    {
        const float down = s + rayV * c;
        if (down <= 0.001f || drop <= half)
            return pdFALSE;
        const float depth = drop / down;
        right = depth * rayU;
        forward = depth * (c - rayV * s);

        float left = INFINITY, top = INFINITY, bottom = -INFINITY, farRight = -INFINITY;
        for (int j = 0; j < 4; ++j)
        {
            const float y = forward + ((j & 1) ? half : -half);
            const float h = drop + ((j & 2) ? half : -half);
            const float z = y * c + h * s;
            if (z <= 0.0f)
                return pdFALSE;
            const float l = (right - half) / z, r = (right + half) / z;
            const float row = (h * c - y * s) / z;
            if (l < left) left = l;
            if (r > farRight) farRight = r;
            if (row < top) top = row;
            if (row > bottom) bottom = row;
        }
        const float du = u - 0.5f * (left + farRight);
        const float dv = v - 0.5f * (top + bottom);
        if (fabsf(du * CUBE_FX_PX) < 0.1f && fabsf(dv * CUBE_FY_PX) < 0.1f)
        {
            /* 预测框超出画面时，截断框中心不能用于该模型。 */
            if (left * CUBE_FX_PX + CUBE_CX_PX < 0.0f ||
                farRight * CUBE_FX_PX + CUBE_CX_PX >= IMAGE_WIDTH ||
                top * CUBE_FY_PX + CUBE_CY_PX < 0.0f ||
                bottom * CUBE_FY_PX + CUBE_CY_PX >= IMAGE_HEIGHT)
                return pdFALSE;
            break;
        }
        if (i == 4)
            return pdFALSE;
        rayU += du;
        rayV += dv;
    }

    /* 车体右、前 -> 场地 X、Y。先得到物体相对车心的全局位移。 */
    right += CUBE_CAMERA_RIGHT_MM;
    forward += cameraY;
    if (forward <= 0.0f)
        return pdFALSE;
    const float yaw = car.yaw * DEG_TO_RAD;
    const float cy = cosf(yaw), sy = sinf(yaw);
    const float dx = right * cy - forward * sy;
    const float dy = right * sy + forward * cy;
    const float distance = sqrtf(dx * dx + dy * dy);
    const float objectX = car.x + dx, objectY = car.y + dy;

    /* 从物体沿最终车头方向退回夹爪偏置，得到车心停车点。 */
    Odometry_t result;
    result.x = objectX - CUBE_GOAL_FORWARD_MM * dx / distance;
    result.y = objectY - CUBE_GOAL_FORWARD_MM * dy / distance;
    result.yaw = atan2f(-dx, dy) / DEG_TO_RAD;
    if (result.yaw >= 180.0f) result.yaw -= 360.0f;
    if (!(objectX >= 0.0f && objectX <= 3000.0f && objectY >= 0.0f && objectY <= 3000.0f &&
          result.x >= 0.0f && result.x <= 3000.0f && result.y >= 0.0f && result.y <= 3000.0f))
        return pdFALSE;
    *goal = result;
    return pdTRUE;
}

#endif
