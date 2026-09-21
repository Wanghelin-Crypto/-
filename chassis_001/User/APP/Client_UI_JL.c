/**
 * @file Client_UI_JL.c
 * @brief 上层 UI 绘制任务 — 复现 Client_UI.c, 使用 JLUI API
 * @attention
 *   绘制的 UI 元素:
 *     - "Spin" / "Booster" 文字标签 (静态)
 *     - Spin / Booster 状态圆 (Green=激活, Yellow=待命)
 *     - 超级电容电量条 + 四边边框
 *     - 底盘相对角度弧 (60°, 圆心 960×540, 半径 300)
 *     - Booster 速度差字符串
 * @hardware H-V1 H-V2
 * @version 1.0
 * @date 2026-05-25
 * @author LNPU TCN
 * @copyright Copyright (c) LNPU TCN
 */
#include "Client_UI_JL.h"

#include "math.h"
#include "string.h"
#include <stdio.h>
#include "Referee.h"
#include "SuperCap_task.h"
#include "chassisR_task.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "VMC_calc.h"


/* ================================================================
 *  Layout (same as Client_UI.c)
 * ================================================================ */

#define LEFT_TEXT_X       60
#define CIRCLE_X_OFFSET   150
#define CIRCLE_Y_OFFSET   8
#define CIRCLE_RADIUS     16

#define SUCAP_BAR_X1      710
#define SUCAP_BAR_Y       40

#define ARC_CENTER_X      960
#define ARC_CENTER_Y      540
#define ARC_RADIUS        300
#define ARC_LENGTH        60

#define SPEED_STR_X       900
#define SPEED_STR_Y       400

#define Leg_K             400

#define PI 3.14159265358979323846f

/* ================================================================
 *  Triangle indicator struct & API
 * ================================================================ */

typedef struct {
    JLUI_Handle hUpper, hLower, hDot;
    int cx, cy;
} JLUI_Triangle_t;

/* 初始化: 创建线条和圆环句柄 */
static void JLUI_Triangle_Init(JLUI_Triangle_t *tri,
                                int cx, int cy,
                                uint8_t lineColor, uint8_t dotColor,
                                uint8_t lineWidth, uint8_t dotRadius)
{
    tri->cx = cx;
    tri->cy = cy;

    tri->hUpper = JLUI_CreateLine(lineWidth, lineColor, 0, cx, cy, cx, cy);
    tri->hLower = JLUI_CreateLine(lineWidth, lineColor, 0, cx, cy, cx, cy);
    tri->hDot   = JLUI_CreateCircle(lineWidth, dotColor, 0, cx, cy, dotRadius);
}

/*
 *  绘制三角形指示器 (参数全部动态传入)
 *
 *      旋转中心 (tri->cx, tri->cy)
 *         /|
 * upperLen/ | baseLen (虚拟边, 不绘制, 竖直向下时 angleDeg=0)
 *       /   |
 *      *----+  ← 圆环 hDot 跟随此点
 *       lowerLen
 *
 *  tri       : 三角形实例 (Init 时创建, 存句柄和中心坐标)
 *  baseLen   : 虚拟基准边长度 (不绘制)
 *  upperLen  : 左上边长度
 *  lowerLen  : 左下边长度
 *  angleDeg  : 旋转角度 (度, 0=基准边竖直向下, 逆时针为正)
 */
static void JLUI_Triangle_Draw(JLUI_Triangle_t *tri,
                                float baseLen, float upperLen, float lowerLen,
                                float angleDeg)
{
    float theta = angleDeg * PI / 180.0f;
    float cos_t = cosf(theta);
    float sin_t = sinf(theta);
    int   cx    = tri->cx;
    int   cy    = tri->cy;

    float h = (baseLen * baseLen + upperLen * upperLen - lowerLen * lowerLen)
            / (2.0f * baseLen);
    float w2 = upperLen * upperLen - h * h;
    float w  = (w2 > 0.0f) ? sqrtf(w2) : 0.0f;

    float Bx = -baseLen * sin_t;
    float By = baseLen * cos_t;

    float Lx = -w * cos_t - h * sin_t;
    float Ly = -w * sin_t + h * cos_t;

    JLUI_MoveTo(tri->hUpper, cx, cy);
    JLUI_MoveP2To(tri->hUpper, cx + (int)(Lx + 0.5f), cy + (int)(Ly + 0.5f));

    JLUI_MoveTo(tri->hLower, cx + (int)(Lx + 0.5f), cy + (int)(Ly + 0.5f));
    JLUI_MoveP2To(tri->hLower, cx + (int)(Bx + 0.5f), cy + (int)(By + 0.5f));

    JLUI_MoveTo(tri->hDot, cx + (int)(Bx + 0.5f), cy + (int)(By + 0.5f));
}

/* ================================================================
 *  External data
 * ================================================================ */

extern SuperCapDataTypeDef SuperCap_Data;
extern Host_Ctrl_t          host_ctrl;
extern chassis_t            chassis_move;
extern Gimbal_t             gimbal_ctrl;
extern vmc_leg_t            right;
extern vmc_leg_t            left;

/* ================================================================
 *  JLUI_UI_Task
 * ================================================================ */

void JLUI_UI_Task(void)
{
    /* ---- text labels (dynamic, like speed string) ---- */
    char spinLabel[]  = "Spin";
    char boostLabel[] = "Booster";
    JLUI_Handle hSpinLabel = JLUI_CreateString(2, JLUI_Color_Orange, 0,
                                               LEFT_TEXT_X, 820, 16, spinLabel);
    JLUI_Handle hBoostLabel = JLUI_CreateString(2, JLUI_Color_Orange, 0,
                                                LEFT_TEXT_X, 760, 16, boostLabel);

    /* ---- status circles ---- */
    JLUI_Handle hSpinCircle = JLUI_CreateCircle(6, JLUI_Color_Yellow, 0,
                                                LEFT_TEXT_X + CIRCLE_X_OFFSET,
                                                820 - CIRCLE_Y_OFFSET,
                                                CIRCLE_RADIUS);
    JLUI_Handle hBoostCircle = JLUI_CreateCircle(6, JLUI_Color_Yellow, 0,
                                                 LEFT_TEXT_X + CIRCLE_X_OFFSET,
                                                 760 - CIRCLE_Y_OFFSET,
                                                 CIRCLE_RADIUS);

    /* ---- supercap bar border (static) ---- */
    JLUI_CreateLine(4, JLUI_Color_Team, 0, 710, 50, 1210, 50);
    JLUI_CreateLine(4, JLUI_Color_Team, 0, 710, 30, 1210, 30);
    JLUI_CreateLine(4, JLUI_Color_Team, 0, 710, 50,  710, 30);
    JLUI_CreateLine(4, JLUI_Color_Team, 0, 1210, 50, 1210, 30);

    /* ---- supercap energy bar ---- */
    JLUI_Handle hSucapBar = JLUI_CreateLine(15, JLUI_Color_Green, 0,
                                            SUCAP_BAR_X1, SUCAP_BAR_Y,
                                            SUCAP_BAR_X1, SUCAP_BAR_Y);

    /* ---- relative angle arc ---- */
    JLUI_Handle hRelAngle = JLUI_CreateArc(7, JLUI_Color_Team, 0,
                                           ARC_CENTER_X, ARC_CENTER_Y,
                                           ARC_RADIUS, ARC_RADIUS,
                                           0, ARC_LENGTH);

    /* ---- center dot (solid-looking via thick small circle) ---- */
    JLUI_CreateCircle(5, JLUI_Color_Green, 0, 962, 500, 2);

    /* ---- triangle indicators ---- */
    JLUI_Triangle_t tri1, tri2;
    JLUI_Triangle_Init(&tri1, 1500, 700,
                       JLUI_Color_Cyan, JLUI_Color_Yellow, 3, 6);
    JLUI_Triangle_Init(&tri2, 1700, 700,
                       JLUI_Color_Cyan, JLUI_Color_Yellow, 3, 6);

    /* ---- booster speed string ---- */
    char speedStr[20];
    sprintf(speedStr, "%d", 0);
    JLUI_Handle hSpeedStr = JLUI_CreateString(2, JLUI_Color_Team, 0,
                                              LEFT_TEXT_X, 700,
                                              16, speedStr);

    /* ================================================================
     *  Main loop (50Hz)
     * ================================================================ */

    uint32_t loopTick = 0;

    while (1) {

        /* -- Spin circle (every 0.5s) -- */
        if (loopTick % 25 == 0) {
            if (chassis_move.spin_flag == 1)
                JLUI_SetColor(hSpinCircle, JLUI_Color_Green);
            else
                JLUI_SetColor(hSpinCircle, JLUI_Color_Yellow);
        }

        /* -- Booster circle (every 0.5s) -- */
        if (loopTick % 25 == 0) {
            if (gimbal_ctrl.booster_state == 1)
                JLUI_SetColor(hBoostCircle, JLUI_Color_Green);
            else
                JLUI_SetColor(hBoostCircle, JLUI_Color_Yellow);
        }

        /*
         *  Dynamic elements — staggered across 3 ticks to stay under
         *  the backend's 7-object-per-tick limit.
         *  0: supercap bar + arc    (~16.7Hz, 2-3 dirty)
         *  1: left leg triangle     (~16.7Hz, 3 dirty)
         *  2: right leg triangle    (~16.7Hz, 3 dirty)
         */
        switch (loopTick % 3) {

        case 0:
            /* -- Supercap energy bar -- */
            {
                int barLen = (int)(500.0f * (SuperCap_Data.energy / 100.0f));
                JLUI_MoveP2To(hSucapBar, SUCAP_BAR_X1 + barLen, SUCAP_BAR_Y);
            }
            /* -- Relative angle arc -- */
            {
                float arcStart = ((float)host_ctrl.RelativeAngle / 1000.0f)
                                 * 180.0f / PI + 330.0f;
                while (arcStart >= 360.0f) arcStart -= 360.0f;
                while (arcStart < 0.0f)    arcStart += 360.0f;

                float arcEnd = arcStart + (float)ARC_LENGTH;
                if (arcEnd >= 360.0f) arcEnd -= 360.0f;

                JLUI_SetStartAngle(hRelAngle, (int)arcStart);
                JLUI_SetEndAngle(hRelAngle,   (int)arcEnd);
            }
            break;

        case 1:
            /* -- Left leg triangle -- */
            {
                float triUp  = Leg_K * 0.2f;
                float triLow = Leg_K * 0.25f;
                float angle  = 180.0f - left.theta * 180.0f / PI;
                JLUI_Triangle_Draw(&tri1, Leg_K * left.L0, triUp, triLow, angle);
            }
            break;

        case 2:
            /* -- Right leg triangle -- */
            {
                float triUp  = Leg_K * 0.2f;
                float triLow = Leg_K * 0.25f;
                float angle  = 180.0f - right.theta * 180.0f / PI;
                JLUI_Triangle_Draw(&tri2, Leg_K * right.L0, triUp, triLow, angle);
            }
            break;
        }

        /* -- Friction wheel speeds (every 0.5s) -- */
        if (loopTick % 25 == 0) {
            int L = ((int)gimbal_ctrl.Booster_Speed_L + 50) / 100;
            int R = (-(int)gimbal_ctrl.Booster_Speed_R + 50) / 100;
            sprintf(speedStr, "L%02d  R%02d", L, R);
            JLUI_SetStringChanged(hSpeedStr);
        }
        if (loopTick % 25 == 8) {
            JLUI_SetStringChanged(hSpinLabel);
        }
        if (loopTick % 25 == 16) {
            JLUI_SetStringChanged(hBoostLabel);
        }

        loopTick++;
        osDelay(20);
    }
}

/*********************************END OF FILE*********************************/
