/**
 * @file Client_UI_Backend_JL.c
 * @brief JLUI 纯C移植 — 裁判系统图形绘制后端 (30Hz, 中断发送)
 * @attention 基于吉林大学 TARS_Go JLUI 库 (jlui.cpp) 改写为纯C
 * @version 1.0
 * @date 2026-05-25
 * @author LNPU TCN
 * @copyright Copyright (c) LNPU TCN
 */
#include "Client_UI_Backend_JL.h"

#include "Referee_Protocol.h"
#include "Referee.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "usart.h"
#include <string.h>

/* ================================================================
 *  Configuration
 * ================================================================ */

#define JLUI_TOTAL_COUNT         30
#define JLUI_MAX_INDEX           0x00FFFFFF
#define JLUI_BASE_DELAY_MS       10    /* 100Hz loop base */
#define JLUI_TX_INTERVAL_MS      30    /* 30/10=3 → TX every 30ms (33Hz) */
#define JLUI_REFRESH_INTERVAL_MS 2000  /* 2000/10=200 → refresh every 2s */
#define JLUI_MUTEX_TIMEOUT_MS    10

#define JLUI_UART_PORT           &huart10

#define JLUI_DEFAULT_ROBOT_ID    Ref_RobotID_R_Infantry1
#define JLUI_DEFAULT_CLIENT_ID   Ref_ClientID_R_Infantry1

/* ================================================================
 *  Metadata flags (uint8_t bitfield)
 * ================================================================ */

#define JLUI_FLAG_VALID            0x01
#define JLUI_FLAG_DELETED          0x02
#define JLUI_FLAG_DIRTY            0x04
#define JLUI_FLAG_DIRTY_VISIBILITY 0x08
#define JLUI_FLAG_VISIBLE          0x10
#define JLUI_FLAG_FORCE_ADD        0x20  /* 全局刷新时置位 → Tick 用 Add 代替 Modify */

/* ================================================================
 *  Internal types
 * ================================================================ */

typedef struct {
    uint8_t       flags;
    Ref_Graphic_t graphic;
    const char   *strVal;
} JLUI_Object_t;

/* Temp queue item for two-phase scan-then-build */
typedef struct {
    uint32_t objIdx;
    uint8_t  op;
} JLUI_QueueItem_t;

/* ================================================================
 *  Pre-allocated TX packet buffers (same pattern as Client_UI_Backend.c)
 * ================================================================ */

#pragma pack(1)

__attribute__((aligned(4))) static struct {
    Ref_Header_t           Header;
    uint16_t               CMD_ID;
    Ref_ExchData_Graphic_t Data;
    uint16_t               CRC16;
} JLUI_Buff_1 = {
    {Ref_SOF, sizeof(Ref_ExchData_Graphic_t)},
    Ref_CMDID_ExchData,
    {{Ref_ExchID_Draw1, 0, 0}, {0}}
};

__attribute__((aligned(4))) static struct {
    Ref_Header_t            Header;
    uint16_t                CMD_ID;
    Ref_ExchData_Graphic2_t Data;
    uint16_t                CRC16;
} JLUI_Buff_2 = {
    {Ref_SOF, sizeof(Ref_ExchData_Graphic2_t)},
    Ref_CMDID_ExchData,
    {{Ref_ExchID_Draw2, 0, 0}}
};

__attribute__((aligned(4))) static struct {
    Ref_Header_t            Header;
    uint16_t                CMD_ID;
    Ref_ExchData_Graphic5_t Data;
    uint16_t                CRC16;
} JLUI_Buff_5 = {
    {Ref_SOF, sizeof(Ref_ExchData_Graphic5_t)},
    Ref_CMDID_ExchData,
    {{Ref_ExchID_Draw5, 0, 0}}
};

__attribute__((aligned(4))) static struct {
    Ref_Header_t            Header;
    uint16_t                CMD_ID;
    Ref_ExchData_Graphic7_t Data;
    uint16_t                CRC16;
} JLUI_Buff_7 = {
    {Ref_SOF, sizeof(Ref_ExchData_Graphic7_t)},
    Ref_CMDID_ExchData,
    {{Ref_ExchID_Draw7, 0, 0}}
};

__attribute__((aligned(4))) static struct {
    Ref_Header_t          Header;
    uint16_t              CMD_ID;
    Ref_ExchData_String_t Data;
    uint16_t              CRC16;
} JLUI_Buff_Str = {
    {Ref_SOF, sizeof(Ref_ExchData_String_t)},
    Ref_CMDID_ExchData,
    {{Ref_ExchID_DrawChar, 0, 0}, {0}}
};

#pragma pack()

/* ================================================================
 *  Static state
 * ================================================================ */

static JLUI_Object_t jluiObjects[JLUI_TOTAL_COUNT];

static uint32_t jluiAutoIncrementId  = 1;
static uint32_t jluiScanOffset       = 0;
static uint8_t  jluiPendingString    = 0;
static uint32_t jluiPendingStringIdx = 0;
static uint16_t jluiSeq              = 0;
static uint8_t  jluiInitialized      = 0;
static uint8_t  jluiSwitchAddModify  = 1;  /* 全局刷新时交替用 Add/Modify */

/* ================================================================
 *  Helpers – lock
 * ================================================================ */

static int JLUI_Lock(void)
{
    extern osMutexId uart10_mutexHandle;
    if (uart10_mutexHandle == NULL) return 0;
    return (osMutexWait(uart10_mutexHandle, JLUI_MUTEX_TIMEOUT_MS) == osOK);
}

static void JLUI_Unlock(void)
{
    extern osMutexId uart10_mutexHandle;
    if (uart10_mutexHandle != NULL) {
        osMutexRelease(uart10_mutexHandle);
    }
}

/* ================================================================
 *  Helpers – send
 * ================================================================ */

static void JLUI_SetExchHeader(Ref_ExchData_Header_t *hdr)
{
    uint8_t ID = Referee_Point()->RobotStatus.Robot_ID;
    if (!ID) ID = JLUI_DEFAULT_ROBOT_ID;
    hdr->Sender_ID   = ID;
    hdr->Receiver_ID = Ref_GetClientFromRobot(ID);
}

static void JLUI_SendPacket(Ref_Header_t *header, uint16_t *crc16)
{
    header->SOF = Ref_SOF;
    header->Seq = jluiSeq++;
    Ref_CalcCRC_Header(header);
    Ref_CalcCRC_Frame(&header->SOF, header->DataLen, crc16);
    HAL_UART_Transmit_IT(JLUI_UART_PORT, (uint8_t *)header,
                         Referee_Header_Len + header->DataLen + Referee_CRC16_Len);
}

/* ================================================================
 *  Helpers – graphic copy
 * ================================================================ */

static void JLUI_CopyGraphic(Ref_Graphic_t *dst, const JLUI_Object_t *obj, uint8_t op)
{
    memcpy(dst, &obj->graphic, sizeof(Ref_Graphic_t));
    dst->Operate_Type = op;
}

/* advance index with wrap */
static uint32_t JLUI_NextIndex(uint32_t idx)
{
    return (idx + 1) % JLUI_TOTAL_COUNT;
}

/* ================================================================
 *  Internal – create object slot
 * ================================================================ */

static int32_t JLUI_Internal_CreateSlot(void)
{
    uint32_t i;
    for (i = 0; i < JLUI_TOTAL_COUNT; i++) {
        if (!(jluiObjects[i].flags & JLUI_FLAG_VALID)) {
            jluiObjects[i].flags = JLUI_FLAG_VALID
                                 | JLUI_FLAG_DIRTY_VISIBILITY
                                 | JLUI_FLAG_VISIBLE;
            memset(&jluiObjects[i].graphic, 0, sizeof(Ref_Graphic_t));
            jluiObjects[i].graphic.Graphic_Index[0] = (uint8_t)jluiAutoIncrementId;
            jluiObjects[i].graphic.Graphic_Index[1] = (uint8_t)(jluiAutoIncrementId >> 8);
            jluiObjects[i].graphic.Graphic_Index[2] = (uint8_t)(jluiAutoIncrementId >> 16);
            jluiObjects[i].strVal = NULL;

            jluiAutoIncrementId++;
            if (jluiAutoIncrementId > JLUI_MAX_INDEX) {
                jluiAutoIncrementId = 1;
            }
            return (int32_t)i;
        }
    }
    return JLUI_NO_MORE_SPACE;
}

/* ================================================================
 *  Internal – send string packet
 * ================================================================ */

static void JLUI_TransmitString(uint32_t idx, uint8_t op)
{
    JLUI_Object_t *obj = &jluiObjects[idx];

    JLUI_Buff_Str.Data.ExchHeader.Data_CMD_ID = Ref_ExchID_DrawChar;
    JLUI_SetExchHeader(&JLUI_Buff_Str.Data.ExchHeader);

    JLUI_CopyGraphic(&JLUI_Buff_Str.Data.Graphic, obj, op);

    memset(JLUI_Buff_Str.Data.str, 0, 30);
    if (obj->strVal != NULL) {
        uint8_t len = obj->graphic.Details_B;
        if (len > 30) len = 30;
        memcpy(JLUI_Buff_Str.Data.str, obj->strVal, len);
    }

    JLUI_SendPacket(&JLUI_Buff_Str.Header, &JLUI_Buff_Str.CRC16);
}

/* ================================================================
 *  Internal – send non-string packet (1/2/5/7 graphics)
 *  Packet type selected by count:
 *    1 -> Draw1,  2 -> Draw2,  3-5 -> Draw5,  6-7 -> Draw7
 * ================================================================ */

static void JLUI_TransmitOthers(const JLUI_QueueItem_t *queue, uint32_t count)
{
    uint32_t i;
    uint16_t contentId;

    if (count == 0) return;

    if (count == 1) {
        contentId = Ref_ExchID_Draw1;
        JLUI_Buff_1.Data.ExchHeader.Data_CMD_ID = contentId;
        JLUI_SetExchHeader(&JLUI_Buff_1.Data.ExchHeader);
        JLUI_CopyGraphic(&JLUI_Buff_1.Data.Graphic,
                         &jluiObjects[queue[0].objIdx], queue[0].op);
        JLUI_SendPacket(&JLUI_Buff_1.Header, &JLUI_Buff_1.CRC16);

    } else if (count == 2) {
        contentId = Ref_ExchID_Draw2;
        JLUI_Buff_2.Data.ExchHeader.Data_CMD_ID = contentId;
        JLUI_SetExchHeader(&JLUI_Buff_2.Data.ExchHeader);
        for (i = 0; i < 2; i++) {
            JLUI_CopyGraphic(&JLUI_Buff_2.Data.Graphic[i],
                             &jluiObjects[queue[i].objIdx], queue[i].op);
        }
        JLUI_SendPacket(&JLUI_Buff_2.Header, &JLUI_Buff_2.CRC16);

    } else if (count <= 5) {
        contentId = Ref_ExchID_Draw5;
        JLUI_Buff_5.Data.ExchHeader.Data_CMD_ID = contentId;
        JLUI_SetExchHeader(&JLUI_Buff_5.Data.ExchHeader);
        for (i = 0; i < count; i++) {
            JLUI_CopyGraphic(&JLUI_Buff_5.Data.Graphic[i],
                             &jluiObjects[queue[i].objIdx], queue[i].op);
        }
        /* fill remaining slots with Noop */
        for (i = count; i < 5; i++) {
            memset(&JLUI_Buff_5.Data.Graphic[i], 0, sizeof(Ref_Graphic_t));
            JLUI_Buff_5.Data.Graphic[i].Operate_Type = Ref_Graphic_OType_NULL;
        }
        JLUI_SendPacket(&JLUI_Buff_5.Header, &JLUI_Buff_5.CRC16);

    } else {
        contentId = Ref_ExchID_Draw7;
        JLUI_Buff_7.Data.ExchHeader.Data_CMD_ID = contentId;
        JLUI_SetExchHeader(&JLUI_Buff_7.Data.ExchHeader);
        for (i = 0; i < count; i++) {
            JLUI_CopyGraphic(&JLUI_Buff_7.Data.Graphic[i],
                             &jluiObjects[queue[i].objIdx], queue[i].op);
        }
        for (i = count; i < 7; i++) {
            memset(&JLUI_Buff_7.Data.Graphic[i], 0, sizeof(Ref_Graphic_t));
            JLUI_Buff_7.Data.Graphic[i].Operate_Type = Ref_Graphic_OType_NULL;
        }
        JLUI_SendPacket(&JLUI_Buff_7.Header, &JLUI_Buff_7.CRC16);
    }
}

/* ================================================================
 *  Public API – Init
 * ================================================================ */

void JLUI_Init(void)
{
    if (jluiInitialized) return;

    jluiSeq              = 0;
    jluiScanOffset       = 0;
    jluiAutoIncrementId  = 1;
    jluiPendingString    = 0;
    jluiPendingStringIdx = 0;
    jluiSwitchAddModify  = 1;
    memset(jluiObjects, 0, sizeof(jluiObjects));

    jluiInitialized = 1;
}

/* ================================================================
 *  Public API – Tick (call at 30Hz)
 *
 *  Strategy (from JLUI):
 *   - If a pending string was deferred last tick, send it first.
 *   - Then scan round-robin from jluiScanOffset, collecting dirty
 *     non-string objects into a queue (max 7).
 *   - String objects that are dirty are NOT put in the queue;
 *     they are deferred to the next tick (one string per tick).
 *   - This alternation prevents strings from starving regular graphics.
 * ================================================================ */

void JLUI_Tick(void)
{
    JLUI_QueueItem_t queue[7];
    uint32_t         queueCount = 0;
    uint32_t         scanned    = 0;
    uint32_t         i;

    if (!jluiInitialized) return;
    if (!JLUI_Lock()) return;

    /* ---- Phase 1: send pending string from last tick ---- */
    if (jluiPendingString) {
        JLUI_Object_t *obj = &jluiObjects[jluiPendingStringIdx];
        uint8_t op;

        obj->flags &= ~JLUI_FLAG_DIRTY;

        if ((obj->flags & JLUI_FLAG_DIRTY_VISIBILITY) && (obj->flags & JLUI_FLAG_VISIBLE)) {
            obj->flags &= ~JLUI_FLAG_DIRTY_VISIBILITY;
            op = Ref_Graphic_OType_Add;
        } else if (obj->flags & JLUI_FLAG_FORCE_ADD) {
            obj->flags &= ~JLUI_FLAG_FORCE_ADD;
            op = Ref_Graphic_OType_Add;
        } else {
            op = Ref_Graphic_OType_Modify;
        }
        JLUI_TransmitString(jluiPendingStringIdx, op);

        jluiPendingStringIdx = JLUI_NextIndex(jluiPendingStringIdx);
        jluiPendingString = 0;

        /* scan forward for more dirty strings */
        i = jluiPendingStringIdx;
        while (i != jluiScanOffset) {
            JLUI_Object_t *s = &jluiObjects[i];
            if ((s->flags & JLUI_FLAG_VALID)
                && (s->flags & (JLUI_FLAG_DIRTY | JLUI_FLAG_DIRTY_VISIBILITY | JLUI_FLAG_DELETED))
                && s->graphic.Graphic_Type == Ref_Graphic_GType_Char) {
                jluiPendingString    = 1;
                jluiPendingStringIdx = i;
                break;
            }
            i = JLUI_NextIndex(i);
        }

        JLUI_Unlock();
        return;
    }

    /* ---- Phase 2: scan for dirty non-string objects ---- */
    i = jluiScanOffset;
    do {
        JLUI_Object_t *obj = &jluiObjects[i];

        jluiScanOffset = JLUI_NextIndex(jluiScanOffset);

        if (!(obj->flags & JLUI_FLAG_VALID))   goto next_obj;
        if (!(obj->flags & (JLUI_FLAG_DIRTY | JLUI_FLAG_DIRTY_VISIBILITY | JLUI_FLAG_DELETED)))
            goto next_obj;

        /* -- deleted -- */
        if (obj->flags & JLUI_FLAG_DELETED) {
            obj->flags &= ~JLUI_FLAG_VALID;
            queue[queueCount].objIdx = i;
            queue[queueCount].op     = Ref_Graphic_OType_Del;
            queueCount++;
            goto check_full;
        }

        /* -- visibility changed -- */
        if (obj->flags & JLUI_FLAG_DIRTY_VISIBILITY) {
            if (obj->flags & JLUI_FLAG_VISIBLE) {
                if (obj->graphic.Graphic_Type == Ref_Graphic_GType_Char) {
                    /* string: defer */
                    if (!jluiPendingString) {
                        jluiPendingString    = 1;
                        jluiPendingStringIdx = i;
                    }
                } else {
                    obj->flags &= ~JLUI_FLAG_DIRTY_VISIBILITY;
                    queue[queueCount].objIdx = i;
                    queue[queueCount].op     = Ref_Graphic_OType_Add;
                    queueCount++;
                }
            } else {
                obj->flags &= ~JLUI_FLAG_DIRTY_VISIBILITY;
                queue[queueCount].objIdx = i;
                queue[queueCount].op     = Ref_Graphic_OType_Del;
                queueCount++;
            }
            goto check_full;
        }

        /* -- dirty -- */
        if (obj->flags & JLUI_FLAG_DIRTY) {
            if (obj->graphic.Graphic_Type == Ref_Graphic_GType_Char
                && !jluiPendingString) {
                /* string: defer, forceAdd flag checked in Phase 1/3 */
                jluiPendingString    = 1;
                jluiPendingStringIdx = i;
            } else {
                uint8_t op = (obj->flags & JLUI_FLAG_FORCE_ADD)
                           ? Ref_Graphic_OType_Add : Ref_Graphic_OType_Modify;
                obj->flags &= ~(JLUI_FLAG_DIRTY | JLUI_FLAG_FORCE_ADD);
                queue[queueCount].objIdx = i;
                queue[queueCount].op     = op;
                queueCount++;
            }
            goto check_full;
        }

    check_full:
        if (queueCount >= 7) break;

    next_obj:
        i = JLUI_NextIndex(i);
        scanned++;
    } while (scanned < JLUI_TOTAL_COUNT);

    /* ---- Phase 3: send collected items ---- */
    if (queueCount > 0) {
        JLUI_TransmitOthers(queue, queueCount);
    } else if (jluiPendingString) {
        /* no items but a string was deferred — send it now */
        JLUI_Object_t *obj = &jluiObjects[jluiPendingStringIdx];
        uint8_t op;

        obj->flags &= ~JLUI_FLAG_DIRTY;

        if ((obj->flags & JLUI_FLAG_DIRTY_VISIBILITY) && (obj->flags & JLUI_FLAG_VISIBLE)) {
            obj->flags &= ~JLUI_FLAG_DIRTY_VISIBILITY;
            op = Ref_Graphic_OType_Add;
        } else if (obj->flags & JLUI_FLAG_FORCE_ADD) {
            obj->flags &= ~JLUI_FLAG_FORCE_ADD;
            op = Ref_Graphic_OType_Add;
        } else {
            op = Ref_Graphic_OType_Modify;
        }
        JLUI_TransmitString(jluiPendingStringIdx, op);
        jluiPendingString = 0;
    }

    JLUI_Unlock();
}

/* ================================================================
 *  Public API – Backend Task (FreeRTOS, 30Hz + global refresh)
 * ================================================================ */

static void JLUI_GlobalRefresh(void)
{
    uint32_t i;
    if (!JLUI_Lock()) return;

    for (i = 0; i < JLUI_TOTAL_COUNT; i++) {
        if (!(jluiObjects[i].flags & JLUI_FLAG_VALID)) continue;
        if (!(jluiObjects[i].flags & JLUI_FLAG_VISIBLE)) continue;

        jluiObjects[i].flags |= JLUI_FLAG_DIRTY;
        if (jluiSwitchAddModify) {
            jluiObjects[i].flags |= JLUI_FLAG_FORCE_ADD;
        }
    }

    jluiSwitchAddModify ^= 1;  /* 每轮交替: Add → Modify → Add → ... */

    JLUI_Unlock();
}

void JLUI_Backend_Task(void)
{
    static uint16_t tx_count = 0;
    static uint16_t refresh_count = 0;

    JLUI_Init();
    osDelay(100);

    while (1) {
        tx_count++;
        refresh_count++;

        if (tx_count >= (JLUI_TX_INTERVAL_MS / JLUI_BASE_DELAY_MS)) {
            JLUI_Tick();
            tx_count = 0;
        }

        if (refresh_count >= (JLUI_REFRESH_INTERVAL_MS / JLUI_BASE_DELAY_MS)) {
            JLUI_GlobalRefresh();
            refresh_count = 0;
        }

        osDelay(JLUI_BASE_DELAY_MS);
    }
}

/* ================================================================
 *  Create functions
 * ================================================================ */

JLUI_Handle JLUI_CreateLine(int width, JLUI_Color_e color, int layer,
                            int x1, int y1, int x2, int y2)
{
    int32_t id;
    if (!JLUI_Lock()) return JLUI_MUTEX_TIMEOUT;

    id = JLUI_Internal_CreateSlot();
    if (id < 0) { JLUI_Unlock(); return JLUI_NO_MORE_SPACE; }

    {
        JLUI_Object_t *obj = &jluiObjects[id];
        obj->graphic.Graphic_Type = Ref_Graphic_GType_Line;
        obj->graphic.Layer        = (uint32_t)layer;
        obj->graphic.Color        = (uint32_t)color;
        obj->graphic.Width        = (uint32_t)width;
        obj->graphic.Start_X      = (uint32_t)x1;
        obj->graphic.Start_Y      = (uint32_t)y1;
        obj->graphic.Details_D    = (uint32_t)x2;
        obj->graphic.Details_E    = (uint32_t)y2;
    }

    JLUI_Unlock();
    return (JLUI_Handle)id;
}

JLUI_Handle JLUI_CreateRect(int width, JLUI_Color_e color, int layer,
                            int x1, int y1, int x2, int y2)
{
    int32_t id;
    if (!JLUI_Lock()) return JLUI_MUTEX_TIMEOUT;

    id = JLUI_Internal_CreateSlot();
    if (id < 0) { JLUI_Unlock(); return JLUI_NO_MORE_SPACE; }

    {
        JLUI_Object_t *obj = &jluiObjects[id];
        obj->graphic.Graphic_Type = Ref_Graphic_GType_Rect;
        obj->graphic.Layer        = (uint32_t)layer;
        obj->graphic.Color        = (uint32_t)color;
        obj->graphic.Width        = (uint32_t)width;
        obj->graphic.Start_X      = (uint32_t)x1;
        obj->graphic.Start_Y      = (uint32_t)y1;
        obj->graphic.Details_D    = (uint32_t)x2;
        obj->graphic.Details_E    = (uint32_t)y2;
    }

    JLUI_Unlock();
    return (JLUI_Handle)id;
}

JLUI_Handle JLUI_CreateCircle(int width, JLUI_Color_e color, int layer,
                              int x, int y, int radius)
{
    int32_t id;
    if (!JLUI_Lock()) return JLUI_MUTEX_TIMEOUT;

    id = JLUI_Internal_CreateSlot();
    if (id < 0) { JLUI_Unlock(); return JLUI_NO_MORE_SPACE; }

    {
        JLUI_Object_t *obj = &jluiObjects[id];
        obj->graphic.Graphic_Type = Ref_Graphic_GType_Circle;
        obj->graphic.Layer        = (uint32_t)layer;
        obj->graphic.Color        = (uint32_t)color;
        obj->graphic.Width        = (uint32_t)width;
        obj->graphic.Start_X      = (uint32_t)x;
        obj->graphic.Start_Y      = (uint32_t)y;
        obj->graphic.Details_C    = (uint32_t)radius;
    }

    JLUI_Unlock();
    return (JLUI_Handle)id;
}

JLUI_Handle JLUI_CreateEllipse(int width, JLUI_Color_e color, int layer,
                               int x, int y, int xSemiaxis, int ySemiaxis)
{
    int32_t id;
    if (!JLUI_Lock()) return JLUI_MUTEX_TIMEOUT;

    id = JLUI_Internal_CreateSlot();
    if (id < 0) { JLUI_Unlock(); return JLUI_NO_MORE_SPACE; }

    {
        JLUI_Object_t *obj = &jluiObjects[id];
        obj->graphic.Graphic_Type = Ref_Graphic_GType_Elliptic;
        obj->graphic.Layer        = (uint32_t)layer;
        obj->graphic.Color        = (uint32_t)color;
        obj->graphic.Width        = (uint32_t)width;
        obj->graphic.Start_X      = (uint32_t)x;
        obj->graphic.Start_Y      = (uint32_t)y;
        obj->graphic.Details_D    = (uint32_t)xSemiaxis;
        obj->graphic.Details_E    = (uint32_t)ySemiaxis;
    }

    JLUI_Unlock();
    return (JLUI_Handle)id;
}

JLUI_Handle JLUI_CreateArc(int width, JLUI_Color_e color, int layer,
                           int x, int y,
                           int xSemiaxis, int ySemiaxis,
                           int startAngle, int endAngle)
{
    int32_t id;
    if (!JLUI_Lock()) return JLUI_MUTEX_TIMEOUT;

    id = JLUI_Internal_CreateSlot();
    if (id < 0) { JLUI_Unlock(); return JLUI_NO_MORE_SPACE; }

    {
        JLUI_Object_t *obj = &jluiObjects[id];
        obj->graphic.Graphic_Type = Ref_Graphic_GType_Arc;
        obj->graphic.Layer        = (uint32_t)layer;
        obj->graphic.Color        = (uint32_t)color;
        obj->graphic.Width        = (uint32_t)width;
        obj->graphic.Start_X      = (uint32_t)x;
        obj->graphic.Start_Y      = (uint32_t)y;
        obj->graphic.Details_D    = (uint32_t)xSemiaxis;
        obj->graphic.Details_E    = (uint32_t)ySemiaxis;
        obj->graphic.Details_A    = (uint32_t)startAngle;
        obj->graphic.Details_B    = (uint32_t)endAngle;
    }

    JLUI_Unlock();
    return (JLUI_Handle)id;
}

JLUI_Handle JLUI_CreateFloat(int width, JLUI_Color_e color, int layer,
                             int x, int y, int fontSize, float value)
{
    return JLUI_CreateFloatWithInt(width, color, layer, x, y, fontSize,
                                   (int32_t)(value * 1000.0f));
}

JLUI_Handle JLUI_CreateFloatWithInt(int width, JLUI_Color_e color, int layer,
                                    int x, int y, int fontSize, int value)
{
    int32_t id;
    if (!JLUI_Lock()) return JLUI_MUTEX_TIMEOUT;

    id = JLUI_Internal_CreateSlot();
    if (id < 0) { JLUI_Unlock(); return JLUI_NO_MORE_SPACE; }

    {
        JLUI_Object_t *obj = &jluiObjects[id];
        obj->graphic.Graphic_Type = Ref_Graphic_GType_Float;
        obj->graphic.Layer        = (uint32_t)layer;
        obj->graphic.Color        = (uint32_t)color;
        obj->graphic.Width        = (uint32_t)width;
        obj->graphic.Start_X      = (uint32_t)x;
        obj->graphic.Start_Y      = (uint32_t)y;
        obj->graphic.Details_A    = (uint32_t)fontSize;
        *(int32_t *)&obj->graphic.Config3 = value;
    }

    JLUI_Unlock();
    return (JLUI_Handle)id;
}

JLUI_Handle JLUI_CreateInt(int width, JLUI_Color_e color, int layer,
                           int x, int y, int fontSize, int value)
{
    int32_t id;
    if (!JLUI_Lock()) return JLUI_MUTEX_TIMEOUT;

    id = JLUI_Internal_CreateSlot();
    if (id < 0) { JLUI_Unlock(); return JLUI_NO_MORE_SPACE; }

    {
        JLUI_Object_t *obj = &jluiObjects[id];
        obj->graphic.Graphic_Type = Ref_Graphic_GType_Int;
        obj->graphic.Layer        = (uint32_t)layer;
        obj->graphic.Color        = (uint32_t)color;
        obj->graphic.Width        = (uint32_t)width;
        obj->graphic.Start_X      = (uint32_t)x;
        obj->graphic.Start_Y      = (uint32_t)y;
        obj->graphic.Details_A    = (uint32_t)fontSize;
        *(int32_t *)&obj->graphic.Config3 = value;
    }

    JLUI_Unlock();
    return (JLUI_Handle)id;
}

JLUI_Handle JLUI_CreateString(int width, JLUI_Color_e color, int layer,
                              int x, int y, int fontSize, const char *str)
{
    int32_t  id;
    uint32_t slen;

    if (!JLUI_Lock()) return JLUI_MUTEX_TIMEOUT;

    id = JLUI_Internal_CreateSlot();
    if (id < 0) { JLUI_Unlock(); return JLUI_NO_MORE_SPACE; }

    slen = (str != NULL) ? strlen(str) : 0;
    if (slen > 30) slen = 30;

    {
        JLUI_Object_t *obj = &jluiObjects[id];
        obj->graphic.Graphic_Type = Ref_Graphic_GType_Char;
        obj->graphic.Layer        = (uint32_t)layer;
        obj->graphic.Color        = (uint32_t)color;
        obj->graphic.Width        = (uint32_t)width;
        obj->graphic.Start_X      = (uint32_t)x;
        obj->graphic.Start_Y      = (uint32_t)y;
        obj->graphic.Details_A    = (uint32_t)fontSize;
        obj->graphic.Details_B    = (uint32_t)slen;
        obj->strVal               = str;
    }

    JLUI_Unlock();
    return (JLUI_Handle)id;
}

/* ================================================================
 *  Setter helpers – bounds-check, early-return, lock, set, unlock
 * ================================================================ */

#define JLUI_CHECK_HANDLE(id)                                    \
    do {                                                         \
        if ((id) < 0 || (uint32_t)(id) >= JLUI_TOTAL_COUNT)     \
            return;                                              \
        if (!(jluiObjects[(id)].flags & JLUI_FLAG_VALID))        \
            return;                                              \
    } while (0)

/* ================================================================
 *  Modify functions
 * ================================================================ */

void JLUI_SetVisible(JLUI_Handle id, bool visible)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];

    if (((obj->flags & JLUI_FLAG_VISIBLE) != 0) == visible) return;

    if (!JLUI_Lock()) return;

    obj->flags |= JLUI_FLAG_DIRTY_VISIBILITY;
    if (visible)
        obj->flags |= JLUI_FLAG_VISIBLE;
    else
        obj->flags &= ~JLUI_FLAG_VISIBLE;

    JLUI_Unlock();
}

void JLUI_SetColor(JLUI_Handle id, JLUI_Color_e color)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Color == (uint32_t)color) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Color = (uint32_t)color;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetWidth(JLUI_Handle id, int width)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Width == (uint32_t)width) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Width = (uint32_t)width;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetFontSize(JLUI_Handle id, int fontSize)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Details_A == (uint32_t)fontSize) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Details_A = (uint32_t)fontSize;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetStringChanged(JLUI_Handle id)
{
    JLUI_Object_t *obj;
    uint32_t slen;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];

    if (!JLUI_Lock()) return;

    if (obj->strVal != NULL) {
        slen = strlen(obj->strVal);
        if (slen > 30) slen = 30;
        obj->graphic.Details_B = slen;
    }
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_MoveTo(JLUI_Handle id, int x, int y)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Start_X == (uint32_t)x && obj->graphic.Start_Y == (uint32_t)y) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Start_X = (uint32_t)x;
    obj->graphic.Start_Y = (uint32_t)y;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_MoveP2To(JLUI_Handle id, int x, int y)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Details_D == (uint32_t)x && obj->graphic.Details_E == (uint32_t)y) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Details_D = (uint32_t)x;
    obj->graphic.Details_E = (uint32_t)y;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetRadius(JLUI_Handle id, int radius)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Details_C == (uint32_t)radius) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Details_C = (uint32_t)radius;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetSemiaxis(JLUI_Handle id, int xSemiaxis, int ySemiaxis)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Details_D == (uint32_t)xSemiaxis
        && obj->graphic.Details_E == (uint32_t)ySemiaxis) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Details_D = (uint32_t)xSemiaxis;
    obj->graphic.Details_E = (uint32_t)ySemiaxis;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetStartAngle(JLUI_Handle id, int startAngle)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Details_A == (uint32_t)startAngle) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Details_A = (uint32_t)startAngle;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetEndAngle(JLUI_Handle id, int endAngle)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (obj->graphic.Details_B == (uint32_t)endAngle) return;

    if (!JLUI_Lock()) return;

    obj->graphic.Details_B = (uint32_t)endAngle;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetFloat(JLUI_Handle id, float value)
{
    JLUI_SetFloatWithInt(id, (int32_t)(value * 1000.0f));
}

void JLUI_SetFloatWithInt(JLUI_Handle id, int value)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (*(int32_t *)&obj->graphic.Config3 == value) return;

    if (!JLUI_Lock()) return;

    *(int32_t *)&obj->graphic.Config3 = value;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetInt(JLUI_Handle id, int value)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];
    if (*(int32_t *)&obj->graphic.Config3 == value) return;

    if (!JLUI_Lock()) return;

    *(int32_t *)&obj->graphic.Config3 = value;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetString(JLUI_Handle id, const char *str)
{
    JLUI_Object_t *obj;
    uint32_t slen;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];

    if (!JLUI_Lock()) return;

    slen = (str != NULL) ? strlen(str) : 0;
    if (slen > 30) slen = 30;

    obj->strVal            = str;
    obj->graphic.Details_B = slen;
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

void JLUI_SetStringWithLength(JLUI_Handle id, const char *str, int length)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];

    if (!JLUI_Lock()) return;

    obj->strVal            = str;
    obj->graphic.Details_B = (uint32_t)((length > 30) ? 30 : length);
    obj->flags |= JLUI_FLAG_DIRTY;

    JLUI_Unlock();
}

/* ================================================================
 *  Delete
 * ================================================================ */

void JLUI_Delete(JLUI_Handle id)
{
    JLUI_Object_t *obj;

    JLUI_CHECK_HANDLE(id);
    obj = &jluiObjects[id];

    if (!JLUI_Lock()) return;

    obj->flags |= JLUI_FLAG_DELETED;

    JLUI_Unlock();
}

void JLUI_DeleteAll(void)
{
    uint32_t i;

    if (!JLUI_Lock()) return;

    for (i = 0; i < JLUI_TOTAL_COUNT; i++) {
        if (jluiObjects[i].flags & JLUI_FLAG_VALID) {
            jluiObjects[i].flags |= JLUI_FLAG_DELETED;
        }
    }

    JLUI_Unlock();
}

/*********************************END OF FILE*********************************/
