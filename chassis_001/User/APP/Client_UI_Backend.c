/**
 * @file Client_UI_Backend.c
 * @brief RoboMaster 裁判系统通信
 * @attention
 * @hardware H-V1 H-V2
 * @version 0.2
 * @date 2024-03-02
 * @author he
 * @copyright Copyright (c) LNPU TCN
 *
 */
#include "Client_UI_Backend.h"

#include "math.h"
#include "string.h"
#include "Referee.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "timers.h"
#include "usart.h"

#ifndef PI
#define PI 3.1415926535897932384626f
#endif

#define Referee_UART_Port &huart10
#define Default_RobotID   Ref_RobotID_R_Infantry1
#define Default_ClientID  Ref_ClientID_R_Infantry1

#define SCREEN_X (1920)
#define SCREEN_Y (1080)
#define CENTER_X (SCREEN_X >> 1)
#define CENTER_Y (SCREEN_Y >> 1)
#define MAX_INDEX (0x00FFFFFF)
#define MAX_ITEMS 50
#define UPDATE_QUEUE_MAX 20
#define TX_INTERVAL_MS 20
#define REFRESH_INTERVAL_MS 2000
#define MUTEX_TIMEOUT_MS 10

#define G_NULL         Ref_Graphic_OType_NULL
#define G_Add          Ref_Graphic_OType_Add
#define G_Modify       Ref_Graphic_OType_Modify
#define G_Del          Ref_Graphic_OType_Del

#define GType_Line     Ref_Graphic_GType_Line
#define GType_Rect     Ref_Graphic_GType_Rect
#define GType_Circle   Ref_Graphic_GType_Circle
#define GType_Elliptic Ref_Graphic_GType_Elliptic
#define GType_Arc      Ref_Graphic_GType_Arc
#define GType_Float    Ref_Graphic_GType_Float
#define GType_Int      Ref_Graphic_GType_Int
#define GType_Char     Ref_Graphic_GType_Char

#define GC_RedBule     Ref_Graphic_Color_RedBule
#define GC_Yellow      Ref_Graphic_Color_Yellow
#define GC_Green       Ref_Graphic_Color_Green
#define GC_Orange      Ref_Graphic_Color_Orange
#define GC_Purple      Ref_Graphic_Color_Purple
#define GC_Pink        Ref_Graphic_Color_Pink
#define GC_Cyan        Ref_Graphic_Color_Cyan
#define GC_Black       Ref_Graphic_Color_Black
#define GC_White       Ref_Graphic_Color_White

#pragma pack(1)
__attribute__((aligned(4))) static struct {
	Ref_Header_t Header;
	uint16_t CMD_ID;
	Ref_ExchData_DelGraphic_t Data;
	uint16_t CRC16;
} Buff_DelGraphic = {
	{Ref_SOF, sizeof(Ref_ExchData_DelGraphic_t)},
	Ref_CMDID_ExchData,
	{{Ref_ExchID_DelGraphic, Default_RobotID, Default_ClientID},
	 {0}}};

__attribute__((aligned(4))) static struct {
	Ref_Header_t Header;
	uint16_t CMD_ID;
	Ref_ExchData_Graphic_t Data;
	uint16_t CRC16;
} Buff_Graphic_1 = {
	{Ref_SOF, sizeof(Ref_ExchData_Graphic_t)},
	Ref_CMDID_ExchData,
	{{Ref_ExchID_Draw1, Default_RobotID, Default_ClientID},
	 {0}}};

__attribute__((aligned(4))) static struct {
	Ref_Header_t Header;
	uint16_t CMD_ID;
	Ref_ExchData_Graphic2_t Data;
	uint16_t CRC16;
} Buff_Graphic_2 = {
	{Ref_SOF, sizeof(Ref_ExchData_Graphic2_t)},
	Ref_CMDID_ExchData,
	{{Ref_ExchID_Draw2, Default_RobotID, Default_ClientID}}};

__attribute__((aligned(4))) static struct {
	Ref_Header_t Header;
	uint16_t CMD_ID;
	Ref_ExchData_Graphic5_t Data;
	uint16_t CRC16;
} Buff_Graphic_5 = {
	{Ref_SOF, sizeof(Ref_ExchData_Graphic5_t)},
	Ref_CMDID_ExchData,
	{{Ref_ExchID_Draw5, Default_RobotID, Default_ClientID}}};

__attribute__((aligned(4))) static struct {
	Ref_Header_t Header;
	uint16_t CMD_ID;
	Ref_ExchData_Graphic7_t Data;
	uint16_t CRC16;
} Buff_Graphic_7 = {
	{Ref_SOF, sizeof(Ref_ExchData_Graphic7_t)},
	Ref_CMDID_ExchData,
	{{Ref_ExchID_Draw7, Default_RobotID, Default_ClientID}}};

__attribute__((aligned(4))) static struct {
	Ref_Header_t Header;
	uint16_t CMD_ID;
	Ref_ExchData_String_t Data;
	uint16_t CRC16;
} Buff_Graphic_Str = {
	{Ref_SOF, sizeof(Ref_ExchData_String_t)},
	Ref_CMDID_ExchData,
	{{Ref_ExchID_DrawChar, Default_RobotID, Default_ClientID}}};
#pragma pack()

static uint16_t Seq = 0;
static uint32_t AllocatedIndexMax = 1;
static uint8_t SwitchAddModify = 1;
static uint8_t backend_initialized = 0;
static uint32_t update_scan_offset = 0;

LinkedListS_t UI_StorageItems;
LinkedListS_t UI_UpdateQueue;

void UI_Backend_Init(void) {
	if (backend_initialized) return;
	
	LinkedListS_Init(&UI_StorageItems);
	LinkedListS_Init(&UI_UpdateQueue);
	AllocatedIndexMax = 1;
	Seq = 0;
	SwitchAddModify = 1;
	update_scan_offset = 0;
	backend_initialized = 1;
}

uint32_t UI_NewIndex(void) {
	if (AllocatedIndexMax < MAX_INDEX) {
		return AllocatedIndexMax++;
	}
	AllocatedIndexMax = 1;
	return AllocatedIndexMax++;
}

void UI_SetExchHeader(Ref_ExchData_Header_t *header) {
	uint8_t ID = Referee_Point()->RobotStatus.Robot_ID;
	if (!ID) ID = Default_RobotID;
	header->Sender_ID = ID;
	header->Receiver_ID = Ref_GetClientFromRobot(ID);
}

void UI_Send(Ref_Header_t *header, uint16_t *CRC16) {
	extern osMutexId uart10_mutexHandle;
	
	if (uart10_mutexHandle == NULL) return;
	
	if (osMutexWait(uart10_mutexHandle, MUTEX_TIMEOUT_MS) == osOK) {
		Ref_CalcCRC_Header(header);
		Ref_CalcCRC_Frame(&header->SOF, header->DataLen, CRC16);
		HAL_UART_Transmit_IT(Referee_UART_Port, (uint8_t *)header, 
						   Referee_Header_Len + header->DataLen + Referee_CRC16_Len);
		osMutexRelease(uart10_mutexHandle);
	}
}

/*
LinkedListS_Node *UI_FindItemInList(LinkedListS_Node *StartNode, Ref_Graphic_t *pGraphic) {
	LinkedListS_Node *Node = StartNode;
	while (Node->next != NULL) {
		UI_Item *pItem = container_of(Node, UI_Item, Node);
		if (pItem->Graphic.Graphic_Index[0] == pGraphic->Graphic_Index[0] &&
			pItem->Graphic.Graphic_Index[1] == pGraphic->Graphic_Index[1] &&
			pItem->Graphic.Graphic_Index[2] == pGraphic->Graphic_Index[2]) return Node;
		Node = Node->next;
	}
	return 0;
}
*/

void UI_Item_New(UI_Item *item, uint8_t Layer) {
	if (item == NULL) return;
	
	item->Node_Storage.next = NULL;
	item->Node_Storage.type = 1;
	item->Node_Update.next = NULL;
	item->Node_Update.type = 1;
	item->Prv_gIndex = UI_NewIndex();
	item->Prv_Display = UI_Display_Hidden;
	item->Prv_StringLen = 0;
	item->Prv_New = 1;
	memset(&item->Prv_Graphic, 0, sizeof(Ref_Graphic_t));
	
	item->Prv_Graphic.Graphic_Index[0] = item->Prv_gIndex;
	item->Prv_Graphic.Graphic_Index[1] = item->Prv_gIndex >> 8;
	item->Prv_Graphic.Graphic_Index[2] = item->Prv_gIndex >> 16;
	item->Prv_Graphic.Layer = Layer;
	
	LinkedListS_Append(&UI_StorageItems, &item->Node_Storage);
}

void UI_Item_NewWithParams(UI_Item *item, uint8_t Layer, uint8_t Color, uint16_t Width) {
	UI_Item_New(item, Layer);
	if (item != NULL) {
		item->Prv_Graphic.Color = Color;
		item->Prv_Graphic.Width = Width;
	}
}

void UI_Item_NewWithString(UI_Item *item, uint8_t Layer, uint8_t Color, uint16_t Width, const char *string, uint8_t Len, uint16_t Pos_X, uint16_t Pos_Y, uint16_t FontSize) {
	UI_Item_NewWithParams(item, Layer, Color, Width);
	if (item != NULL && string != NULL) {
		UI_Item_DrawString(item, string, Len, Pos_X, Pos_Y, FontSize);
	}
}

static void UI_Item_Update(UI_Item *item) {
	if (item == NULL) return;
	
	item->Prv_Graphic.Operate_Type = item->Prv_New ? G_Add : G_Modify;
	if (item->Node_Update.next == NULL) {
		LinkedListS_Append(&UI_UpdateQueue, &item->Node_Update);
	}
}

void UI_Item_Delete(UI_Item *item) {
	if (item == NULL) return;
	
	item->Prv_Display = UI_Display_Hidden;
	item->Prv_Graphic.Operate_Type = G_Del;
	LinkedListS_Remove(&UI_StorageItems, &item->Node_Storage);
	UI_Item_Update(item);
}


void UI_Item_SetDisplay(UI_Item *item, UI_Display_e isDisplay) {
	if (item == NULL) return;
	
	item->Prv_Display = isDisplay;
	if (item->Prv_Display == UI_Display_Show) {
		item->Prv_Graphic.Operate_Type = G_Add;
		item->Prv_New = 1;
	} else {
		item->Prv_Graphic.Operate_Type = G_Del;
	}
	UI_Item_Update(item);
}

void UI_Item_SetBasic(UI_Item *item, uint8_t Layer, uint8_t Color, uint16_t Width) {
	item->Prv_Graphic.Layer = Layer;
	item->Prv_Graphic.Color = Color;
	item->Prv_Graphic.Width = Width;
	UI_Item_Update(item);
}

void UI_Item_SetColorWidth(UI_Item *item, uint8_t Color, uint8_t Width) {
	item->Prv_Graphic.Color = Color;
	item->Prv_Graphic.Width = Width;
	UI_Item_Update(item);
}

void UI_Item_SetLayer(UI_Item *item, uint8_t Layer) {
	item->Prv_Graphic.Layer = Layer;
	UI_Item_Update(item);
}

void UI_Item_SetColor(UI_Item *item, uint8_t Color) {
	item->Prv_Graphic.Color = Color;
	UI_Item_Update(item);
}

void UI_Item_SetWidth(UI_Item *item, uint8_t Width) {
	item->Prv_Graphic.Width = Width;
	UI_Item_Update(item);
}

void UI_Item_DrawLine(UI_Item *item, uint16_t X1, uint16_t Y1, uint16_t X2, uint16_t Y2) {
	if (item == NULL) return;
	
	item->Prv_Display = UI_Display_Show;
	item->Prv_Graphic.Operate_Type = item->Prv_New ? G_Add : G_Modify;
	item->Prv_Graphic.Graphic_Type = Ref_Graphic_GType_Line;
	item->Prv_Graphic.Start_X = X1;
	item->Prv_Graphic.Start_Y = Y1;
	item->Prv_Graphic.Details_D = X2;
	item->Prv_Graphic.Details_E = Y2;
	UI_Item_Update(item);
}

void UI_Item_DrawCenterLine(UI_Item *item, uint16_t C_X, uint16_t C_Y, uint16_t Length, float Angle) {
	if (item == NULL) return;
	
	float x = (float)(Length >> 1) * cosf(Angle / 180.0f * PI);
	float y = (float)(Length >> 1) * sinf(Angle / 180.0f * PI);
	
	item->Prv_Display = UI_Display_Show;
	item->Prv_Graphic.Operate_Type = item->Prv_New ? G_Add : G_Modify;
	item->Prv_Graphic.Graphic_Type = Ref_Graphic_GType_Line;
	item->Prv_Graphic.Start_X = C_X - (int16_t)x;
	item->Prv_Graphic.Start_Y = C_Y - (int16_t)y;
	item->Prv_Graphic.Details_D = C_X + (int16_t)x;
	item->Prv_Graphic.Details_E = C_Y + (int16_t)y;
	UI_Item_Update(item);
}

void UI_Item_DrawRect(UI_Item *item, uint16_t X1, uint16_t Y1, uint16_t X2, uint16_t Y2) {
	if (item == NULL) return;
	
	item->Prv_Display = UI_Display_Show;
	item->Prv_Graphic.Operate_Type = item->Prv_New ? G_Add : G_Modify;
	item->Prv_Graphic.Graphic_Type = Ref_Graphic_GType_Rect;
	item->Prv_Graphic.Start_X = X1;
	item->Prv_Graphic.Start_Y = Y1;
	item->Prv_Graphic.Details_D = X2;
	item->Prv_Graphic.Details_E = Y2;
	UI_Item_Update(item);
}

void UI_Item_DrawCircle(UI_Item *item, uint16_t X1, uint16_t Y1, uint16_t Radius) {
	if (item == NULL) return;
	
	item->Prv_Display = UI_Display_Show;
	item->Prv_Graphic.Operate_Type = item->Prv_New ? G_Add : G_Modify;
	item->Prv_Graphic.Graphic_Type = Ref_Graphic_GType_Circle;
	item->Prv_Graphic.Start_X = X1;
	item->Prv_Graphic.Start_Y = Y1;
	item->Prv_Graphic.Details_C = Radius;
	UI_Item_Update(item);
}

void UI_Item_DrawArc(UI_Item *item, uint16_t Center_X, uint16_t Center_Y, uint16_t Radius, float Arc_Length, float Rotation_Angle) {
	if (item == NULL) return;
	
	item->Prv_Display = UI_Display_Show;
	item->Prv_Graphic.Operate_Type = item->Prv_New ? G_Add : G_Modify;
	item->Prv_Graphic.Graphic_Type = Ref_Graphic_GType_Arc;
	item->Prv_Graphic.Start_X = Center_X;
	item->Prv_Graphic.Start_Y = Center_Y;
	item->Prv_Graphic.Details_C = 0;
	item->Prv_Graphic.Details_D = Radius;
	item->Prv_Graphic.Details_E = Radius;
	
	float actual_rotation = Rotation_Angle;
	while (actual_rotation < 0.0f) actual_rotation += 360.0f;
	while (actual_rotation >= 360.0f) actual_rotation -= 360.0f;
	
	float actual_end = actual_rotation + Arc_Length;
	while (actual_end < 0.0f) actual_end += 360.0f;
	while (actual_end >= 360.0f) actual_end -= 360.0f;
	
	item->Prv_Graphic.Details_A = (uint32_t)actual_rotation;
	item->Prv_Graphic.Details_B = (uint32_t)actual_end;
	UI_Item_Update(item);
}

void UI_Item_DrawString(UI_Item *item, const char *string, uint8_t Len, uint16_t Pos_X, uint16_t Pos_Y, uint16_t FontSize) {
	if (item == NULL || string == NULL) return;
	if (Len == 0) return;
	if (Len > 30) Len = 30;
	
	memcpy(item->Prv_String, string, Len);
	item->Prv_StringLen = Len;
	item->Prv_Display = UI_Display_Show;
	item->Prv_Graphic.Operate_Type = item->Prv_New ? G_Add : G_Modify;
	item->Prv_Graphic.Graphic_Type = Ref_Graphic_GType_Char;
	item->Prv_Graphic.Start_X = Pos_X;
	item->Prv_Graphic.Start_Y = Pos_Y;
	item->Prv_Graphic.Details_A = FontSize;
	item->Prv_Graphic.Details_B = item->Prv_StringLen;
	UI_Item_Update(item);
}

static void UI_Tx_osTimer_CbHandler(void *argument) {
	uint8_t Show_Count = 0;
	uint8_t String_Count = 0;

	if (LinkedListS_Size(&UI_UpdateQueue) == 0) return;

	LinkedListS_Node_t *Node = UI_UpdateQueue.BaseNode.next;
	if (Node == NULL) return;
	
	UI_Item *pItem = container_of(Node, UI_Item, Node_Update);
	if (pItem == NULL) {
		LinkedListS_Pop(&UI_UpdateQueue);
		return;
	}

	if (pItem->Prv_Graphic.Graphic_Type == Ref_Graphic_GType_Char) {
		memset(Buff_Graphic_Str.Data.str, 0, 30);
		memcpy(&Buff_Graphic_Str.Data.Graphic, &pItem->Prv_Graphic, sizeof(Ref_Graphic_t));
		memcpy(Buff_Graphic_Str.Data.str, pItem->Prv_String, pItem->Prv_StringLen);
		pItem->Prv_New = 0;
		LinkedListS_Pop(&UI_UpdateQueue);
		Buff_Graphic_Str.Header.Seq = Seq++;
		UI_SetExchHeader(&Buff_Graphic_Str.Data.ExchHeader);
		UI_Send(&Buff_Graphic_Str.Header, &Buff_Graphic_Str.CRC16);
		return;
	}
	
	Show_Count = 1;
	for (int i = 1; i < 7; i++) {
		Node = Node->next;
		if (Node == NULL) break;
		pItem = container_of(Node, UI_Item, Node_Update);
		if (pItem == NULL) break;
		
		if (pItem->Prv_Graphic.Graphic_Type == Ref_Graphic_GType_Char) {
			String_Count++;
			if (String_Count > 0) break;
		} else {
			Show_Count++;
		}
	}
	
	if (Show_Count >= 7) {
		for (int i = 0; i < 7; i++) {
			Node = UI_UpdateQueue.BaseNode.next;
			if (Node == NULL) break;
			pItem = container_of(Node, UI_Item, Node_Update);
			if (pItem == NULL) break;
			
			memcpy(&Buff_Graphic_7.Data.Graphic[i], &pItem->Prv_Graphic, sizeof(Ref_Graphic_t));
			pItem->Prv_New = 0;
			LinkedListS_Pop(&UI_UpdateQueue);
		}
		Buff_Graphic_7.Header.Seq = Seq++;
		UI_SetExchHeader(&Buff_Graphic_7.Data.ExchHeader);
		UI_Send(&Buff_Graphic_7.Header, &Buff_Graphic_7.CRC16);
		return;
	}
	
	if (Show_Count >= 5) {
		for (int i = 0; i < 5; i++) {
			Node = UI_UpdateQueue.BaseNode.next;
			if (Node == NULL) break;
			pItem = container_of(Node, UI_Item, Node_Update);
			if (pItem == NULL) break;
			
			memcpy(&Buff_Graphic_5.Data.Graphic[i], &pItem->Prv_Graphic, sizeof(Ref_Graphic_t));
			pItem->Prv_New = 0;
			LinkedListS_Pop(&UI_UpdateQueue);
		}
		Buff_Graphic_5.Header.Seq = Seq++;
		UI_SetExchHeader(&Buff_Graphic_5.Data.ExchHeader);
		UI_Send(&Buff_Graphic_5.Header, &Buff_Graphic_5.CRC16);
		return;
	}
	
	if (Show_Count >= 2) {
		for (int i = 0; i < 2; i++) {
			Node = UI_UpdateQueue.BaseNode.next;
			if (Node == NULL) break;
			pItem = container_of(Node, UI_Item, Node_Update);
			if (pItem == NULL) break;
			
			memcpy(&Buff_Graphic_2.Data.Graphic[i], &pItem->Prv_Graphic, sizeof(Ref_Graphic_t));
			pItem->Prv_New = 0;
			LinkedListS_Pop(&UI_UpdateQueue);
		}
		Buff_Graphic_2.Header.Seq = Seq++;
		UI_SetExchHeader(&Buff_Graphic_2.Data.ExchHeader);
		UI_Send(&Buff_Graphic_2.Header, &Buff_Graphic_2.CRC16);
		return;
	}
	
	memcpy(&Buff_Graphic_1.Data.Graphic, &pItem->Prv_Graphic, sizeof(Ref_Graphic_t));
	pItem->Prv_New = 0;
	LinkedListS_Pop(&UI_UpdateQueue);
	Buff_Graphic_1.Header.Seq = Seq++;
	UI_SetExchHeader(&Buff_Graphic_1.Data.ExchHeader);
	UI_Send(&Buff_Graphic_1.Header, &Buff_Graphic_1.CRC16);
}

static void UI_GlobalRefresh_osTimer_CbHandler(void *argument) {
	LinkedListS_Node_t *Node = UI_StorageItems.BaseNode.next;
	while (Node != NULL) {
		UI_Item *pItem = container_of(Node, UI_Item, Node_Storage);
		// if (pItem != NULL) {
		// 	pItem->Prv_New = SwitchAddModify;
		// 	UI_Item_Update(pItem);
		// }
		pItem->Prv_New = SwitchAddModify;
		UI_Item_Update(pItem);
		Node = Node->next;
	}
	SwitchAddModify ^= 1;
}

void UI_Backend_task(void)
{
	static uint16_t tx_count = 0;
	static uint16_t refresh_count = 0;
	
	UI_Backend_Init();
	osDelay(100);
	
	while (1) {
		tx_count++;
		refresh_count++;

		if (tx_count >= (TX_INTERVAL_MS / 20)) {
			UI_Tx_osTimer_CbHandler(NULL);
			tx_count = 0;
		}

		if (refresh_count >= (REFRESH_INTERVAL_MS / 20)) {
			UI_GlobalRefresh_osTimer_CbHandler(NULL);
			refresh_count = 0;
		}

		osDelay(20);
	}
}