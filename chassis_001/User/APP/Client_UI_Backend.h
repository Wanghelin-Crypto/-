/**
 * @file Client_UI_Backend.h
 * @brief RoboMaster 裁判系统通信
 * @attention
 * @hardware H-V1 H-V2
 * @version 0.1
 * @date 2023-04-19
 * @author he
 * @copyright Copyright (c) LNPU TCN
 *
 */
#ifndef __Client_UI_Backend_H
#define __Client_UI_Backend_H

#include "main.h"

#include "Referee_Protocol.h"

#include "LinkedList_Singly.h"


#define GC_RedBule     Ref_Graphic_Color_RedBule  // 红蓝主色 红方为红色，蓝方为蓝色
#define GC_Yellow      Ref_Graphic_Color_Yellow   // 黄色
#define GC_Green       Ref_Graphic_Color_Green    // 绿色
#define GC_Orange      Ref_Graphic_Color_Orange   // 橙色
#define GC_Purple      Ref_Graphic_Color_Purple   // 紫红色
#define GC_Pink        Ref_Graphic_Color_Pink     // 粉色
#define GC_Cyan        Ref_Graphic_Color_Cyan     // 青色
#define GC_Black       Ref_Graphic_Color_Black    // 黑色
#define GC_White       Ref_Graphic_Color_White    // 白色

typedef enum {
    UI_Display_Hidden = 0,
    UI_Display_Show
} UI_Display_e;

typedef struct UI_Item {
    LinkedListS_Node_t Node_Storage;
    LinkedListS_Node_t Node_Update;
    uint32_t Prv_gIndex;
    UI_Display_e Prv_Display;
    Ref_Graphic_t Prv_Graphic;
    char Prv_String[30];
    uint8_t Prv_StringLen;
    uint8_t Prv_New;
} UI_Item;

/**
 * @brief  UI后端初始化函数
 * @note   初始化UI元素存储链表和更新队列链表
 */
void UI_Backend_Init(void);

/**
 * @brief  创建新的UI元素
 * @param  item: UI元素结构体指针
 * @param  Layer: 图层编号(0-9)
 * @note   为UI元素分配唯一索引并添加到存储链表中
 */
void UI_Item_New(UI_Item *item, uint8_t Layer);

/**
 * @brief  创建新的UI元素并设置基本参数
 * @param  item: UI元素结构体指针
 * @param  Layer: 图层编号(0-9)
 * @param  Color: 颜色代码(使用GC_宏定义)
 * @param  Width: 线条宽度(像素)
 * @note   在创建UI元素的同时设置颜色和宽度属性
 */
void UI_Item_NewWithParams(UI_Item *item, uint8_t Layer, uint8_t Color, uint16_t Width);

/**
 * @brief  创建新的UI元素并绘制字符串
 * @param  item: UI元素结构体指针
 * @param  Layer: 图层编号(0-9)
 * @param  Color: 颜色代码(使用GC_宏定义)
 * @param  Width: 线条宽度(像素)
 * @param  string: 字符串内容
 * @param  Len: 字符串长度(最大30字符)
 * @param  Pos_X: 起始X坐标(0-1919)
 * @param  Pos_Y: 起始Y坐标(0-1079)
 * @param  FontSize: 字体大小(像素)
 * @note   创建UI元素并立即显示指定字符串
 */
void UI_Item_NewWithString(UI_Item *item, uint8_t Layer, uint8_t Color, uint16_t Width, const char *string, uint8_t Len, uint16_t Pos_X, uint16_t Pos_Y, uint16_t FontSize);

/**
 * @brief  删除UI元素
 * @param  item: UI元素结构体指针
 * @note   从存储链表中移除UI元素并发送删除指令
 */
void UI_Item_Delete(UI_Item *item);

/**
 * @brief  设置UI元素的显示状态
 * @param  item: UI元素结构体指针
 * @param  isDisplay: 显示状态(UI_Display_Hidden隐藏/UI_Display_Show显示)
 * @note   控制UI元素在裁判系统界面上的显示或隐藏
 */
void UI_Item_SetDisplay(UI_Item *item, UI_Display_e isDisplay);

/**
 * @brief  设置UI元素的基本属性
 * @param  item: UI元素结构体指针
 * @param  Layer: 图层编号(0-9)
 * @param  Color: 颜色代码(使用GC_宏定义)
 * @param  Width: 线条宽度(像素)
 * @note   同时设置图层、颜色和宽度属性
 */
void UI_Item_SetBasic(UI_Item *item, uint8_t Layer, uint8_t Color, uint16_t Width);

/**
 * @brief  设置UI元素的颜色和宽度
 * @param  item: UI元素结构体指针
 * @param  Color: 颜色代码(使用GC_宏定义)
 * @param  Width: 线条宽度(像素)
 * @note   同时更新颜色和宽度属性
 */
void UI_Item_SetColorWidth(UI_Item *item, uint8_t Color, uint8_t Width);

/**
 * @brief  设置UI元素的图层
 * @param  item: UI元素结构体指针
 * @param  Layer: 图层编号(0-9)
 * @note   图层编号越大显示越靠前
 */
void UI_Item_SetLayer(UI_Item *item, uint8_t Layer);

/**
 * @brief  设置UI元素的颜色
 * @param  item: UI元素结构体指针
 * @param  Color: 颜色代码(使用GC_宏定义)
 */
void UI_Item_SetColor(UI_Item *item, uint8_t Color);

/**
 * @brief  设置UI元素的线条宽度
 * @param  item: UI元素结构体指针
 * @param  Width: 线条宽度(像素)
 */
void UI_Item_SetWidth(UI_Item *item, uint8_t Width);

/**
 * @brief  绘制直线
 * @param  item: UI元素结构体指针(需先调用UI_Item_New创建)
 * @param  X1: 起始点X坐标(0-1919)
 * @param  Y1: 起始点Y坐标(0-1079)
 * @param  X2: 终止点X坐标(0-1919)
 * @param  Y2: 终止点Y坐标(0-1079)
 * @note   必须先调用UI_Item_New或UI_Item_NewWithParams创建UI元素
 */
void UI_Item_DrawLine(UI_Item *item, uint16_t X1, uint16_t Y1, uint16_t X2, uint16_t Y2);

/**
 * @brief  绘制中心对称直线
 * @param  item: UI元素结构体指针(需先调用UI_Item_New创建)
 * @param  C_X: 中心点X坐标(0-1919)
 * @param  C_Y: 中心点Y坐标(0-1079)
 * @param  Length: 直线长度(像素)
 * @param  Angle: 直线角度(度,0-360)
 * @note   以指定中心点绘制指定长度和角度的直线
 */
void UI_Item_DrawCenterLine(UI_Item *item, uint16_t C_X, uint16_t C_Y, uint16_t Length, float Angle);

/**
 * @brief  绘制矩形
 * @param  item: UI元素结构体指针(需先调用UI_Item_New创建)
 * @param  X1: 左上角X坐标(0-1919)
 * @param  Y1: 左上角Y坐标(0-1079)
 * @param  X2: 右下角X坐标(0-1919)
 * @param  Y2: 右下角Y坐标(0-1079)
 * @note   绘制空心矩形边框
 */
void UI_Item_DrawRect(UI_Item *item, uint16_t X1, uint16_t Y1, uint16_t X2, uint16_t Y2);

/**
 * @brief  绘制圆形
 * @param  item: UI元素结构体指针(需先调用UI_Item_New创建)
 * @param  X1: 圆心X坐标(0-1919)
 * @param  Y1: 圆心Y坐标(0-1079)
 * @param  Radius: 圆半径(像素)
 * @note   绘制空心圆形边框
 */
void UI_Item_DrawCircle(UI_Item *item, uint16_t X1, uint16_t Y1, uint16_t Radius);

/**
 * @brief  绘制圆弧(不完全闭合的圆圈)
 * @param  item: UI元素结构体指针(需先调用UI_Item_New创建)
 * @param  Center_X: 圆心X坐标(0-1919)
 * @param  Center_Y: 圆心Y坐标(0-1079)
 * @param  Radius: 圆弧半径(像素)
 * @param  Arc_Length: 圆弧长度(度,0-360)
 * @param  Rotation_Angle: 旋转角度(度,0-360)
 * @note   绘制可变长度的圆弧，支持旋转
 *         - Arc_Length定义圆弧的长度
 *         - Rotation_Angle控制整体旋转角度，0度为初始位置
 *         - 角度会自动规范化到0-360度范围
 */
void UI_Item_DrawArc(UI_Item *item, uint16_t Center_X, uint16_t Center_Y, uint16_t Radius, float Arc_Length, float Rotation_Angle);

/**
 * @brief  绘制字符串
 * @param  item: UI元素结构体指针(需先调用UI_Item_New创建)
 * @param  string: 字符串内容
 * @param  Len: 字符串长度(最大30字符)
 * @param  Pos_X: 起始X坐标(0-1919)
 * @param  Pos_Y: 起始Y坐标(0-1079)
 * @param  FontSize: 字体大小(像素)
 * @note   在指定位置显示指定大小的字符串
 */
void UI_Item_DrawString(UI_Item *item, const char *string, uint8_t Len, uint16_t Pos_X, uint16_t Pos_Y, uint16_t FontSize);

/**
 * @brief  UI后端主任务函数
 * @note   定期发送UI更新指令到裁判系统,处理UI元素更新队列
 *        - 每100ms发送一次UI更新
 *        - 每2秒进行一次全局刷新
 */
void UI_Backend_task(void);

#endif /* __Client_UI_Backend_H */

/*********************************END OF FILE*********************************/