/**
 * @file Client_UI_Backend_JL.h
 * @brief JLUI 纯C移植 — 裁判系统图形绘制接口 (33Hz, 中断发送)
 * @attention
 *   基于吉林大学 TARS_Go JLUI 库 (jlui.cpp) 改写为纯C版本。
 *   通过裁判系统串口协议将图形指令发送至操作手 PC 屏幕 (1920×1080)。
 *
 *   === 架构 ===
 *   上层应用 → Create/Set 修改图形属性 → 内部标记脏位
 *            → JLUI_Tick (33Hz) 扫描脏对象 → 打包为裁判协议包
 *            → UART 中断发送 → 裁判系统 → 操作手 PC
 *
 *   === 核心设计 ===
 *   - 静态数组管理图形对象 (最多 JLUI_TOTAL_COUNT=30 个)
 *   - Round-robin 脏标记扫描, 每次 Tick 最多发送 7 个非字符串图形
 *   - 字符串与普通图形交替发送, 避免字符串占用全部带宽
 *   - 中断方式发送 (HAL_UART_Transmit_IT), 不阻塞任务
 *   - 每 2 秒全局强制刷新, 防止丢包导致图形残留
 *
 *   === 使用步骤 ===
 *   1. JLUI_Init(mutex, sender_id, receiver_id)    初始化
 *   2. xTaskCreate(..., JLUI_Backend_Task, ...)    创建后端任务
 *   3. JLUI_CreateXxx(...)                          创建图形, 获取句柄
 *   4. JLUI_SetXxx(handle, ...)                     修改图形属性
 *   5. JLUI_Delete(handle)                          删除图形
 *
 * @version 1.0
 * @date 2026-05-25
 * @author LNPU TCN
 * @copyright Copyright (c) LNPU TCN
 */
#ifndef __CLIENT_UI_BACKEND_JL_H
#define __CLIENT_UI_BACKEND_JL_H

#include <stdint.h>
#include <stdbool.h>

/* ================================================================
 *  图形类型枚举
 *  对应裁判系统协议中的 Graphic_Type 字段 (3 bits)
 * ================================================================ */

typedef enum {
    JLUI_Type_Line    = 0,  /**< 直线   — 由两点确定 */
    JLUI_Type_Rect    = 1,  /**< 矩形   — 由左上角和右下角确定 */
    JLUI_Type_Circle  = 2,  /**< 正圆   — 由圆心和半径确定 */
    JLUI_Type_Ellipse = 3,  /**< 椭圆   — 由圆心和两个半轴确定 */
    JLUI_Type_Arc     = 4,  /**< 圆弧   — 由圆心、半轴、起止角度确定 */
    JLUI_Type_Float   = 5,  /**< 浮点数 — 显示浮点数值 (内部 ×1000 存储) */
    JLUI_Type_Int     = 6,  /**< 整型数 — 显示整型数值 */
    JLUI_Type_Str     = 7,  /**< 字符串 — 显示文本 (最多 30 字符) */
} JLUI_Type_e;

/* ================================================================
 *  颜色枚举
 *  对应裁判系统协议中的 Color 字段 (4 bits)
 *  注意: JLUI_Color_Team 在红方显示红色, 蓝方显示蓝色
 * ================================================================ */

typedef enum {
    JLUI_Color_Team    = 0,  /**< 红蓝主色 — 红方为红色, 蓝方为蓝色 */
    JLUI_Color_Yellow  = 1,  /**< 黄色 */
    JLUI_Color_Green   = 2,  /**< 绿色 */
    JLUI_Color_Orange  = 3,  /**< 橙色 */
    JLUI_Color_Magenta = 4,  /**< 紫红色 */
    JLUI_Color_Pink    = 5,  /**< 粉色 */
    JLUI_Color_Cyan    = 6,  /**< 青色 */
    JLUI_Color_Black   = 7,  /**< 黑色 */
    JLUI_Color_White   = 8,  /**< 白色 */
} JLUI_Color_e;

/* ================================================================
 *  错误码
 *  创建图形失败时返回以下负值
 * ================================================================ */

#define JLUI_NO_MORE_SPACE  (-1)  /**< 图形槽位已满, 无可用空间 (最大 30 个) */
#define JLUI_MUTEX_TIMEOUT  (-2)  /**< 互斥锁获取超时 (10ms) */

/* ================================================================
 *  图形句柄
 *  创建图形成功时返回 0 ~ 29 的有效索引
 *  失败时返回负值错误码 (见上方)
 *  所有 Set/Delete 操作均通过此句柄引用图形
 * ================================================================ */

typedef int32_t JLUI_Handle;

/* ================================================================
 *                       初始化
 * ================================================================ */

/**
 * @brief  初始化 JLUI 后端 (由 JLUI_Backend_Task 内部自动调用)
 * @note   互斥锁通过 extern uart10_mutexHandle 获取 (需在 freertos.c 中创建)
 *         发送者/接收者 ID 通过 Referee_Point() 动态获取
 *         如果裁判系统尚未就绪, 使用默认步兵 ID
 *         该函数可多次调用, 内部有 initialized 标志保护
 */
void JLUI_Init(void);

/* ================================================================
 *                     任务函数
 * ================================================================ */

/**
 * @brief  JLUI 后端任务 (可直接作为 FreeRTOS 任务函数)
 * @note   内部以 100Hz 循环 (osDelay(10)), TX 每 30ms 触发一次 (33Hz)
 *         每 2 秒执行一次全局刷新, 将所有可见图形重新标记为脏
 * @usage  xTaskCreate(JLUI_Backend_Task, "jlui_backend", 256, NULL, 2, NULL);
 */
void JLUI_Backend_Task(void);

/**
 * @brief  JLUI 单次 Tick (33Hz 调用)
 * @note   如果不想使用独立的 Backend_Task, 可在自己的循环中以约 30Hz 调用此函数
 *         Backend_Task 内部就是循环调用此函数 + 全局刷新
 */
void JLUI_Tick(void);

/* ================================================================
 *                     创建图形
 *
 *  通用参数说明:
 *    width    — 线条宽度 (像素, 1~1023)
 *    color    — 颜色 (JLUI_Color_e 枚举)
 *    layer    — 图层 (0~9, 数值越大越靠前)
 *    x / y    — 坐标 (像素, 0~1919 / 0~1079)
 *
 *  返回值:
 *    成功 → 0~29 的图形句柄 (JLUI_Handle)
 *    失败 → JLUI_NO_MORE_SPACE (-1) 或 JLUI_MUTEX_TIMEOUT (-2)
 * ================================================================ */

/**
 * @brief  创建直线
 * @param  x1, y1  起点坐标
 * @param  x2, y2  终点坐标
 */
JLUI_Handle JLUI_CreateLine(int width, JLUI_Color_e color, int layer,
                            int x1, int y1, int x2, int y2);

/**
 * @brief  创建矩形 (空心)
 * @param  x1, y1  左上角坐标
 * @param  x2, y2  右下角坐标
 */
JLUI_Handle JLUI_CreateRect(int width, JLUI_Color_e color, int layer,
                            int x1, int y1, int x2, int y2);

/**
 * @brief  创建正圆 (空心)
 * @param  x, y    圆心坐标
 * @param  radius  半径 (像素)
 */
JLUI_Handle JLUI_CreateCircle(int width, JLUI_Color_e color, int layer,
                              int x, int y, int radius);

/**
 * @brief  创建椭圆 (空心)
 * @param  x, y         圆心坐标
 * @param  xSemiaxis    X 轴半轴长度 (像素)
 * @param  ySemiaxis    Y 轴半轴长度 (像素)
 */
JLUI_Handle JLUI_CreateEllipse(int width, JLUI_Color_e color, int layer,
                               int x, int y, int xSemiaxis, int ySemiaxis);

/**
 * @brief  创建圆弧
 * @param  x, y         圆心坐标
 * @param  xSemiaxis    X 轴半轴长度 (像素)
 * @param  ySemiaxis    Y 轴半轴长度 (像素)
 * @param  startAngle   起始角度 (度, 0~360)
 * @param  endAngle     终止角度 (度, 0~360)
 */
JLUI_Handle JLUI_CreateArc(int width, JLUI_Color_e color, int layer,
                           int x, int y,
                           int xSemiaxis, int ySemiaxis,
                           int startAngle, int endAngle);

/**
 * @brief  创建浮点数显示
 * @param  fontSize  字体大小 (像素)
 * @param  value     显示的浮点数值
 * @note   内部转换为 ×1000 的整数存储, 精度约 0.001
 */
JLUI_Handle JLUI_CreateFloat(int width, JLUI_Color_e color, int layer,
                             int x, int y, int fontSize, float value);

/**
 * @brief  创建浮点数显示 (直接传入 ×1000 的整数值)
 * @param  fontSize  字体大小 (像素)
 * @param  value     已乘以 1000 的整数值 (如 3.14 → 3140)
 * @note   比 CreateFloat 更精确, 避免浮点转换丢失精度
 */
JLUI_Handle JLUI_CreateFloatWithInt(int width, JLUI_Color_e color, int layer,
                                    int x, int y, int fontSize, int value);

/**
 * @brief  创建整数显示
 * @param  fontSize  字体大小 (像素)
 * @param  value     显示的整数值
 */
JLUI_Handle JLUI_CreateInt(int width, JLUI_Color_e color, int layer,
                           int x, int y, int fontSize, int value);

/**
 * @brief  创建字符串显示
 * @param  fontSize  字体大小 (像素)
 * @param  str       字符串指针 (最多 30 字符, 超出部分截断)
 * @warning str 指向的内存必须在图形存活期间保持有效 (库不复制字符串)
 */
JLUI_Handle JLUI_CreateString(int width, JLUI_Color_e color, int layer,
                              int x, int y, int fontSize, const char *str);

/* ================================================================
 *                     修改图形属性
 *
 *  通用行为:
 *    - 如果新值与当前值相同, 函数直接返回 (不做任何操作)
 *    - 修改后在内部标记 dirty, 下一次 Tick 时自动发送到裁判系统
 *    - 操作均在互斥锁保护下进行, 可从不同任务调用
 * ================================================================ */

/**
 * @brief  设置图形可见性
 * @param  visible  true=显示, false=隐藏
 * @note   隐藏的图形不会被 Tick 发送, 但对象仍然存在, 可再次设为可见
 */
void JLUI_SetVisible(JLUI_Handle id, bool visible);

/**
 * @brief  修改图形颜色
 * @param  color  新的颜色 (JLUI_Color_e)
 */
void JLUI_SetColor(JLUI_Handle id, JLUI_Color_e color);

/**
 * @brief  修改线条宽度
 * @param  width  新的线宽 (像素)
 */
void JLUI_SetWidth(JLUI_Handle id, int width);

/**
 * @brief  修改文字类图形的字体大小
 * @param  fontSize  新的字体大小 (像素)
 * @note   仅对 Float / Int / String 类型有效
 */
void JLUI_SetFontSize(JLUI_Handle id, int fontSize);

/**
 * @brief  通知库字符串内容已变更 (字符串指针不变, 但指向的内容变了)
 * @note   当字符串缓冲区内容被直接修改 (而不是通过 SetString 换指针) 时调用
 *         例如: sprintf(buffer, "%d", value); JLUI_SetStringChanged(handle);
 */
void JLUI_SetStringChanged(JLUI_Handle id);

/**
 * @brief  移动图形到新坐标 (修改第一个坐标点)
 * @param  x, y  新的坐标
 * @note   对直线/矩形: 移动起点; 对圆/椭圆/弧: 移动圆心; 对文字: 移动起始位置
 */
void JLUI_MoveTo(JLUI_Handle id, int x, int y);

/**
 * @brief  移动图形的第二个坐标点
 * @param  x, y  新的第二坐标
 * @note   仅对直线和矩形有效 (移动终点/右下角)
 */
void JLUI_MoveP2To(JLUI_Handle id, int x, int y);

/**
 * @brief  修改圆的半径
 * @param  radius  新的半径 (像素)
 * @note   仅对正圆类型有效
 */
void JLUI_SetRadius(JLUI_Handle id, int radius);

/**
 * @brief  修改椭圆/圆弧的半轴长度
 * @param  xSemiaxis  新的 X 轴半轴 (像素)
 * @param  ySemiaxis  新的 Y 轴半轴 (像素)
 * @note   仅对椭圆和圆弧类型有效
 */
void JLUI_SetSemiaxis(JLUI_Handle id, int xSemiaxis, int ySemiaxis);

/**
 * @brief  修改圆弧的起始角度
 * @param  startAngle  起始角度 (度)
 * @note   仅对圆弧类型有效
 */
void JLUI_SetStartAngle(JLUI_Handle id, int startAngle);

/**
 * @brief  修改圆弧的终止角度
 * @param  endAngle  终止角度 (度)
 * @note   仅对圆弧类型有效
 */
void JLUI_SetEndAngle(JLUI_Handle id, int endAngle);

/**
 * @brief  修改浮点数的值
 * @param  value  新的浮点值 (内部 ×1000 存储, 精度约 0.001)
 * @note   仅对 Float 类型有效
 */
void JLUI_SetFloat(JLUI_Handle id, float value);

/**
 * @brief  修改浮点数的值 (直接传入 ×1000 的整数)
 * @param  value  已乘以 1000 的整数值
 * @note   比 SetFloat 更精确, 避免浮点转换丢失精度
 */
void JLUI_SetFloatWithInt(JLUI_Handle id, int value);

/**
 * @brief  修改整数的值
 * @param  value  新的整数值
 * @note   仅对 Int 类型有效
 */
void JLUI_SetInt(JLUI_Handle id, int value);

/**
 * @brief  修改字符串内容 (更换字符串指针)
 * @param  str  新的字符串指针 (最多 30 字符)
 * @warning str 指向的内存必须在图形存活期间保持有效
 */
void JLUI_SetString(JLUI_Handle id, const char *str);

/**
 * @brief  修改字符串内容 (指定长度, 不依赖 '\0' 结尾)
 * @param  str     字符串指针
 * @param  length  字符串长度 (超过 30 会被截断)
 * @note   适用于非 '\0' 结尾的字符数组
 */
void JLUI_SetStringWithLength(JLUI_Handle id, const char *str, int length);

/* ================================================================
 *                     删除图形
 * ================================================================ */

/**
 * @brief  删除单个图形
 * @param  id  图形句柄
 * @note   标记为删除后, 下一次 Tick 会向裁判系统发送删除指令, 并释放槽位
 */
void JLUI_Delete(JLUI_Handle id);

/**
 * @brief  删除所有图形
 * @note   将所有有效图形标记为删除, 下一次 Tick 逐个发送删除指令
 *         注意: 未使用裁判系统的一次性全删命令, 而是逐个标记删除
 */
void JLUI_DeleteAll(void);

#endif /* __CLIENT_UI_BACKEND_JL_H */

/*********************************END OF FILE*********************************/
