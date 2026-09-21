/**
 * @file Client_UI_JL.h
 * @brief JLUI 上层 UI 绘制任务 — 使用 Client_UI_Backend_JL API
 * @attention 对应原 Client_UI.c, 改用 JLUI 接口重写
 * @version 1.0
 * @date 2026-05-25
 * @author LNPU TCN
 * @copyright Copyright (c) LNPU TCN
 */
#ifndef __CLIENT_UI_JL_H
#define __CLIENT_UI_JL_H

#include "main.h"

#include "Client_UI_Backend_JL.h"

void JLUI_UI_Task(void);

#endif /* __CLIENT_UI_JL_H */

/*********************************END OF FILE*********************************/
