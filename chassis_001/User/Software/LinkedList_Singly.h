/**
 * @file LinkedList_Singly.h
 * @brief 单向链表
 * @attention 
 * @version 0.2
 * @date 2024-04-05
 * @author he
 *
 */
#ifndef __LinkedList_Singly_H
#define __LinkedList_Singly_H

#include "main.h"

#define container_of(ptr, type, member) ((type *)((char *)(ptr) - (uint32_t)(&((type *)0)->member)))

typedef struct LinkedListS_Node {
	struct LinkedListS_Node *next;
	uint8_t type;
} LinkedListS_Node_t;

typedef struct LinkedListS_t {
	LinkedListS_Node_t BaseNode;
	LinkedListS_Node_t *prvTail;
	uint32_t prvSize;
} LinkedListS_t;

void LinkedListS_Init(LinkedListS_t *list);
LinkedListS_Node_t* LinkedListS_FindPrev(LinkedListS_t *list, LinkedListS_Node_t *Target);
void LinkedListS_Insert_After(LinkedListS_t *list, LinkedListS_Node_t *Target, LinkedListS_Node_t *InsertNode);
void LinkedListS_Insert_Before(LinkedListS_t *list, LinkedListS_Node_t *Target, LinkedListS_Node_t *InsertNode);
void LinkedListS_Push(LinkedListS_t *list, LinkedListS_Node_t *Target);
void LinkedListS_Append(LinkedListS_t *list, LinkedListS_Node_t *Target);
void LinkedListS_MoveToTail(LinkedListS_t *list, LinkedListS_Node_t *Target);
void LinkedListS_Remove(LinkedListS_t *list, LinkedListS_Node_t *Target);
void LinkedListS_Pop(LinkedListS_t *list);
uint32_t LinkedListS_Size(LinkedListS_t *list);

#endif /* __LinkedList_Singly_H */

/**********************************END OF FILE*********************************/