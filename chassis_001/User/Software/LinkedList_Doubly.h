/**
 * @file LinkedList_Doubly.h
 * @brief 双向链表
 * @attention
 * @version 0.2
 * @date 2024-04-10
 * @author he
 *
 */
#ifndef __LinkedList_Doubly_H
#define __LinkedList_Doubly_H

#include "main.h"

#define container_of(ptr, type, member) ((type *)((char *)(ptr) - (uint32_t)(&((type *)0)->member)))

typedef struct LinkedListD_Node_t {
	struct LinkedListD_Node_t *prev;
	struct LinkedListD_Node_t *next;
	uint8_t type;
} LinkedListD_Node_t;

typedef struct LinkedListD_t {
	LinkedListD_Node_t BaseNode;
	uint32_t prvSize;
} LinkedListD_t;

void LinkedListD_Init(LinkedListD_t *list);
void LinkedListD_Insert_Before(LinkedListD_t *list, LinkedListD_Node_t *Target, LinkedListD_Node_t *InsertNode);
void LinkedListD_Insert_After(LinkedListD_t *list, LinkedListD_Node_t *Target, LinkedListD_Node_t *InsertNode);
void LinkedListD_Append(LinkedListD_t *list, LinkedListD_Node_t *Target);
void LinkedListD_Remove(LinkedListD_t *list, LinkedListD_Node_t *Target);
void LinkedListD_MoveToTail(LinkedListD_t *list, LinkedListD_Node_t *Target);
void LinkedListD_Pop(LinkedListD_t *list);
uint32_t LinkedListD_Size(LinkedListD_t *list);

#endif /* __LinkedList_Doubly_H */

/**********************************END OF FILE*********************************/