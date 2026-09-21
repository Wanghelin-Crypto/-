/**
 * @file LinkedList_Doubly.c
 * @brief 双向链表
 * @attention
 * @version 0.2
 * @date 2024-04-10
 * @author he
 *
 */
#include "LinkedList_Doubly.h"

void LinkedListD_Init(LinkedListD_t *list) {
	list->BaseNode.next = &list->BaseNode;
	list->BaseNode.prev = &list->BaseNode;
	list->BaseNode.type = 0;
	list->prvSize = 0;
}

void LinkedListD_Insert_Before(LinkedListD_t *list, LinkedListD_Node_t *Target, LinkedListD_Node_t *InsertNode) {
	if (Target == NULL || InsertNode == NULL) return;
	if (!(InsertNode->next == NULL || Target->next == Target)) return;
	if (!(InsertNode->prev == NULL || Target->prev == Target)) return;
	Target->prev->next = InsertNode;
	InsertNode->prev = Target->prev;
	Target->prev = InsertNode;
	InsertNode->next = Target;
	list->prvSize++;
}

void LinkedListD_Insert_After(LinkedListD_t *list, LinkedListD_Node_t *Target, LinkedListD_Node_t *InsertNode) {
	if (Target == NULL || InsertNode == NULL) return;
	if (!(InsertNode->next == NULL || Target->next == Target)) return;
	if (!(InsertNode->prev == NULL || Target->prev == Target)) return;
	Target->next->prev = InsertNode;
	InsertNode->next = Target->next;
	Target->next = InsertNode;
	InsertNode->prev = Target;
	list->prvSize++;
}

void LinkedListD_Append(LinkedListD_t *list, LinkedListD_Node_t *Target) {
	LinkedListD_Insert_Before(list, &list->BaseNode, Target);
}

void LinkedListD_Remove(LinkedListD_t *list, LinkedListD_Node_t *Target) {
	if (Target == NULL) return;
	if (Target->next == NULL || Target->next == Target) return;
	if (Target->prev == NULL || Target->prev == Target) return;
	Target->prev->next = Target->next;
	Target->next->prev = Target->prev;
	Target->prev = Target;
	Target->next = Target;
	list->prvSize--;
}

void LinkedListD_MoveToTail(LinkedListD_t *list, LinkedListD_Node_t *Target) {
	if (Target == list->BaseNode.prev) return;
	LinkedListD_Remove(list, Target);
	LinkedListD_Insert_Before(list, &list->BaseNode, Target);
}

void LinkedListD_Pop(LinkedListD_t *list) {
	LinkedListD_Remove(list, list->BaseNode.next);
}

uint32_t LinkedListD_Size(LinkedListD_t *list) {
	return list->prvSize;
}

/**********************************END OF FILE*********************************/