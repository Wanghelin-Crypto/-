/**
 * @file LinkedList_Singly.c
 * @brief 单向链表
 * @attention
 * @version 0.1
 * @date 2024-04-05
 * @author he
 *
 */
#include "LinkedList_Singly.h"

void LinkedListS_Init(LinkedListS_t *list) {
	list->BaseNode.next = NULL;
	list->BaseNode.type = 0;
	list->prvTail = &list->BaseNode;
	list->prvSize = 0;
}

LinkedListS_Node_t* LinkedListS_FindPrev(LinkedListS_t *list, LinkedListS_Node_t *Target) {
	LinkedListS_Node_t *Node = &list->BaseNode;
	while (Node->next != NULL) {
		if (Node->next == Target) {
			return Node;
		}
		Node = Node->next;
	}
	return NULL;
}

void LinkedListS_Insert_After(LinkedListS_t *list, LinkedListS_Node_t *Target, LinkedListS_Node_t *InsertNode) {
	if (Target == NULL || InsertNode == NULL) return;
	if (Target == list->prvTail) list->prvTail = InsertNode;
	InsertNode->next = Target->next;
	Target->next = InsertNode;
	list->prvSize++;
}

void LinkedListS_Insert_Before(LinkedListS_t *list, LinkedListS_Node_t *Target, LinkedListS_Node_t *InsertNode) {
	if (Target == NULL || InsertNode == NULL) return;
	if (Target == &list->BaseNode) return;
	LinkedListS_Node_t *Node = LinkedListS_FindPrev(list, Target);
	if (Node) LinkedListS_Insert_After(list, Node, InsertNode);
}

void LinkedListS_Push(LinkedListS_t *list, LinkedListS_Node_t *Target) {
	if (Target == NULL) return;
	LinkedListS_Insert_After(list, &list->BaseNode, Target);
}

void LinkedListS_Append(LinkedListS_t *list, LinkedListS_Node_t *Target) {
	if (Target == NULL) return;
	LinkedListS_Insert_After(list, list->prvTail, Target);
}

void LinkedListS_MoveToTail(LinkedListS_t *list, LinkedListS_Node_t *Target) {
	if (Target == NULL) return;
	if (Target == list->prvTail) return;
	if (!Target->next) {
		LinkedListS_Insert_After(list, list->prvTail, Target);
		return;
	}
	LinkedListS_Node_t *Node = LinkedListS_FindPrev(list, Target);
	if (Node) {
		Node->next = Target->next;
		LinkedListS_Insert_After(list, list->prvTail, Target);
	}
}

void LinkedListS_Remove(LinkedListS_t *list, LinkedListS_Node_t *Target) {
	if (Target == NULL) return;

	LinkedListS_Node_t *NodePrev = LinkedListS_FindPrev(list, Target);
	if (NodePrev == NULL) return;
	
	if (Target == list->prvTail) {
		list->prvTail = NodePrev;
		list->prvTail->next = NULL;
	} else {
		NodePrev->next = Target->next;
		Target->next = NULL;
	}
	list->prvSize--;
}

void LinkedListS_Pop(LinkedListS_t *list) {
	if (list->BaseNode.next == NULL) return;
	if (list->BaseNode.next->next == NULL) list->prvTail = &list->BaseNode;
	LinkedListS_Node_t *Node = list->BaseNode.next;
	list->BaseNode.next = list->BaseNode.next->next;
	Node->next = NULL;
	list->prvSize--;
}

uint32_t LinkedListS_Size(LinkedListS_t *list) {
	return list->prvSize;
}

/**********************************END OF FILE*********************************/