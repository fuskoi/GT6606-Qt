#ifndef _LINKLIST_H
#define _LINKLIST_H



#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include "WebSeriver.h"
 
//定义出路高度数据的单链表的节点
typedef struct SListNode
{
	DeepthPara data;//数据域
	struct SListNode* next;//指针域
}SLTNode;

/* 断面深度点链表接口（MeasureStateMachine 的断面深度点管理在用） */
//打印链表（调试输出）
void SLTPrint(SLTNode** phead);

int Size_SLTList(SLTNode *phead);

//创建新节点
SLTNode* SLTBuyNode(DeepthPara n);
 
//尾插
void SLTPushBack(SLTNode** pphead, DeepthPara n);
 
//查找
SLTNode* SLTFind(SLTNode* phead, DeepthPara n);
 
//销毁链表
void SLTDestroy(SLTNode** pphead);

#endif
