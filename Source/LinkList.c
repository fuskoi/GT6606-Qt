#include "LinkList.h"
#include "log.h"
SLTNode* g_pDeepList;
SLTNode* g_pSectionList;




//打印链表
void SLTPrint(SLTNode** phead)
{
	SLTNode* cur = *phead;//定义指针指向头节点
	while (cur != NULL)//最后一个节点的next为空,cur等于空则说明遍历结束
	{
		LOG(LOG_DEBUG,"SLTPrint element is %08x deepth is %2x ",cur->data.u32Element, cur->data.u8Deepth);
		cur = cur->next;
	}
}

// 获取SLTNode链表的长度（节点数量）
int Size_SLTList(SLTNode* phead) {
    int count = 0;
    SLTNode* current = phead;
    
    while (current != NULL) {
        count++;
        current = current->next;
    }
    
    return count;
}
 
//创建新节点
SLTNode* SLTBuyNode(DeepthPara n)
{
	SLTNode* newnode = (SLTNode*)malloc(sizeof(SLTNode));//动态开辟一个节点大小的内存
	if (newnode == NULL)//内存开辟失败,则直接退出程序
	{
		perror("malloc");
		exit(1);
	}
	newnode->data = n;//将数据赋值给节点的数据域
	newnode->next = NULL;//为了确保链表末尾为空指针,所以创建的所有节点默认next为空
	return newnode;//将节点返回
}
 
//尾插
void SLTPushBack(SLTNode** pphead, DeepthPara n)
{
	assert(pphead);
	
	SLTNode* newnode = SLTBuyNode(n);//创建新节点
	if (*pphead == NULL)//头指针为空说明链表为空
	{
		//LOG(LOG_ERROR,"SLTPushBack pphead is  null\n");
		//链表为空,此时插入第一个元素,需要将头指针指向新节点,
		//而在函数内修改头指针就要传入头指针的地址,也就是二级指针
		*pphead = newnode;
	}
	else//链表不为空的情况
	{
		SLTNode* cur = *pphead;
		while (cur->next != NULL)//从头节点开始,循环遍历找到最后一个节点
		{
			cur = cur->next;
		}
		cur->next = newnode;//将新节点的地址赋值给最后一个节点的指针域
		LOG(LOG_DEBUG, "SLTPushBack SUCCESS");
	}
}
 
SLTNode* SLTFind(SLTNode* phead, DeepthPara n)
{
	SLTNode* cur = phead;
	while (cur != NULL)//遍历链表的所有节点
	{
		if (cur->data.u8Deepth == n.u8Deepth)//匹配成功,返回该节点的地址
		{
			return cur;
		}
		cur = cur->next;
	}
	return NULL;//没有找到,返回空指针
}
 
//指定位置之前插入
void SLTDestroy(SLTNode** pphead)
{
	assert(pphead);
	SLTNode* cur = *pphead;//从头节点开始遍历
	while (cur != NULL)
	{
		SLTNode* next = cur->next;//先记录下一个节点
		free(cur);//释放当前节点
		cur = next;//释放后,cur指向记录的节点
	}
	*pphead = NULL;//将头指针制空
}


