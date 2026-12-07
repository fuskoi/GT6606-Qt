
#include "Common.h"
#include "log.h"
#include "ringfifo.h"
#define is_power_of_2(x) ((x) != 0&& (((x)&((x)-1)) == 0))		 //判断缓冲区大小是不是2的幂次方	
#define min(a,b) (((a) < (b)) ? (a) : (b))




// ringfifo.c - 安全版本,避免复杂的memcpy操作

#include "Common.h"
#include "log.h"
#include "ringfifo.h"
#define is_power_of_2(x) ((x) != 0&& (((x)&((x)-1)) == 0))
#define min(a,b) (((a) < (b)) ? (a) : (b))

struct kfifo* kfifo_init(unsigned int size)
{
    struct kfifo *fifo = NULL;
    pthread_mutexattr_t attr;
    
    if(!is_power_of_2(size)) {
        LOG(LOG_ERROR, "kfifo_init: size %u must be power of 2", size);
        return NULL;
    }
    
    fifo = (struct kfifo *)malloc(sizeof(struct kfifo));
    if(!fifo) {
        LOG(LOG_ERROR, "kfifo_init: malloc struct failed");
        return NULL;
    }
    
    memset(fifo, 0, sizeof(struct kfifo));
    
    // 初始化互斥锁属性
    if (pthread_mutexattr_init(&attr) != 0) {
        LOG(LOG_ERROR, "kfifo_init: mutexattr_init failed");
        free(fifo);
        return NULL;
    }
    
    // 设置互斥锁为错误检查类型
    if (pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_ERRORCHECK) != 0) {
        LOG(LOG_ERROR, "kfifo_init: settype failed");
        pthread_mutexattr_destroy(&attr);
        free(fifo);
        return NULL;
    }
    
    // 设置互斥锁为robust,这样当持有锁的线程死亡时,其他线程可以获得锁
    if (pthread_mutexattr_setrobust(&attr, PTHREAD_MUTEX_ROBUST) != 0) {
        LOG(LOG_ERROR, "kfifo_init: setrobust failed");
        pthread_mutexattr_destroy(&attr);
        free(fifo);
        return NULL;
    }
    
    // 初始化互斥锁
    if (pthread_mutex_init(&fifo->lock, &attr) != 0) {
        LOG(LOG_ERROR, "kfifo_init: mutex init failed");
        pthread_mutexattr_destroy(&attr);
        free(fifo);
        return NULL;
    }
    
    pthread_mutexattr_destroy(&attr);
    
    fifo->buffer = (unsigned char *)malloc(size);
    if(!fifo->buffer) {
        LOG(LOG_ERROR, "kfifo_init: malloc buffer failed");
        pthread_mutex_destroy(&fifo->lock);
        free(fifo);
        return NULL;
    }
    
    memset(fifo->buffer, 0, size);
    fifo->size = size;
    fifo->in = 0;
    fifo->out = 0;
    
    LOG(LOG_DEBUG, "kfifo_init: success, size=%u", size);
    return fifo;
}

/*
*函数名称:kfifo_put
*函数功能:向环形缓冲区写入数据 - 安全版本
*/
unsigned int kfifo_put(struct kfifo *fifo, const unsigned char *buffer, unsigned int len)
{
    unsigned int i, avail;
    
    if (!fifo || !buffer || !fifo->buffer) {
        LOG(LOG_ERROR, "kfifo_put: invalid parameters");
        return 0;
    }
    
    pthread_mutex_lock(&fifo->lock);
    
    avail = fifo->size - (fifo->in - fifo->out);
    if (len > avail) {
        LOG(LOG_WARNING, "kfifo_put: truncating %u to %u bytes", len, avail);
        len = avail;
    }
    
    // 安全写入：逐个字节复制
    for (i = 0; i < len; i++) {
        fifo->buffer[(fifo->in + i) & (fifo->size - 1)] = buffer[i];
    }
    fifo->in += len;
    
    pthread_mutex_unlock(&fifo->lock);
    return len;
}

/*
*函数名称:kfifo_get
*函数功能:从环形缓冲区读取数据 - 安全版本
*/
unsigned int kfifo_get(struct kfifo *fifo, unsigned char *buffer, unsigned int len)
{
    unsigned int i, avail;
    
    if (!fifo || !buffer || !fifo->buffer) {
        LOG(LOG_ERROR, "kfifo_get: invalid parameters");
        return 0;
    }
    
    pthread_mutex_lock(&fifo->lock);
    
    avail = fifo->in - fifo->out;
    if (avail == 0) {
        pthread_mutex_unlock(&fifo->lock);
        return 0;
    }
    
    if (len > avail) {
        len = avail;
    }
    
    // 安全读取：逐个字节复制
    for (i = 0; i < len; i++) {
        buffer[i] = fifo->buffer[(fifo->out + i) & (fifo->size - 1)];
    }
    fifo->out += len;
    
    pthread_mutex_unlock(&fifo->lock);
    return len;
}

/*
*函数名称:kfifo_preview
*函数功能:不出队的情况下查看缓冲区中的数据 - 安全版本
*/
unsigned int kfifo_preview(struct kfifo *fifo, unsigned char *buffer, unsigned int len)
{
    unsigned int i, avail;
    
    if (!fifo || !buffer || !fifo->buffer) {
        LOG(LOG_ERROR, "kfifo_preview: invalid parameters");
        return 0;
    }
    
    pthread_mutex_lock(&fifo->lock);
    
    avail = fifo->in - fifo->out;
    if (avail == 0) {
        pthread_mutex_unlock(&fifo->lock);
        return 0;
    }
    
    if (len > avail) {
        len = avail;
    }
    
    // 安全预览：逐个字节复制
    for (i = 0; i < len; i++) {
        buffer[i] = fifo->buffer[(fifo->out + i) & (fifo->size - 1)];
    }
    
    pthread_mutex_unlock(&fifo->lock);
    return len;
}


/*
*函数名称:kfifo_len
*函数功能:获取缓冲区的数据长度
*输   入:struct kfifo *fifo  缓冲区指针
*输   出:无
*返   回:缓冲区数据长度
*/
unsigned int kfifo_len(struct kfifo *fifo)
{
    unsigned int uLen = 0;
    
    if (!fifo) {
        return 0;
    }
    
    pthread_mutex_lock(&fifo->lock);
    uLen = fifo->in - fifo->out;
    pthread_mutex_unlock(&fifo->lock);
    
    return uLen;
}

/*
*函数名称:kfifo_lenLeft
*函数功能:缓冲区剩余数据数据长度
*输   入:struct kfifo *fifo  缓冲区指针
*输   出:无
*返   回:缓冲区数据长度
*/
unsigned int kfifo_lenLeft(struct kfifo *fifo)
{
    unsigned int uLeft = 0;
    
    if (!fifo) {
        return 0;
    }
    
    pthread_mutex_lock(&fifo->lock);
    uLeft = fifo->size - (fifo->in - fifo->out);
    pthread_mutex_unlock(&fifo->lock);
    
    return uLeft;
}

/*
*函数名称:kfifo_clear
*函数功能:清除缓冲区
*输   入:struct kfifo *fifo  缓冲区指针
*输   出:无
*返   回:无
*/
void kfifo_clear(struct kfifo *fifo)
{
    if (fifo == NULL) {
        return;
    }
    
    // 检查互斥锁是否已经初始化
    // 我们无法直接检查,但可以尝试安全地获取锁
    int lock_result = pthread_mutex_lock(&fifo->lock);
    if (lock_result != 0) {
        // 如果获取锁失败,可能互斥锁已损坏
        LOG(LOG_ERROR, "kfifo_clear: failed to acquire lock (errno=%d)", lock_result);
        return;  // 直接返回,不要尝试操作损坏的互斥锁
    }
    
    // 检查buffer是否存在
    if (fifo->buffer == NULL) {
        LOG(LOG_WARNING, "kfifo_clear: buffer is NULL, cannot clear");
        pthread_mutex_unlock(&fifo->lock);
        return;
    }
    
    fifo->in = fifo->out = 0;
    
    pthread_mutex_unlock(&fifo->lock);
}

/*
*函数名称:kfifo_free
*函数功能:释放环形缓冲区
*输   入:struct kfifo *fifo  缓冲区指针
*输   出:无
*返   回:无
*/
void kfifo_free(struct kfifo *fifo)
{
    if(!fifo)
    {
        return;
    }
    
    // 先获取锁,确保没有其他线程在使用
    pthread_mutex_lock(&fifo->lock);
    
    if(fifo->buffer)
    {
        free(fifo->buffer);
        fifo->buffer = NULL;
        LOG(LOG_DEBUG, "kfifo_free: buffer freed");
    }
    
    fifo->size = 0;
    fifo->in = 0;
    fifo->out = 0;
    
    pthread_mutex_unlock(&fifo->lock);
    pthread_mutex_destroy(&fifo->lock);
    
    free(fifo);
    LOG(LOG_DEBUG, "kfifo_free: complete");
}
/*
*函数名称:uartFindFrameHead
*函数功能:查找帧头
*输   入:KFIFO_ID fifo    要查找的缓冲区  uint8_t framehead1   帧头第1个字节   uint8_t framehead2 帧头第2个字节  
*输   出:无
*返   回:true - 找到相匹配的帧头   false - 没找到匹配的帧头
*/
bool uartFindFrameHead(KFIFO_ID fifo,uint8_t framehead1,uint8_t framehead2)
{
	bool flag = false;
	unsigned char ui8_head[2];
	//LOG(LOG_DEBUG ,"HEAD is %02x,head 2 is %02x",framehead1,framehead2);
	while (kfifo_len(fifo) > 4)
	{
		kfifo_preview(fifo, ui8_head, 2); 
		if ((ui8_head[0] == framehead1) && (ui8_head[1] == framehead2))
		{
			flag = true;
			break; 
		}
		else
		{
			kfifo_get(fifo, ui8_head, 1); 
		}
	}
	return flag;
}


/**
 * @brief 通过帧尾标识在FIFO中查找完整帧的长度
 * @param fifo FIFO句柄,用于存储串口接收的数据
 * @param tail 帧尾标识字节数组指针
 * @param taillen 帧尾标识的长度
 * @return 返回找到的完整帧长度,未找到则返回0
 * @note 函数会动态分配内存,请确保在使用结束后释放该内存。只有在找到正确的帧头之后才能使用这个函数
 */
int uartGetFrameLenbyTail(KFIFO_ID fifo,uint8_t * tail,uint8_t taillen)
{
	// 帧长度计数器和位置偏移量
	
	int frame_len = 0;
	int pos = 0;
	
	// 动态分配内存用于存储从FIFO预览的数据
	uint8_t * ptail = malloc(taillen);
	
	if (ptail == NULL) {
		return 0;
	}
	
	memset(ptail, 0, taillen);
	uint32_t fifolen = kfifo_len(fifo); 
	// 在FIFO中查找帧尾标识,直到找到匹配的帧尾或数据不足
	if (fifolen == 0 || fifolen < (uint32_t)taillen)
	{
		/* 数据不足一个帧尾：既不能比较也不能返回长度，直接放弃（避免 fifolen-3 下溢） */
		free(ptail);
		return 0;
	}
	
	uint8_t *tempbuffer= malloc(fifolen);
	if(tempbuffer == NULL)	
	{
		LOG(LOG_ERROR, "uartGetFrameLenbyTail: malloc failed");
		free(ptail);
		return 0;
	}
	kfifo_preview(fifo, tempbuffer, fifolen);	//	预览全部数据
	//LOG(LOG_DEBUG, "uartGetFrameLenbyTail: fifolen=%d", fifolen);
	//LOG_ARRAY(LOG_DEBUG, tempbuffer, fifolen,"%02x");
	while ((uint32_t)pos + (uint32_t)taillen <= fifolen)
	{
		memcpy(ptail, tempbuffer + pos, taillen);		
		// 比较预览数据与帧尾标识是否匹配
		if(memcmp(ptail, tail, taillen) == 0)
		{
			// 找到匹配的帧尾,计算帧总长度
			frame_len = pos + taillen;
			break;
		}
		else
		{
			//LOG(LOG_DEBUG, "uartGetFrameLenbyTail: not find tail,POS is %d",pos);
			pos ++;
		}
	}

	// 释放动态分配的内存
	free(ptail);
	free(tempbuffer);
	return frame_len;

}



uint8_t uartFindDeviceType(KFIFO_ID fifo,uint8_t type1head1,uint8_t type1head2,uint8_t type2head1,uint8_t type2head2)
{
	uint8_t  DeviceType = 0;
	unsigned char ui8_head[2];


	while (kfifo_len(fifo) > 4)
	{
		kfifo_preview(fifo, ui8_head, 2); 
		//LOG(LOG_INFO,"ui8_head");
		//LOG_ARRAY(LOG_INFO,ui8_head,2,"%02x");
		if ((ui8_head[0] == type1head1) && (ui8_head[1] == type1head2))
		{
			DeviceType = 1;
			break; 
		}
		else if ((ui8_head[0] == type2head1) && (ui8_head[1] == type2head2))
		{
			DeviceType = 2;
			break; 
		}
		else
		{
			kfifo_get(fifo, ui8_head, 1); 
		}
	}
	return DeviceType;
}





uint8_t uartFindMultiDevice(KFIFO_ID fifo,kfifo_head stfifohead)
{
	uint8_t  DeviceType = 0;
	unsigned char ui8_head[2];

	while (kfifo_len(fifo) > 4)
	{
		kfifo_preview(fifo, ui8_head, 2); 
		LOG(LOG_INFO,"ui8_head");
		LOG_ARRAY(LOG_INFO,ui8_head,2,"%02x");
		if ((ui8_head[0] == stfifohead.u8Head1_1) && (ui8_head[1] == stfifohead.u8Head1_2))
		{
			DeviceType = 1;
			break; 
		}
		else if ((ui8_head[0] == stfifohead.u8Head2_1) && (ui8_head[1] == stfifohead.u8Head2_2))
		{
			DeviceType = 2;
			break; 
		}
		else if((ui8_head[0] == stfifohead.u8Head3_1) && (ui8_head[1] == stfifohead.u8Head3_2))
		{
			DeviceType = 3;
			break; 
		}
		else if((ui8_head[0] == stfifohead.u8Head4_1) && (ui8_head[1] == stfifohead.u8Head4_2))
		{
			DeviceType = 4;
			break; 
		}
		else
		{
			kfifo_get(fifo, ui8_head, 1); 
		}
	}
	return DeviceType;
}