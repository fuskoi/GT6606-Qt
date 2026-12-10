#include "WebSeriver.h"
#include "Encoder.h"
#include "CRC.h"
#include "AMPSTechMotor.h"
#include <math.h>
#include "Relay.h"
#include "sensor_proc.h"
#include <sys/reboot.h>
#include "timer_manager.h"
#include "log.h"
#include "Delta_Motor.h"
#include "SL651_2014.h"
#include "task_queue.h"
#include "WaterLevel.h"
#include "dma_5213.h"
#include "MeasureStateMachine.h"
#include "simple_measure.h"
#include "zigbee_Data_proc.h"
#include "UartProcess.h"
#include "Coulomb.h"
#include "send_queue.h"
#include "dacai.h"
//#include "PID.h"    
#include "MeasurementDataStore.h"
#include "UM982.h"
#include <sys/inotify.h>
int32_t g_i32GetWaterFrameCount = 0;
int32_t g_i32GetfishLimitFrameCount = 0;
uint32_t  g_final_u32WaterFlow = 0;
DOWN_COMMAND_GROUP g_stDownCommandGroup;  //下行接收命令
UP_COMMAND_GROUP g_stUpCommandGroup;		//上行发送命令      
float g_fAirHight;  //空气高度
/*全局变量区*/
SetSection g_stSection;//断面信息
SetSection_new g_stSection_new; 
SetCableway g_stSetCableway;//缆道参数
AutoMeasure g_stAutoMeasure;//自动测量参数
ROTATOR_CONFIG g_stRotatorConfig;	//转子参数
ElemDeepth g_DeepthPara;//各个元素深度参数
uint32_t g_u32waterLevel = 0;//水位
uint32_t g_WebSendWaterLevel = 1000000;//服务器发送的水位
ReportState g_stReportState;		//状态报告
int16_t g_i16CarReportEncoderFishHigh = 0; //小车上报编码器垂线高度
MeasureMode g_ChoosedMode;//选择的测量模式
struct _ResultPara g_stResultPara;//测量结果参数
uint8_t g_u8Mode = 0;
NotouchSpeedData g_stAutoNCSArray[MAX_LINE_NUM];//自动非接触测流数据
AutoMudsData g_stAutoMudsArray[MAX_LINE_NUM];//自动测沙数据
AutoADCPData g_stAutoADCPArray[MAX_LINE_NUM];//单波束ADCP自动流量
AutoRotatorData g_stAutoRotatorArray[MAX_LINE_NUM];//转子自动流量
CurrMudsData g_stCurrMudsArray[MAX_LINE_NUM];//泥沙即时数据
ReportManuRotatorBody g_stManuRotatorResultBody;
WaterFlowPara g_stWaterFLowPara[MAX_LINE_NUM];// 流量参数
uint32_t g_u32CurrentCommandSerial; // 当前命令序号
int16_t g_i16FishHeightBase = 0;
/* uint8_t g_GetResultFlag = 0;
uint8_t g_TimeoutFlag = 0;
SLTNode* cur = NULL; */

uint8_t	g_u8sendStatuscount = 0;
UpgradeState g_upgradeState = {0};
bool g_b8IsmeasureingFlag = false;
float g_fCarManualZeroOffset = 0.0f;        // 小车零位修正


// 超时定义
#define UPGRADE_TIMEOUT_SEC     60
#define UPGRADE_ACK_RETRY_SEC   20
#define UPGRADE_MAX_RETRY       3
static pthread_mutex_t g_upgrade_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_upgrade_monitor_thread = 0;          // 监控线程ID
static int  g_upgrade_monitor_exit = 0;            // 线程退出标志
static pthread_mutex_t g_upgrade_monitor_mutex = PTHREAD_MUTEX_INITIALIZER; // 保护线程控制变量

PassbyUpgradeState g_passbyState = {0};
static pthread_mutex_t g_passby_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_passby_monitor_thread = 0;
static int g_passby_monitor_exit = 0;
static pthread_mutex_t g_passby_monitor_mutex = PTHREAD_MUTEX_INITIALIZER;

/* ---- 运行日志上报：等待服务器 WEB_REPORT_GETLOG(GETLOGREPORT) 逐包回执 ----
 * dtudata_proc.c 的 RecCommandProc 收到回执时调用 LogReportHandleAck() 唤醒上报线程。
 * 使用独立回执组,避免与 g_stFrameResponse / ADCP 状态帧互踩。 */
static pthread_mutex_t g_log_report_ack_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_log_report_ack_cond  = PTHREAD_COND_INITIALIZER;
static bool     g_log_report_ack_pending = false;   // 是否正在等待日志回执
static uint16_t g_log_report_wait_seri   = 0xFFFF;  // 期望回执的包序号
static bool     g_log_report_ack_ok      = false;   // 是否收到匹配回执
static bool     g_log_report_busy        = false;   // 是否已有一次日志上报在进行

#define PASSBY_UPGRADE_TIMEOUT 60   // 超时阈值（秒）



/**
 * @brief 计算编码器的周长
 * 
 * 根据编码器的直径计算其周长,使用公式：周长 = 直径 × π
 * 
 * @param encoderDm 编码器的直径
 * @return 返回编码器的周长
 */
float GenerateEncodercircumference(float encoderDm)
{
    
    #ifdef CAR_DEVICE
    encoderDm = g_stTyls_config.fFishEncoderDm;
    //encoderDm = 8.30;
    //encoderDm = 12.30;
    #endif
    LOG(LOG_DEBUG, "GenerateEncodercircumference,encoderDm IS %.02f",encoderDm);
    return (float)(encoderDm) * M_PI;
}


/*
*函数名称:SetSectionPara
*函数功能:设置断面参数,将断面参数保存到duanmian.data文件中,起始字节是断面序号
*输   入: uint8_t *pData  接收数据     ,   uint16_t u16datalen   数据长度
*输   出: SetSection  *pstSection 断面参数
*返   回: SUCCESS - 成功  ERROR - 错误
*/

int SetSectionPara(uint8_t *pData,SetSection  *pstSection,uint16_t u16datalen)
{
	int ret = ERROR;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/duanmian.data",strlen("/duanmian.data"));
	if (pData == NULL || pstSection == NULL || u16datalen > sizeof(*pstSection))
	{
		LOG(LOG_ERROR, "[断面参数] 数据长度 %u 超出结构体 %u,拒绝写入",
		    u16datalen, (unsigned)sizeof(*pstSection));
		return ERROR;
	}
	printf("SectionDataLen is %d\n",u16datalen);
	memcpy(pstSection,pData,u16datalen);
	int i = 0;
	printf("pdata is :");
	for(i = 0;i< u16datalen;i++)
	{
		printf(" %02x",pData[i]);
	}
	printf("\npstSection->u16SectionNum is %d\n",swap_u16( pstSection->u16SectionNum));
    FILE* pFile = fopen(FileDir,"wb+");
    if(NULL != pFile)
    {
        ret = fwrite(pData,1,u16datalen,pFile);
		LOG(LOG_INFO,"Set Section file write uint8_ts is %d",ret);
        fclose(pFile);
		return SUCCESS;
    }
    else
    {
        LOG(LOG_ERROR,"open duanmian file error");
		return ERROR;
    }
	
}


/*
*函数名称:ReadSectionPara
*函数功能:读取断面参数,将读取到的参数保存在pstSection中,读取到的字节以断面序号开始
*输   入: 无
*输   出:  SectionPara *pstSection)
*返   回: SUCCESS - 成功  ERROR - 错误
*/
int ReadSectionPara(SetSection *pstSection)
{
	int ret = ERROR;
	int i = 0;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/duanmian.data",strlen("/duanmian.data"));
    FILE* pFile = fopen(FileDir,"rb");
    if(NULL != pFile)
    {
		int file_size;   //保存文件字符数
    	char* tmp;       //将文件内容读到此指针位置
		fseek(pFile, 0, SEEK_END);      //将文件指针指向该文件的最后
		file_size = ftell(pFile);       //根据指针位置,此时可以算出文件的字符数
		printf("file_size %d\n", file_size);
		tmp = (char*)malloc(file_size * sizeof(char) + 1); //根据文件大小为tmp动态分配空间
		memset(tmp, '\0', file_size * sizeof(char));  //初始化此控件内容,否则可能会有乱码
		fseek(pFile, 0, SEEK_SET);                 //重新将指针指向文件首部
		IGNORE_RESULT(fread(tmp, sizeof(char), file_size, pFile)); //开始读取整个文件
		printf("duanmian.data is");

		for(i= 0;i< file_size;i++)
		{
			printf(" %02x",tmp[i]);
		}
		printf("\n");
		fclose(pFile);
		
		{
			size_t dst_off = (size_t)((uint8_t*)&pstSection->u16SectionSeri - (uint8_t*)pstSection);
			if (file_size <= 0 || (size_t)file_size > sizeof(*pstSection) - dst_off)
			{
				LOG(LOG_ERROR, "[断面参数] 文件长度 %d 超出结构体,拒载", file_size);
				free(tmp);
				return ERROR;
			}
		}
		memcpy(&pstSection->u16SectionSeri,tmp,file_size);
		printf("SectionNum is %04x\n",pstSection->u16SectionNum);
	
		for(i = 0;i< (pstSection->u16SectionNum) && i < MAX_LINE_NUM;i++)
		{
			printf("pstSection->stSection[%d].u32StartDestence is %08x\n",i,( pstSection->stSection[i].u32StartDestence));
		}
		free(tmp);
		tmp = NULL;
		ret = SUCCESS;
    }
	else
	{
		LOG(LOG_ERROR,"open duanmian file error");
		
	}
	return ret;
}


/*
*函数名称:SetSectionPara
*函数功能:设置断面参数,将断面参数保存到duanmian.data文件中,起始字节是断面序号
*输   入: uint8_t *pData  接收数据     ,   uint16_t u16datalen   数据长度
*输   出: SetSection  *pstSection 断面参数
*返   回: SUCCESS - 成功  ERROR - 错误
*/

int SetSectionPara_new(uint8_t *pData,SetSection_new  *pstSection,uint16_t u16datalen)
{
	int ret = ERROR;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/duanmian_new.data",strlen("/duanmian_new.data"));
	if (pData == NULL || pstSection == NULL || u16datalen > sizeof(*pstSection))
	{
		LOG(LOG_ERROR, "[断面参数] 数据长度 %u 超出结构体 %u,拒绝写入",
		    u16datalen, (unsigned)sizeof(*pstSection));
		return ERROR;
	}
	printf("SectionDataLen is %d\n",u16datalen);
	memcpy(pstSection,pData,u16datalen);
	int i = 0;
	printf("pdata is :");
	for(i = 0;i< u16datalen;i++)
	{
		printf(" %02x",pData[i]);
	}
	printf("\npstSection->u16SectionNum is %d\n",swap_u16( pstSection->u16SectionNum));
    FILE* pFile = fopen(FileDir,"wb+");
    if(NULL != pFile)
    {
        ret = fwrite(pData,1,u16datalen,pFile);
		LOG(LOG_INFO,"[断面参数] 设置断面参数 %s",ret == SUCCESS?"成功":"失败");
        fclose(pFile);
		return SUCCESS;
    }
    else
    {
        LOG(LOG_ERROR,"[断面参数] 设置断面参数打开失败");
		return ERROR;
    }
	
}


/*
*函数名称:ReadSectionPara
*函数功能:读取断面参数,将读取到的参数保存在pstSection中,读取到的字节以断面序号开始
*输   入: 无
*输   出:  SectionPara *pstSection)
*返   回: SUCCESS - 成功  ERROR - 错误
*/
int ReadSectionPara_new(SetSection_new *pstSection)
{
	int ret = ERROR;
	int i = 0;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/duanmian_new.data",strlen("/duanmian_new.data"));
    FILE* pFile = fopen(FileDir,"rb");
    if(NULL != pFile)
    {
		int file_size;   //保存文件字符数
    	char* tmp;       //将文件内容读到此指针位置
		fseek(pFile, 0, SEEK_END);      //将文件指针指向该文件的最后
		file_size = ftell(pFile);       //根据指针位置,此时可以算出文件的字符数
		printf("file_size %d\n", file_size);
		tmp = (char*)malloc(file_size * sizeof(char) + 1); //根据文件大小为tmp动态分配空间
		memset(tmp, '\0', file_size * sizeof(char));  //初始化此控件内容,否则可能会有乱码
		fseek(pFile, 0, SEEK_SET);                 //重新将指针指向文件首部
		IGNORE_RESULT(fread(tmp, sizeof(char), file_size, pFile)); //开始读取整个文件
		printf("duanmian_new.data is");

		for(i= 0;i< file_size;i++)
		{
			printf(" %02x",tmp[i]);
		}
		printf("\n");
		fclose(pFile);
		
		{
			size_t dst_off = (size_t)((uint8_t*)&pstSection->u16SectionSeri - (uint8_t*)pstSection);
			if (file_size <= 0 || (size_t)file_size > sizeof(*pstSection) - dst_off)
			{
				LOG(LOG_ERROR, "[断面参数] 文件长度 %d 超出结构体,拒载", file_size);
				free(tmp);
				return ERROR;
			}
		}
		memcpy(&pstSection->u16SectionSeri,tmp,file_size);
		LOG(LOG_DEBUG,"[断面参数] 断面参数测线数量 %d",pstSection->u16SectionNum);
	
		for(i = 0;i< (pstSection->u16SectionNum) && i < MAX_LINE_NUM;i++)
		{
			LOG(LOG_DEBUG,"[断面参数] 断面测线[%d] 起点距 %d cm,行车距离 %d cm",i,( pstSection->stSection[i].u32StartDestence),pstSection->stSection[i].i32CableLength);
		}
		free(tmp);
		tmp = NULL;
		ret = SUCCESS;
    }
	else
	{
		LOG(LOG_ERROR,"[断面参数] 本地加载断面参数失败,请下发断面参数");
		
	}
	return ret;
}




/*
*函数名称:SetCablewayPara
*函数功能:设置缆道参数,将缆道参数保存在landao.data中,初始字节从缆车高度开始
*输   入: uint8_t *pData  接收数据     ,   uint16_t u16datalen   数据长度
*输   出:  SetCableway    *pstSetCableway,  缆道参数
*返   回: SUCCESS - 成功  ERROR - 错误
*/
int SetCablewayPara(uint8_t *pData,SetCableway  *pstSetCableway,uint16_t u16datalen)
{
	int ret = ERROR;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/landao.data",strlen("/landao.data"));
	if (pData == NULL || pstSetCableway == NULL || u16datalen > sizeof(*pstSetCableway))
	{
		LOG(LOG_ERROR, "[缆道参数] 数据长度 %u 超出结构体 %u,拒绝写入",
		    u16datalen, (unsigned)sizeof(*pstSetCableway));
		return ERROR;
	}
	memcpy(pstSetCableway,pData,u16datalen);
    FILE* pFile = fopen(FileDir,"wb+");
    if(NULL != pFile)
    {
        ret = fwrite(pData,1,u16datalen,pFile);
		LOG(LOG_INFO,"write Cableway uint8_ts is %d",ret);
        fclose(pFile);
		return SUCCESS;
    }
    else
    {
        LOG(LOG_ERROR,"open landao file error");
		return ERROR;
    }

}


/*
*函数名称:ReadCablewayPara
*函数功能:读取缆道参数
*输   入: 无
*输   出:  SetCableway *pstSetCableway
*返   回: SUCCESS - 成功  ERROR - 错误
*/
int ReadCablewayPara(SetCableway *pstSetCableway)
{
	int ret = ERROR;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/landao.data",strlen("/landao.data"));
    FILE* pFile = fopen(FileDir,"rb");
    if(NULL != pFile)
    {
		int file_size;   //保存文件字符数
    	char* tmp;       //将文件内容读到此指针位置
		fseek(pFile, 0, SEEK_END);      //将文件指针指向该文件的最后
		file_size = ftell(pFile);       //根据指针位置,此时可以算出文件的字符数
		printf("file_size %d\n", file_size);
		tmp = (char*)malloc(file_size * sizeof(char) + 1); //根据文件大小为tmp动态分配空间
		memset(tmp, '\0', file_size * sizeof(char));  //初始化此控件内容,否则可能会有乱码
		fseek(pFile, 0, SEEK_SET);                 //重新将指针指向文件首部
		IGNORE_RESULT(fread(tmp, sizeof(char), file_size, pFile)); //开始读取整个文件
		LOG(LOG_DEBUG,"[缆道参数] 本地加载缆道参数成功");
		LOG_ARRAY(LOG_DEBUG,tmp,file_size,"%02x");
		fclose(pFile);
		
		if (file_size < (int)sizeof(SetCableWayBody))
		{
			LOG(LOG_ERROR,"[缆道参数] 文件长度 %d 小于缆道参数结构 %u,拒载",
			    file_size, (unsigned)sizeof(SetCableWayBody));
			free(tmp);
			return ERROR;
		}
		memcpy(&pstSetCableway->stSetCablewayBody,tmp,sizeof(SetCableWayBody));
		/* printf("Read cableway para 16HoriWheelDm is %04x\n",swap_u16( pstSetCableway->stSetCablewayBody.u16HoriWheelDm));
		printf("Read cableway para 16VeriWheelDm is %04x\n",swap_u16( pstSetCableway->stSetCablewayBody.u16VeriWheelDm));
		printf("Read cableway para HoriEncoderDm is %04x\n",swap_u16( pstSetCableway->stSetCablewayBody.u16HoriEncoderDm));
		printf("Read cableway para VeriEncoderDm is %04x\n",swap_u16( pstSetCableway->stSetCablewayBody.u16VeriEncoderDm));
		printf("Read cableway para CableHight is %08x\n",swap_u32( pstSetCableway->stSetCablewayBody.u32CableHight));
		printf("orgional data is %08x\n",pstSetCableway->stSetCablewayBody.u32CableHight); */
		ret = SUCCESS;
		free(tmp);
		tmp = NULL;
    }
	else
	{
		LOG(LOG_ERROR,"[缆道参数] 本地缆道参数文件加载失败,必须下发缆道参数");	
	}
	return ret;
}


/*
*函数名称:SetAutoMeasurePara
*函数功能:设置自动测量参数,将自动测量参数保存在automeasure.data中,初始字节从自动运行参数序列号开始
*输   入: uint8_t *pData  接收数据     ,   uint16_t u16datalen   数据长度
*输   出: AutoMeasure  *pstAutoMeasure,  自动测量参数
*返   回: SUCCESS - 成功  ERROR - 错误
*/
int SetAutoMeasurePara(uint8_t *pData,AutoMeasure  *pstAutoMeasure,uint16_t u16datalen)
{

	int ret = ERROR;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/automeasure.data",strlen("/automeasure.data"));
	/* 长度校验：远程下发的长度不可信，防止溢出 g_stAutoMeasure（复审 C9） */
	if (pstAutoMeasure == NULL || u16datalen > sizeof(AutoMeasure))
	{
		LOG(LOG_ERROR, "SetAutoMeasurePara: bad length %u (max %u)",
		    (unsigned)u16datalen, (unsigned)sizeof(AutoMeasure));
		return ERROR;
	}
	memcpy(pstAutoMeasure,pData,u16datalen);
    FILE* pFile = fopen(FileDir,"wb+");
    if(NULL != pFile)
    {
        ret = fwrite(pData,1,u16datalen,pFile);
		LOG(LOG_INFO,"automeasure write  uint8_ts is %d",ret);
        fclose(pFile);
		return SUCCESS;
    }
    else
    {
        LOG(LOG_ERROR,"open automeasure file error");
		return ERROR;
    }
}


/*
*函数名称:ReadCablewayPara
*函数功能:读取缆道参数
*输   入: 无
*输   出:  SetCableway *pstSetCableway
*返   回: SUCCESS - 成功  ERROR - 错误
*/
int ReadAutoMeasurePara(AutoMeasure  *pstAutoMeasure)
{
	int ret = ERROR;
	int tempModeNum = 0;//用于循环条件
	MeasureMode modeArray[MAX_MODE_NUM];//模式数组
	MeasureLine lineArray[MAX_LINE_NUM];//测线数组
    char FileDir[256];
    memset(FileDir,0,256);
	uint32_t u32offset = 0;  //数据偏移量
	uint16_t u16GetLineNum = 0;//从文件读取到的测量数量
	memset(&modeArray,0,sizeof(MeasureMode) * MAX_MODE_NUM);
	memset(&lineArray,0, sizeof(MeasureLine) * MAX_LINE_NUM);
    GetAppDir(FileDir);
    strncat(FileDir,"/automeasure.data",strlen("/automeasure.data"));
    FILE* pFile = fopen(FileDir,"rb");
    if(NULL != pFile)
    {
		int file_size;   //保存文件字符数
    	char* tmp;       //将文件内容读到此指针位置
		fseek(pFile, 0, SEEK_END);      //将文件指针指向该文件的最后
		file_size = ftell(pFile);       //根据指针位置,此时可以算出文件的字符数
		tmp = (char*)malloc(file_size * sizeof(char) + 1); //根据文件大小为tmp动态分配空间
		memset(tmp, '\0', file_size * sizeof(char));  //初始化此控件内容,否则可能会有乱码
		fseek(pFile, 0, SEEK_SET);                 //重新将指针指向文件首部
		IGNORE_RESULT(fread(tmp, sizeof(char), file_size, pFile)); //开始读取文件全部内容
		LOG(LOG_DEBUG,"automeasure.data  file_size is %d,data is ",file_size);
		LOG_ARRAY(LOG_DEBUG,tmp,file_size,"%02x");
		
		fclose(pFile);
		u32offset = sizeof(pstAutoMeasure->stAutoMeaHead.u16ParaSeri) + sizeof(pstAutoMeasure->stAutoMeaHead.u8ModeNum);//
		memcpy((uint8_t *)&pstAutoMeasure->stAutoMeaHead.u16ParaSeri,tmp,u32offset);
		LOG(LOG_DEBUG,"[自动测流参数] 读取测流模式数量 %d",pstAutoMeasure->stAutoMeaHead.u8ModeNum);

		for(tempModeNum = 0;tempModeNum < pstAutoMeasure->stAutoMeaHead.u8ModeNum;tempModeNum ++)
		{
			//累计偏移量 =自动测量参数头部信息 +                每个模式测线数量 * 测线要素所占字节 + 模式头部信息所占字节 *模式数量
			u32offset += u16GetLineNum * sizeof(MeasureLine)  + sizeof(MeasureModeHead) * (tempModeNum );
			//复制数据到模式头部信息
			memcpy((uint8_t*)&pstAutoMeasure->stMode[tempModeNum].stMeaModeHead,tmp + u32offset,sizeof(MeasureModeHead));			
			u16GetLineNum = ( pstAutoMeasure->stMode[tempModeNum].stMeaModeHead.u16LineNum);
			LOG(LOG_DEBUG,"[自动测流参数] 模式序号[%d] 测线数量 %d",tempModeNum, u16GetLineNum);
			//复制数据到模式测线信息
			memcpy((uint8_t*)&pstAutoMeasure->stMode[tempModeNum].stLine,tmp + u32offset + sizeof(MeasureModeHead),sizeof(MeasureLine) * u16GetLineNum);
			int i = 0;
			for(i = 0;i< u16GetLineNum;i++)
			{
				LOG(LOG_DEBUG,"[自动测流参数] 模式序号[%d] 测线序号[%d] 起点距  %d,测量要素 %08x",tempModeNum,i,
                    (pstAutoMeasure->stMode[tempModeNum].stLine[i].i32StartDistance),
                    (pstAutoMeasure->stMode[tempModeNum].stLine[i].u32MeaElement)
                );
			}
		}
		free(tmp);
		tmp = NULL;
		ret = SUCCESS;
		
    }
	else
	{
		LOG(LOG_ERROR,"[自动测量参数] 本地加载自动测量参数文件失败,请下发自动测量参数\n");
		
	}
	return ret;
}



/*
*函数名称:sendSpeedAndSectionSeir
*函数功能:发送测流和断面序号
*输   入:无
*输   出:无
*返   回:无
*/
void sendSpeedAndSectionSeir(void * arg)
{
    ReportMesureSeri reposeri;

    reposeri.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    reposeri.stCommandHead.u32CommandLen = sizeof(ReportMesureSeri) + 3;
    memcpy(reposeri.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID)) ;
    reposeri.stCommandHead.u32Command = REPORT_MEASUREANDSECTION_SERI;
	
    //reposeri.stCommandHead.u32CommandSeri = swap_u32(reposeri.stCommandHead.u32CommandSeri);
    //reposeri.stCommandHead.u32CommandLen = swap_u32(reposeri.stCommandHead.u32CommandLen);
    //reposeri.stCommandHead.u32Command = swap_u32(reposeri.stCommandHead.u32Command);
    reposeri.u16SectionSeri= g_stSection_new.u16SectionSeri;// swap_u16( g_stSection.u16SectionSeri);
    reposeri.u16SpeedSeri = g_stAutoMeasure.stAutoMeaHead.u16ParaSeri;//swap_u16( g_stAutoMeasure.stAutoMeaHead.u16ParaSeri);
    SendWeb_ICD_Data(UP_EXPAND_CODE,(uint8_t * )&reposeri,sizeof(ReportMesureSeri),SD_RTU_ID,SD_RTU_ID);
    LOG(LOG_DEBUG,"Send Section Seri is %04x,SpeedPara Seri is %04x ",( g_stSection_new.u16SectionSeri),( g_stAutoMeasure.stAutoMeaHead.u16ParaSeri));


}


/*
*函数名称:SendStatusFrame
*函数功能:发送状态信息
*输   入:无
*输   出:无
*返   回:无
*/
void  SendStatusFrame(void * arg)
{
    if(g_upgradeState.is_upgrading == true || g_passbyState.is_upgrading == true)
    {
        return ;
    }
    g_u8sendStatuscount ++;
    if(g_stReportState.u8HoriCtrlState == IS_RUNNING_STATE || g_stReportState.u8VeriCtrlState == IS_RUNNING_STATE || g_u8sendStatuscount == 10)
    {
        ReportState stReStatus;
        g_u8sendStatuscount = 0;
        memcpy(&stReStatus,&g_stReportState,sizeof(ReportState));
        stReStatus.stCommandHead.u32CommandSeri = g_u32CommansSeri;
        stReStatus.stCommandHead.u32CommandLen = sizeof(ReportState) + 4;
        memcpy(stReStatus.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID)) ;
        stReStatus.stCommandHead.u32Command = REPORT_STATE;
        //stReStatus.u32CurWaterLevel = g_stReportState.u32CurWaterLevel;
        stReStatus.u32CurWaterLevel  = g_u32waterLevel;
        
       
        LOG(LOG_DEBUG,"SendStatusFrame ,datalen is %d,fish postion is %d",sizeof(ReportState),g_stReportState.i16FishToCarhight);
		//#ifdef RTU_DEVICE

        SendWeb_ICD_Data(UP_EXPAND_CODE,(uint8_t * )&stReStatus,sizeof(ReportState),SD_RTU_ID,SD_WEB_ID);
		//#else
		//SendDataToDes()
		//#endif


	}
}


void SendStatusFrame_fish(void * arg)
{
    if(g_upgradeState.is_upgrading == true || g_passbyState.is_upgrading == true)
    {
        return ;
    }
    ReportState stReStatus;
    g_u8sendStatuscount = 0;
    memcpy(&stReStatus,&g_stReportState,sizeof(ReportState));
    stReStatus.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stReStatus.stCommandHead.u32CommandLen = sizeof(ReportState) + sizeof (SeriverCommandTail);
    memcpy(stReStatus.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID)) ;
    stReStatus.stCommandHead.u32Command = REPORT_STATE;
    stReStatus.u16CarVol = 0;
    stReStatus.u16FishVol = g_stReportState.u16FishVol;
    stReStatus.i32CarHoriDist = 0;
    stReStatus.i16CarVeriHight = 0;
    stReStatus.i16FishToCarhight = 0;
    stReStatus.u16FishInwaterDeep = 0;
    stReStatus.u16HoriCarSpeed = 0;
    stReStatus.u16VeriUpSpeed = 0;
    stReStatus.u16Current = 0;
    stReStatus.u8Mode = 0;
    stReStatus.u8HoriCtrlState = 0;
    stReStatus.u8VeriCtrlState = 0;
    stReStatus.u16FishVol =  (uint16_t)(g_u16voltage /100);//290;
    if(stReStatus.u16FishVol < 100)
    {
        g_stUpCommandGroup.stBasicState.u8FishState = VOLTAGE_LOW_STATE;
    }
    else
    {
        g_stUpCommandGroup.stBasicState.u8FishState = NORMAL_STATE;
    }
    stReStatus.u8FishState = g_stUpCommandGroup.stBasicState.u8FishState; 
    stReStatus.u32CurWaterLevel  =0;
    
    LOG(LOG_DEBUG,"SendStatusFrame ,fish voltsge is %.02f v,state is  %d",(float)stReStatus.u16FishVol / 10,stReStatus.u8FishState);
    
    SendDataToDes((uint8_t * )&stReStatus,sizeof(ReportState),SD_FISH_ID,SD_CAR_ID);
		
}
void SendStatusFrame_car(void * arg)
{
    if(g_upgradeState.is_upgrading == true || g_passbyState.is_upgrading == true)
    {
        return ;
    }
    ReportState stReStatus;
    g_u8sendStatuscount = 0;
    memcpy(&stReStatus,&g_stReportState,sizeof(ReportState));
    stReStatus.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stReStatus.stCommandHead.u32CommandLen = sizeof(ReportState) + sizeof(SeriverCommandTail);
    memcpy(stReStatus.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID)) ;
    stReStatus.stCommandHead.u32Command = REPORT_STATE;
    stReStatus.i32CarHoriDist = 0;
    stReStatus.i16CarVeriHight = g_stEncoderPara.fFishTotalSpace  ;
    stReStatus.i16FishToCarhight = g_stEncoderPara.fFishTotalSpace ;
    //stReStatus.u16FishInwaterDeep = g_stEncoderPara.fFishTotalSpace  - g_u32waterLevel + 20;
    stReStatus.u16HoriCarSpeed = 0;
    stReStatus.u16VeriUpSpeed = 0;
    stReStatus.u16Current = 0;
    stReStatus.u8Mode = 0;
    stReStatus.u8HoriCtrlState = 0;
    stReStatus.u8VeriCtrlState = 0;
    
    stReStatus.u8FishState = g_stReportState.u8FishState; 
    
    
    stReStatus.u32CurWaterLevel  =0;
    stReStatus.u8Soc =   g_stCoulombData.u8Soc;
    stReStatus.u16CarVol =  g_stCoulombData.u16Voltage; 
    stReStatus.u16Current = g_stCoulombData.u16Current;
    stReStatus.u8ChargeState = g_stCoulombData.u8ChargeState;
    LOG(LOG_DEBUG,"SendStatusFrame ,datalen is %d,fish postion is %f,fish voltage is %d",sizeof(ReportState),g_stEncoderPara.fFishTotalSpace,stReStatus.u16FishVol);
    
    SendDataToDes((uint8_t * )&stReStatus,sizeof(ReportState),SD_CAR_ID,SD_DRIVE_ID);
}

void SendStatusFrame_drive(void * arg)
{
    if(g_upgradeState.is_upgrading == true || g_passbyState.is_upgrading == true)
    {
        return ;
    }
    (void)GetCurrentWaterLevel();                        /* 仅需触发一次水位刷新 */
    (void)calculate_catenary_depth(g_stEncoderPara.fCarTotalSpace);
    ReportState stReStatus;
    g_u8sendStatuscount = 0;
    memcpy(&stReStatus,&g_stReportState,sizeof(ReportState));
    stReStatus.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stReStatus.stCommandHead.u32CommandLen = sizeof(ReportState);
    memcpy(stReStatus.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID));
    stReStatus.stCommandHead.u32Command = REPORT_STATE;

    // ========== 原点限位触发时清零所有水平偏移 ==========
    if (g_stDIStatusFlag.u8Original_flag == 1 || is_Motor_OriginalLimited()) {
        if (g_fCarManualZeroOffset != 0 || g_fCarManualInputOffset != 0) {
            g_fCarManualZeroOffset = 0;
            g_fCarManualInputOffset = 0;
            LOG(LOG_INFO, "Original limit triggered, reset car position offsets (zero offset and input offset)");
        }
    }

    // ========== 上限位触发时清除垂直清零效果 ==========
    if (is_Motor_UpLimited()) {
        if (g_manual_air_height_enable != 0) {
            g_manual_air_height_enable = 0;
            LOG(LOG_INFO, "Up limit triggered, clear manual air height mode, auto surface detection restored");
        }
    }

    // ==================== 水平位置（应用手动零点偏移和手动输入偏移） ====================
    float rawCarPos = g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes;
    float carPos = rawCarPos - g_fCarManualZeroOffset - g_fCarManualInputOffset;
    stReStatus.i32CarHoriDist = (int32_t)carPos;

    // ==================== 铅鱼高度（原始值,不偏移） ====================
    float fishHeight = (float)g_i16CarReportEncoderFishHigh;
    stReStatus.i16CarVeriHight = (int16_t)fishHeight;
    stReStatus.i16FishToCarhight = (int16_t)fishHeight;

    /* ==================== 水面/触底标志的状态维护 ====================
       现场特性：水面信号、触底信号都是"接触瞬间发一次"的事件型脉冲（CAR 发完即清零），
       DRIVE 侧把"是否在水中"当状态量用，因此必须自己维护：
       1) 出水兜底：铅鱼已高于空高 SURFACE_CLEAR_MARGIN_CM 以上（收顶/提升），
          说明早已离开水面；若收顶过程漏掉"上升出水"脉冲，标志会一直保持 1，
          下次找水面就会被误判成"起始就在水下"。
       2) 自动空高只认"入水上升沿"(0->1) 更新一次。
          原来写成 while(flag==1) 每秒都把空高覆盖成当前铅鱼高度，
          结果入水深恒为 0、水面基准跟着铅鱼往下走。
       3) 触底是瞬时事件：保持一帧（约 1 秒）后清掉，避免永久"定格"为 1。 */
    #define SURFACE_CLEAR_MARGIN_CM   50.0f

    if (g_stDIStatusFlag.u8UP_WaterSurface_flag == 1 &&
        g_fAirHight > 0.0f &&
        fishHeight < (g_fAirHight - SURFACE_CLEAR_MARGIN_CM))
    {
        g_stDIStatusFlag.u8UP_WaterSurface_flag = 0;
        LOG(LOG_INFO, "Fish above water by %.0f cm, clear in-water flag (h=%.0f air=%.0f)",
            (double)(g_fAirHight - fishHeight), (double)fishHeight, (double)g_fAirHight);
    }

    {
        static uint8_t s_last_surface_flag = 0;
        uint8_t cur_surface = g_stDIStatusFlag.u8UP_WaterSurface_flag;

        if (cur_surface == 1 && s_last_surface_flag == 0 && g_manual_air_height_enable == 0)
        {
            g_fAirHight = (float)g_i16CarReportEncoderFishHigh;
            LOG(LOG_INFO, "Auto surface detection: air height updated to %.2f cm (edge)", (double)g_fAirHight);
        }
        s_last_surface_flag = cur_surface;
    }

    // ==================== 入水深度（基于空高 g_fAirHight） ====================
    int inwater = 0;
    if ((g_stDIStatusFlag.u8UP_WaterSurface_flag == 1) || (g_manual_air_height_enable == 1)) {
        inwater = (int)(fishHeight - g_fAirHight);
        if (inwater < 0) inwater = 0;
    }
    stReStatus.u16FishInwaterDeep = (uint16_t)inwater;

    /* 触底脉冲只保持这一帧：本帧上报用完就清，避免永久为 1 */
    g_stDIStatusFlag.u8Traditional_Bottom_limit_flag = 0;

    if(g_LocationType == RTK_LOCATION_MODE)
    {
        stReStatus.i16CableSag = (int16_t) calculate_sag((float)g_stTyls_config.u16Main_Tower_high,
                                (float)g_stTyls_config.Secondary_Towe_high,
                                (float)g_stSetCableway.stSetCablewayBody.u32MaxDistance,
                                g_stEncoderPara.fCableSag,
                                g_stEncoderPara.fCarTotalSpace);
    }

    stReStatus.u8Mode = GetCurrentMode();
    stReStatus.u16HoriCarSpeed = g_stUpCommandGroup.stBasicState.u16HoriCarSpeed;
    stReStatus.u16VeriUpSpeed = g_stUpCommandGroup.stBasicState.u16VeriUpSpeed;

    if (g_LocationType == RTK_LOCATION_MODE && 
        (GetFixStatusDescription() < FIX_STATUS_FIXED || !is_base_point_valid_threadsafe())) {
        stReStatus.u8HoriCtrlState = IS_LOW_FIXSTATE_ERROR;
        LOG(LOG_ERROR, "RTK IS_LOW_FIXSTATE_ERROR");
    } 
    else 
    {
        stReStatus.u8HoriCtrlState = g_stUpCommandGroup.stBasicState.u8HoriCtrlState;
    }

    stReStatus.u8VeriCtrlState = g_stUpCommandGroup.stBasicState.u8VeriCtrlState;

    if(g_stTyls_config.u8Fish_type == TRADITION_FISH)
    {
        stReStatus.u8FishState = NORMAL_STATE; 
    }
    else
    {
        if(g_stErrorState.bWaterFlagError)
        {
            stReStatus.u8FishState  = IS_ERROR_STATE;
        }
        else
        {
            stReStatus.u8FishState = g_stReportState.u8FishState;
        }
    }
    g_car_voltage = g_stReportState.u16CarVol;
    /* 测量状态：简化引擎启用时用 SimpleMeasure 的运行状态。
       旧状态机休眠时 g_measureCtx.u8MeasureState 恒为 0，会让 RTU 侧
       "测量中拒绝动作类命令"的判断永远失效。 */
    if (g_stTyls_config.u8MeasureEngine == 1)
    {
        stReStatus.u8Measuretate = SimpleMeasure_IsRunning() ? MEASURE_RUNNING : MEASURE_IDLE;
    }
    else
    {
        stReStatus.u8Measuretate = g_measureCtx.u8MeasureState;
    }
    stReStatus.u16RTUVol = (uint16_t)(g_fRelay_RtuVoltage *10);
    stReStatus.u8Car_driver_state = g_u8Relay_1_state;
    stReStatus.u8Fish_driver_state =g_u8Relay_2_state;
    /* if(g_stErrorState.bFishLimitError)
    {
        stReStatus.u8VeriCtrlState  = ERROR_STATE;
    }
    else
    {
        stReStatus.u8VeriCtrlState = g_stReportState.u8VeriCtrlState;
    } */
    

    LOG(LOG_DEBUG,"SendStatusFrame ,car position is %d,rec fish postion is %d,stReStatus.i16CableSag is %d",stReStatus.i32CarHoriDist,g_i16CarReportEncoderFishHigh,stReStatus.i16CableSag);
    
    SendDataToDes((uint8_t * )&stReStatus,sizeof(ReportState),SD_DRIVE_ID,SD_RTU_ID);
}




/*
*函数名称:SwitchoperaMode
*函数功能:切换控制模式
*输   入: uint8_t *pData  接收到的数据,uint16_t u16datalen 数据长度
*输   出:  无
*返   回: SUCCESS - 成功  ERROR - 错误
*/
int SwitchoperaMode(void * arg)
{
    if (arg == NULL) 
    {
        SendExecutionResult(0,0,PARAM_ERROR,PARAM_ERROR,SD_DRIVE_ID,SD_RTU_ID);
        return ERROR;
    }
    CommandProcParam *pParam = (CommandProcParam *)arg;

	SwitchMode *pSwitchParam = (SwitchMode *)pParam->pData;

	uint8_t u8Mode = pSwitchParam->u8Mode;
	
	
	LOG(LOG_DEBUG,"SwitchoperaMode  mode is %02x",u8Mode);
	pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.ZigBee_up].logic_mutex);
	g_u8Mode = u8Mode;
	pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.ZigBee_up].logic_mutex);
    SendExecutionResult(pSwitchParam->stCommandHead.u32Command,pSwitchParam->stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
	return SUCCESS;

}

//前往拉偏地点任务函数
void Goto_Mount_posHandler(void *arg)
{
    if (arg == NULL) 
    {
        SendExecutionResult(0,0,PARAM_ERROR,PARAM_ERROR,SD_DRIVE_ID,SD_RTU_ID);
        return ;
    }
    CommandProcParam *pParam = (CommandProcParam *)arg;

	Goto_Mount_pos *pmountParam = (Goto_Mount_pos *)pParam->pData;
    SendExecutionResult(pmountParam->stCommandHead.u32Command,pmountParam->stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
	int32_t  i32CarAimPos = pmountParam->i32CarAimPos;
    uint16_t  u16FishAimPos = pmountParam->u16FishAimPos;
	LOG(LOG_DEBUG,"Goto_Mount_posHandler car aim : %08x,fish aim : %04x",i32CarAimPos,u16FishAimPos);
    Fish_up();
    sleep(5);
    carMovetopoint(i32CarAimPos);
    sleep(5);
    fishMovetoPoint((int16_t)u16FishAimPos);
   
}

uint8_t GetCurrentMode()
{
    uint8_t u8Mode = 0;
    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.ZigBee_up].logic_mutex);
	u8Mode =   g_u8Mode ;
	pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.ZigBee_up].logic_mutex);
    return u8Mode;

}



/*
*函数名称:Fish_up
*函数功能:收起铅鱼
*输   入:无
*输   出:无
*返   回:SUCCESS - 成功     ERROR  - 错误
*/


void Fish_up()
{
	const int timeout = 30 * 60 *1000;    //设置超时时间为10分钟
    int ret = SUCCESS;
    long start_time = get_current_time_ms();  // 获取开始时间
    bool timeout_occurred = false;            // 超时标志
    int touchCount = 0;
    sleep(1);
    Relay_MotorUnbreak(RELAY_COM1_ADDR);
    #ifdef AMPS_MOTOR
        AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_fish, (AMPS_BWD)*(FISH_RPM * 10));
    #elif defined(DATLA_MOTOR)
        Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, DETLA_UP);  // 上升
    #endif

    mSleep(50);
    while (1)
    {
        // 检查是否超时
        long current_time = get_current_time_ms();
        if (current_time - start_time > timeout) {
            timeout_occurred = true;
            LOG(LOG_ERROR, "Fish_up operation timed out after %ld ms!", current_time - start_time);
            break;
        }
        // if(current_time - start_time > 3000 * 2)
        // {   
        //     if(resend_count > 3)
        //     {
                
        //         LOG(LOG_ERROR, "Fish_up error after %d times!", resend_count);
        //         resend_count = 0;
        //         Detla_motor_Stop(MOTOR_FISH,SPEED_1);
        //         Relay_MotorBreak(RELAY_COM1_ADDR);
        //         return ;
        //     }
        //     else
        //     {
        //         if(fabs(fFishCurPosition - fFishPrePosition) < 1)
        //         {
        //             LOG(LOG_ERROR, "Fish_up operation havent move,retry %d times",resend_count);
        //             Relay_MotorUnbreak(RELAY_COM1_ADDR);
        //             #ifdef AMPS_MOTOR
        //                 AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_fish, (AMPS_BWD)*(FISH_RPM * 10));
        //             #elif defined(DATLA_MOTOR)
        //                 Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, DETLA_UP);  // 上升
        //             #endif
        //             resend_count ++;
        //         }

        //     }

        // }
        if (1 == g_stDIStatusFlag.u8Top_limit_flag || g_stDIStatusFlag.u8Top_limit_flag_drive || g_stDIStatusFlag.u8Fish_Emergency_flag || is_Motor_UpLimited())  // 触碰到上限位
        {
            touchCount ++;
            if(touchCount > 5)
            {
                touchCount = 0;
                break;
            }
            else
            {
                mSleep(10);
            }
        }
        
        // 定期记录状态（每秒记录一次）
        static long last_log_time = 0;
        if (current_time - last_log_time > 1000) {
            LOG(LOG_INFO, "Fish is uping... [Elapsed: %ld ms, Limit: %d]", 
                current_time - start_time, g_stDIStatusFlag.u8Top_limit_flag);
            last_log_time = current_time;
        }
        
        mSleep(50);
		/*此时读取限位状态需要根据车上的主机发回的数据判断 */
    }

    mSleep(50);
#ifdef AMPS_MOTOR
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_fish);
#elif defined(DATLA_MOTOR)
    Detla_motor_Stop(MOTOR_FISH,SPEED_1);
#endif
   
    Relay_MotorBreak(RELAY_COM1_ADDR);
    
    g_stDIStatusFlag.u8Top_limit_flag = 0;
    g_stDIStatusFlag.u8Top_limit_flag_drive = 0;


	
    //ResetEncoder(g_stDeviceAddr.u8Encoder_fish);
    
    
    // 处理超时情况
    if (timeout_occurred) {
        // 执行超时恢复操作
        
        
        // 可能的恢复操作：
        // 1. 重试机制
        // 2. 安全停止所有相关设备
        // 3. 通知监控系统
        
        ret = DEAL_TIMEOUT;
    }
    
    LOG(LOG_DEBUG, "fish_up end, Fish stop, ret is %d", ret);
    return;
}



void  Car_Goback_Home()
{
    
    const int timeout = 25 * 60 *1000;    //设置超时时间为25分钟
    int ret = SUCCESS;
    long start_time = get_current_time_ms();  // 获取开始时间
    bool timeout_occurred = false;            // 超时标志
    int resend_count = 0;
    float fCarPrePosition = g_stEncoderPara.fCarTotalSpace;
    sleep(1);
    
#ifdef AMPS_MOTOR
    AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_car, (AMPS_BWD)*(FISH_RPM * 10));
#elif defined(DATLA_MOTOR)
    Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, DETLA_BACKWARD);  // 后退
#endif
    Relay_MotorUnbreak(RELAY_COM0_ADDR);

    mSleep(50);
    LOG(LOG_DEBUG, "car goback home start");
    while (1)
    {
        // 检查是否超时
        long current_time = get_current_time_ms();
        float fCarCurPosition = g_stEncoderPara.fCarTotalSpace;
        if (current_time - start_time > timeout || resend_count >5) 
        {
            timeout_occurred = true;
            resend_count = 0;
            LOG(LOG_ERROR, "car goback home operation timed out after %ld ms!", current_time - start_time);
            break;
        }
        
        if(current_time - start_time > 30000)
        {   
            if(resend_count > 5)
            {
                
                LOG(LOG_ERROR, "car goback home  error after %d times!", resend_count);
                resend_count = 0;
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                return ;
            }
            else
            {
                
                if(fabs(fCarCurPosition - fCarPrePosition) < 1)
                {
                    LOG(LOG_ERROR, "car goback home  operation havent move,retry %d times", resend_count);
                    Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, DETLA_BACKWARD);  // 后退
                   
                    Relay_MotorUnbreak(RELAY_COM0_ADDR);
                    resend_count ++;
                }
                else
                {
                    resend_count = 0;
                }
            }
        }
        
        if (1 == g_stDIStatusFlag.u8Original_flag  || g_stDIStatusFlag.u8Car_Emergency_flag || is_Motor_OriginalLimited())  // 触碰到原点限位
        {
            mSleep(10);
            if (1 == g_stDIStatusFlag.u8Original_flag || g_stDIStatusFlag.u8Car_Emergency_flag || is_Motor_OriginalLimited())  // 消抖
            {
                LOG(LOG_DEBUG,"car goback home touch original limit");
                break;
            }
        }

        
        // 定期记录状态（每秒记录一次）
        static long last_log_time = 0;
        if (current_time - last_log_time > 1000) {
            LOG(LOG_INFO, "car is going home... [Elapsed: %ld ms, Limit: %d]", 
                current_time - start_time, g_stDIStatusFlag.u8Top_limit_flag);
            last_log_time = current_time;
        }
        //GetMotorDIStatusCmd(MOTOR_CAR);
        //mSleep(20);
		/*根据驱动器的输入段子判断*/
    }

    mSleep(50);
#ifdef AMPS_MOTOR
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_car);
#elif defined(DATLA_MOTOR)
    Detla_motor_Stop(MOTOR_CAR,SPEED_1);
#endif
   
    Relay_MotorBreak(RELAY_COM0_ADDR);
    
    g_stDIStatusFlag.u8Original_flag = 0;

    //ResetEncoder(g_stDeviceAddr.u8Encoder_car);
    
    // 处理超时情况
    if (timeout_occurred) {
        // 执行超时恢复操作
        
        
        // 可能的恢复操作：
        // 1. 重试机制
        // 2. 安全停止所有相关设备
        ret = DEAL_TIMEOUT;
        LOG(LOG_DEBUG, "up_go_home end,  but timeout .ret is %d", ret);
        
    }
    
    LOG(LOG_DEBUG, "car go home end, car stop, ret is %d", ret);
    return;
}

void up_go_home(void * arg)
{
    g_workmode = MEASURE_MODE;
    Fish_up();
    mSleep(2000);
    Car_Goback_Home();   
}




int Rotator_manuMeasureStart(void * arg)
{
	CommandProcParam *stCommandPara = (CommandProcParam *)arg;
	RotatorManuMeaStart stMearpara ;
	stMearpara.u32StartDistence = *(uint32_t *)stCommandPara->pData;
	stMearpara.u8Deepth = *(uint8_t *)(stCommandPara->pData + 4);
	const int timeout = 25 * 60 *1000;    //设置超时时间为25分钟
    long start_time = get_current_time_ms();  // 获取开始时间
    bool timeout_occurred = false;            // 超时标志
    
    
	/****************水平处理************************* */
    LOG(LOG_DEBUG,"g_stRotatormeasureStart.u32StartDistence %d",stMearpara.u32StartDistence);
    Relay_MotorUnbreak(RELAY_COM0_ADDR);    
	#ifdef AMPS_MOTOR
		AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_car, (AMPS_BWD)*(FISH_RPM * 10));
	#elif defined(DATLA_MOTOR)
		Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, DETLA_FORWARD);  //前进
	#endif

    while (g_stEncoderPara.fCarTotalSpace <=  stMearpara.u32StartDistence && (!g_stDIStatusFlag.u8Farest_flag))
    {
		long current_time = get_current_time_ms();
        if (current_time - start_time > timeout) {
            timeout_occurred = true;
            LOG(LOG_ERROR, "car forword operation timed out after %ld ms!", current_time - start_time);
            break;
        } 
        if(fabs( g_stEncoderPara.fCarTotalSpace - stMearpara.u32StartDistence) < SPEED_DOWN_DENTENCE )
        {
			#ifdef AMPS_MOTOR
            	AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_car,(AMPS_FWD) * CAR_RPM * 5);
			#elif defined(DATLA_MOTOR)
				Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1 / 2, DETLA_FORWARD);  //前进,减速
			#endif


        }
        //printf("Car is going fwd...\n");
        mSleep(50);

		//读取驱动器输入状态
        //Read_DI_Status(g_stDeviceAddr.u8Motor_Drive_car);
        //readComStatus(g_stDeviceAddr.u8Motor_Drive_car);

    }
    LOG(LOG_DEBUG,"Car Stop , Start fish down");
    mSleep(50);
    #ifdef AMPS_MOTOR
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_car);
	#elif defined(DATLA_MOTOR)
	Detla_motor_Stop(MOTOR_CAR,SPEED_1);
	#endif
   
    Relay_MotorBreak(RELAY_COM0_ADDR);
    g_stDIStatusFlag.u8Farest_flag = 0;
    sleep(1);


	if(timeout_occurred)
	{
		LOG(LOG_ERROR,"Fish timeout, rotator measure failed");
		return DEAL_TIMEOUT;
	}

	/**********下降处理 ***************/ 
    Relay_MotorUnbreak(RELAY_COM1_ADDR);
	#ifdef AMPS_MOTOR
    AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_fish,(AMPS_FWD)*(FISH_RPM * 10));//下
    #elif defined(DATLA_MOTOR)
	Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, DETLA_DOWN);  //下降
	#endif
	
	mSleep(50);
    //int riverBedHigh = GetCurrentPosRiverbedHigh(&g_stSection,stMearpara.u32StartDistence);
    int riverBedHigh = GetCurrentPosRiverbedHigh_new(&g_stSection_new,stMearpara.u32StartDistence);
    if(riverBedHigh == ERROR)
    {
        LOG(LOG_ERROR,"GetCurrentPosRiverbedHigh Error");
        return ERROR;
    }
    uint32_t currentwaterlevel = GetCurrentWaterLevel();
    int inwaterdeepth = GenerateinWaterDeepth( riverBedHigh , currentwaterlevel , stMearpara.u8Deepth);
    float fishneedtomove  = inwaterdeepth + g_stSetCableway.stSetCablewayBody.u32CableHight-currentwaterlevel+FISH_BODY_HIGHT;
	start_time = get_current_time_ms();  // 更新开始时间
    while(1)
    {
		long current_time = get_current_time_ms();
        if (current_time - start_time > timeout) {
            timeout_occurred = true;
            LOG(LOG_ERROR, "car forword operation timed out after %ld ms!", current_time - start_time);
            break;
        } 
        mSleep(50);
        if(fabs(g_i16CarReportEncoderFishHigh - fishneedtomove)  < SPEED_DOWN_DENTENCE)
        {
			#ifdef AMPS_MOTOR
            AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_fish,(AMPS_FWD) *  FISH_RPM * 3) ;//速度降低到正常速度30%
			#elif defined(DATLA_MOTOR)
			Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1/2, DETLA_DOWN);  //减速
			#endif
        }
        bool flag = fabs(g_i16CarReportEncoderFishHigh - fishneedtomove)  < g_stTyls_config.u16FishAdjustLen ;
        if(flag  || g_i16CarReportEncoderFishHigh > fishneedtomove -g_stTyls_config.u16FishAdjustLen)
        {
            LOG(LOG_DEBUG,"fish has arrived position");
            break;
        }
        else if(g_stDIStatusFlag.u8Bottom_limit_flag )
        {
            mSleep(50);
            
            if(g_stDIStatusFlag.u8Bottom_limit_flag)//消抖
            {
                LOG(LOG_DEBUG,"fish has Touch RiverBed");
                g_stDIStatusFlag.u8Bottom_limit_flag = 0;
                
                break;
            }
                
        }
        LOG(LOG_INFO,"Fish is moving down...\n");	
        //Read_DI_Status(g_stDeviceAddr.u8Motor_Drive_fish);

    }

	#ifdef AMPS_MOTOR
		AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_fish);		
	#elif defined(DATLA_MOTOR)
		Detla_motor_Stop(MOTOR_FISH,SPEED_1);
	#endif
    	
    Relay_MotorBreak(RELAY_COM1_ADDR);		
    LOG(LOG_DEBUG,"Fish Stop , Start rotator measure");


	if(timeout_occurred)
	{
		LOG(LOG_ERROR,"Fish timeout, rotator measure failed");
		return DEAL_TIMEOUT;
	}
	pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.ZigBee_down].logic_mutex);
	Start_stop_signal_inner stStart_stopSig;
	memset(&stStart_stopSig, 0, sizeof(stStart_stopSig));
	stStart_stopSig.u32StartDistence = stMearpara.u32StartDistence;
	stStart_stopSig.u8Deepth = stMearpara.u8Deepth;
	stStart_stopSig.u32Element = ROTATOR;
	stStart_stopSig.u8Start_stop_signal= START_SIGNAL;
	/* params 是指针成员：必须先分配再写，否则是野指针写（原代码直接 params[0]=...） */
	stStart_stopSig.params = (Element_Param *)malloc(sizeof(Element_Param));
	if (stStart_stopSig.params != NULL)
	{
		memset(stStart_stopSig.params, 0, sizeof(Element_Param));
		stStart_stopSig.u16ElementCount = 1;
		stStart_stopSig.params[0].u32ElementType = ROTATOR;
		stStart_stopSig.params[0].u16MeasureTime = g_stMeasureTime.u16Rotator;
		stStart_stopSig.params[0].u8StartStopSignal = START_SIGNAL;
		get_bcd_time(stStart_stopSig.params[0].startTime);
	}
	else
	{
		LOG(LOG_ERROR, "Rotator_manuMeasureStart: malloc params failed, send mask only");
	}
	send_startFlag_inner(SD_DRIVE_ID,SD_CAR_ID,stStart_stopSig);
	free(stStart_stopSig.params);
	stStart_stopSig.params = NULL;
	pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.ZigBee_down].logic_mutex);
    return SUCCESS;
      
}


int Rotator_manuMeasureStop(void *arg)
{
	
    
	CommandProcParam *stCommandPara = (CommandProcParam *)arg;
	RotatorManuMeaStop stMearpara ;
	//bool timeout_occurred = false;            // 超时标志
	const int timeout = 2 * 60 *1000;    //设置超时时间为2分钟
	long stop_time = get_current_time_ms();  // 获取结束时间
	stMearpara.u32StartDistence = *(uint32_t *)stCommandPara->pData;
	stMearpara.u8Deepth = *(uint8_t *)(stCommandPara->pData + 4);
    
	Start_stop_signal_inner stStart_stopSig;
	memset(&stStart_stopSig, 0, sizeof(stStart_stopSig));
	stStart_stopSig.u32StartDistence = stMearpara.u32StartDistence;
	stStart_stopSig.u8Deepth = stMearpara.u8Deepth;
	/* params 是指针成员：必须先分配再写 */
	stStart_stopSig.params = (Element_Param *)malloc(sizeof(Element_Param));
	if (stStart_stopSig.params != NULL)
	{
		memset(stStart_stopSig.params, 0, sizeof(Element_Param));
		stStart_stopSig.u16ElementCount = 1;
		stStart_stopSig.params[0].u32ElementType = ROTATOR;
		stStart_stopSig.params[0].u16MeasureTime = g_stMeasureTime.u16Rotator;
		stStart_stopSig.params[0].u8StartStopSignal = STOP_SIGNAL;
		get_bcd_time(stStart_stopSig.params[0].endTime);
	}
	else
	{
		LOG(LOG_ERROR, "Rotator_manuMeasureStop: malloc params failed, send mask only");
	}
	stStart_stopSig.u32Element = ROTATOR;
	stStart_stopSig.u8Start_stop_signal= STOP_SIGNAL;
	send_startFlag_inner(SD_DRIVE_ID,SD_CAR_ID,stStart_stopSig);  //给小车主机发送停止信号
	free(stStart_stopSig.params);
	stStart_stopSig.params = NULL;

	
    while (!AllDataReceived(ROTATOR,&g_dataReceivedFlag))//等待测量之前的值返回
    {
		long current_time = get_current_time_ms();
        if (current_time - stop_time > timeout) 
		{
            //timeout_occurred = true;
            LOG(LOG_ERROR, "car forword operation timed out after %ld ms!", current_time - stop_time);
            return ERROR;
        } 
        
    }

    ReportManuRotatorSpeed stReportRotatorManu;
    stReportRotatorManu.stCommandHead.u32Command = REPORT_MANU_ROTATOR_DATA;
    stReportRotatorManu.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stReportRotatorManu.stCommandHead.u32CommandLen = sizeof(ReportManuRotatorSpeed);
    memcpy(stReportRotatorManu.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID)) ;
    memcpy(&stReportRotatorManu.stResultBody,&g_stManuRotatorResultBody,sizeof(ReportManuRotatorBody));

	SendWeb_ICD_Data(UP_EXPAND_CODE,(uint8_t* )&stReportRotatorManu,sizeof(ReportManuRotatorSpeed),SD_DRIVE_ID,SD_RTU_ID);

    
    Fish_up();
    
    Car_Goback_Home();

    return SUCCESS;

}










/*
*函数名称:CarMovetoAim
*函数功能:小车运行到指定位置
*输   入: 入参,目标起点距
*输   出:  无
*返   回: SUCCESS - 成功  ERROR - 错误
*/

int CarMovetoAim(void * arg)
{
    g_workmode = MEASURE_MODE;
    bool bspeedDownflag = false;
    CommandProcParam *stCommandPara = (CommandProcParam *)arg;
    LOG(LOG_INFO, "CarMovetoAim task rceived data len is %d",stCommandPara->u16datalen);
	LOG_ARRAY(LOG_DEBUG, stCommandPara->pData, stCommandPara->u16datalen,"%02x");
	
    int32_t i32AimStartDistance  = 0;
	memcpy(&i32AimStartDistance, stCommandPara->pData, sizeof(i32AimStartDistance));
    bool timeout_flag = false;

    LOG(LOG_DEBUG, "CarMove to aim Distance is %d", i32AimStartDistance);

    //Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power, RELAY_COM0_ADDR); // 驱动器1上电
    sleep(1);

    TimeoutTimer my_timer = start_timeout_timer(20 * 60 * 1000); // 20分钟超时

    // 目标距离计算
    //i32AimStartDistance = startDistanceToCableLength(&g_stSection_new,i32AimStartDistance);

    int32_t i32NeedToMoveDistance = i32AimStartDistance + g_stSetCableway.stSetCablewayBody.i16StartPointDes;
    LOG(LOG_DEBUG, "i32AimStartDistance is %dcm,Car need to Move %d cm", i32AimStartDistance,i32NeedToMoveDistance);

    float fCurrentPosition = g_stEncoderPara.fCarTotalSpace;

    // 检查当前位置是否有效
    if (!isfinite(fCurrentPosition)) {
        LOG(LOG_ERROR, "Invalid encoder position detected.");
        cancel_timeout_timer(&my_timer);
        return ERROR;
    }

    int32_t distance_diff = i32NeedToMoveDistance - (int32_t)fCurrentPosition;

    // 当前位置已为目标位置
    if (abs(distance_diff) <= g_stTyls_config.u16CarAdjustLen) {
        LOG(LOG_INFO, "Car already at target position.");
        cancel_timeout_timer(&my_timer);
        return SUCCESS;
    }

    // 判断方向
    bool move_forward = distance_diff > 0;

    Relay_MotorUnbreak(RELAY_COM0_ADDR);

    // 启动电机

#ifdef AMPS_MOTOR
    AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_car, (move_forward ? AMPS_FWD : AMPS_BWD) * CAR_RPM * 10);
#elif defined(DATLA_MOTOR)
    Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, move_forward ? DETLA_FORWARD : DETLA_BACKWARD);
#else
#error "No motor type defined. Please define AMPS_MOTOR or DATLA_MOTOR."
#endif


    // 等待到位或超时
    while (abs(i32NeedToMoveDistance - (int32_t)g_stEncoderPara.fCarTotalSpace) > g_stTyls_config.u16CarAdjustLen ) 
    {
        timeout_flag = timeout_expired(&my_timer);
        if (timeout_flag) 
        {
            LOG(LOG_ERROR, "CarMovetoAim timeout occurred!");
            break;
        }
        if(abs(i32NeedToMoveDistance - (int32_t)g_stEncoderPara.fCarTotalSpace) < SPEED_DOWN_DENTENCE && !bspeedDownflag)
        {
            bspeedDownflag = true;
            SetMotorSpeed(MOTOR_CAR,SPEED_1,(move_forward ? DETLA_FORWARD : DETLA_BACKWARD) * DEFAULT_SPEED_1 /5);
        }
        // if(g_stDIStatusFlag.u8Original_flag == 1)
        // {
        //     LOG(LOG_DEBUG,"Car has touch original point") ;
        //     break;
        // }
        // // 可选：添加短暂延时避免忙等
        //GetMotorDIStatusCmd(MOTOR_CAR);
        usleep(20000); // 20ms
    }

    mSleep(50);

    // 停止电机
#ifdef AMPS_MOTOR
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_car);
#elif defined(DATLA_MOTOR)
    Detla_motor_Stop(MOTOR_CAR, SPEED_1);
#endif

    Relay_MotorBreak(RELAY_COM0_ADDR);

    if (timeout_flag) {
        cancel_timeout_timer(&my_timer);
        return ERROR;
    }

    cancel_timeout_timer(&my_timer);
    return SUCCESS;
}





// 修改后的PIDCarMovetoAim函数,使用实际可用的时间函数
int PIDCarMovetoAim(void *arg)
{
//     g_workmode = MEASURE_MODE;
//     CommandProcParam *stCommandPara = (CommandProcParam *)arg;
    
//     if (!stCommandPara || !stCommandPara->pData || 
//         stCommandPara->u16datalen != sizeof(CarMotionControlParam)) {
//         LOG(LOG_ERROR, "Invalid parameters for PIDCarMovetoAim");
//         return ERROR;
//     }
    
//     CarMotionControlParam *control_param = (CarMotionControlParam *)stCommandPara->pData;
    
//     LOG(LOG_INFO, "PIDCarMovetoAim: target=%dcm, accuracy=%dcm", 
//         control_param->target_distance, control_param->target_accuracy);
    
//     // 计算实际目标位置（考虑起点偏移）
//     int32_t target_position = control_param->target_distance + 
//                               g_stSetCableway.stSetCablewayBody.i16StartPointDes;
//      // 在这里初始化运动状态（每次任务开始时）
//      CarMotionState motion_state;
//      CarMotionState_Init(&motion_state, target_position, control_param);
//     // 使用已有的超时定时器函数
//     TimeoutTimer my_timer = start_timeout_timer(30 * 60 * 1000);
//     bool timeout_flag = false;
    
//     // 获取初始位置
//     float start_position = g_stEncoderPara.fCarTotalSpace;
//     LOG(LOG_DEBUG, "Start position: %.1fcm, Target: %dcm", 
//         start_position, target_position);
    
//     // 计算需要移动的距离和方向
//     int32_t distance_to_move = target_position - (int32_t)start_position;
//     bool move_forward = distance_to_move > 0;
    
//     // 释放刹车
//     Relay_MotorUnbreak(RELAY_COM0_ADDR);
//     mSleep(50);
    
//     // 初始化PID控制器
//     PID_Controller pid;
//     memset(&pid, 0, sizeof(PID_Controller));
    
//     // 根据距离选择PID参数
//     if (abs(distance_to_move) > 100) {
//         // 长距离运动使用快速PID参数
//         pid.Kp = control_param->fast_pid_kp;
//         pid.Ki = control_param->fast_pid_ki;
//         pid.Kd = control_param->fast_pid_kd;
//     } else {
//         // 短距离运动使用慢速PID参数
//         pid.Kp = control_param->slow_pid_kp;
//         pid.Ki = control_param->slow_pid_ki;
//         pid.Kd = control_param->slow_pid_kd;
//     }
    
//     pid.output_max = control_param->max_speed;
//     pid.output_min = control_param->min_speed;
//     pid.integral_max = control_param->max_speed * 0.6f;
//     pid.anti_windup = true;
//     pid.deadband = 1.0f;  // 1cm死区
//     pid.sample_time = 20;  // 20ms采样时间
//     pid.mode = PID_MODE_INCREMENTAL;
//     pid.enable = true;
//     pid.alpha = 0.3f;  // 低通滤波系数
    
//     // 主控制循环
//     uint32_t last_update_time = getCurrentTimeMs();  // 假设有这个函数
//     uint8_t adjust_attempts = 0;
//     uint8_t overshoot_count = 0;
//     int32_t last_position = (int32_t)start_position;
//     bool in_fine_adjust = false;
    
//     // 启动电机初始速度
//     int32_t initial_speed = control_param->max_speed * 0.7f;
    
// #ifdef DATLA_MOTOR
//     Detla_motor_Move(MOTOR_CAR, SPEED_1, initial_speed,
//                      move_forward ? DETLA_FORWARD : DETLA_BACKWARD);
// #endif
    
//     while (!timeout_flag && adjust_attempts < control_param->max_adjust_attempts) {
//         // 检查超时
//         timeout_flag = timeout_expired(&my_timer);
//         if (timeout_flag) {
//             LOG(LOG_ERROR, "PIDCarMovetoAim timeout!");
//             break;
//         }
        
//         // 获取当前位置
//         float current_pos_f = g_stEncoderPara.fCarTotalSpace;
//         int32_t current_position = (int32_t)current_pos_f;
        
//         // 计算误差
//         int32_t error = target_position - current_position;
        
//         // 检查是否达到目标精度
//         if (abs(error) <= control_param->target_accuracy) {
//             LOG(LOG_INFO, "Target position reached! Error=%dcm", error);
//             break;
//         }
        
//         // 检测过冲
//         if ((move_forward && error < 0) || (!move_forward && error > 0)) {
//             overshoot_count++;
//             LOG(LOG_WARNING, "Overshoot detected! Count=%d, Error=%dcm", 
//                 overshoot_count, error);
            
//             if (overshoot_count >= control_param->max_overshoot_allowed) {
//                 LOG(LOG_ERROR, "Too many overshoots, stopping!");
//                 break;
//             }
            
//             // 改变方向
//             move_forward = !move_forward;
            
//             // 短暂停止后反向运动
//             Detla_motor_Stop(MOTOR_CAR, SPEED_1);
//             mSleep(100);
//         }
        
//         // PID控制逻辑
//         uint32_t current_time = getCurrentTimeMs();
//         uint32_t elapsed = current_time - last_update_time;
        
//         if (elapsed >= pid.sample_time) {
//             // 简单的位置式PID（增量式需要更多测试）
//             float pid_output = 0;
            
//             // 根据误差大小调整控制策略
//             if (abs(error) > control_param->adjust_threshold) {
//                 // 大误差阶段：比例控制为主
//                 pid_output = pid.Kp * error;
                
//                 // 限制最大速度
//                 if (pid_output > pid.output_max) {
//                     pid_output = pid.output_max;
//                 } else if (pid_output < -pid.output_max) {
//                     pid_output = -pid.output_max;
//                 }
                
//                 in_fine_adjust = false;
//             } else {
//                 // 小误差阶段：开始精确调整
//                 if (!in_fine_adjust) {
//                     LOG(LOG_DEBUG, "Entering fine adjustment phase");
//                     in_fine_adjust = true;
//                 }
                
//                 // 使用完整的PID控制
//                 float p_term = pid.Kp * error;
                
//                 // 积分项（抗饱和）
//                 static float integral = 0;
//                 if (abs(error) < 10) {  // 只在误差较小时积分
//                     integral += pid.Ki * error * elapsed / 1000.0f;
                    
//                     // 积分限幅
//                     if (integral > pid.integral_max) {
//                         integral = pid.integral_max;
//                     } else if (integral < -pid.integral_max) {
//                         integral = -pid.integral_max;
//                     }
//                 }
                
//                 // 微分项
//                 float derivative = pid.Kd * (current_position - last_position) / (elapsed / 1000.0f);
                
//                 pid_output = p_term + integral + derivative;
                
//                 // 限制输出
//                 if (pid_output > pid.output_max * 0.3f) {  // 精细调整阶段限制速度
//                     pid_output = pid.output_max * 0.3f;
//                 } else if (pid_output < -pid.output_max * 0.3f) {
//                     pid_output = -pid.output_max * 0.3f;
//                 }
//             }
            
//             // 设置电机速度
//             int32_t motor_speed = (int32_t)fabs(pid_output);
//             if (motor_speed < pid.output_min) {
//                 motor_speed = pid.output_min;
//             }
            
//             bool current_direction = pid_output > 0;
            
// #ifdef DATLA_MOTOR
//             Detla_motor_Move(MOTOR_CAR, SPEED_1, motor_speed,
//                              current_direction ? DETLA_FORWARD : DETLA_BACKWARD);
// #endif
            
//             // 记录日志（每秒一次）
//             static uint32_t last_log_time = 0;
//             if (current_time - last_log_time > 1000) {
//                 last_log_time = current_time;
//                 LOG(LOG_DEBUG, "PID Control: Pos=%dcm, Target=%dcm, Error=%dcm, "
//                               "Speed=%d, PID out=%.1f", 
//                     current_position, target_position, error, 
//                     motor_speed, pid_output);
//             }
            
//             last_position = current_position;
//             last_update_time = current_time;
//         }
        
//         // 短暂休眠
//         usleep(10000);  // 10ms
//     }
    
//     // 停止电机并刹车
//     Detla_motor_Stop(MOTOR_CAR, SPEED_1);
//     Relay_MotorBreak(RELAY_COM0_ADDR);
    
//     // 最终位置验证
//     mSleep(200);
//     float final_position = g_stEncoderPara.fCarTotalSpace;
//     int32_t final_error = target_position - (int32_t)final_position;
    
//     LOG(LOG_INFO, "Motion completed: Start=%.1fcm, Final=%.1fcm, Target=%dcm, "
//                   "Error=%dcm, Overshoots=%d", 
//         start_position, final_position, target_position, 
//         final_error, overshoot_count);
    
//     cancel_timeout_timer(&my_timer);
    
//     // 检查最终精度
//     if (abs(final_error) <= control_param->target_accuracy) {
//         LOG(LOG_INFO, "Success: Achieved required accuracy of %dcm", 
//             control_param->target_accuracy);
//         return SUCCESS;
//     } else {
//         LOG(LOG_WARNING, "Failed: Final error %dcm exceeds required accuracy %dcm", 
//             abs(final_error), control_param->target_accuracy);
//         return ERROR;
//     }
    return SUCCESS;
}






/*
*函数名称:FishMovetoAim
*函数功能:铅鱼运行到指定位置
*输   入: uint8_t *pData  接收到的数据
*输   出:  无
*返   回: SUCCESS - 成功  ERROR - 错误
*/

/* 同一时间只允许一个"移动到目标深度"任务控制垂直电机：
   新命令到达时递增 generation，旧任务检测到后自行退出，
   避免多个线程同时对同一台电机发运动/停止指令（曾出现 3 个任务同时收尾、
   同时调 Detla_motor_Stop 的情况）。 */
static pthread_mutex_t s_fish_move_lock = PTHREAD_MUTEX_INITIALIZER;
static uint32_t        s_fish_move_gen  = 0;

int FishMovetoAim(void *arg)
{
    g_workmode = MEASURE_MODE;
    bool bspeedDownflag = false;
    CommandProcParam *stCommandPara = (CommandProcParam *)arg;

    uint32_t my_gen;
    pthread_mutex_lock(&s_fish_move_lock);
    my_gen = ++s_fish_move_gen;      /* 让之前还在跑的同名任务失效 */
    pthread_mutex_unlock(&s_fish_move_lock);
    LOG(LOG_INFO, "FishMovetoAim task received data len is %d", stCommandPara->u16datalen);
    LOG_ARRAY(LOG_DEBUG, stCommandPara->pData, stCommandPara->u16datalen, "%02x");
    
    int16_t i16AimDepth = 0;
    memcpy(&i16AimDepth, stCommandPara->pData, sizeof(i16AimDepth));
    bool timeout_flag = false;
    
    LOG(LOG_DEBUG, "Fish move to aim depth is %d cm", i16AimDepth);
    
    Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power, RELAY_COM1_ADDR); // 驱动器2上电
    sleep(1);
    
    TimeoutTimer my_timer = start_timeout_timer(20 * 60 * 1000); // 20分钟超时
    
    float fCurrentPosition = g_i16CarReportEncoderFishHigh;
    
    // 检查当前位置是否有效
    if (!isfinite(fCurrentPosition)) {
        LOG(LOG_ERROR, "Invalid encoder position detected.");
        cancel_timeout_timer(&my_timer);
        return ERROR;
    }
    
    int16_t depth_diff = i16AimDepth - (int16_t)fCurrentPosition;
    
    // 当前位置已为目标位置
    if (abs(depth_diff) <= g_stTyls_config.u16FishAdjustLen) {
        LOG(LOG_INFO, "Fish already at target depth.");
        cancel_timeout_timer(&my_timer);
        return SUCCESS;
    }
    
    // 判断方向
    bool move_down = depth_diff > 0;
    LOG(LOG_DEBUG,"depth_diff : %d,move_down : %d",depth_diff,move_down);
    
    // 检查限位开关
    if (/* (move_down && g_stDIStatusFlag.u8Bottom_limit_flag_drive == 0) || */ (!move_down && g_stMotorErrorCode.u16FishErrorCode == 0x0015)) 
    {
        LOG(LOG_WARNING, "Limit switch activated, cannot move in this direction.move down is %d,bottom_limit_flag is %d,top_limit_flag is %d",
                                                move_down,g_stDIStatusFlag.u8Top_limit_flag_drive,
                                                g_stDIStatusFlag.u8Top_limit_flag_drive
                                            );
        cancel_timeout_timer(&my_timer);
        return ERROR;
    }
    
    Relay_MotorUnbreak(RELAY_COM1_ADDR);
    
    // 启动电机
#ifdef AMPS_MOTOR
    AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_fish, 
                   (move_down ? AMPS_FWD : AMPS_BWD) * FISH_RPM * 10);
#elif defined(DATLA_MOTOR)
    Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, 
                     move_down ? DETLA_DOWN : DETLA_UP);
#else
#error "No motor type defined. Please define AMPS_MOTOR or DATLA_MOTOR."
#endif

    // 等待到位或超时
    while (abs(i16AimDepth - (int16_t)g_i16CarReportEncoderFishHigh) > g_stTyls_config.u16FishAdjustLen) 
    {
        /* 已被更新的一条"移动"命令取代：直接退出，由新任务接管电机 */
        pthread_mutex_lock(&s_fish_move_lock);
        bool superseded = (my_gen != s_fish_move_gen);
        pthread_mutex_unlock(&s_fish_move_lock);
        if (superseded)
        {
            LOG(LOG_INFO, "FishMovetoAim: 目标 %d cm 的任务已被新命令取代,退出", i16AimDepth);
            cancel_timeout_timer(&my_timer);
            return SUCCESS;
        }
        // 检查限位开关
        if (/* (move_down && g_stDIStatusFlag.u8Bottom_limit_flag_drive == 0 ) ||*/
                (!move_down && g_stMotorErrorCode.u16FishErrorCode == 0x0015)
           ) 
            {
            LOG(LOG_WARNING, "Limit switch activated during movement.move down is %d,u8Top_limit_flag_drive is %d,ERROR code is %x",
                                                move_down,
                                                g_stDIStatusFlag.u8Top_limit_flag_drive,
                                                g_stMotorErrorCode.u16FishErrorCode);
            break;
        }
        
        timeout_flag = timeout_expired(&my_timer);
        if (timeout_flag) 
        {
            LOG(LOG_ERROR, "FishMovetoAim timeout occurred!");
            break;
        }
        
        // 减速逻辑
        if (abs(i16AimDepth - (int16_t)g_i16CarReportEncoderFishHigh) < SPEED_DOWN_DENTENCE && !bspeedDownflag)
        {
            bspeedDownflag = true;
            #ifdef DATLA_MOTOR
            Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1 / 2, move_down ? DETLA_DOWN : DETLA_UP);
            #endif
        }
        
        // 添加短暂延时避免忙等
        usleep(10000); // 10ms
    }
    
    mSleep(50);
    
    // 停止电机
#ifdef AMPS_MOTOR
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_fish);
#elif defined(DATLA_MOTOR)
    Detla_motor_Stop(MOTOR_FISH, SPEED_1);
#endif
    
    Relay_MotorBreak(RELAY_COM1_ADDR);
    
    if (timeout_flag) {
        cancel_timeout_timer(&my_timer);
        return ERROR;
    }
    
    LOG(LOG_DEBUG, "Fish move to aim %d cm completed, final position: %.2f cm", 
        i16AimDepth, g_i16CarReportEncoderFishHigh);
    
    cancel_timeout_timer(&my_timer);
    return SUCCESS;
}












void  ProcFinalResult(uint8_t *pData,uint16_t u16datalen)
{
	FinalResutlBddy stFinalBody;
	memset(&stFinalBody,0,sizeof(FinalResutlBddy));
	memcpy(&stFinalBody,pData,sizeof(FinalResutlBddy));
    g_final_u32WaterFlow = stFinalBody.u32WaterFlow;
	if(stFinalBody.u16Element == ROTATOR)
	{
		g_FinalResult[AUTO_MEASUREMENT_ROTATOR].u32WaterFlow = stFinalBody.u32WaterFlow;
		g_FinalResult[AUTO_MEASUREMENT_ROTATOR].u32Area = stFinalBody.u32Area;
        g_FinalResult[AUTO_MEASUREMENT_ROTATOR].u32AvagerSpeed = stFinalBody.u32AvagerSpeed;
	}
    if(stFinalBody.u16Element == NCS)
    {
        g_FinalResult[AUTO_MEASUREMENT_NCS].u32WaterFlow = stFinalBody.u32WaterFlow;
		g_FinalResult[AUTO_MEASUREMENT_NCS].u32Area = stFinalBody.u32Area;
        g_FinalResult[AUTO_MEASUREMENT_NCS].u32AvagerSpeed = stFinalBody.u32AvagerSpeed;
    }
    if(stFinalBody.u16Element == ADCP)
    {
        g_FinalResult[AUTO_MEASUREMENT_DOPPLOR].u32WaterFlow = stFinalBody.u32WaterFlow;
		g_FinalResult[AUTO_MEASUREMENT_DOPPLOR].u32Area = stFinalBody.u32Area;
        g_FinalResult[AUTO_MEASUREMENT_DOPPLOR].u32AvagerSpeed = stFinalBody.u32AvagerSpeed;
    }
    if(stFinalBody.u16Element == VE_ADCP)
    {
        g_FinalResult[AUTO_MEASUREMENT_VE_ADCP].u32WaterFlow = stFinalBody.u32WaterFlow;
		g_FinalResult[AUTO_MEASUREMENT_VE_ADCP].u32Area = stFinalBody.u32Area;
        g_FinalResult[AUTO_MEASUREMENT_VE_ADCP].u32AvagerSpeed = stFinalBody.u32AvagerSpeed;
    }

	

}

Start_stop_signal_inner Get_Start_stopPara(uint32_t u32StartDistence, uint8_t u8Depth, uint32_t u32Element, uint8_t u8Start_stop_signal)
{
    // 初始化要素参数
    Start_stop_signal_inner stStart_stopSig;
    memset(&stStart_stopSig, 0, sizeof(Start_stop_signal_inner));
    
    stStart_stopSig.u32StartDistence = u32StartDistence;
    stStart_stopSig.u8Deepth = u8Depth;
    stStart_stopSig.u32Element = u32Element;
    stStart_stopSig.u8Start_stop_signal = u8Start_stop_signal;
    LOG(LOG_DEBUG, "Start_stopPara is element u32StartDistence: %d,u8Depth %d,u32Element %d,u8Start_stop_signal %d", 
        u32StartDistence, u8Depth, stStart_stopSig.u32Element, u8Start_stop_signal);
    // 计算要素数量
    stStart_stopSig.u16ElementCount = 0;
    if (u32Element & MUDS) stStart_stopSig.u16ElementCount++;
    if (u32Element & ROTATOR) stStart_stopSig.u16ElementCount++;
    if (u32Element & TEMPRATURE) stStart_stopSig.u16ElementCount++;
    if (u32Element & ADCP) stStart_stopSig.u16ElementCount++;
    if (u32Element & NCS) stStart_stopSig.u16ElementCount++;
    if (u32Element & VE_ADCP) stStart_stopSig.u16ElementCount++;
    
    // 为要素参数分配内存
    if (stStart_stopSig.u16ElementCount > 0) {
        Element_Param * pElementPara = (Element_Param *)malloc(stStart_stopSig.u16ElementCount * sizeof(Element_Param));
        if (pElementPara == NULL) {
            LOG(LOG_ERROR, "Failed to allocate memory for Element_Param");
            stStart_stopSig.u16ElementCount = 0;
            return stStart_stopSig; // 返回空的参数列表
        }
        stStart_stopSig.params = pElementPara;
        
        // 设置每个要素的参数
        int paramIndex = 0;
        struct {
            uint32_t elementType;
            uint16_t *measureTime;
        } elementMap[] = {
            {MUDS, &g_stMeasureTime.u16Muds},
            {ROTATOR, &g_stMeasureTime.u16Rotator},
            {TEMPRATURE, &g_stMeasureTime.u16temperature},
            {ADCP, &g_stMeasureTime.u16Adcp},
            {NCS, &g_stMeasureTime.u16Ncs},
            {VE_ADCP, &g_stMeasureTime.u16VE_ADCP}
        };
        
        for (int i = 0; i < sizeof(elementMap)/sizeof(elementMap[0]); i++) 
        {
            if (u32Element & elementMap[i].elementType) 
            {
                pElementPara[paramIndex].u32ElementType = elementMap[i].elementType;
                pElementPara[paramIndex].u8StartStopSignal = u8Start_stop_signal;
                
                // 设置开始时间、结束时间和测量时长
                get_bcd_time(pElementPara[paramIndex].startTime);
                memset(pElementPara[paramIndex].endTime, 0, 6);
                pElementPara[paramIndex].u16MeasureTime = *elementMap[i].measureTime;
                
                if (elementMap[i].elementType == ROTATOR) {
                    LOG(LOG_DEBUG, "ROTATOR u8StartStopSignal is %d, u16MeasureTime:%d", 
                        pElementPara[paramIndex].u8StartStopSignal, 
                        pElementPara[paramIndex].u16MeasureTime);
                }
                if (elementMap[i].elementType == NCS) {
                    LOG(LOG_DEBUG, "NCS u8StartStopSignal is %d, u16MeasureTime:%d", 
                        pElementPara[paramIndex].u8StartStopSignal, 
                        pElementPara[paramIndex].u16MeasureTime);
                }
                
                paramIndex++;
            }
        }
    } else {
        stStart_stopSig.params = NULL;
    }
    
    return stStart_stopSig;
}

void SendSensorStartStopSignal(uint8_t u8Source, uint8_t u8Dest, Start_stop_Sensor_Signal stStart_stop)
{
    SeriverCommandHead stCommandHead;
    stCommandHead.u32Command = SENSOR_START_STOP_INNER;
    stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stCommandHead.u32CommandLen = sizeof(SeriverCommandHead) + sizeof(Start_stop_Sensor_Signal) + 4;
    memcpy(stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    uint32_t command_seri = stCommandHead.u32CommandSeri;
    uint8_t *pData = malloc(stCommandHead.u32CommandLen);
    memcpy(pData, &stCommandHead, sizeof(SeriverCommandHead));
    memcpy(pData + sizeof(SeriverCommandHead), &stStart_stop, sizeof(Start_stop_Sensor_Signal));
    SendDataToDes(pData, stCommandHead.u32CommandLen - 4, u8Source, u8Dest);
    // 等待响应
    pthread_mutex_lock(&g_stFrameResponse.mutex);
    g_stFrameResponse.response_received = false;
    g_stFrameResponse.expected_frame_seri = command_seri;
    g_stFrameResponse.expected_emelent = stStart_stop.u32Element;
    g_stFrameResponse.response_result = -1;
    pthread_mutex_unlock(&g_stFrameResponse.mutex);
    LOG(LOG_DEBUG,"SEND_START_STOP_SENSOR_SIGNAL");
       
    free(pData);

}





void send_startFlag_inner(uint8_t u8Source, uint8_t u8Dest, Start_stop_signal_inner stStart_stop)
{
    SeriverCommandHead stCommandHead;
    /* 只统计工程里已知的要素位：Get_Start_stopPara 是按这 6 个要素分配 params 的，
       按 32 位统计会在远程下发未知位时越界读 params（复审 R12） */
    uint32_t element = stStart_stop.u32Element &
                       (uint32_t)(MUDS | ROTATOR | TEMPRATURE | ADCP | NCS | VE_ADCP);
    stCommandHead.u32Command = INNER_START_STOP;
    stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stStart_stop.u16ElementCount = 0;
    for(int i = 0;i< 32;i++)
    {
        if(element & 1 )
        {
            stStart_stop.u16ElementCount ++;
        }
        element >>= 1;

    }
    // 计算数据部分长度
    // 基础字段: 起点距(4) + 深度(1) + 要素(4) + 要素数量(2) = 11字节
    // 每个要素: 要素类型(4) + 启动停止信号(1) + 开始时间(6) + 结束时间(6) + 测量时长(2) = 19字节
    uint32_t data_length = 12 + (19 * stStart_stop.u16ElementCount);
    stCommandHead.u32CommandLen = sizeof(SeriverCommandHead) + data_length + 4;
    LOG(LOG_DEBUG, "send_startFlag_inner,element count is %d,CommandLen is %d",stStart_stop.u16ElementCount,stCommandHead.u32CommandLen);
    memcpy(stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    
    // 分配内存用于存储完整的命令数据包
    uint8_t *pData = (uint8_t *)malloc(stCommandHead.u32CommandLen);
    if(pData == NULL)
    {
        return; // 内存分配失败
    }
    
    // 构造完整的数据包
    uint8_t *p = pData;
    memcpy(p, &stCommandHead, sizeof(SeriverCommandHead));
    p += sizeof(SeriverCommandHead);
    
    // 添加起点距
    memcpy(p, &stStart_stop.u32StartDistence, 4);
    p += 4;
    
    // 添加深度
    *p = stStart_stop.u8Deepth;
    p += 1;
    
    // 添加要素位掩码
    memcpy(p, &stStart_stop.u32Element, 4);
    p += 4;
    
    // 添加要素数量
    memcpy(p, &stStart_stop.u16ElementCount, 2);
    p += 2;
    memcpy(p, &stStart_stop.u8Start_stop_signal, 1);
    p += 1;
    
    // 添加每个要素的信息
    for(int i = 0; i < stStart_stop.u16ElementCount; i++)
    {
        if (stStart_stop.params == NULL)
        {
            /* 调用方没有提供要素参数（暂停/继续/停止/重发等只需要掩码+启停位的场景）：
               按 19 字节全 0 填充。绝不能解引用未初始化/野指针 params，否则会
               把栈上的随机地址当数组读，组装出"起点距乱码、要素明细乱码"的帧。 */
            memset(p, 0, 19);
            p += 19;
            continue;
        }
        // 要素类型
        memcpy(p, &stStart_stop.params[i].u32ElementType, 4);
        p += 4;
        
        // 启动停止信号
        memcpy(p,&stStart_stop.params[i].u8StartStopSignal, 1);
        
        p += 1;
        
        // 开始时间 (6字节BCD时间)
        memcpy(p, stStart_stop.params[i].startTime, 6);
        p += 6;
        
        // 结束时间 (6字节BCD时间)
        memcpy(p, stStart_stop.params[i].endTime, 6);
        p += 6;
        
        // 测量时长
        memcpy(p, &stStart_stop.params[i].u16MeasureTime, 2);
        p += 2;
    }
    
    int retry_count = 0;
    bool send_success = false;
    bool wait_timed_out = false;
    uint32_t command_seri = stCommandHead.u32CommandSeri;
    LOG(LOG_DEBUG,"SEND_START_STOP_SIGNAL");
    while (retry_count < MAX_RETRY_COUNT && !send_success) 
    {
        wait_timed_out = false;

        // 发送数据包
        SendDataToDes(pData, stCommandHead.u32CommandLen - 4, u8Source, u8Dest);
        
        // 等待响应
        pthread_mutex_lock(&g_stFrameResponse.mutex);
        g_stFrameResponse.response_received = false;
        g_stFrameResponse.expected_frame_seri = command_seri;
        g_stFrameResponse.expected_emelent = stStart_stop.u32Element;
        g_stFrameResponse.response_result = -1;
        
        // 设置超时时间（1秒）
        struct timespec timeout;
        clock_gettime(CLOCK_REALTIME, &timeout);
        timeout.tv_sec += MAX_RESEND_TIMEOUT_TIME;
        
        int wait_ret = 0;
        while (!g_stFrameResponse.response_received) 
        {
            wait_ret = pthread_cond_timedwait(&g_stFrameResponse.cond, 
                                             &g_stFrameResponse.mutex, 
                                             &timeout);
            if (wait_ret == ETIMEDOUT) 
            {
                // 超时：记录日志,准备重试
                LOG(LOG_WARNING, "send_startFlag_inner timeout ,(retry %d/%d)", retry_count + 1,MAX_RETRY_COUNT);
                retry_count++;
                wait_timed_out = true;
                break;
            } 
            else if (wait_ret != 0) 
            {
                // 其他错误：不重试,直接失败
                LOG(LOG_ERROR, "Wait response failed (err=%d), command seri %u", 
                    wait_ret, command_seri);
                retry_count = MAX_RETRY_COUNT;
                wait_timed_out = true;
                break;
            }
        }
        
        // 检查响应结果
        if (g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0 
            && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent) 
        {
            // 响应成功
            send_success = true;
            LOG(LOG_DEBUG, "send_startFlag_inner sent successfully,signal is %s",stStart_stop.u8Start_stop_signal == START_SIGNAL ? "START_SIGNAL" : "STOP_SIGNAL");
        }
        pthread_mutex_unlock(&g_stFrameResponse.mutex);
        
        if (!send_success)
        {
            /* 收到应答但结果/要素不匹配时也必须计数并退避，
               否则外层 while 会以全速无限重发同一帧（现象：同一 seri 每 ~200ms 连发） */
            if (!wait_timed_out)
            {
                retry_count++;
            }
            if (retry_count < MAX_RETRY_COUNT)
            {
                mSleep(200);  // 200ms间隔后重试
            }
        }
    }
    
    // 检查最终发送结果
    if (!send_success) 
    {
        // 三次重试都失败
        LOG(LOG_ERROR, "send_startFlag_inner failed after %d retries, seri: %u",MAX_RETRY_COUNT, command_seri);
        // 这里可以添加额外的错误处理,如发送执行结果通知
    }
    
    free(pData);

}







/*
*函数名称:
*函数功能:
*输   入: struct AutoMeasure AutoMeasurePara  自动测量参数
*输   出:  SetCableway *pstSetCableway
*返   回: SUCCESS - 成功  ERROR - 错误
*/
MeasureMode GetMaeasureMode(AutoMeasure AutoMeasurePara)
{
	int i = 0;
	int getFlag = 0;
    uint32_t currentLevel = 0;
	MeasureMode ChoosedMode;//选择的测量模式
	memset(&ChoosedMode,0,sizeof(MeasureMode));
	
	for(i = 0;i< 24;i++)
    {
        ChoosedMode.stMeaModeHead.au16AutoMeaTime[i] = 0x0018 ;
    }
	
	currentLevel = g_WebSendWaterLevel == 1000000? g_u32waterLevel : g_WebSendWaterLevel;//获取当前水位
	
	LOG(LOG_DEBUG,"Curent water Level is %d, AutoMeasurePara ModeNum is %d",currentLevel,AutoMeasurePara.stAutoMeaHead.u8ModeNum);
	for(i = 0;i< AutoMeasurePara.stAutoMeaHead.u8ModeNum;i++)//遍历水位每个模式的水位,找到与当前水位匹配的测量模式
	{
		LOG(LOG_INFO,"stMode[%d].stMeaModeHead.u32StartWaterlevel is %d,stMode[%d].stMeaModeHead.u32EndWaterlevel is %d",i, AutoMeasurePara.stMode[i].stMeaModeHead.u32StartWaterlevel,i, AutoMeasurePara.stMode[i].stMeaModeHead.u32EndWaterlevel);
	    if(currentLevel >= ( AutoMeasurePara.stMode[i].stMeaModeHead.u32StartWaterlevel) && currentLevel < ( AutoMeasurePara.stMode[i].stMeaModeHead.u32EndWaterlevel))
	    {
			LOG(LOG_INFO," measure mode NO.%d is choosed",i +1);
	    	memcpy(&ChoosedMode,&AutoMeasurePara.stMode[i],sizeof(MeasureMode)) ;
			getFlag = 1;
	    }
	
	}

	if(0 == getFlag)
	{
		LOG(LOG_INFO,"No mode is choosen,please check water Level!");
	}
    return ChoosedMode;
}












int GenerateinWaterDeepth(uint32_t RiverBedHigh,uint32_t WaterLevel,uint8_t DeepPercent)
{
	int i32DownDeep = 0;
	LOG(LOG_DEBUG,"WaterLevel is %d,RiverBedHigh is %d,DeepPercent is %d\n",WaterLevel,RiverBedHigh,DeepPercent);
	if(WaterLevel < RiverBedHigh)
	{
		LOG(LOG_ERROR,"WaterLevel is lower than RiverBedHight!");
		return ERROR;
	}
	i32DownDeep =(int32_t) ((WaterLevel - RiverBedHigh) * (float)DeepPercent / 10);
	return i32DownDeep;
}

int GetCurrentPosRiverbedHigh(SetSection *pSetsection,uint32_t u32Startdentence)
{
	int i = 0;
	for(i = 0;i< pSetsection->u16SectionNum;i++)
	{
		if(u32Startdentence == pSetsection->stSection[i].u32StartDestence)
		{
			return pSetsection->stSection[i].u32RiverBedElevation;
		}
	}

	return ERROR;
}

int GetCurrentPosRiverbedHigh_new(SetSection_new *pSetsection,uint32_t u32Startdentence)
{
	int i = 0;
	for(i = 0;i< pSetsection->u16SectionNum;i++)
	{
		if(u32Startdentence == pSetsection->stSection[i].u32StartDestence)
		{
			return pSetsection->stSection[i].u32RiverBedElevation;
		}
	}

	return ERROR;
}



void ReStart(uint8_t *pData)
{
	Restart stResart;
	memset(&stResart,0,sizeof(Restart));
	memcpy(&stResart.u8Device,pData,sizeof(stResart.u8Device));
	sync();
	reboot(RB_AUTOBOOT);
	
	return ;
}





// 交换函数
void swap(DeepthPara *a, DeepthPara *b) {
    DeepthPara temp = *a;
    *a = *b;
    *b = temp;
}

// 分区函数
int partition(DeepthPara arr[], int low, int high) {
    uint8_t pivot = arr[high].u8Deepth;
    int i = (low - 1);
	int j = 0;
    for (j = low; j <= high - 1; j++) {
        if (arr[j].u8Deepth <= pivot) {
            i++;
            swap(&arr[i], &arr[j]);
        }
    }
    swap(&arr[i + 1], &arr[high]);
    return (i + 1);
}

/*
*函数名称:QuickSort
*函数功能:将深度信息进行快速排序
*输   入: DeepthPara *a    深度信息数据, int low,   第一个元素的下标             int high   最后一个元素的下标
*输   出: DeepthPara *a    深度信息数据
*返   回: SUCCESS 成功
*/
void QuickSort(DeepthPara arr[], int low, int high) {
    if (low < high) {
        int pi = partition(arr, low, high);
        QuickSort(arr, low, pi - 1);
        QuickSort(arr, pi + 1, high);
    }
}



/**
 * 计算水流量
 * 
 * 根据河段参数和测流断面数据,计算指定河段的水流量
 * 
 * @param sections 指向WaterFlowPara结构体数组的指针,包含测流断面数据
 * @param num_lines 测流断面的数量
 * @return 返回计算得到的水流量,如果输入参数非法或计算过程中出现错误,返回ERROR
 * 
 * 此函数首先检查输入参数的有效性,然后根据河床地形数据确定左端起始点和右端结束点
 * 接着计算左岸和右岸的斜率,以及左端和右端的无水河堤长度
 * 最后,根据测流断面数据和计算得到的斜率,使用梯形公式计算每个断面的流量,并累加得到总流量
 */
// float GenerateWaterFlow(WaterFlowPara* sections, int num_lines)
// {
//     if (sections == NULL || num_lines < 0 || g_stSection.u16SectionNum <= 1) 
// 	{
//         return ERROR; // 输入参数非法或数据不足以计算
//     }

//     int i = 0;
//     float fLeftRate = 0.0;  // 左岸斜率
//     float fRightRate = 0.0; // 右岸斜率
//     uint32_t u32LeftStartSeri = 0; // 左端起始序号
//     uint32_t u32RightEndSeri = 0; // 右端结束序号
//     SectionPara stLeftStartSec = g_stSection.stSection[0];  // 左端起始断面
//     SectionPara stRightEndSec = g_stSection.stSection[g_stSection.u16SectionNum - 1]; // 右端结束断面
//     float fLeftDryLen;  // 左端无水河堤长度
//     float fRightDryLen; // 右端无水河堤长度
//     float fTotal_flow = 0.0;
//     WaterFlowPara *pSectionpara = malloc((num_lines + 2) * sizeof(WaterFlowPara)); // 动态分配内存

//     if (pSectionpara == NULL) 
// 	{
//         return ERROR; // 内存分配失败
//     }

//     // 获取左端起始点
//     for (i = 0; i < g_stSection.u16SectionNum - 1; i++) 
// 	{
//         if (g_stSection.stSection[i + 1].u32RiverBedElevation < g_stSection.stSection[i].u32RiverBedElevation) 
// 		{
//             stLeftStartSec = g_stSection.stSection[i];
//             u32LeftStartSeri = i;
//             break;
//         }
//     }

//     // 获取右端结束点
//     for (i = g_stSection.u16SectionNum - 1; i > 0; i--) 
// 	{
//         if (g_stSection.stSection[i - 1].u32RiverBedElevation < g_stSection.stSection[i].u32RiverBedElevation) 
// 		{
//             stRightEndSec = g_stSection.stSection[i];
//             u32RightEndSeri = i;
//             break;
//         }
//     }

//     LOG(LOG_DEBUG, "u32LeftStartSeri is %d, u32RightEndSeri is %d", u32LeftStartSeri, u32RightEndSeri);

// 	LOG(LOG_DEBUG,"first start is %d, second start is %d",g_stSection.stSection[u32LeftStartSeri].u32StartDestence,g_stSection.stSection[u32LeftStartSeri +1].u32StartDestence);
// 	LOG(LOG_DEBUG ,"first bed is %d,second bed is %d",g_stSection.stSection[u32LeftStartSeri].u32RiverBedElevation,g_stSection.stSection[u32LeftStartSeri +1].u32RiverBedElevation);
//     // 计算左岸斜率
//     if (g_stSection.stSection[u32LeftStartSeri].u32StartDestence != g_stSection.stSection[u32LeftStartSeri + 1].u32StartDestence) 
// 	{
//         fLeftRate = abs((g_stSection.stSection[u32LeftStartSeri].u32RiverBedElevation - g_stSection.stSection[u32LeftStartSeri + 1].u32RiverBedElevation) /
//                         (g_stSection.stSection[u32LeftStartSeri +1].u32StartDestence - g_stSection.stSection[u32LeftStartSeri ].u32StartDestence));
//     } 
// 	else 
// 	{
//         fLeftRate = 0.0; // 防止除零
//     }

//     // 计算右岸斜率
//     if (g_stSection.stSection[u32RightEndSeri].u32StartDestence != g_stSection.stSection[u32RightEndSeri - 1].u32StartDestence) 
// 	{
//         fRightRate = abs((g_stSection.stSection[u32RightEndSeri].u32RiverBedElevation - g_stSection.stSection[u32RightEndSeri - 1].u32RiverBedElevation) /
//                          (g_stSection.stSection[u32RightEndSeri].u32StartDestence - g_stSection.stSection[u32RightEndSeri - 1].u32StartDestence));
//     } 
// 	else 
// 	{
//         fRightRate = 0.0; // 防止除零
//     }

//     LOG(LOG_DEBUG, "fLeftRate is %.3f, fRightRate is %.3f", fLeftRate, fRightRate);

//     // 计算左端和右端无水河堤长度
//     if (fLeftRate > 0.0) 
// 	{
//         fLeftDryLen = (stLeftStartSec.u32RiverBedElevation - g_u32waterLevel) / fLeftRate;
//     } 
// 	else 
// 	{
//         fLeftDryLen = 0.0; // 防止除零
//     }

//     if (fRightRate > 0.0) 
// 	{
//         fRightDryLen = (stRightEndSec.u32RiverBedElevation - g_u32waterLevel) / fRightRate;
//     } 
// 	else 
// 	{
//         fRightDryLen = 0.0; // 防止除零
//     }

//     // 初始化岸边垂线
//     pSectionpara[0].u32StartDestence = stLeftStartSec.u32StartDestence;
//     pSectionpara[0].u32RiverBedElevation = stLeftStartSec.u32RiverBedElevation;
//     pSectionpara[0].u16Speed = (uint16_t)(sections[0].u16Speed / fLeftRate);

//     for (i = 0; i < num_lines; i++) 
// 	{
//         pSectionpara[i + 1] = sections[i];
//     }

//     pSectionpara[num_lines].u32RiverBedElevation = stRightEndSec.u32RiverBedElevation;
//     pSectionpara[num_lines].u32StartDestence = stRightEndSec.u32StartDestence;
//     pSectionpara[num_lines].u16Speed = (uint16_t)(sections[num_lines - 1].u16Speed / fRightRate);

//     // 计算总流量
//     for (i = 0; i < g_stSection.u16SectionNum - 1; i++) 
// 	{
//         float spacing = 0.0f;
//         float depth_left = g_u32waterLevel - pSectionpara[i].u32RiverBedElevation;
//         float depth_right = g_u32waterLevel - pSectionpara[i + 1].u32RiverBedElevation;
//         float vel_left = pSectionpara[i].u16Speed;
//         float vel_right = pSectionpara[i + 1].u16Speed;

//         if (i == 0) 
// 		{
//             spacing = pSectionpara[i + 1].u32StartDestence - pSectionpara[i].u32StartDestence - fLeftDryLen;
//         } 
// 		else if (i == g_stSection.u16SectionNum - 2) 
// 		{
//             spacing = pSectionpara[i + 1].u32StartDestence - pSectionpara[i].u32StartDestence - fRightDryLen;
//         } 
// 		else 
// 		{
//             spacing = pSectionpara[i + 1].u32StartDestence - pSectionpara[i].u32StartDestence;
//         }

//         // 数据有效性检查
//         if (spacing <= 0.0f || depth_left < 0.0f || depth_right < 0.0f || vel_left < 0.0f || vel_right < 0.0f) 
// 		{
//             free(pSectionpara);
//             return ERROR;
//         }

//         // 计算部分面积（梯形公式）
//         const float avg_depth = (depth_left + depth_right) / 2.0f;
//         const float area = spacing * avg_depth;

//         // 计算部分平均流速
//         const float avg_velocity = (vel_left + vel_right) / 2.0f;

//         // 累加部分流量
//         fTotal_flow += area * avg_velocity;
//     }

//     free(pSectionpara); // 释放动态分配的内存
// 	LOG(LOG_DEBUG,"Total flow is  %04f",fTotal_flow);
//     return fTotal_flow;
// }

int SetRotatorpara(uint8_t *pData, ROTATOR_CONFIG *pstRotator,uint16_t u16datalen)
{
    int ret = ERROR;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/rotator.data",strlen("/rotator.data"));
	printf("rotator.data len is %d\n",u16datalen);
	memcpy(pstRotator,pData,sizeof(ROTATOR_CONFIG));
	//LOG(LOG_DEBUG,"pdata is :");
	//LOG_ARRAY(LOG_DEBUG,pData,u16datalen,"%02x");
	
    FILE* pFile = fopen(FileDir,"wb+");
    if(NULL != pFile)
    {
        ret = fwrite(pData,1,u16datalen,pFile);
		printf("Set rotator config file write uint8_ts is %d",ret);

        fclose(pFile);
		return SUCCESS;
    }
    else
    {
        LOG(LOG_ERROR,"open rotator file error");
		return ERROR;
    }

    
}


int ReadRotatorConfig(ROTATOR_CONFIG *pstRotatorconfig)
{
	int ret = ERROR;
    char FileDir[256];
    memset(FileDir,0,256);
    GetAppDir(FileDir);
    strncat(FileDir,"/rotator.data",strlen("/rotator.data"));
    FILE* pFile = fopen(FileDir,"rb");
    if(NULL != pFile)
    {
		int file_size;   //保存文件字符数
    	char* tmp;       //将文件内容读到此指针位置
		fseek(pFile, 0, SEEK_END);      //将文件指针指向该文件的最后
		file_size = ftell(pFile);       //根据指针位置,此时可以算出文件的字符数
		printf("file_size %d\n", file_size);
		tmp = (char*)malloc(file_size * sizeof(char) + 1); //根据文件大小为tmp动态分配空间
		memset(tmp, '\0', file_size * sizeof(char));  //初始化此控件内容,否则可能会有乱码
		fseek(pFile, 0, SEEK_SET);                 //重新将指针指向文件首部
		IGNORE_RESULT(fread(tmp, sizeof(char), file_size, pFile)); //开始读取整个文件
		LOG(LOG_DEBUG,"rotator.data is");
		LOG_ARRAY(LOG_DEBUG,tmp,file_size,"%02x");
		fclose(pFile);
		
		memcpy(pstRotatorconfig,tmp,sizeof(ROTATOR_CONFIG));
        
		LOG(LOG_DEBUG,"[转子参数] 本地加载转子参数 a:%f  b: %f  n: %d",pstRotatorconfig->fa_value,pstRotatorconfig->fb_value,pstRotatorconfig->u16n_value);
		ret = SUCCESS;
		free(tmp);
		tmp = NULL;
    }
	else
	{
		LOG(LOG_ERROR,"[转子参数] 本地加载转子参数文件失败，请下发转子参数");	
	}
	return ret;
}




// 修改紧急停止处理函数
void * emergency_stop_handler(void * arg) 
{
    (void)arg;
    LOG(LOG_ERROR,"emergency_stop_trigger!!!");

    /* 急停要把两台电机"同时"停下：
       原来是先停水平、sleep 2 秒、再停垂直，导致垂直要等到 2 秒后才开始减速。
       这里先同时下发 0 速，再并行等两台都停稳（最多 DEFAULT_SPEED_DOWN_TIME），
       最后统一失能 + 抱闸。 */
#if defined(DATLA_MOTOR)
    SetMotorSpeed(MOTOR_CAR,  SPEED_1, 0);
    SetMotorSpeed(MOTOR_FISH, SPEED_1, 0);

    uint32_t t0 = getCurrentTimeMs();
    while (getCurrentTimeMs() - t0 < (uint32_t)DEFAULT_SPEED_DOWN_TIME)
    {
        if (abs((int)GetCarMotorRpm())  <= 50 &&
            abs((int)GetFishMotorRpm()) <= 50)
        {
            break;
        }
        mSleep(20);
    }

    Detla_motor_Stop(MOTOR_CAR,  SPEED_1);   /* 0 速 + 失能 + 应答确认 */
    Detla_motor_Stop(MOTOR_FISH, SPEED_1);
#elif defined(AMPS_MOTOR)
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_car);
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_fish);
#endif

    Relay_MotorBreak(RELAY_COM0_ADDR);
    Relay_MotorBreak(RELAY_COM1_ADDR);

    // 使用重置函数来重置状态机
    reset_measurement_state_machine();
    Start_stop_Sensor_Signal stSignal_inner;
    stSignal_inner.u32Element = ALLDEVICE;
    stSignal_inner.u8Start_stop_signal = STOP_SIGNAL;
    // 发送数据包
    SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);

    LOG(LOG_WARNING,"emergency_stop done: 两台电机已停止并抱闸");
    return (void *)SUCCESS;
}



// 辅助函数：发送子设备配置文件
void SendSubDeviceConfigFile(uint8_t subDeviceType, const char* filename, uint32_t command_seri)
{
    
    int fd = open(filename, O_RDONLY);
    if (fd < 0) {
        // 文件不存在或无法打开
        LOG(LOG_ERROR, "Failed to open file: %s", filename);
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_OPEN_ERROR, FILE_OPEN_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return;
    }
    
    // 获取文件大小
    off_t file_size = lseek(fd, 0, SEEK_END);
    lseek(fd, 0, SEEK_SET);
    
    // 分配缓冲区
    uint8_t* buffer = malloc(file_size);
    if (!buffer) 
    {   
        LOG(LOG_ERROR, "Failed to malloc");
        close(fd);
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return;
    }
    
    // 读取文件内容
    ssize_t bytes_read = read(fd, buffer, file_size);
    close(fd);
    
    if (bytes_read != file_size) 
    {
        LOG(LOG_ERROR, "Failed to read file");
        free(buffer);
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_READ_ERROR, FILE_READ_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return;
    }
    
    // 构建上报包
    uint32_t packet_size = sizeof(SeriverCommandHead)  + 3 + file_size + 4;
    ReportSubDeviceConfig *pReport = (ReportSubDeviceConfig *)malloc(packet_size);
    if (!pReport) 
    {
        LOG(LOG_DEBUG, "malloc pReport error");
        free(buffer);
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri,  FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return;
    }
    
    // 填充上报包
    pReport->stCommandHead.u32Command = REPORT_SUB_DEVICE_CONFIG;
    pReport->stCommandHead.u32CommandSeri = g_u32CurrentCommandSerial++;
    pReport->stCommandHead.u32CommandLen = packet_size;
    memcpy(pReport->stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    
    pReport->u8SubDevice = subDeviceType;
    pReport->u16FileLen = file_size;
    memcpy(pReport->u8pFileData, buffer, file_size);
    LOG(LOG_DEBUG, "SendSubDeviceConfigFile file name is %s,file size is %d",filename,file_size);
    LOG(LOG_DEBUG, "SendFile: %s, %d bytes,packet_size is %d",filename,file_size,packet_size);
    sleep(1);
    // 发送数据
    #ifdef RTU_DEVICE
    SendWeb_ICD_Data(UP_EXPAND_CODE, (uint8_t *)pReport, packet_size, SD_RTU_ID, SD_WEB_ID);
    SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri,SUCCESS, NO_ERROR, SD_RTU_ID, SD_WEB_ID);
    
    #endif
    
    // 释放资源
    free(buffer);
    free(pReport);
    
    // 发送执行结果
    
}





// 3.2.33.获取子设备本地配置文件处理函数
void GetSubDeviceConfigHandler(void *arg)
{
    if (arg == NULL) {
        return;
    }
    
    CommandProcParam *stCommand = (CommandProcParam *)arg;
    GETSUBDEVICECONFIG *pConfig = (GETSUBDEVICECONFIG *)stCommand->pData;
    
    // 获取子设备类型
    uint8_t subDeviceType = pConfig->u8SubDevice;
    LOG(LOG_DEBUG, "GetSubDeviceConfigHandler: subDeviceType = %d", subDeviceType);
    
    // 根据子设备类型确定配置文件路径
    const char *configFile = NULL;
    switch (subDeviceType) {
        case SD_RTU_ID:
            configFile = RTU_CONFIG_FILE;
            break;
        case SD_DRIVE_ID:
            configFile = DRIVE_CONFIG_FILE;
            break;
        case SD_CAR_ID:
            configFile = CAR_CONFIG_FILE;
            break;
        case SD_FISH_ID:
            configFile = FISH_CONFIG_FILE;
            break;
        default:
            // 无效的子设备类型
            SendExecutionResult(GET_SUB_DEVICE_CONFIG, pConfig->stCommandHead.u32CommandSeri, 
                               PARAM_ERROR, PARAM_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            return;
    }
    
    // 发送配置文件
    #ifdef RTU_DEVICE
    SendSubDeviceConfigFile(subDeviceType, configFile, pConfig->stCommandHead.u32CommandSeri);
    #elif defined(DRIVE_DEVICE)
    SendSubdeviceConfig_inner(subDeviceType, configFile, pConfig->stCommandHead.u32CommandSeri);
    //SendExecutionResult(GET_SUB_DEVICE_CONFIG, pConfig->stCommandHead.u32CommandSeri,SUCCESS, NO_ERROR, SD_DRIVE_ID, SD_RTU_ID);
    #elif defined(CAR_DEVICE)
    SendSubdeviceConfig_inner(subDeviceType, configFile, pConfig->stCommandHead.u32CommandSeri);
    //SendExecutionResult(GET_SUB_DEVICE_CONFIG, pConfig->stCommandHead.u32CommandSeri,SUCCESS, NO_ERROR, SD_CAR_ID, SD_DRIVE_ID);
    #elif defined(FISH_DEVICE)
    SendSubdeviceConfig_inner(subDeviceType, configFile, pConfig->stCommandHead.u32CommandSeri);
    //SendExecutionResult(GET_SUB_DEVICE_CONFIG, pConfig->stCommandHead.u32CommandSeri,SUCCESS, NO_ERROR, SD_FISH_ID, SD_CAR_ID);
    #endif
}


// 3.2.34.设置子设备本地配置文件处理函数

void SetSubDeviceConfigHandler(void *arg)
{
    if (arg == NULL) {
        return;
    }
    
    CommandProcParam *stCommand = (CommandProcParam *)arg;
    if (stCommand->pData == NULL) {
        LOG(LOG_ERROR, "SetSubDeviceConfigHandler: pData is NULL");
        free(stCommand); // 释放CommandProcParam结构体
        return;
    }

    // 验证数据长度是否足够容纳SetSubDeviceConfig结构体
    if (stCommand->u16datalen < sizeof(SetSubDeviceConfig)) 
    {
        LOG(LOG_ERROR, "SetSubDeviceConfigHandler: Data length too short: %d < %zu", stCommand->u16datalen, sizeof(SetSubDeviceConfig));
        free(stCommand->pData);
        free(stCommand);
        return;
    }

    SetSubDeviceConfig *pConfig = (SetSubDeviceConfig *)stCommand->pData;
    
    // 进一步验证文件数据长度是否一致
    if (stCommand->u16datalen < sizeof(SetSubDeviceConfig) + pConfig->u16FileLen) {
        LOG(LOG_ERROR, "SetSubDeviceConfigHandler: Data length inconsistent with file length");
        free(stCommand->pData);
        free(stCommand);
        return;
    }
    
    // 获取子设备类型
    uint8_t subDeviceType = pConfig->u8SubDevice;
    LOG(LOG_DEBUG, "SetSubDeviceConfigHandler: subDeviceType = %d", subDeviceType);
    
    // 根据子设备类型确定配置文件路径
    const char *configFile = NULL;
    switch (subDeviceType) 
    {
        case SD_RTU_ID:     //设置RTU配置文件,直接保存
            configFile = RTU_CONFIG_FILE;
            // 保存配置文件
            {
                uint8_t result = SaveConfigFile(configFile, pConfig->u16FileLen, pConfig->u8pFileData);
                LOG(LOG_DEBUG, "SaveConfigFile result: %d", result);
                SendExecutionResult(SET_SUB_DEVICE_CONFIG, pConfig->stCommandHead.u32CommandSeri, 
                                   result, NO_ERROR, SD_RTU_ID, SD_WEB_ID);
            }
            break;
        case SD_DRIVE_ID:   //设置驱动主机、行车主机、铅鱼主机配置文件,分包下发给其他子设备
            LOG(LOG_DEBUG, "Handling SD_DRIVE_ID config");
            SendSetSubdeviceConfig_inner(pConfig->stCommandHead.u32CommandSeri, subDeviceType, pConfig->u16FileLen, pConfig->u8pFileData);
            break;
        case SD_CAR_ID:
            LOG(LOG_DEBUG, "Handling SD_CAR_ID config");
            SendSetSubdeviceConfig_inner(pConfig->stCommandHead.u32CommandSeri, subDeviceType, pConfig->u16FileLen, pConfig->u8pFileData);
            break;
        case SD_FISH_ID:
            LOG(LOG_DEBUG, "Handling SD_FISH_ID config");
            SendSetSubdeviceConfig_inner(pConfig->stCommandHead.u32CommandSeri, subDeviceType, pConfig->u16FileLen, pConfig->u8pFileData);
            break;
        default:
            // 无效的子设备类型
            LOG(LOG_ERROR, "Invalid subDeviceType: %d", subDeviceType);
            SendExecutionResult(SET_SUB_DEVICE_CONFIG, pConfig->stCommandHead.u32CommandSeri, 
                               PARAM_ERROR, PARAM_ERROR, SD_WEB_ID, SD_RTU_ID);
    }

    // 释放内存
    free(stCommand->pData);
    free(stCommand);
}

// 全局变量定义
uint8_t *g_ptempRecConfigFileData = NULL;
uint16_t g_u16SetConfigRecDatalen = 0;
uint16_t g_u16SetConfigFileLenAlloc = 0;   /* 首帧实际 malloc 的大小，后续帧校验以此为上限 */
uint16_t g_u16SetConfigExpectedNextFrame = 0xFFFF; // 期望的下一帧序号
void SetSubDeviceConfigInnerProc(void * arg)
{
    assert(arg != NULL);
    CommandProcParam *stCommand = (CommandProcParam *)arg;
    SetSubDeviceConfig_Inner *stSetConfig = (SetSubDeviceConfig_Inner *)stCommand->pData;
    
    LOG(LOG_DEBUG, "SetSubDeviceConfigInnerProc stConfigBody.u16FileLen IS %04X,Current frame file len is %04x, frame seri: %d, total frames: %d, expected next: %d",
        stSetConfig->stConfigBody.u16FileLen, 
        stSetConfig->stConfigBody.u16CurrentFrameDataLen,
        stSetConfig->stConfigBody.u16CurrentFrameSeri,
        stSetConfig->stConfigBody.u16TotalFrameCount,
        g_u16SetConfigExpectedNextFrame);
    
    // 检查是否是首帧但期望的不是首帧（传输重新开始）
    if (stSetConfig->stConfigBody.u16CurrentFrameSeri == 0 && g_u16SetConfigExpectedNextFrame != 0xFFFF && g_u16SetConfigExpectedNextFrame != 0) 
    {
        LOG(LOG_DEBUG, "Received first frame again. Resetting and starting over.");
        // 丢弃原有数据,重新开始
        if (g_ptempRecConfigFileData != NULL) 
        {
            free(g_ptempRecConfigFileData);
            g_ptempRecConfigFileData = NULL;
        }
        g_u16SetConfigRecDatalen = 0;
        g_u16SetConfigFileLenAlloc = 0;
        g_u16SetConfigExpectedNextFrame = 0xFFFF; // 重置为初始状态
    }
    
    // 检查帧序号是否重复或乱序
    if (stSetConfig->stConfigBody.u16CurrentFrameSeri != g_u16SetConfigExpectedNextFrame) 
    {
        // 如果是首帧且期望的是初始状态,则允许接收
        if (!(stSetConfig->stConfigBody.u16CurrentFrameSeri == 0 && g_u16SetConfigExpectedNextFrame == 0xFFFF)) 
        {
            LOG(LOG_DEBUG, "Frame out of order or duplicate. Expected %d, got %d. Discarding.",g_u16SetConfigExpectedNextFrame, stSetConfig->stConfigBody.u16CurrentFrameSeri);
            return;
        }
    }
    
    if(stSetConfig->stConfigBody.u16CurrentFrameSeri == 0) // 首帧,创建空间
    {
        LOG(LOG_DEBUG, "SetSubDeviceConfigInnerProc: the first frame, malloc space");
        if(g_ptempRecConfigFileData != NULL)
        {
            free(g_ptempRecConfigFileData);  // 防止重复分配导致内存泄漏
            g_ptempRecConfigFileData = NULL;
        }
        g_ptempRecConfigFileData = malloc(stSetConfig->stConfigBody.u16FileLen);
        if(g_ptempRecConfigFileData == NULL)
        {
            LOG(LOG_DEBUG, "SetSubDeviceConfigInnerProc malloc error");
            return;
        }
        g_u16SetConfigFileLenAlloc = stSetConfig->stConfigBody.u16FileLen;  /* 记住实际分配大小 */
        g_u16SetConfigRecDatalen = 0;
        g_u16SetConfigExpectedNextFrame = 1; // 下一帧期望序号为1
        
    }
    else
    {
        // 更新期望的下一帧序号
        g_u16SetConfigExpectedNextFrame = stSetConfig->stConfigBody.u16CurrentFrameSeri + 1;
    }
    
    // 检查是否超出文件长度：必须以"首帧实际分配的大小"为准，
    // 不能用本帧自带的 u16FileLen（否则中途改大 fileLen 即可写越界）。
    if (stSetConfig->stConfigBody.u16FileLen != g_u16SetConfigFileLenAlloc ||
        (uint32_t)g_u16SetConfigRecDatalen + stSetConfig->stConfigBody.u16CurrentFrameDataLen >
            (uint32_t)g_u16SetConfigFileLenAlloc)
    {
        LOG(LOG_DEBUG, "Data overflow detected! Discarding frame.");
        // 如果是错误情况,重置状态
        if (g_ptempRecConfigFileData != NULL) 
        {
            free(g_ptempRecConfigFileData);
            g_ptempRecConfigFileData = NULL;
        }
        g_u16SetConfigRecDatalen = 0;
        g_u16SetConfigFileLenAlloc = 0;
        g_u16SetConfigExpectedNextFrame = 0xFFFF;
        return;
    }
    
    // 复制数据
    if(g_ptempRecConfigFileData != NULL)
    {
        /* 这里的 &stSetConfig->u8pFileData 实际是"载荷紧跟结构体布局存放"的起始地址，
           必须保证本帧数据长度不超过实际收到的整帧字节数减去载荷起始偏移，
           否则伪造帧可让 u16CurrentFrameDataLen 达到 64KB，从而越界读帧缓冲。 */
        size_t   body_off  = (size_t)((uint8_t*)&stSetConfig->u8pFileData - (uint8_t*)stSetConfig);
        uint32_t frame_len = (uint32_t)stCommand->u16datalen;
        uint16_t data_len  = stSetConfig->stConfigBody.u16CurrentFrameDataLen;

        if (body_off + (size_t)data_len > (size_t)frame_len)
        {
            LOG(LOG_ERROR, "SetSubDeviceConfigInnerProc: data len %u exceeds frame len %u (load off %u), discard frame",
                data_len, frame_len, (unsigned)body_off);
            free(g_ptempRecConfigFileData);
            g_ptempRecConfigFileData = NULL;
            g_u16SetConfigRecDatalen = 0;
            g_u16SetConfigFileLenAlloc = 0;
            g_u16SetConfigExpectedNextFrame = 0xFFFF;
            return;
        }

        memcpy(g_ptempRecConfigFileData + g_u16SetConfigRecDatalen, 
               &stSetConfig->u8pFileData, 
               data_len);
        g_u16SetConfigRecDatalen += data_len;
        LOG(LOG_DEBUG, "SetSubDeviceConfigInnerProc start");
    }

    if(stSetConfig->stConfigBody.u16CurrentFrameSeri == stSetConfig->stConfigBody.u16TotalFrameCount) // 最后一帧
    {
        
        // 验证接收的数据长度是否正确
        if (g_u16SetConfigRecDatalen != stSetConfig->stConfigBody.u16FileLen) {
            LOG(LOG_DEBUG, "Received data length mismatch: expected %d, got %d", 
                stSetConfig->stConfigBody.u16FileLen, g_u16SetConfigRecDatalen);
            if (g_ptempRecConfigFileData != NULL) {
                free(g_ptempRecConfigFileData);
                g_ptempRecConfigFileData = NULL;
            }
            g_u16SetConfigRecDatalen = 0;
            g_u16SetConfigFileLenAlloc = 0;
            g_u16SetConfigExpectedNextFrame = 0xFFFF;
            
            // 发送错误响应
            #if defined(DRIVE_DEVICE)
            SendExecutionResult(SET_SUB_DEVICE_CONFIG, stSetConfig->stCommandHead.u32CommandSeri, 
                               DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
            SendExecutionResult(SET_SUB_DEVICE_CONFIG, stSetConfig->stCommandHead.u32CommandSeri,
                               DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
            SendExecutionResult(SET_SUB_DEVICE_CONFIG, stSetConfig->stCommandHead.u32CommandSeri,
                               DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
            return;
        }
        
        // 发送配置文件
        #if defined(DRIVE_DEVICE)
        if(stSetConfig->stConfigBody.u8SubDevice == SD_DRIVE_ID)
        {
            uint8_t result = SaveConfigFile(DRIVE_CONFIG_FILE, stSetConfig->stConfigBody.u16FileLen, g_ptempRecConfigFileData);
            SendExecutionResult(SET_SUB_DEVICE_CONFIG, stSetConfig->stCommandHead.u32CommandSeri,
                               result == 0 ? SUCCESS : FILE_CREATE_ERROR, 
                               result == 0 ? NO_ERROR : FILE_CREATE_ERROR, 
                               SD_DRIVE_ID, SD_RTU_ID);
        }
        #elif defined(CAR_DEVICE)
        if(stSetConfig->stConfigBody.u8SubDevice == SD_CAR_ID)
        {
            uint8_t result = SaveConfigFile(CAR_CONFIG_FILE, stSetConfig->stConfigBody.u16FileLen, g_ptempRecConfigFileData);
            SendExecutionResult(SET_SUB_DEVICE_CONFIG, stSetConfig->stCommandHead.u32CommandSeri,
                               result == 0 ? SUCCESS : FILE_CREATE_ERROR,
                               result == 0 ? NO_ERROR : FILE_CREATE_ERROR,
                               SD_CAR_ID, SD_DRIVE_ID);
        }
        #elif defined(FISH_DEVICE)
        if(stSetConfig->stConfigBody.u8SubDevice == SD_FISH_ID)
        {
            uint8_t result = SaveConfigFile(FISH_CONFIG_FILE, stSetConfig->stConfigBody.u16FileLen, g_ptempRecConfigFileData);
            SendExecutionResult(SET_SUB_DEVICE_CONFIG, stSetConfig->stCommandHead.u32CommandSeri,
                               result == 0 ? SUCCESS : FILE_CREATE_ERROR,
                               result == 0 ? NO_ERROR : FILE_CREATE_ERROR,
                               SD_FISH_ID, SD_CAR_ID);
        }
        #endif
        
        // 释放内存并重置状态
        if (g_ptempRecConfigFileData != NULL) {
            free(g_ptempRecConfigFileData);
            g_ptempRecConfigFileData = NULL;
        }
        g_u16SetConfigRecDatalen = 0;
        g_u16SetConfigExpectedNextFrame = 0xFFFF;
    }
}







// 3.1.20.上报运行日志文件（分包 + 服务器逐包回执）
/*
 * 下行：GTE_LOG            -> GETDEVICELOG { u8SubdeviceType, u8LogLevel }
 * 上行：REPORT_LOG         { 命令头; u8SubdeviceType; u8LogLevel; u32FileLen;
 *                             u16TotalPacketCount; u16packetSeri(从1开始); 分包数据(<=3072) }
 * 回执：WEB_REPORT_GETLOG  -> GETLOGREPORT { u8SubdeviceType, u8LogLevel, PacketSeri }
 *       每包等待回执 LOG_REPORT_ACK_TIMEOUT_S 秒,最多重发 LOG_REPORT_MAX_RETRY 次,
 *       仍无回执则终止本次上报（避免链路异常时长时间占用任务线程）。
 */

/**
 * @brief 读取 log.lg 环形缓冲的全部有效内容（物理顺序即时间顺序：先旧后新）
 *
 * log.c 的文件布局为 LogHeader{head,size} + MAX_LOG_SIZE 数据区,写入按 0->末尾->0 回绕：
 *   - 未回绕：数据区 = [0..head) 有效 + [head..MAX) 全 0x00 空白 -> 裁掉尾部 NUL 得有效长度
 *   - 已回绕：数据区 = [head..MAX) + [0..head),物理顺序就是"先旧后新",尾部非 0,不裁
 * 因此无需读 head/size：按物理顺序整块读数据区,再裁掉尾部 0x00 即可。
 *
 * @return 有效数据长度（写入 out）
 */
static uint32_t ReadLogRing(uint8_t *out, uint32_t out_cap, const char *path)
{
    if (out == NULL || out_cap == 0 || path == NULL) return 0;

    int fd = open(path, O_RDONLY);
    if (fd < 0)
    {
        LOG(LOG_ERROR, "ReadLogRing: open %s failed (%s)", path, strerror(errno));
        return 0;
    }

    uint32_t total = 0;
    uint32_t to_read = (out_cap < MAX_LOG_SIZE) ? out_cap : MAX_LOG_SIZE;

    if (lseek(fd, (off_t)sizeof(LogHeader), SEEK_SET) >= 0)
    {
        ssize_t r = read(fd, out, to_read);
        if (r < 0) r = 0;
        total = (uint32_t)r;
    }
    close(fd);

    /* 裁掉尾部 NUL：未回绕时尾部是未写入的 0x00 空白 */
    while (total > 0 && out[total - 1] == 0x00)
    {
        total--;
    }

    return total;
}

/**
 * @brief 服务器 GETLOGREPORT 回执处理
 * 由 dtudata_proc.c 的 RecCommandProc 在收到 WEB_REPORT_GETLOG 时调用,唤醒正在等该包的上报线程。
 */
void LogReportHandleAck(uint16_t packetSeri)
{
    pthread_mutex_lock(&g_log_report_ack_mutex);
    if (g_log_report_ack_pending && packetSeri == g_log_report_wait_seri)
    {
        g_log_report_ack_ok = true;
        g_log_report_ack_pending = false;
        pthread_cond_signal(&g_log_report_ack_cond);
        LOG(LOG_DEBUG, "LogReportHandleAck: GETLOGREPORT pkt %u acked", packetSeri);
    }
    else
    {
        LOG(LOG_DEBUG, "LogReportHandleAck: pkt %u (wait=%u pending=%d) ignored",
            packetSeri, g_log_report_wait_seri, g_log_report_ack_pending ? 1 : 0);
    }
    pthread_mutex_unlock(&g_log_report_ack_mutex);
}

/**
 * @brief 日志分包上送任务（RTU统一发往WEB）
 * @param arg GetLogTaskParam*（本函数负责释放；为NULL时按本机RTU日志处理）
 *
 * 同一时刻只允许一次日志上报：并发上报会互相覆盖等回执的包号,
 * 故用 g_log_report_busy 做互斥,重复请求直接忽略。
 */
void ReportLogFileEx(void *arg)
{
    GetLogTaskParam localParam;
    uint8_t *logData = NULL;

    memset(&localParam, 0, sizeof(localParam));

    if (arg != NULL)
    {
        GetLogTaskParam *p = (GetLogTaskParam *)arg;
        localParam = *p;
        free(p);
    }
    else
    {
        /* 兼容无参调用：上报本机日志 */
        localParam.u8SubdeviceType = SD_RTU_ID;
        localParam.u8LogLevel = 0;
        snprintf(localParam.filePath, sizeof(localParam.filePath), "%s", LOG_FILE);
    }

    /* 同一时刻只允许一次上报：并发上报会互相覆盖等待中的包号 */
    pthread_mutex_lock(&g_log_report_ack_mutex);
    if (g_log_report_busy)
    {
        pthread_mutex_unlock(&g_log_report_ack_mutex);
        LOG(LOG_WARNING, "ReportLogFileEx: another log report is running, device=%u request ignored",
            localParam.u8SubdeviceType);
        return;
    }
    g_log_report_busy = true;
    pthread_mutex_unlock(&g_log_report_ack_mutex);

    LOG(LOG_INFO, "ReportLogFileEx: device=%u level=%u file=%s",
        localParam.u8SubdeviceType, localParam.u8LogLevel, localParam.filePath);

    /* 读取日志环形缓冲全部有效数据 */
    logData = (uint8_t *)malloc(MAX_LOG_SIZE);
    if (logData == NULL)
    {
        LOG(LOG_ERROR, "ReportLogFileEx: malloc %u bytes for log failed", (unsigned)MAX_LOG_SIZE);
        goto cleanup;
    }

    uint32_t file_len = ReadLogRing(logData, MAX_LOG_SIZE, localParam.filePath);
    if (file_len == 0)
    {
        LOG(LOG_WARNING, "ReportLogFileEx: no log data in %s", localParam.filePath);
        goto cleanup;
    }

    uint32_t total_pkts = (file_len + LOG_REPORT_PACKET_MAX - 1) / LOG_REPORT_PACKET_MAX;
    if (total_pkts > 0xFFFF)
    {
        LOG(LOG_WARNING, "ReportLogFileEx: too many packets(%u), truncate to 0xFFFF", total_pkts);
        total_pkts = 0xFFFF;
    }

    LOG(LOG_INFO, "ReportLogFileEx: file_len=%u, packets=%u", file_len, total_pkts);

    for (uint32_t pkt = 0; pkt < total_pkts; pkt++)
    {
        uint32_t offset = pkt * LOG_REPORT_PACKET_MAX;
        uint32_t remain = file_len - offset;
        uint32_t this_len = (remain > LOG_REPORT_PACKET_MAX) ? LOG_REPORT_PACKET_MAX : remain;

        /* 组包：命令头 + 子设备类型 + 日志等级 + 文件总长 + 总包数 + 包序号 + 数据 */
        uint32_t pktsize = (uint32_t)sizeof(SeriverCommandHead)
                         + sizeof(uint8_t) + sizeof(uint8_t)
                         + sizeof(uint32_t) + sizeof(uint16_t) + sizeof(uint16_t)
                         + this_len;
        uint8_t *buf = (uint8_t *)calloc(1, pktsize);
        if (buf == NULL)
        {
            LOG(LOG_ERROR, "ReportLogFileEx: malloc packet buffer failed");
            goto cleanup;
        }

        SeriverCommandHead stHead;
        memset(&stHead, 0, sizeof(stHead));
        stHead.u32Command = REPORT_LOG;
        stHead.u32CommandSeri = g_u32CurrentCommandSerial++;
        stHead.u32CommandLen = pktsize;
        memcpy(stHead.au8StationID, g_aStationID, sizeof(g_aStationID));

        uint16_t total_pkts_u16 = (uint16_t)total_pkts;
        uint16_t pkt_u16 = (uint16_t)(pkt + 1);

        uint8_t *pPayload = buf;
        memcpy(pPayload, &stHead, sizeof(stHead));  pPayload += sizeof(stHead);
        *pPayload++ = localParam.u8SubdeviceType;
        *pPayload++ = localParam.u8LogLevel;
        memcpy(pPayload, &file_len, sizeof(uint32_t));         pPayload += sizeof(uint32_t);
        memcpy(pPayload, &total_pkts_u16, sizeof(uint16_t));   pPayload += sizeof(uint16_t);
        memcpy(pPayload, &pkt_u16, sizeof(uint16_t));          pPayload += sizeof(uint16_t);
        memcpy(pPayload, logData + offset, this_len);
        /* 不手动追加尾部：SendWeb_ICD_Data 会自动补 0xFFFFFFFF + EOF + CRC */

        bool acked = false;
        for (int retry = 0; retry < LOG_REPORT_MAX_RETRY && !acked; retry++)
        {
            /* 先登记等待的包号,再发送,避免回执早于登记导致丢唤醒 */
            pthread_mutex_lock(&g_log_report_ack_mutex);
            g_log_report_ack_pending = true;
            g_log_report_wait_seri = pkt_u16;
            g_log_report_ack_ok = false;
            pthread_mutex_unlock(&g_log_report_ack_mutex);

            SendWeb_ICD_Data(UP_EXPAND_CODE, buf, (uint16_t)pktsize, SD_RTU_ID, SD_WEB_ID);

            /* 等待服务器 WEB_REPORT_GETLOG 回执（PacketSeri == 当前包号） */
            pthread_mutex_lock(&g_log_report_ack_mutex);
            struct timespec timeout;
            clock_gettime(CLOCK_REALTIME, &timeout);
            timeout.tv_sec += LOG_REPORT_ACK_TIMEOUT_S;

            while (!g_log_report_ack_ok)
            {
                /* 超时或其他错误都退出等待,进入重发判断 */
                if (pthread_cond_timedwait(&g_log_report_ack_cond,
                                           &g_log_report_ack_mutex, &timeout) != 0)
                {
                    break;
                }
            }
            acked = g_log_report_ack_ok;
            g_log_report_ack_pending = false;
            pthread_mutex_unlock(&g_log_report_ack_mutex);

            if (!acked)
            {
                LOG(LOG_WARNING, "ReportLogFileEx: pkt %u no ack, retry %d/%d",
                    pkt_u16, retry + 1, LOG_REPORT_MAX_RETRY);
            }
        }

        free(buf);

        if (!acked)
        {
            LOG(LOG_ERROR, "ReportLogFileEx: server not ACK pkt %u after %d tries, abort sending log",
                pkt_u16, LOG_REPORT_MAX_RETRY);
            goto cleanup;
        }
    }

    LOG(LOG_INFO, "ReportLogFileEx: complete, %u packets sent (device=%u)",
        total_pkts, localParam.u8SubdeviceType);

cleanup:
    if (logData != NULL) free(logData);

    pthread_mutex_lock(&g_log_report_ack_mutex);
    g_log_report_busy = false;
    g_log_report_ack_pending = false;
    g_log_report_ack_ok = false;
    pthread_mutex_unlock(&g_log_report_ack_mutex);
}

/**
 * @brief 目标设备(DRIVE/CAR)：GTE_LOG 命中本机日志时,起 httpd 把 log.lg 提供给 RTU 拉取
 * @param arg CommandProcParam*（仅作占位,task_queue 要求 arg 非 NULL,本函数负责释放）
 */
void ServeLogFile(void *arg)
{
    if (arg != NULL)
    {
        CommandProcParam *p = (CommandProcParam *)arg;
        if (p->pData != NULL) free(p->pData);
        free(p);
    }

    /* 复制 log.lg 到公共目录（busybox httpd 需要可访问的路径）,并重启 httpd */
    char cmd[320];
    snprintf(cmd, sizeof(cmd),
             "mkdir -p /tmp/logserve; cp -f %s /tmp/logserve/log.lg 2>/dev/null; "
             "killall httpd 2>/dev/null; sleep 1; busybox httpd -h /tmp/logserve -p %d",
             LOG_FILE, LOG_SERVE_PORT);
    LOG(LOG_DEBUG, "ServeLogFile: serving %s on port %d", LOG_FILE, LOG_SERVE_PORT);
    LOG(LOG_DEBUG, "ServeLogFile: cmd=%s", cmd);
    IGNORE_RESULT(system(cmd));
}

/*
 * 旧接口保留（兼容老代码）：改为走新的分包+回执流程,上报本机RTU日志。
 * 注意：task_queue 要求 arg 非 NULL 才会执行回调,故这里构造参数入队。
 */
void ReportLogFile()
{
    GetLogTaskParam *pLogParam = (GetLogTaskParam *)malloc(sizeof(GetLogTaskParam));
    if (pLogParam == NULL)
    {
        LOG(LOG_ERROR, "ReportLogFile: malloc param failed");
        return;
    }
    memset(pLogParam, 0, sizeof(GetLogTaskParam));
    pLogParam->u8SubdeviceType = SD_RTU_ID;
    pLogParam->u8LogLevel = 0;
    snprintf(pLogParam->filePath, sizeof(pLogParam->filePath), "%s", LOG_FILE);

    if (!IsDtuChannelReady()) {
        LOG(LOG_ERROR, "ReportLogFile: platform channel not ready");
        free(pLogParam);
        return;
    }
    task_queue_add(&g_stUartDataTool[g_stDevicelist.DTU].taskQueue,
                   ReportLogFileEx, pLogParam, 0, 30 * 60 * 1000);
}

// 3.2.16.设置运行车本地配置文件
void SetCarConfig(void * arg) 
{
    if (arg == NULL) {
        // 处理空参数情况,避免空指针解引用
        return;
    }
    
    CommandProcParam *stCommand = (CommandProcParam *)arg;
    if (stCommand->pData == NULL) {
        // 处理空数据指针情况
        SendExecutionResult(SET_CAR_CONFIG, 0, 0,DEAL_TIMEOUT,SD_DRIVE_ID,SD_RTU_ID); // 发送失败结果,序列号设为0
        free(stCommand);   /* 复审 N6：入队时是深拷贝，三条路径都必须释放 */
        return;
    }
    
    SETCARCONFIG* config = (SETCARCONFIG *)stCommand->pData;
    uint8_t result = SaveConfigFile(CAR_CONFIG_FILE, config->u16FileLen, config->u8pFileData);
    SendExecutionResult(SET_CAR_CONFIG, config->stCommandHead.u32CommandSeri, result,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);

    /* 复审 N6：释放深拷贝的 pData 与参数结构体本身 */
    free(stCommand->pData);
    free(stCommand);
}

// 3.2.17.设置铅鱼本地配置文件
void SetFishConfig(void * arg) 
{
	if (arg == NULL) {
        // 处理空参数情况,避免空指针解引用
        return;
    }

	CommandProcParam *stCommand= (CommandProcParam *)arg;
	if (stCommand->pData == NULL) {
        // 处理空数据指针情况
        SendExecutionResult(SET_CAR_CONFIG, 0, 0,DEAL_TIMEOUT,SD_FISH_ID,SD_CAR_ID); // 发送失败结果,序列号设为0
        free(stCommand);   /* 复审 N6：入队时是深拷贝，三条路径都必须释放 */
        return;
    }
	SETFISHCONFIG* config = (SETFISHCONFIG*)stCommand->pData;
    uint8_t result = SaveConfigFile(FISH_CONFIG_FILE, config->u16FileLen, config->u8pFileData);
    SendExecutionResult(SET_FISH_CONFIG, config->stCommandHead.u32CommandSeri, result,NO_ERROR,SD_FISH_ID,SD_CAR_ID);

    /* 复审 N6：释放深拷贝的 pData 与参数结构体本身 */
    free(stCommand->pData);
    free(stCommand);
}



static void* upgrade_timeout_monitor(void* arg) {
    while (1) {
        sleep(10); // 每10秒检查一次

        // 检查退出标志
        pthread_mutex_lock(&g_upgrade_monitor_mutex);
        if (g_upgrade_monitor_exit) {
            pthread_mutex_unlock(&g_upgrade_monitor_mutex);
            break;
        }
        pthread_mutex_unlock(&g_upgrade_monitor_mutex);

        pthread_mutex_lock(&g_upgrade_mutex);
        if (g_upgradeState.is_upgrading) {
            time_t now = time(NULL);

            // 1. 整体超时检查（60秒无任何包）
            if (now - g_upgradeState.last_packet_time > UPGRADE_TIMEOUT_SEC) {
                LOG(LOG_WARNING, "Upgrade timeout detected (no packet for %ld seconds), aborting",
                    now - g_upgradeState.last_packet_time);
                
                // 清理资源
                if (g_upgradeState.file_fd > 0) {
                    close(g_upgradeState.file_fd);
                    g_upgradeState.file_fd = -1;
                }
                if (access(g_upgradeState.file_path, F_OK) == 0) {
                    remove(g_upgradeState.file_path);
                }
                
                // 重置升级状态
                memset(&g_upgradeState, 0, sizeof(UpgradeState));

                // 通知监控线程退出
                pthread_mutex_lock(&g_upgrade_monitor_mutex);
                g_upgrade_monitor_exit = 1;
                pthread_mutex_unlock(&g_upgrade_monitor_mutex);

                pthread_mutex_unlock(&g_upgrade_mutex);
                break; // 退出线程
            }

            // 2. 响应重发检查（30秒无下一包,且未达到最大重试次数）
            if (g_upgradeState.ack_sent && 
                (now - g_upgradeState.last_ack_time >= UPGRADE_ACK_RETRY_SEC)) {
                
                if (g_upgradeState.retry_count < UPGRADE_MAX_RETRY) {
                    // 发送上一包的确认响应
                    uint32_t cmd_seri = g_upgradeState.last_ack_seri;
                    #ifdef RTU_DEVICE
                        SendExecutionResultEx(UPDATE_SOFTWARE, cmd_seri, cmd_seri, SUCCESS, NO_ERROR, SD_RTU_ID, SD_WEB_ID);
                    #elif defined(DRIVE_DEVICE)
                        SendExecutionResultEx(UPDATE_SOFTWARE, cmd_seri, cmd_seri, SUCCESS, NO_ERROR, SD_DRIVE_ID, SD_RTU_ID);
                    #elif defined(CAR_DEVICE)
                        SendExecutionResultEx(UPDATE_SOFTWARE, cmd_seri, cmd_seri, SUCCESS, NO_ERROR, SD_CAR_ID, SD_DRIVE_ID);
                    #elif defined(FISH_DEVICE)
                        SendExecutionResultEx(UPDATE_SOFTWARE, cmd_seri, cmd_seri, SUCCESS, NO_ERROR, SD_FISH_ID, SD_CAR_ID);
                    #endif
                    LOG(LOG_DEBUG, "Re-sent ACK for packet seri %u (retry %d/%d)", 
                        cmd_seri, g_upgradeState.retry_count + 1, UPGRADE_MAX_RETRY);
                    
                    g_upgradeState.retry_count++;
                    g_upgradeState.last_ack_time = now;        // 刷新重发计时
                    g_upgradeState.last_packet_time = now;     // 重置整体超时计时
                } else {
                    // 已经重发了3次,不再重发,等待整体超时
                    LOG(LOG_DEBUG, "Reached max retry (%d) for packet seri %u, waiting for overall timeout", 
                        UPGRADE_MAX_RETRY, g_upgradeState.last_ack_seri);
                }
            }
        } else {
            // 升级已正常结束,退出监控线程
            pthread_mutex_lock(&g_upgrade_monitor_mutex);
            g_upgrade_monitor_exit = 1;
            pthread_mutex_unlock(&g_upgrade_monitor_mutex);
            pthread_mutex_unlock(&g_upgrade_mutex);
            break;
        }
        pthread_mutex_unlock(&g_upgrade_mutex);
    }

    // 线程退出,重置ID和标志
    pthread_mutex_lock(&g_upgrade_monitor_mutex);
    g_upgrade_monitor_thread = 0;
    g_upgrade_monitor_exit = 0;
    pthread_mutex_unlock(&g_upgrade_monitor_mutex);

    LOG(LOG_DEBUG, "Upgrade monitor thread exited");
    return NULL;
}


/* ===== 远程升级方案A：辅助函数 ===== */
#if !defined(RTU_DEVICE)   /* 仅目标机侧(FetchAndUpgradeTask)使用 */
/* 目标设备的可执行文件名（与各机 TARGET_FILE 尾名、RTU 缓存文件名保持一致） */
static const char *GetFirmwareTargetName(uint8_t u8SubDevice)
{
    switch (u8SubDevice)
    {
        case SD_RTU_ID:   return "xunhuan_rtu";
        case SD_DRIVE_ID: return "xunhuan_drive";
        case SD_CAR_ID:   return "xunhuan_car";
        default:          return "xunhuan_drive";
    }
}
#endif /* !RTU_DEVICE */


#if !defined(RTU_DEVICE)
/* 目标机侧：RTU 的 IP 字符串（优先用 tyls.conf 的 RTU_TCP_IP,未配置时用默认宏） */
static void GetFirmwareServerIp(char *out, size_t outLen)
{
    uint32_t ip = g_stTyls_config.u32RtuTcpIP;
    if (ip != 0)
    {
        snprintf(out, outLen, "%u.%u.%u.%u",
                 (unsigned)(ip & 0xFFu), (unsigned)((ip >> 8) & 0xFFu),
                 (unsigned)((ip >> 16) & 0xFFu), (unsigned)((ip >> 24) & 0xFFu));
    }
    else
    {
        snprintf(out, outLen, "%s", FIRMWARE_SERVER_IP);
    }
}
#endif


#if !defined(RTU_DEVICE)
/* 目标机侧：拉取固件前先确认能到达 RTU */
static bool IsLanRtuReachable(const char *szRtuIp)
{
    if (szRtuIp == NULL || szRtuIp[0] == '\0') return false;

    char cmd[128];
    snprintf(cmd, sizeof(cmd), "ping -c 1 -W 2 %s >/dev/null 2>&1", szRtuIp);
    int rc = system(cmd);
    LOG(LOG_DEBUG, "LAN check: ping RTU %s rc=%d", szRtuIp, rc);
    if (rc == 0) return true;
    if (rc == 127 || rc == 32512) return true;   /* 无 ping 命令时不阻塞升级 */
    return false;
}
#endif

// 3.2.26.远程升级 - 处理升级包
// 全局互斥锁,保护升级状态


void ProcessUpgradePacket(void *arg) 
{
    CommandProcParam *stCommand = (CommandProcParam *)arg;
    if (stCommand == NULL) {
        LOG(LOG_ERROR, "ProcessUpgradePacket: NULL argument");
        return;
    }
    
    // 深度复制参数，避免原始数据被修改
    CommandProcParam localParam;
    memset(&localParam, 0, sizeof(CommandProcParam));
    localParam.u16datalen = stCommand->u16datalen;
    localParam.u8ActionType = stCommand->u8ActionType;
    
    // 复制数据
    if (stCommand->pData && stCommand->u16datalen > 0) 
    {
        localParam.pData = malloc(stCommand->u16datalen);
        if (!localParam.pData) 
        {
            LOG(LOG_ERROR, "ProcessUpgradePacket: Failed to allocate memory for data copy");
            // 释放传入的参数
            if (stCommand->pData) free(stCommand->pData);
            free(stCommand);
            return;
        }
        memcpy(localParam.pData, stCommand->pData, stCommand->u16datalen);
    }
    
    // 立即释放传入的参数
    if (stCommand->pData) free(stCommand->pData);
    free(stCommand);
    
    // 使用本地副本继续处理
    uint8_t *pData = localParam.pData;
    uint32_t data_len = localParam.u16datalen;
    
    // 验证最小数据长度
    uint32_t min_header_len = sizeof(SeriverCommandHead) + 1 + sizeof(UpdateSoftwareHead);
    if (data_len < min_header_len) 
    {
        LOG(LOG_ERROR, "Data too short: %d < %d", data_len, min_header_len);
        #ifdef RTU_DEVICE
        
            SendExecutionResult(UPDATE_SOFTWARE, 0, DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_RTU_ID, SD_WEB_ID);
        #elif defined(DRIVE_DEVICE)
            SendExecutionResult(UPDATE_SOFTWARE, 0, DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        #elif defined(CAR_DEVICE)
            SendExecutionResult(UPDATE_SOFTWARE, 0, DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_CAR_ID, SD_DRIVE_ID);
        #elif defined(FISH_DEVICE)
            SendExecutionResult(UPDATE_SOFTWARE, 0, DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_FISH_ID, SD_CAR_ID);
        #endif
        // 清理本地副本
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    // 安全地访问结构体数据
    UpdateSoftware upgrade;
    memset(&upgrade, 0, sizeof(UpdateSoftware));
    
    // 复制命令头（安全方式）- 添加NULL检查
    if (pData == NULL) 
    {
        LOG(LOG_ERROR, "ProcessUpgradePacket: pData is NULL after copy");
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    memcpy(&upgrade.stCommandHead, pData, sizeof(SeriverCommandHead));
    
    // 计算偏移量
    uint32_t offset = sizeof(SeriverCommandHead);
    
    // 复制子设备类型
    upgrade.u8SubDevice = pData[offset];
    offset += 1;
    
    // 复制升级文件头
    memcpy(&upgrade.stUpdateSoftwareHead, pData + offset, sizeof(UpdateSoftwareHead));
    offset += sizeof(UpdateSoftwareHead);
    
    // 现在 fileData 指向实际的数据部分
    upgrade.fileData = pData + offset;
    
    uint16_t packet_seq = upgrade.stUpdateSoftwareHead.u16Seri;
    uint32_t file_size = upgrade.stUpdateSoftwareHead.u32FileSize;
    
    // 计算实际文件数据长度
    uint32_t file_data_len = data_len - offset;
    
    LOG(LOG_DEBUG, "ProcessUpgradePacket: total_len=%d, packet_seq=%d, file_size=%d, data_offset=%d, file_data_len=%d", 
        data_len, packet_seq, file_size, offset, file_data_len);

#if !defined(RTU_DEVICE)
    // ===== 方案A：识别 RTU 下发的"固件就绪，请拉取"通知包 =====
    // 约定：u16Seri == 0xFFFF 且 u32FileSize == 0 且无有效文件数据 = 拉取通知（非逐包数据）
    // 注意：通知包总长 35 = 24(命令头)+1(子设备)+6(升级头)+4(0xFFFFFFFF尾部)，
    //       offset=31 后 file_data_len=4（即尾部），故用 <= 4 兼容。
    if (packet_seq == 0xFFFF && file_size == 0 && file_data_len <= 4)
    {
        LOG(LOG_INFO, "Received firmware fetch notification from RTU, will download via httpd and upgrade");
        CommandProcParam *fetchParam = malloc(sizeof(CommandProcParam));
        if (fetchParam)
        {
            memset(fetchParam, 0, sizeof(CommandProcParam));
            fetchParam->u16datalen = 0;
            fetchParam->u8ActionType = START_SIGNAL;
            fetchParam->pData = NULL;
            task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                           FetchAndUpgradeTask, fetchParam, 0, 30*60*1000);
        }
        if (localParam.pData) free(localParam.pData);
        return;
    }
#endif

    // 保护全局升级状态的访问
    pthread_mutex_lock(&g_upgrade_mutex);

    // 获取当前时间
    time_t now = time(NULL);

    // 如果正在升级，检查整体超时（60秒无包）——这里作为第一层防护，监控线程也会做同样检查
    if (g_upgradeState.is_upgrading) 
    {
        if (now - g_upgradeState.last_packet_time > 120) 
        {
            LOG(LOG_WARNING, "Upgrade timeout detected (last packet %ld seconds ago), aborting current upgrade", 
                now - g_upgradeState.last_packet_time);
            
            // 清理当前升级资源
            if (g_upgradeState.file_fd > 0) {
                close(g_upgradeState.file_fd);
                g_upgradeState.file_fd = -1;
            }
            if (access(g_upgradeState.file_path, F_OK) == 0) {
                remove(g_upgradeState.file_path);
            }
            // 重置状态
            memset(&g_upgradeState, 0, sizeof(UpgradeState));
            g_upgradeState.is_upgrading = false;
            // 不发送错误，等待新包处理时决定如何处理
        }
    }
    
    // 第一包初始化
    if (packet_seq == 1) 
    {
        // ========== 启动监控线程 ==========
        pthread_mutex_lock(&g_upgrade_monitor_mutex);
        // 如果存在之前的监控线程，先等待其结束
        if (g_upgrade_monitor_thread != 0) 
        {
            LOG(LOG_DEBUG, "Previous monitor thread still running, waiting for it to finish...");
            g_upgrade_monitor_exit = 1;  // 请求退出
            pthread_mutex_unlock(&g_upgrade_monitor_mutex);
            pthread_join(g_upgrade_monitor_thread, NULL);  // 等待结束
            pthread_mutex_lock(&g_upgrade_monitor_mutex);
            g_upgrade_monitor_thread = 0;
            g_upgrade_monitor_exit = 0;  // 重置退出标志
        }
        // 创建新监控线程
        if (pthread_create(&g_upgrade_monitor_thread, NULL, upgrade_timeout_monitor, NULL) != 0) {
            LOG(LOG_ERROR, "Failed to create upgrade monitor thread");
            g_upgrade_monitor_thread = 0;
        }
        pthread_mutex_unlock(&g_upgrade_monitor_mutex);
        // ========== 监控线程启动完成 ==========

        // 检查是否已经在处理升级（可能由于超时后状态已清，这里重新初始化）
        if (g_upgradeState.file_fd > 0) {
            LOG(LOG_WARNING, "Upgrade already in progress, closing previous file");
            close(g_upgradeState.file_fd);
            g_upgradeState.file_fd = -1;
        }
        
        // 初始化升级状态
        memset(&g_upgradeState, 0, sizeof(UpgradeState));
        g_upgradeState.total_size = file_size;
        g_upgradeState.received_size = 0;
        g_upgradeState.packet_sequence = 1;
        g_upgradeState.is_upgrading = true;
        g_upgradeState.last_packet_time = now;          // 整体超时起始时间
        // 注意：ack_sent 和 retry_count 默认0，稍后在处理成功后设置
        // 安全复制文件路径
        // 方案A：RTU 按目标设备选择缓存路径；本机目标仍用 TMP_FILE
        #ifdef RTU_DEVICE
        if (upgrade.u8SubDevice != SD_RTU_ID)
        {
            // 确保固件缓存目录存在
            mkdir(FIRMWARE_CACHE_DIR, 0755);
            // 目标文件名与各机 TARGET_FILE 同名，供目标机 wget 拉取
            const char *targetName = NULL;
            switch (upgrade.u8SubDevice)
            {
                case SD_DRIVE_ID: targetName = "xunhuan_drive"; break;
                case SD_CAR_ID:   targetName = "xunhuan_car";   break;
                case SD_FISH_ID:  targetName = "xunhuan_fish";  break;
                default:          targetName = "xunhuan_drive"; break;
            }
            snprintf(g_upgradeState.file_path, sizeof(g_upgradeState.file_path),
                     "%s/%s", FIRMWARE_CACHE_DIR, targetName);
            LOG(LOG_DEBUG, "RTU caching firmware for subdevice %u to %s", 
                upgrade.u8SubDevice, g_upgradeState.file_path);
        }
        else
        {
            strncpy(g_upgradeState.file_path, TMP_FILE, sizeof(g_upgradeState.file_path) - 1);
            g_upgradeState.file_path[sizeof(g_upgradeState.file_path) - 1] = '\0';
        }
        #else
        strncpy(g_upgradeState.file_path, TMP_FILE, sizeof(g_upgradeState.file_path) - 1);
        g_upgradeState.file_path[sizeof(g_upgradeState.file_path) - 1] = '\0';
        #endif
        
        LOG(LOG_DEBUG, "Creating temporary file: %s", g_upgradeState.file_path);
        
        // 创建临时文件
        g_upgradeState.file_fd = open(g_upgradeState.file_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (g_upgradeState.file_fd < 0) 
        {
            LOG(LOG_ERROR, "Failed to create temp file: %s, error: %s", g_upgradeState.file_path, strerror(errno));
            g_upgradeState.is_upgrading = false;
            #ifdef RTU_DEVICE
                // void SendUpdateState(uint16_t u16FileSeri, uint8_t state,uint8_t subDeviceType,  uint8_t u8Source, uint8_t u8Dest)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_RTU_ID,SD_RTU_ID,SD_WEB_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_DRIVE_ID,SD_DRIVE_ID,SD_RTU_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_CAR_ID,SD_CAR_ID,SD_DRIVE_ID);
               // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_FISH_ID,SD_FISH_ID,SD_CAR_ID);
                // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
            
            pthread_mutex_unlock(&g_upgrade_mutex);
            if (localParam.pData) free(localParam.pData);
            return;
        }
        
        LOG(LOG_INFO, "Created upgrade file: %s, total size: %u bytes", TMP_FILE, file_size);
    }
    else  // 非第一包，检查是否正处于升级状态
    {
        if (!g_upgradeState.is_upgrading) 
        {
            LOG(LOG_ERROR, "Received packet %d but no upgrade in progress (possible timeout or not started)", packet_seq);
             #ifdef RTU_DEVICE
                // void SendUpdateState(uint16_t u16FileSeri, uint8_t state,uint8_t subDeviceType,  uint8_t u8Source, uint8_t u8Dest)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_RTU_ID,SD_RTU_ID,SD_WEB_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_DRIVE_ID,SD_DRIVE_ID,SD_RTU_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_CAR_ID,SD_CAR_ID,SD_DRIVE_ID);
               // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_FISH_ID,SD_FISH_ID,SD_CAR_ID);
                // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
            pthread_mutex_unlock(&g_upgrade_mutex);
            if (localParam.pData) free(localParam.pData);
            return;
        }
    }
    
    // 检查包序号是否连续
    if (packet_seq != g_upgradeState.packet_sequence) 
    {
        // 重复旧包（packet_seq < expected）：说明是发送方重传已确认过的包，
        // 只需重新回 UPDATE_WAINTING 确认，不中止升级、不清状态
        if (packet_seq < g_upgradeState.packet_sequence) 
        {
            LOG(LOG_WARNING, "Received duplicate packet %d (expected %d), re-send WAINTING ACK",
                packet_seq, g_upgradeState.packet_sequence);
            #ifdef RTU_DEVICE
                SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_FISH_ID, SD_CAR_ID);
            #endif
            pthread_mutex_unlock(&g_upgrade_mutex);
            if (localParam.pData) free(localParam.pData);
            return;
        }

        // 丢包/乱序（packet_seq > expected）：真正的异常，中止升级
        LOG(LOG_ERROR, "Packet sequence mismatch: expected %d, got %d", 
            g_upgradeState.packet_sequence, packet_seq);
        g_upgradeState.is_upgrading = false;
         #ifdef RTU_DEVICE
                // void SendUpdateState(uint16_t u16FileSeri, uint8_t state,uint8_t subDeviceType,  uint8_t u8Source, uint8_t u8Dest)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_RTU_ID,SD_RTU_ID,SD_WEB_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_DRIVE_ID,SD_DRIVE_ID,SD_RTU_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_CAR_ID,SD_CAR_ID,SD_DRIVE_ID);
               // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_FISH_ID,SD_FISH_ID,SD_CAR_ID);
                // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
        
        pthread_mutex_unlock(&g_upgrade_mutex);
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    // 验证文件数据长度
    if (file_data_len == 0) 
    {
        LOG(LOG_ERROR, "File data length is 0");
        g_upgradeState.is_upgrading = false;
         #ifdef RTU_DEVICE
                // void SendUpdateState(uint16_t u16FileSeri, uint8_t state,uint8_t subDeviceType,  uint8_t u8Source, uint8_t u8Dest)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_RTU_ID,SD_RTU_ID,SD_WEB_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_DRIVE_ID,SD_DRIVE_ID,SD_RTU_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_CAR_ID,SD_CAR_ID,SD_DRIVE_ID);
               // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_FISH_ID,SD_FISH_ID,SD_CAR_ID);
                // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
        
        pthread_mutex_unlock(&g_upgrade_mutex);
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    // 检查文件指针是否有效
    if (upgrade.fileData == NULL) 
    {
        LOG(LOG_ERROR, "File data pointer is NULL");
        g_upgradeState.is_upgrading = false;
         #ifdef RTU_DEVICE
                // void SendUpdateState(uint16_t u16FileSeri, uint8_t state,uint8_t subDeviceType,  uint8_t u8Source, uint8_t u8Dest)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_RTU_ID,SD_RTU_ID,SD_WEB_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_DRIVE_ID,SD_DRIVE_ID,SD_RTU_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_CAR_ID,SD_CAR_ID,SD_DRIVE_ID);
               // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_FISH_ID,SD_FISH_ID,SD_CAR_ID);
                // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
        
        pthread_mutex_unlock(&g_upgrade_mutex);
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    // 验证文件数据指针是否在有效范围内
    if ((uintptr_t)upgrade.fileData < (uintptr_t)pData || 
        (uintptr_t)upgrade.fileData + file_data_len > (uintptr_t)pData + data_len)
    {
        LOG(LOG_ERROR, "File data pointer out of bounds");
        g_upgradeState.is_upgrading = false;
         #ifdef RTU_DEVICE
                // void SendUpdateState(uint16_t u16FileSeri, uint8_t state,uint8_t subDeviceType,  uint8_t u8Source, uint8_t u8Dest)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_RTU_ID,SD_RTU_ID,SD_WEB_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_DRIVE_ID,SD_DRIVE_ID,SD_RTU_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_CAR_ID,SD_CAR_ID,SD_DRIVE_ID);
               // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_FISH_ID,SD_FISH_ID,SD_CAR_ID);
                // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
        
        pthread_mutex_unlock(&g_upgrade_mutex);
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    LOG(LOG_DEBUG, "Writing %d bytes to file fd=%d", file_data_len, g_upgradeState.file_fd);
    
    /* ===== 首包 ELF 魔数守卫 =====
       升级文件必须以 7F 45 4C 46 开头; 若首包开头不是 ELF, 说明取数偏移/多写已错位,
       立即中止并保留旧程序, 避免把坏文件替换上去(表现为 PLT reloc / nit 错误)。 */
    if (packet_seq == 1 && memcmp(upgrade.fileData, "\x7f" "ELF", 4) != 0)
    {
        LOG(LOG_ERROR, "upgrade: packet1 not ELF (%02x %02x %02x %02x), abort, keep old program",
            (unsigned char)upgrade.fileData[0], (unsigned char)upgrade.fileData[1],
            (unsigned char)upgrade.fileData[2], (unsigned char)upgrade.fileData[3]);
        g_upgradeState.is_upgrading = false;
        if (g_upgradeState.file_fd > 0) { close(g_upgradeState.file_fd); g_upgradeState.file_fd = -1; }
        if (g_upgradeState.file_path[0] != '\0') remove(g_upgradeState.file_path);
        pthread_mutex_unlock(&g_upgrade_mutex);
        if (localParam.pData) free(localParam.pData);
        return;
    }

    if (packet_seq == 1 && file_data_len > 1400)
    {
        const unsigned char *q = (const unsigned char *)upgrade.fileData + 1330;
        LOG(LOG_ERROR, "PROBE p1[1330..1373]: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x",
            q[0],q[1],q[2],q[3],q[4],q[5],q[6],q[7],q[8],q[9],q[10],q[11],
            q[12],q[13],q[14],q[15],q[16],q[17],q[18],q[19],q[20],q[21],q[22],q[23],
            q[24],q[25],q[26],q[27],q[28],q[29],q[30],q[31],q[32],q[33],q[34],q[35],
            q[36],q[37],q[38],q[39],q[40],q[41],q[42],q[43]);
    }

    // 写入文件
    ssize_t written = write(g_upgradeState.file_fd, upgrade.fileData, file_data_len);
    if (written != file_data_len) 
    {
        g_upgradeState.is_upgrading = false;
        LOG(LOG_ERROR, "Write failed: expected %d bytes, written %ld bytes, error: %s (errno=%d)", 
            file_data_len, written, strerror(errno), errno);
        
        // 检查具体错误原因
        if (errno == EFAULT) 
        {
            LOG(LOG_ERROR, "EFAULT: Bad address - fileData pointer is invalid");
            LOG(LOG_DEBUG, "fileData pointer: %p, data range: [%p, %p]", 
                upgrade.fileData, pData, pData + data_len);
        } 
        else if (errno == EBADF) 
        {
            LOG(LOG_ERROR, "EBADF: Bad file descriptor - file fd=%d is invalid", g_upgradeState.file_fd);
        } 
        else if (errno == ENOSPC) 
        {
            LOG(LOG_ERROR, "ENOSPC: No space left on device");
        }
        
        // 清理资源
        if (g_upgradeState.file_fd > 0) 
        {
            close(g_upgradeState.file_fd);
            g_upgradeState.file_fd = -1;
        }
        
        if (access(TMP_FILE, F_OK) == 0) 
        {
            remove(TMP_FILE);
        }
        
         #ifdef RTU_DEVICE
                // void SendUpdateState(uint16_t u16FileSeri, uint8_t state,uint8_t subDeviceType,  uint8_t u8Source, uint8_t u8Dest)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_RTU_ID,SD_RTU_ID,SD_WEB_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_DRIVE_ID,SD_DRIVE_ID,SD_RTU_ID);
                //SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_CAR_ID,SD_CAR_ID,SD_DRIVE_ID);
               // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendUpdateState(packet_seq,UPDATE_ERROR,SD_FISH_ID,SD_FISH_ID,SD_CAR_ID);
                // SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
        
        // 重置升级状态
        memset(&g_upgradeState, 0, sizeof(UpgradeState));
        
        pthread_mutex_unlock(&g_upgrade_mutex);
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    // 确保数据写入磁盘
    fsync(g_upgradeState.file_fd);
    
    // 更新状态
    g_upgradeState.received_size += file_data_len;
    g_upgradeState.packet_sequence++;
    g_upgradeState.last_packet_time = now;          // 刷新整体超时计时
    
    LOG(LOG_DEBUG, "Packet %d: wrote %d bytes, total received: %u/%u bytes", 
        packet_seq, file_data_len, g_upgradeState.received_size, g_upgradeState.total_size);
    {
        off_t cur = lseek(g_upgradeState.file_fd, 0, SEEK_CUR);
        LOG(LOG_INFO, "upgrade probe: seq=%u off=%ld chunk=%u head=%02x%02x%02x%02x",
            packet_seq, (long)cur, file_data_len,
            (unsigned char)upgrade.fileData[0], (unsigned char)upgrade.fileData[1],
            (unsigned char)upgrade.fileData[2], (unsigned char)upgrade.fileData[3]);
    }

    /* ===== 收尾三关校验：大小 / ELF 魔数 / ARM 机器码 ===== */
    if (g_upgradeState.file_fd > 0 && file_size > 0)
    {
        struct stat st;
        if (fstat(g_upgradeState.file_fd, &st) == 0 && (uint32_t)st.st_size >= (uint32_t)file_size)
        {
            uint8_t hdr[20];
            memset(hdr, 0, sizeof(hdr));
            if (pread(g_upgradeState.file_fd, hdr, sizeof(hdr), 0) == (ssize_t)sizeof(hdr))
            {
                if ((uint32_t)st.st_size != (uint32_t)file_size ||
                    memcmp(hdr, "\x7f" "ELF", 4) != 0 || hdr[18] != 0x28)
                {
                    LOG(LOG_ERROR, "upgrade verify FAIL: size=%ld/%u magic=%02x%02x%02x%02x mach=%02x%02x -> keep old program",
                        (long)st.st_size, file_size, hdr[0], hdr[1], hdr[2], hdr[3], hdr[18], hdr[19]);
                    g_upgradeState.is_upgrading = false;
                    close(g_upgradeState.file_fd);
                    g_upgradeState.file_fd = -1;
                    if (g_upgradeState.file_path[0] != '\0') remove(g_upgradeState.file_path);
                    pthread_mutex_unlock(&g_upgrade_mutex);
                    if (localParam.pData) free(localParam.pData);
                    return;
                }
                /* ===== ELF 结构校验：段表在文件内 + 每个 section 数据不越界 ===== */
                {
                    uint8_t eh[52];
                    uint32_t e_shoff = 0; uint16_t e_shentsize = 0, e_shnum = 0;
                    if (pread(g_upgradeState.file_fd, eh, 52, 0) == 52)
                    {
                        memcpy(&e_shoff, eh + 0x20, 4);
                        memcpy(&e_shentsize, eh + 0x2E, 2);
                        memcpy(&e_shnum, eh + 0x30, 2);

                        uint32_t sh_end = e_shoff + (uint32_t)e_shentsize * (uint32_t)e_shnum;
                        int bad_idx = -1;
                        uint32_t bad_off = 0, bad_size = 0;

                        if (e_shentsize == 0 || e_shnum == 0 || sh_end > (uint32_t)file_size)
                        {
                            bad_idx = -2;
                        }
                        else
                        {
                            uint16_t si;
                            for (si = 0; si < e_shnum; si++)
                            {
                                uint8_t sh[40];
                                uint32_t o = 0, sz = 0;
                                if (pread(g_upgradeState.file_fd, sh, 40,
                                          (off_t)e_shoff + (off_t)si * e_shentsize) != 40)
                                { bad_idx = si; break; }
                                memcpy(&o, sh + 16, 4);
                                memcpy(&sz, sh + 20, 4);
                                if ((uint64_t)o + (uint64_t)sz > (uint64_t)file_size)
                                { bad_idx = si; bad_off = o; bad_size = sz; break; }
                            }
                        }

                        if (bad_idx != -1)
                        {
                            LOG(LOG_ERROR,
                                "upgrade verify FAIL: ELF structure bad: e_shoff=%u entsize=%u num=%u "
                                "sh_end=%u file_size=%u bad_section=%d off=%u size=%u -> keep old program",
                                e_shoff, e_shentsize, e_shnum, sh_end, file_size, bad_idx, bad_off, bad_size);
                            g_upgradeState.is_upgrading = false;
                            close(g_upgradeState.file_fd);
                            g_upgradeState.file_fd = -1;
                            if (g_upgradeState.file_path[0] != '\0') remove(g_upgradeState.file_path);
                            pthread_mutex_unlock(&g_upgrade_mutex);
                            if (localParam.pData) free(localParam.pData);
                            return;
                        }
                        LOG(LOG_INFO, "upgrade verify: section table OK (%u sections, sh_end=%u, file=%u)",
                            e_shnum, sh_end, file_size);
                    }
                }

                fsync(g_upgradeState.file_fd);
                LOG(LOG_INFO, "upgrade verify OK: size=%u, ARM ELF", (unsigned)st.st_size);
            }
        }
    }
    
    
    // 检查是否完成 - 使用 >= 防止整数溢出
    if (g_upgradeState.received_size >= g_upgradeState.total_size) 
    {
        // 符合要求：包接收成功（非末包），回复 UPDATE_WAINTING + 接收到的序号
        #ifdef RTU_DEVICE
            SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_RTU_ID, SD_WEB_ID);
        #elif defined(DRIVE_DEVICE)
            SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_DRIVE_ID, SD_RTU_ID);
        #elif defined(CAR_DEVICE)
            SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_CAR_ID, SD_DRIVE_ID);
        #elif defined(FISH_DEVICE)
            SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_FISH_ID, SD_CAR_ID);
        #endif
        g_upgradeState.is_upgrading = false;
        LOG(LOG_INFO, "Upgrade file transfer completed: %u bytes", g_upgradeState.received_size);
        
        // 关闭文件
        if (g_upgradeState.file_fd > 0) 
        {
            close(g_upgradeState.file_fd);
            g_upgradeState.file_fd = -1;
        }
        
        // 验证文件
        if (VerifyUpgradeFile()) 
        {
            /* 升级校验通过：删除旧固件生成的 log.lg。
               RTU 缓存与目标机拉取两条路径都会执行到本分支，
               统一在替换程序前清掉旧日志，避免旧 5MB 缓冲尺寸与新 2MB 程序不兼容导致段错误。 */
            remove(LOG_FILE);
#ifdef RTU_DEVICE
            // ===== 方案A：RTU 缓存完目标机（非RTU）固件后，启动 httpd 并向目标机发拉取通知 =====
            if (upgrade.u8SubDevice != SD_RTU_ID)
            {
                LOG(LOG_INFO, "RTU firmware cached for subdevice %u, starting httpd and notifying target...",
                    upgrade.u8SubDevice);

                // 1. 启动 busybox httpd 服务 /firmware_cache（8080 端口）
                //    先清理历史残留的 httpd 进程，避免 bind: Address already in use
                char httpd_cmd[160];
                snprintf(httpd_cmd, sizeof(httpd_cmd),
                         "killall httpd 2>/dev/null; sleep 1; busybox httpd -h %s -p %d",
                         FIRMWARE_CACHE_DIR, FIRMWARE_HTTP_PORT);
                LOG(LOG_DEBUG, "RTU starting httpd: %s", httpd_cmd);
                IGNORE_RESULT(system(httpd_cmd));

                // 2. 构造"固件就绪，请拉取"通知包：u16Seri=0xFFFF, u32FileSize=0, 无数据
                uint8_t notify_buf[sizeof(SeriverCommandHead) + 1 + sizeof(UpdateSoftwareHead) + 4];
                memset(notify_buf, 0, sizeof(notify_buf));

                SeriverCommandHead nhead;
                memset(&nhead, 0, sizeof(nhead));
                nhead.u32Command = UPDATE_SOFTWARE;
                nhead.u32CommandSeri = g_u32CommansSeri++;
                nhead.u32CommandLen = sizeof(notify_buf);
                memcpy(nhead.au8StationID, g_aStationID, sizeof(g_aStationID));

                uint8_t *np = notify_buf;
                memcpy(np, &nhead, sizeof(nhead)); np += sizeof(nhead);
                *np++ = upgrade.u8SubDevice;

                UpdateSoftwareHead unhead;
                unhead.u16Seri = 0xFFFF;      // 拉取通知标记
                unhead.u32FileSize = 0;       // 无逐包数据
                memcpy(np, &unhead, sizeof(unhead)); np += sizeof(unhead);
                uint32_t tail = SeriverCommandtail;
                memcpy(np, &tail, sizeof(tail));

                // 3. 经现有 TCP/串口命令通道通知目标机（DRIVE/CAR/FISH 收到后走 FetchAndUpgradeTask）
                uint8_t dest_id = upgrade.u8SubDevice;
                uint8_t next_hop = (upgrade.u8SubDevice == SD_DRIVE_ID) ? SD_DRIVE_ID : SD_CAR_ID;
                SendDataToDes(notify_buf, sizeof(notify_buf), SD_RTU_ID, next_hop);

                LOG(LOG_INFO, "RTU sent fetch notification to subdevice %u via hop %u (seri=0xFFFF)",
                    dest_id, next_hop);

                // ===== 通知后保留"待确认拉取"状态（RTU 兜底判定拉取结果）=====
                // 目标机拉取结果(REPORT_RESULT)经链路回 RTU 时清除本状态；
                // 若超时(UPGRADE_TIMEOUT_SEC)仍无任何确认，upgrade_timeout_monitor
                // 将主动向 WEB 回复成功/失败，不再依赖目标机上报。
                {
                    time_t tnow = time(NULL);
                    g_upgradeState.is_upgrading     = true;
                    g_upgradeState.fetch_pending    = true;
                    g_upgradeState.fetch_web_seri   = upgrade.stCommandHead.u32CommandSeri;
                    g_upgradeState.fetch_send_time  = tnow;
                    g_upgradeState.last_packet_time = tnow;
                    g_upgradeState.u8SubDevice      = upgrade.u8SubDevice;
                    g_upgradeState.file_fd          = -1;
                    g_upgradeState.ack_sent         = false;
                    g_upgradeState.retry_count      = 0;
                    g_upgradeState.fetch_seen       = false;
                    g_upgradeState.fetch_inotify_fd = -1;
                    g_upgradeState.fetch_inotify_wd = -1;

                    /* 用 inotify 监控固件缓存文件：目标机 wget 打开/读取文件即触发事件，
                       即使目标机重启导致结果回传丢失，RTU 也能确认"拉取确实发生" */
                    int ifd = inotify_init();
                    if (ifd >= 0)
                    {
                        fcntl(ifd, F_SETFL, fcntl(ifd, F_GETFL, 0) | O_NONBLOCK);
                        int iwd = inotify_add_watch(ifd, g_upgradeState.file_path,
                                                    IN_OPEN | IN_ACCESS | IN_CLOSE_NOWRITE);
                        if (iwd >= 0)
                        {
                            g_upgradeState.fetch_inotify_fd = ifd;
                            g_upgradeState.fetch_inotify_wd = iwd;
                        }
                        else
                        {
                            close(ifd);
                        }
                    }
                    LOG(LOG_DEBUG, "RTU waiting target(%u) fetch confirm, web seri=%u, timeout=%ds",
                        (unsigned)g_upgradeState.u8SubDevice, (unsigned)g_upgradeState.fetch_web_seri,
                        UPGRADE_TIMEOUT_SEC);
                }
                pthread_mutex_unlock(&g_upgrade_mutex);
                if (localParam.pData) free(localParam.pData);
                return;
            }
#endif
            // 备份原文件（如果存在）
            if (access(TARGET_FILE, F_OK) == 0) 
            {
                if (rename(TARGET_FILE, BACKUP_FILE) != 0) {
                    LOG(LOG_WARNING, "Failed to backup original file: %s", strerror(errno));
                }
            }
            
            // 更新文件
            if (rename(TMP_FILE, TARGET_FILE) == 0) 
            {
                LOG(LOG_DEBUG, "Upgrade successful! File replaced: %s", TARGET_FILE);
                #ifdef RTU_DEVICE
                    SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, SUCCESS, UPDATE_SUCCESS, SD_RTU_ID, SD_WEB_ID);
                #elif defined(DRIVE_DEVICE)
                    SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, SUCCESS, UPDATE_SUCCESS, SD_DRIVE_ID, SD_RTU_ID);
                #elif defined(CAR_DEVICE)
                    SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, SUCCESS, UPDATE_SUCCESS, SD_CAR_ID, SD_DRIVE_ID);
                #elif defined(FISH_DEVICE)
                    SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, SUCCESS, UPDATE_SUCCESS, SD_FISH_ID, SD_CAR_ID);
                #endif
                sleep(1);
                sync();
                reboot(RB_AUTOBOOT);
            } 
            else 
            {
                LOG(LOG_ERROR, "Failed to rename temp file: %s", strerror(errno));
                #ifdef RTU_DEVICE
                    SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
                #elif defined(DRIVE_DEVICE)
                    SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
                #elif defined(CAR_DEVICE)
                    SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
                #elif defined(FISH_DEVICE)
                    SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
                #endif
                
                // 如果重命名失败，尝试恢复备份
                if (access(BACKUP_FILE, F_OK) == 0) 
                {
                    if (rename(BACKUP_FILE, TARGET_FILE) == 0) 
                    {
                        LOG(LOG_INFO, "Restored original file from backup");
                    }
                }
            }
        } 
        else 
        {
            LOG(LOG_ERROR, "Upgrade file verification failed");
            g_upgradeState.is_upgrading = false;
            remove(TMP_FILE);
            #ifdef RTU_DEVICE
                SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_RTU_ID, SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
                SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                SendExecutionResult(UPDATE_SOFTWARE, upgrade.stCommandHead.u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_FISH_ID, SD_CAR_ID);
            #endif
        }
        
        // 重置状态（is_upgrading 已为 false）
        memset(&g_upgradeState, 0, sizeof(UpgradeState));
    }
    else  // 非末包
    {
        // 记录待重发信息，重置重发计数
        g_upgradeState.last_ack_seri = upgrade.stCommandHead.u32CommandSeri;
        g_upgradeState.last_ack_time = now;
        g_upgradeState.ack_sent = true;
        g_upgradeState.retry_count = 0;   // 新包开始，重发计数清零
        g_upgradeState.last_packet_seq = packet_seq;   // 保存文件包序号（用于重发ReportUpdateResult）
        g_upgradeState.u8SubDevice = upgrade.u8SubDevice; // 保存子设备类型

        // 符合要求：包接收成功（非末包），回复 UPDATE_WAINTING + 接收到的序号
        #ifdef RTU_DEVICE
            SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_RTU_ID, SD_WEB_ID);
        #elif defined(DRIVE_DEVICE)
            SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_DRIVE_ID, SD_RTU_ID);
        #elif defined(CAR_DEVICE)
            SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_CAR_ID, SD_DRIVE_ID);
        #elif defined(FISH_DEVICE)
            SendUpdateState(packet_seq, UPDATE_WAINTING, upgrade.u8SubDevice, SD_FISH_ID, SD_CAR_ID);
        #endif
    }
    
    // 释放互斥锁
    pthread_mutex_unlock(&g_upgrade_mutex);
    
    // 清理本地副本
    if (localParam.pData) {
        free(localParam.pData);
    }
}

void SendUpdateState(uint16_t u16FileSeri, uint8_t state,uint8_t subDeviceType,  uint8_t u8Source, uint8_t u8Dest)
{
    ReportUpdateResult stUpdateResult;
    memset(&stUpdateResult, 0, sizeof(ReportUpdateResult));
    stUpdateResult.stCommandHead.u32Command = REPORT_UPDATE_SOFTWARE_STATE;
    stUpdateResult.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stUpdateResult.stCommandHead.u32CommandLen = sizeof(ReportUpdateResult)  + sizeof(SeriverCommandTail);
    memcpy(&stUpdateResult.stCommandHead.au8StationID,&g_aStationID,sizeof(g_aStationID));
    stUpdateResult.u8UpdateState = state;
    stUpdateResult.u8SubdeviceType = subDeviceType;
    stUpdateResult.u16ReceivedFileSeri = u16FileSeri;
    if(u8Dest !=SD_WEB_ID)
	{
		SendDataToDes((uint8_t *)&stUpdateResult, sizeof(ReportUpdateResult),u8Source,u8Dest);
	}
	else
	{
		SendWeb_ICD_Data(UP_EXPAND_CODE,(uint8_t *)&stUpdateResult, sizeof(ReportUpdateResult),SD_RTU_ID,SD_WEB_ID);
	}
  
}



#if !defined(RTU_DEVICE)
/* ===== 方案A：目标机(DRIVE/CAR)收到"固件就绪"通知后,从 RTU 的 httpd 拉取固件并升级 =====
 * 流程：wget RTU:8080/<可执行名> -> TMP_FILE -> 校验大小/ELF -> 备份 -> 替换 -> 回执 -> 重启 */
void FetchAndUpgradeTask(void *arg)
{
    /* arg 只是让 task_queue 能执行回调的占位参数（可能已是 NULL）；
       其中的 u32CommandSeri 是后台原始命令序号,用于回执匹配 */
    uint32_t u32CmdSeri = 0;
    if (arg != NULL)
    {
        CommandProcParam *p = (CommandProcParam *)arg;
        u32CmdSeri = p->u32CommandSeri;
        if (p->pData != NULL) free(p->pData);
        free(p);
    }
    (void)u32CmdSeri;   /* FISH 构型下回执分支未编译，避免 unused 告警 */

    char szServerIp[32];
    GetFirmwareServerIp(szServerIp, sizeof(szServerIp));

    /* 拉取前先确认局域网可达,不可达直接回失败,不必等 wget 重试 3 次 */
    if (!IsLanRtuReachable(szServerIp))
    {
        LOG(LOG_ERROR, "FetchAndUpgradeTask: RTU(%s) is unreachable in LAN, abort", szServerIp);
        #ifdef DRIVE_DEVICE
            SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, DEVICE_NOT_CONNECTED, DEVICE_NOT_CONNECTED, SD_DRIVE_ID, SD_RTU_ID);
        #elif defined(CAR_DEVICE)
            SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, DEVICE_NOT_CONNECTED, DEVICE_NOT_CONNECTED, SD_CAR_ID, SD_DRIVE_ID);
        #endif
        return;
    }

    uint8_t u8Self =
    #ifdef DRIVE_DEVICE
        SD_DRIVE_ID;
    #elif defined(CAR_DEVICE)
        SD_CAR_ID;
    #else
        SD_DRIVE_ID;
    #endif

    const char *pTargetName = GetFirmwareTargetName(u8Self);

    char url[160];
    snprintf(url, sizeof(url), "http://%s:%d/%s", szServerIp, FIRMWARE_HTTP_PORT, pTargetName);

    char cmd[256];
    snprintf(cmd, sizeof(cmd), "wget -q \"%s\" -O %s", url, TMP_FILE);

    LOG(LOG_INFO, "FetchAndUpgradeTask: downloading %s", url);

    bool download_ok = false;
    const int max_retries = 3;
    int retry;
    for (retry = 0; retry < max_retries; retry++)
    {
        remove(TMP_FILE);           /* 先清掉上次残留,避免把旧文件当新固件 */
        int rc = system(cmd);
        if (rc == 0 && access(TMP_FILE, F_OK) == 0 && access(TMP_FILE, R_OK) == 0)
        {
            download_ok = true;
            break;
        }
        LOG(LOG_WARNING, "FetchAndUpgradeTask: download failed(rc=%d), retry %d/%d",
            rc, retry + 1, max_retries);
        sleep(1);
    }

    if (!download_ok)
    {
        LOG(LOG_ERROR, "FetchAndUpgradeTask: download failed after %d tries", max_retries);
        #ifdef DRIVE_DEVICE
            SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, UPDATE_FILE_FETCH_ERROR, UPDATE_FILE_FETCH_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        #elif defined(CAR_DEVICE)
            SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, UPDATE_FILE_FETCH_ERROR, UPDATE_FILE_FETCH_ERROR, SD_CAR_ID, SD_DRIVE_ID);
        #endif
        return;
    }

    /* 以实际下载大小作为校验基准,交给 VerifyUpgradeFile 校验大小/权限/ELF */
    {
        struct stat st;
        memset(&st, 0, sizeof(st));
        if (stat(TMP_FILE, &st) == 0)
        {
            g_upgradeState.total_size = (uint32_t)st.st_size;
        }
        strncpy(g_upgradeState.file_path, TMP_FILE, sizeof(g_upgradeState.file_path) - 1);
        g_upgradeState.file_path[sizeof(g_upgradeState.file_path) - 1] = '\0';
    }

    if (!VerifyUpgradeFile())
    {
        LOG(LOG_ERROR, "FetchAndUpgradeTask: verification failed");
        remove(TMP_FILE);
        #ifdef DRIVE_DEVICE
            SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        #elif defined(CAR_DEVICE)
            SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
        #endif
        return;
    }

    /* 备份原程序并替换 */
    if (access(TARGET_FILE, F_OK) == 0)
    {
        remove(BACKUP_FILE);
        if (rename(TARGET_FILE, BACKUP_FILE) != 0)
        {
            LOG(LOG_WARNING, "FetchAndUpgradeTask: backup failed: %s", strerror(errno));
        }
    }

    if (rename(TMP_FILE, TARGET_FILE) != 0)
    {
        LOG(LOG_ERROR, "FetchAndUpgradeTask: rename failed: %s", strerror(errno));
        if (access(BACKUP_FILE, F_OK) == 0) rename(BACKUP_FILE, TARGET_FILE);
        #ifdef DRIVE_DEVICE
            SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        #elif defined(CAR_DEVICE)
            SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_CAR_ID, SD_DRIVE_ID);
        #endif
        return;
    }

    LOG(LOG_INFO, "FetchAndUpgradeTask: upgrade installed: %s", TARGET_FILE);
    #ifdef DRIVE_DEVICE
        SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, SUCCESS, UPDATE_SUCCESS, SD_DRIVE_ID, SD_RTU_ID);
    #elif defined(CAR_DEVICE)
        SendExecutionResult(UPDATE_SOFTWARE, u32CmdSeri, SUCCESS, UPDATE_SUCCESS, SD_CAR_ID, SD_DRIVE_ID);
    #endif

    sleep(1);
    sync();
    reboot(RB_AUTOBOOT);
}
#endif /* !RTU_DEVICE */

// 转发升级超时监控线程
static void* passby_upgrade_timeout_monitor(void* arg) {
    while (1) {
        sleep(10); // 每10秒检查一次

        // 检查线程退出标志
        pthread_mutex_lock(&g_passby_monitor_mutex);
        if (g_passby_monitor_exit) {
            pthread_mutex_unlock(&g_passby_monitor_mutex);
            break;
        }
        pthread_mutex_unlock(&g_passby_monitor_mutex);

        pthread_mutex_lock(&g_passby_mutex);
        if (g_passbyState.is_upgrading) {
            time_t now = time(NULL);
            if (now - g_passbyState.last_packet_time > PASSBY_UPGRADE_TIMEOUT) {
                LOG(LOG_WARNING, "Passby upgrade timeout (no packet for %ld seconds), aborting",
                    now - g_passbyState.last_packet_time);
                // 清除转发状态（is_upgrading 自动变为 false）
                memset(&g_passbyState, 0, sizeof(PassbyUpgradeState));
                // 通知线程退出
                pthread_mutex_lock(&g_passby_monitor_mutex);
                g_passby_monitor_exit = 1;
                pthread_mutex_unlock(&g_passby_monitor_mutex);
                pthread_mutex_unlock(&g_passby_mutex);
                break;
            }
        } else {
            // 升级已正常结束,退出线程
            pthread_mutex_lock(&g_passby_monitor_mutex);
            g_passby_monitor_exit = 1;
            pthread_mutex_unlock(&g_passby_monitor_mutex);
            pthread_mutex_unlock(&g_passby_mutex);
            break;
        }
        pthread_mutex_unlock(&g_passby_mutex);
    }

    // 线程退出,重置ID和标志
    pthread_mutex_lock(&g_passby_monitor_mutex);
    g_passby_monitor_thread = 0;
    g_passby_monitor_exit = 0;
    pthread_mutex_unlock(&g_passby_monitor_mutex);

    LOG(LOG_DEBUG, "Passby upgrade monitor thread exited");
    return NULL;
}

// 转发升级包处理函数（由任务队列调用）
void ProcessPassByUpgradePacket(void* arg)
{
    CommandProcParam *stCommand = (CommandProcParam *)arg;
    if (stCommand == NULL) {
        LOG(LOG_ERROR, "ProcessPassByUpgradePacket: NULL argument");
        return;
    }
    
    // 深度复制参数,避免原始数据被修改
    CommandProcParam localParam;
    memset(&localParam, 0, sizeof(CommandProcParam));
    localParam.u16datalen = stCommand->u16datalen;
    localParam.u8ActionType = stCommand->u8ActionType;
    
    if (stCommand->pData && stCommand->u16datalen > 0) 
    {
        localParam.pData = malloc(stCommand->u16datalen);
        if (!localParam.pData) 
        {
            LOG(LOG_ERROR, "ProcessPassByUpgradePacket: Failed to allocate memory for data copy");
            if (stCommand->pData) free(stCommand->pData);
            free(stCommand);
            return;
        }
        memcpy(localParam.pData, stCommand->pData, stCommand->u16datalen);
    }
    
    // 立即释放传入的参数（由本函数负责释放）
    if (stCommand->pData) free(stCommand->pData);
    free(stCommand);
    
    uint8_t *pData = localParam.pData;
    uint32_t data_len = localParam.u16datalen;
    
    // 验证最小数据长度
    uint32_t min_header_len = sizeof(SeriverCommandHead) + 1 + sizeof(UpdateSoftwareHead);
    if (data_len < min_header_len) 
    {
        LOG(LOG_ERROR, "Data too short: %d < %d", data_len, min_header_len);
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    // 解析数据包
    UpdateSoftware upgrade;
    memset(&upgrade, 0, sizeof(UpdateSoftware));
    
    if (pData == NULL) 
    {
        LOG(LOG_ERROR, "ProcessPassByUpgradePacket: pData is NULL");
        if (localParam.pData) free(localParam.pData);
        return;
    }
    
    memcpy(&upgrade.stCommandHead, pData, sizeof(SeriverCommandHead));
    
    uint32_t offset = sizeof(SeriverCommandHead);
    upgrade.u8SubDevice = pData[offset];
    offset += 1;
    
    memcpy(&upgrade.stUpdateSoftwareHead, pData + offset, sizeof(UpdateSoftwareHead));
    offset += sizeof(UpdateSoftwareHead);
    
    // 文件数据长度（本函数不处理实际数据,仅用于统计）
    uint32_t file_data_len = data_len - offset;
    
    uint16_t packet_seq = upgrade.stUpdateSoftwareHead.u16Seri;
    uint32_t file_size = upgrade.stUpdateSoftwareHead.u32FileSize;
    
    LOG(LOG_DEBUG, "ProcessPassByUpgradePacket: packet_seq=%d, file_size=%d, file_data_len=%d", 
        packet_seq, file_size, file_data_len);
    
    // 保护转发状态
    pthread_mutex_lock(&g_passby_mutex);
    
    time_t now = time(NULL);
    
    // 第一包处理
    if (packet_seq == 1) 
    {
        // 如果已有监控线程在运行,先等待其结束
        pthread_mutex_lock(&g_passby_monitor_mutex);
        if (g_passby_monitor_thread != 0) {
            LOG(LOG_DEBUG, "Previous passby monitor thread still running, waiting for it to finish...");
            g_passby_monitor_exit = 1;
            pthread_mutex_unlock(&g_passby_monitor_mutex);
            pthread_join(g_passby_monitor_thread, NULL);
            pthread_mutex_lock(&g_passby_monitor_mutex);
            g_passby_monitor_thread = 0;
            g_passby_monitor_exit = 0;
        }
        pthread_mutex_unlock(&g_passby_monitor_mutex);
        
        // 初始化转发状态
        memset(&g_passbyState, 0, sizeof(PassbyUpgradeState));
        g_passbyState.is_upgrading = true;
        g_passbyState.total_size = file_size;
        g_passbyState.received_size = file_data_len;   // 第一包数据
        g_passbyState.packet_sequence = 2;              // 期望下一包序号
        g_passbyState.last_packet_time = now;
        
        LOG(LOG_INFO, "Passby upgrade started, total size: %u bytes", file_size);
        
        // 启动监控线程
        pthread_mutex_lock(&g_passby_monitor_mutex);
        if (pthread_create(&g_passby_monitor_thread, NULL, passby_upgrade_timeout_monitor, NULL) != 0) {
            LOG(LOG_ERROR, "Failed to create passby upgrade monitor thread");
            g_passby_monitor_thread = 0;
            // 启动失败,清除状态
            memset(&g_passbyState, 0, sizeof(PassbyUpgradeState));
        }
        pthread_mutex_unlock(&g_passby_monitor_mutex);
    }
    else 
    {
        // 非第一包,检查是否在升级中
        if (!g_passbyState.is_upgrading) {
            LOG(LOG_ERROR, "Received packet %d but no passby upgrade in progress", packet_seq);
            pthread_mutex_unlock(&g_passby_mutex);
            if (localParam.pData) free(localParam.pData);
            return;
        }
        
        // 检查包序号是否连续
        if (packet_seq != g_passbyState.packet_sequence) {
            LOG(LOG_ERROR, "Passby packet sequence mismatch: expected %d, got %d", 
                g_passbyState.packet_sequence, packet_seq);
            // 发生错误,终止升级（设置 is_upgrading = false）
            memset(&g_passbyState, 0, sizeof(PassbyUpgradeState));
            // 通知监控线程退出（通过设置退出标志,让线程在下次循环退出）
            pthread_mutex_lock(&g_passby_monitor_mutex);
            g_passby_monitor_exit = 1;
            pthread_mutex_unlock(&g_passby_monitor_mutex);
            pthread_mutex_unlock(&g_passby_mutex);
            if (localParam.pData) free(localParam.pData);
            return;
        }
        
        // 更新状态
        g_passbyState.received_size += file_data_len;
        g_passbyState.packet_sequence++;
        g_passbyState.last_packet_time = now;
        
        LOG(LOG_DEBUG, "Passby packet %d processed, total received: %u/%u", 
            packet_seq, g_passbyState.received_size, g_passbyState.total_size);
    }
    
    // 检查是否完成（最后一包）
    if (g_passbyState.is_upgrading && g_passbyState.received_size >= g_passbyState.total_size) {
        LOG(LOG_INFO, "Passby upgrade completed, total %u bytes", g_passbyState.received_size);
        // 清除状态（is_upgrading 自动变为 false）
        memset(&g_passbyState, 0, sizeof(PassbyUpgradeState));
        // 通知监控线程退出
        pthread_mutex_lock(&g_passby_monitor_mutex);
        g_passby_monitor_exit = 1;
        pthread_mutex_unlock(&g_passby_monitor_mutex);
    }
    
    pthread_mutex_unlock(&g_passby_mutex);
    
    // 清理本地副本
    if (localParam.pData) {
        free(localParam.pData);
    }
}

// 辅助函数：分包发送文件
int SendFilePacket(uint8_t subdevice, uint32_t command, const char* filename) {
    int fd = open(filename, O_RDONLY);
    if (fd < 0) return -1;  // 文件打开失败
    
    // 获取文件大小
    off_t file_size = lseek(fd, 0, SEEK_END);
    lseek(fd, 0, SEEK_SET);
    
    // 分配缓冲区
    uint8_t* buffer = malloc(MAX_PACKET_SIZE);
    if (!buffer) {
        close(fd);
        return -1;
    }
    
    // 计算总包数
    uint32_t total_packets = (file_size + MAX_PACKET_SIZE - 1) / MAX_PACKET_SIZE;
	LOG(LOG_DEBUG,"%s total_packets:%d",filename,total_packets);
    
    // 分包发送
    ssize_t uint8_ts_read;
    while ((uint8_ts_read = read(fd, buffer, MAX_PACKET_SIZE)) > 0) {
        // 填充上报结构体
        if (command == REPORT_CAR_CONFIG) {
            ReportCarconig report;
			report.u8SubDevice = subdevice;
            report.stCommandHead.u32Command = command;
            report.stCommandHead.u32CommandSeri = g_u32CurrentCommandSerial++;
            report.stCommandHead.u32CommandLen = sizeof(SeriverCommandHead) + 
                                                sizeof(uint16_t) + 
                                                uint8_ts_read;
            report.u16FileLen = uint8_ts_read;
            report.fileBuffer = buffer;
            
            // 发送数据包
            SendDataToDes ((uint8_t *)&report, report.stCommandHead.u32CommandLen,SD_DRIVE_ID,SD_RTU_ID);
        } 
        else if (command == REPORT_FISH_CONFIG) {
            ReportFishconig report;
            report.stCommandHead.u32Command = command;
            report.stCommandHead.u32CommandSeri = g_u32CurrentCommandSerial++;
            report.stCommandHead.u32CommandLen = sizeof(SeriverCommandHead) + 
                                                sizeof(uint16_t) + 
                                                uint8_ts_read;
            report.u16FileLen = uint8_ts_read;
            memcpy(report.fileBuffer, buffer, uint8_ts_read);
            
            // 发送数据包（伪代码,需实现实际发送逻辑）
            SendDataToDes ((uint8_t *)&report, report.stCommandHead.u32CommandLen,SD_FISH_ID,SD_CAR_ID);
        }
        else if (command == REPORT_LOG) {
            /* 日志上报已改为"分包 + 服务器GETLOGREPORT回执"流程,见 ReportLogFileEx()；
               这里不再用结构体直接写串口（指针无法上送）,如需上报请调用 ReportLogFile()。
               SendWeb_ICD_Data/ReportLogFileEx 内部负责补帧尾与CRC。 */
            LOG(LOG_WARNING, "SendFilePacket: REPORT_LOG is handled by ReportLogFileEx now, skip");
        }
        
        // 等待1秒
        sleep(1);
    }
    
    free(buffer);
    close(fd);
    return 0;
}

// 备份配置文件函数
int BackupConfigFile(const char* filename) 
{
    char src_path[256];
    char dst_path[256];
    
    snprintf(src_path, sizeof(src_path), "/%s", filename);
    snprintf(dst_path, sizeof(dst_path), "/%s_bak", filename);
    
    // 先删除旧的备份文件
    remove(dst_path);
    
    // 重命名当前配置文件为备份
    if (rename(src_path, dst_path) == 0) {
        LOG(LOG_DEBUG, "Backup successful: %s -> %s", src_path, dst_path);
        return 0; // 成功
    } else {
        LOG(LOG_DEBUG, "Backup failed: %s -> %s (maybe file doesn't exist)", src_path, dst_path);
        return 1; // 失败,但可能是正常的（文件不存在）
    }
}
// 保存配置文件
int SaveConfigFile(const char* filename, uint16_t file_len, uint8_t* file_data) 
{
    char full_path[256];
    snprintf(full_path, sizeof(full_path), "/%s", filename);
    
    // 先备份原文件
    BackupConfigFile(filename);
    
    int fd = open(full_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) 
    {
        LOG(LOG_DEBUG,"%s open failed",full_path);
        return 1;  // 失败
    }
    
    ssize_t written = write(fd, file_data, file_len);
    close(fd);
    
    if (written == file_len) {
        LOG(LOG_DEBUG, "File saved successfully: %s, size: %d", full_path, file_len);
        return 0;  // 成功
    } else {
        LOG(LOG_DEBUG, "File save failed: %s, expected: %d, written: %d", 
            full_path, file_len, written);
        return 1;  // 失败
    }
}

// 辅助函数：发送执行结果
/**
 * @brief 发送执行结果（可指定帧头序号）
 *
 * 远程升级时平台是按"下发包的序号"来匹配回执的，所以回执帧头必须原样带回下发的序号；
 * 普通命令仍用 SendExecutionResult()（帧头用自增序号）。
 */
void SendExecutionResultEx(uint32_t command, uint32_t frame_seri, uint32_t command_seri,
                           uint8_t result, uint16_t resultDetail, uint8_t u8Source, uint8_t u8Dest)
{
    ReportResult report;

    memset(&report, 0, sizeof(report));
    report.u32Command       = REPORT_RESULT;
    report.u32CommandSeri   = frame_seri;         /* 帧头序号 = 下发包序号 */
    report.u32CommandLen    = sizeof(ReportResult) + 4;
    report.u32ExeCommmand   = command;
    report.u32EceCmandSeri  = command_seri;
    report.u8Result         = result;
    report.u16ResultDetail  = resultDetail;
    memcpy(report.au8StationID, g_aStationID, 12);

    LOG(LOG_DEBUG, "SEND SendExecutionResultEx(seri=%u, exe_seri=%u)", frame_seri, command_seri);
    if (u8Dest != SD_WEB_ID)
    {
        SendDataToDes((uint8_t *)&report, sizeof(ReportResult), u8Source, u8Dest);
    }
    else
    {
        SendWeb_ICD_Data(UP_EXPAND_CODE, (uint8_t *)&report, sizeof(ReportResult), SD_RTU_ID, SD_WEB_ID);
    }
}

void SendExecutionResult(uint32_t command, uint32_t command_seri, uint8_t result,uint16_t resultDetail,uint8_t u8Source,uint8_t u8Dest) 
{
    ReportResult report;

    memset(&report, 0, sizeof(report));
    
    report.u32Command = REPORT_RESULT;
    report.u32CommandSeri = g_u32CurrentCommandSerial++;
    report.u32CommandLen = sizeof(ReportResult)  + 4;
    report.u32ExeCommmand = command;
    report.u32EceCmandSeri = command_seri;
    report.u8Result = result;
    report.u16ResultDetail = resultDetail ;
    // 复制站码（根据实际情况）
    memcpy(report.au8StationID, g_aStationID, 12);
	LOG(LOG_DEBUG,"SEND SendExecutionResult");
	if(u8Dest !=SD_WEB_ID)
	{
		SendDataToDes((uint8_t *)&report, sizeof(ReportResult),u8Source,u8Dest);
	}
	else
	{
		SendWeb_ICD_Data(UP_EXPAND_CODE,(uint8_t *)&report, sizeof(ReportResult),SD_RTU_ID,SD_WEB_ID);
	}
    
}

// 辅助函数：验证升级文件
int VerifyUpgradeFile() 
{
    /* 校验的路径以 g_upgradeState.file_path 为准：
       RTU 给下级设备缓存固件时指向 /firmware_cache/xxx；
       本机升级或目标机 wget 落盘后指向 /xunhuan_temp。 */
    const char *pVerifyPath = (g_upgradeState.file_path[0] != '\0')
                              ? g_upgradeState.file_path
                              : TMP_FILE;

    if (access(pVerifyPath, F_OK) != 0) {
        LOG(LOG_ERROR, "Temporary file does not exist: %s", pVerifyPath);
        return 0;
    }
    
    struct stat file_stat;
    if (stat(pVerifyPath, &file_stat) != 0) {
        LOG(LOG_ERROR, "Failed to stat file: %s, error: %s", pVerifyPath, strerror(errno));
        return 0;
    }
    
    // 检查文件大小
    if (file_stat.st_size != g_upgradeState.total_size) {
        LOG(LOG_ERROR, "File size mismatch: expected %u, got %ld", 
            g_upgradeState.total_size, file_stat.st_size);
        return 0;
    }
    
    LOG(LOG_INFO, "File size verified: %ld bytes", file_stat.st_size);
    
    // 检查文件权限
    if ((file_stat.st_mode & S_IXUSR) == 0) {
        LOG(LOG_WARNING, "File is not executable, setting execute permission");
        if (chmod(pVerifyPath, file_stat.st_mode | S_IXUSR | S_IXGRP | S_IXOTH) != 0) {
            LOG(LOG_WARNING, "Failed to set execute permission: %s", strerror(errno));
        }
    }
    
    // 对于可执行文件,检查ELF魔数
    int fd = open(pVerifyPath, O_RDONLY);
    if (fd < 0) {
        LOG(LOG_ERROR, "Failed to open file for verification: %s", strerror(errno));
        return 0;
    }
    
    unsigned char magic[4];
    ssize_t bytes_read = read(fd, magic, 4);
    close(fd);
    
    if (bytes_read != 4) {
        LOG(LOG_ERROR, "Failed to read magic number");
        return 0;
    }
    
    // 检查是否为ELF文件
    if (magic[0] == 0x7F && magic[1] == 'E' && magic[2] == 'L' && magic[3] == 'F') {
        LOG(LOG_INFO, "ELF file verified successfully");
        return 1;
    } else {
        LOG(LOG_WARNING, "Not a standard ELF file, magic: %02X %02X %02X %02X", 
            magic[0], magic[1], magic[2], magic[3]);
        // 如果不是标准ELF,可能是脚本或其他文件,也可以认为是有效的
        return 1;
    }
}


void findOriginalPoint(void * arg)
{
    g_workmode = FIND_ORIGINAL_MODE;
    Fish_up();
    sleep(2);
    Car_Goback_Home();
    sleep(1);
    //ResetMotorEncoder(MOTOR_CAR);

}
void carMovetopoint(int32_t i32Aimpoint)
{
    bool timeout_flag = false;
    bool bspeedDownflag = false;
    LOG(LOG_DEBUG, "CarMove to aim point is %d", i32Aimpoint);

    //Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power, RELAY_COM0_ADDR); // 驱动器1上电
    sleep(1);

    TimeoutTimer my_timer = start_timeout_timer(20 * 60 * 1000); // 20分钟超时

    // 目标距离计算
    int32_t i32NeedToMoveDistance = i32Aimpoint + g_stSetCableway.stSetCablewayBody.i16StartPointDes;
    

    float fCurrentPosition = g_stEncoderPara.fCarTotalSpace;

    // 检查当前位置是否有效
    if (!isfinite(fCurrentPosition)) {
        LOG(LOG_ERROR, "Invalid encoder position detected.");
        cancel_timeout_timer(&my_timer);
        return ;
    }

    int32_t distance_diff = i32NeedToMoveDistance - (int32_t)fCurrentPosition;
    LOG(LOG_DEBUG, "Car need to Move %d cm", distance_diff);
    // 当前位置已为目标位置
    if (abs(distance_diff) <= g_stTyls_config.u16CarAdjustLen) {
        LOG(LOG_INFO, "Car already at target position.");
        cancel_timeout_timer(&my_timer);
        return ;
    }

    // 判断方向
    bool move_forward = distance_diff > 0;

    Relay_MotorUnbreak(RELAY_COM0_ADDR);

    // 启动电机

#ifdef AMPS_MOTOR
    AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_car, (move_forward ? AMPS_FWD : AMPS_BWD) * CAR_RPM * 10);
#elif defined(DATLA_MOTOR)
    Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, move_forward ? DETLA_FORWARD : DETLA_BACKWARD);
#else
#error "No motor type defined. Please define AMPS_MOTOR or DATLA_MOTOR."
#endif


    // 等待到位或超时
    while (abs(i32NeedToMoveDistance - (int32_t)g_stEncoderPara.fCarTotalSpace) > g_stTyls_config.u16CarAdjustLen ) 
    {
        timeout_flag = timeout_expired(&my_timer);
        if (timeout_flag) 
        {
            LOG(LOG_ERROR, "CarMovetoAim timeout occurred!");
            break;
        }
        if(abs(i32NeedToMoveDistance - (int32_t)g_stEncoderPara.fCarTotalSpace) < SPEED_DOWN_DENTENCE && !bspeedDownflag)
        {
            bspeedDownflag = true;
            SetMotorSpeed(MOTOR_CAR,SPEED_1,(move_forward ? DETLA_FORWARD : DETLA_BACKWARD) * DEFAULT_SPEED_1 / 2);
        }
        if(g_stDIStatusFlag.u8Original_flag == 1)
        {
            LOG(LOG_DEBUG,"Car has touch original point") ;
            break;
        }
        // 可选：添加短暂延时避免忙等
        //GetMotorDIStatusCmd(MOTOR_CAR);
        usleep(20000); // 20ms
    }

    mSleep(50);

    // 停止电机
#ifdef AMPS_MOTOR
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_car);
#elif defined(DATLA_MOTOR)
    Detla_motor_Stop(MOTOR_CAR, SPEED_1);
#endif

    Relay_MotorBreak(RELAY_COM0_ADDR);

    if (timeout_flag) {
        cancel_timeout_timer(&my_timer);
        return ;
    }

    cancel_timeout_timer(&my_timer);
}

void fishMovetoPoint(int16_t i16Aimpoint)
{
    bool bspeedDownflag = false; 
    bool timeout_flag = false;  
    LOG(LOG_DEBUG, "Fish move to aim point is %d cm", i16Aimpoint);
    
    Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power, RELAY_COM1_ADDR); // 驱动器2上电
    sleep(1);
    
    TimeoutTimer my_timer = start_timeout_timer(20 * 60 * 1000); // 20分钟超时
    
    float fCurrentPosition = g_i16CarReportEncoderFishHigh;
    
    // 检查当前位置是否有效
    if (!isfinite(fCurrentPosition)) {
        LOG(LOG_ERROR, "Invalid encoder position detected.");
        cancel_timeout_timer(&my_timer);
        return ;
    }
    
    int16_t depth_diff = i16Aimpoint - (int16_t)fCurrentPosition;
    
    // 当前位置已为目标位置
    if (abs(depth_diff) <= g_stTyls_config.u16FishAdjustLen) {
        LOG(LOG_INFO, "Fish already at target depth.");
        cancel_timeout_timer(&my_timer);
        return ;
    }
    
    // 判断方向
    bool move_down = depth_diff > 0;
    
    // 检查限位开关
    if ((move_down && g_stDIStatusFlag.u8Bottom_limit_flag) || (!move_down && g_stDIStatusFlag.u8Top_limit_flag)) {
        LOG(LOG_WARNING, "Limit switch activated, cannot move in this direction.");
        cancel_timeout_timer(&my_timer);
        return ;
    }
    
    Relay_MotorUnbreak(RELAY_COM1_ADDR);
    
    // 启动电机
#ifdef AMPS_MOTOR
    AMPS_MotorMove(g_stDeviceAddr.u8Motor_Drive_fish, (move_down ? AMPS_FWD : AMPS_BWD) * FISH_RPM * 10);
#elif defined(DATLA_MOTOR)
    Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1,  move_down ? DETLA_DOWN : DETLA_UP);

#endif

    // 等待到位或超时
    while (abs(i16Aimpoint - (int16_t)g_i16CarReportEncoderFishHigh) > g_stTyls_config.u16FishAdjustLen) 
    {
        // 检查限位开关
        if ((move_down && g_stDIStatusFlag.u8Bottom_limit_flag) || (!move_down && g_stDIStatusFlag.u8Top_limit_flag)
            || (!move_down && g_stDIStatusFlag.u8Top_limit_flag_drive) || g_stDIStatusFlag.u8Fish_Emergency_flag) 
            {
            LOG(LOG_WARNING, "Limit switch activated during movement.");
            break;
        }
        
        timeout_flag = timeout_expired(&my_timer);
        if (timeout_flag) 
        {
            LOG(LOG_ERROR, "FishMovetoAim timeout occurred!");
            break;
        }
        
        // 减速逻辑
        if (abs(i16Aimpoint - (int16_t)g_i16CarReportEncoderFishHigh) < SPEED_DOWN_DENTENCE && !bspeedDownflag)
        {
            bspeedDownflag = true;
            #ifdef DATLA_MOTOR
            Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1 / 2, move_down ? DETLA_DOWN : DETLA_UP);
            #endif
        }
        
        // 添加短暂延时避免忙等
        usleep(10000); // 10ms
    }
    
    mSleep(50);
    
    // 停止电机
#ifdef AMPS_MOTOR
    AMPS_MotorStop(g_stDeviceAddr.u8Motor_Drive_fish);
#elif defined(DATLA_MOTOR)
    Detla_motor_Stop(MOTOR_FISH, SPEED_1);
#endif
    
    Relay_MotorBreak(RELAY_COM1_ADDR);
    
    if (timeout_flag) {
        cancel_timeout_timer(&my_timer);
        return ;
    }
    
    LOG(LOG_DEBUG, "Fish move to aim %d cm completed, final position: %.2f cm", 
        i16Aimpoint, g_i16CarReportEncoderFishHigh);
    
    cancel_timeout_timer(&my_timer);
}


/**
 * @brief 在断面参数数组中查找包含指定值的区间
 * @param section 断面参数结构体指针
 * @param value 要查找的值
 * @param isStartDistance true:按起点距查找, false:按缆长查找
 * @param index1 输出:区间开始索引
 * @param index2 输出:区间结束索引
 * @return 0:找到精确匹配, 1:找到区间需要插值, -1:错误或超出范围
 */
static int findSectionInterval(const SetSection_new *section, int32_t value,bool isStartDistance, int *index1, int *index2) 
{
    if (!section || section->u16SectionNum == 0) 
    {
        LOG(LOG_ERROR, "Invalid section or section number is zero.");
        return -1;
    }

    const SectionPara_new *sections = section->stSection;
    uint16_t count = section->u16SectionNum;

    // 边界检查
    if (isStartDistance) 
    {
        // 按起点距查找
        if (value <= sections[0].u32StartDestence) 
        {
            *index1 = *index2 = 0;
            LOG(LOG_DEBUG, "Start distance %d is within the first section.", value);
            return 0;
        }
        if (value >= sections[count-1].u32StartDestence) 
        {
            *index1 = *index2 = count - 1;
            LOG(LOG_DEBUG, "Start distance %d is within the last section.", value);
            return 0;
        }

        // 遍历查找
        for (int i = 0; i < count; i++) 
        {
            if (sections[i].u32StartDestence == value) 
            {
                *index1 = *index2 = i;
                //LOG(LOG_DEBUG, "Start distance %d is within the section %d.", value, i);
                return 0;
            }

            if (i > 0 && sections[i].u32StartDestence > value) 
            {
                *index1 = i - 1;
                *index2 = i;
                //LOG(LOG_DEBUG, "Start distance %d is between section %d and %d.", value, i-1, i);
                return 1;
            }
        }
    } 
    else 
    {
        // 按缆长查找
        if (value <= sections[0].i32CableLength) 
        {
            *index1 = *index2 = 0;
            //LOG(LOG_DEBUG, "Cable length %d is within the first section.", value);
            return 0;
        }
        if (value >= sections[count-1].i32CableLength) 
        {
            *index1 = *index2 = count - 1;
            //LOG(LOG_DEBUG, "Cable length %d is within the last section.", value);
            return 0;
        }

        // 遍历查找
        for (int i = 0; i < count; i++) 
        {
            if (sections[i].i32CableLength == value) 
            {
                *index1 = *index2 = i;
                //LOG(LOG_DEBUG, "Cable length %d is within the section %d.", value, i);
                return 0;
            }

            if (i > 0 && sections[i].i32CableLength > value) 
            {
                *index1 = i - 1;
                *index2 = i;
                //LOG(LOG_DEBUG, "Cable length %d is between section %d and %d.", value, i-1, i);
                return 1;
            }
        }
    }
    LOG(LOG_ERROR, "findSectionInterval Section not found.");
    return -1;  // 未找到
}

/**
* @brief 线性插值计算
* @param x 目标值
* @param x1 第一个点的x
* @param y1 第一个点的y
* @param x2 第二个点的x
* @param y2 第二个点的y
* @return 插值结果
*/
static int32_t linearInterpolate(int32_t x, int32_t x1, int32_t y1, int32_t x2, int32_t y2) 
{
    if (x1 == x2) 
    {
        return y1;  // 避免除零错误
    }

    // 使用64位整数避免溢出
    int64_t numerator = (int64_t)(x - x1) * (y2 - y1);
    int64_t denominator = (int64_t)(x2 - x1);

    return y1 + (int32_t)(numerator / denominator);
}

/**
* @brief 起点距转行车距离（缆长）
* @param section 断面参数结构体指针
* @param startDistance 起点距（厘米）
* @return 行车距离（厘米）,错误返回-1
*/
int32_t startDistanceToCableLength(const SetSection_new *section, int32_t startDistance) 
{
    if (!section) 
    {
        return -1;
    }

    int idx1, idx2;
    int result = findSectionInterval(section, startDistance, true, &idx1, &idx2);

    if (result < 0) 
    {
        LOG(LOG_ERROR, "startDistanceToCableLength: findSectionInterval failed");
        return -1;
    }

    const SectionPara_new *sections = section->stSection;

    if (result == 0) 
    {
        // 精确匹配
        return sections[idx1].i32CableLength;
    } 
    else 
    {
        int32_t finalLength = linearInterpolate(startDistance,sections[idx1].u32StartDestence, sections[idx1].i32CableLength,
                                    sections[idx2].u32StartDestence, sections[idx2].i32CableLength);
        // 插值计算
        return finalLength;
    }
}

/**
* @brief 行车距离（缆长）转起点距
* @param section 断面参数结构体指针
* @param cableLength 行车距离（厘米）
* @return 起点距（厘米）,错误返回-1
*/
int32_t cableLengthToStartDistance(const SetSection_new *section, int32_t cableLength) 
{
    if (!section) 
    {
        LOG(LOG_ERROR, "cableLengthToStartDistance: section is null");
        return -1;
    }

    int idx1, idx2;
    int result = findSectionInterval(section, cableLength, false, &idx1, &idx2);

    if (result < 0) 
    {
        LOG(LOG_ERROR, "cableLengthToStartDistance: findSectionInterval failed");
        return -1;
    }

    const SectionPara_new *sections = section->stSection;

    if (result == 0) 
    {
        // 精确匹配
        return sections[idx1].u32StartDestence;
    } 
    else 
    {
        // 插值计算
        int32_t finalDestence = linearInterpolate(cableLength,sections[idx1].i32CableLength, sections[idx1].u32StartDestence,
                                                        sections[idx2].i32CableLength, sections[idx2].u32StartDestence);
        LOG(LOG_DEBUG, "cableLengthToStartDistance: %d", finalDestence);
        return finalDestence;
    }
}


/**
 * @brief 计算缆道某点的垂度
 * @param main_height   主塔高度（单位与其它参数一致）
 * @param second_height 副塔高度
 * @param span          缆道跨度（水平距离）
 * @param drop          当前点相对于主塔的下降高度（正值表示低于主塔,负值表示高于主塔）
 * @param position      当前点距主塔的水平距离
 * @return 该点的垂度值（若span为0返回0,避免除零错误）
 */
float calculate_sag(float main_height, float second_height,float span, float drop, float position)
{
    if (span == 0.0f) 
    {
        return 0.0f;  // 跨度为0时无法计算,按工程惯例返回0
    }
    return drop + (second_height - main_height) / span * position;
}



// ==================== 当前位置非接触式测流（独立状态机任务） ====================
void CurrPosNcsSpeedTask(void *arg)
{
    CommandProcParam *pParam = (CommandProcParam *)arg;
    if (!pParam || !pParam->pData) {
        LOG(LOG_ERROR, "CurrPosNcsSpeedTask: invalid parameter");
        if (pParam) free(pParam);
        return;
    }

    uint32_t targetStartDist = 0;
    memcpy(&targetStartDist, pParam->pData, sizeof(uint32_t));
    float targetCarSpace = (float)(targetStartDist + g_stSetCableway.stSetCablewayBody.i16StartPointDes);

    LOG(LOG_DEBUG, "CurrPosNcsSpeedTask: target start distance=%u cm, car target=%.2f cm",
        targetStartDist, targetCarSpace);

    typedef enum {
        NCS_CS_SEND_MOVE = 0,
        NCS_CS_CHECK_START,
        NCS_CS_MOVING,
        NCS_CS_CHECK_STOP,
        NCS_CS_START_MEASURE,
        NCS_CS_WAIT_MEASURE,
        NCS_CS_REQUEST_DATA,
        NCS_CS_DONE
    } NcsCurrState;

    NcsCurrState state = NCS_CS_SEND_MOVE;
    uint64_t tStart = 0;
    uint64_t tCmd = 0;
    float   fLastPos = 0;
    int     retryCount = 0;
    bool    bSpeedDown = false;
    int8_t  moveDirection = 0;
    const uint32_t WAIT_MEASURE_MS = (uint32_t)g_stMeasureTime.u16Ncs * 1500;

    while (state != NCS_CS_DONE) 
    {
        uint64_t now = getCurrentTimeMs();
        float fCurrPos = g_stEncoderPara.fCarTotalSpace ;

        switch (state) 
        {
            case NCS_CS_SEND_MOVE:
                g_measureCtx.currentTarget.targetCarSpace = targetCarSpace;
                g_measureCtx.currentTarget.tolerance = 30;
                moveDirection = targetCarSpace > fCurrPos ? DETLA_FORWARD : DETLA_BACKWARD;
                Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, moveDirection);
                Relay_MotorUnbreak(RELAY_COM0_ADDR);
                fLastPos = fCurrPos;
                tCmd = now;
                retryCount = 0;
                bSpeedDown = false;
                state = NCS_CS_CHECK_START;
                break;

            case NCS_CS_CHECK_START:
                if (now - tCmd < 1000) break;
                if (fabs(fCurrPos - fLastPos) >= 3.0f) 
                {
                    state = NCS_CS_MOVING;
                } 
                else 
                {
                    retryCount++;
                    if (retryCount > 5) 
                    {
                        LOG(LOG_ERROR, "CurrPosNcsSpeedTask: motor start failed after 5 retries");
                        Detla_motor_Stop(MOTOR_CAR, SPEED_1);
                        state = NCS_CS_DONE;
                    } 
                    else 
                    {
                        LOG(LOG_DEBUG, "CurrPosNcsSpeedTask: motor not started (diff=%.1f cm), retry %d/5",
                            fabs(fCurrPos - fLastPos), retryCount);
                        Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, moveDirection);
                        Relay_MotorUnbreak(RELAY_COM0_ADDR);
                        fLastPos = fCurrPos;
                        tCmd = now;
                    }
                }
                break;

            case NCS_CS_MOVING:
                if (position_reached(&g_measureCtx.currentTarget, MOTOR_CAR)) 
                {
                    Detla_motor_Stop(MOTOR_CAR, SPEED_1);
                    Relay_MotorBreak(RELAY_COM0_ADDR);
                    fLastPos = fCurrPos;
                    tCmd = now;
                    state = NCS_CS_CHECK_STOP;
                } 
                else if (now - tCmd > 300 * 1000) 
                {
                    LOG(LOG_ERROR, "CurrPosNcsSpeedTask: car move timeout");
                    Detla_motor_Stop(MOTOR_CAR, SPEED_1);
                    state = NCS_CS_DONE;
                } 
                else if (!bSpeedDown && fabs(targetCarSpace - fCurrPos) < 300.0f) 
                {
                    bSpeedDown = true;
                    Detla_motor_SetSpeed(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1 / 3, moveDirection);
                    LOG(LOG_DEBUG, "CurrPosNcsSpeedTask: speed down to %d rpm (%.1f cm to target)",
                        DEFAULT_SPEED_1 / 3, fabs(targetCarSpace - fCurrPos));
                }
                break;

            case NCS_CS_CHECK_STOP:
                if (now - tCmd < 1000) break;
                if (fabs(fCurrPos - fLastPos) <= 1.0f) 
                {
                    state = NCS_CS_START_MEASURE;
                } 
                else 
                {
                    LOG(LOG_DEBUG, "CurrPosNcsSpeedTask: motor still moving after stop (diff=%.1f cm), resend stop",
                        fabs(fCurrPos - fLastPos));
                    Detla_motor_Stop(MOTOR_CAR, SPEED_1);
                    Relay_MotorBreak(RELAY_COM0_ADDR);
                    fLastPos = fCurrPos;
                    tCmd = now;
                }
                break;

            case NCS_CS_START_MEASURE:
            {
                Start_stop_Sensor_Signal stSignal;
                stSignal.u32Element = NCS;
                stSignal.u8Start_stop_signal = START_SIGNAL;
                SendSensorStartStopSignal(SD_DRIVE_ID, SD_CAR_ID, stSignal);
                create_measurement_records_from_element_mask(
                    targetStartDist, 0, NCS, targetStartDist,
                    g_u32waterLevel, &g_measureCtx.measure_time);
                tStart = now;
                state = NCS_CS_WAIT_MEASURE;
                break;
            }

            case NCS_CS_WAIT_MEASURE:
                if (now - tStart >= WAIT_MEASURE_MS) 
                {
                    state = NCS_CS_REQUEST_DATA;
                }
                break;

            case NCS_CS_REQUEST_DATA:
                RequestMeasurementData_Inner(NCS, tStart - 2000, now + 2000);
                state = NCS_CS_DONE;
                break;

            default:
                state = NCS_CS_DONE;
                break;
        }

        if (state != NCS_CS_DONE) 
        {
            usleep(20000);
        }
    }

    free(pParam->pData);
    free(pParam);
    LOG(LOG_INFO, "CurrPosNcsSpeedTask: completed");
}