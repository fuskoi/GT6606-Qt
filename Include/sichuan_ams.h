#ifndef SICHUAN_AMS_H
#define SICHUAN_AMS_H

/**
 * @file sichuan_ams.h
 * @brief 四川省水文测流设备操控规约（AMS 0.6 版）——文本帧解析
 *
 * 依据：《2023.AMS四川测流设备操控规约.通信协议.2024.6.3》《…操作流程.12.16》
 *
 * 帧格式（□为空格分隔符）：
 *   ST□<站号>□<命令>[□参数…]□CN□<端口(102)>□<校验2字符>NN
 *   例：ST□6006676841□NWL□230.45□CN□102□hbNN
 *       ST□6070360041□RNUD□-5□CN□102□ocNN
 *
 * 命令一览（↓=平台下发,↑=遥测站上传）：
 *   ↓  TT 校时            TT ?  |  TT yymmddhhmmss
 *   ↓  Q  建立测流任务    Q ? Z <开始水位> [ADD <天气S/C/R> <风力> <风向> SE <借用断面号>]
 *   ↓  SEL 测深垂线       SEL <起点距…> | SEL ?
 *   ↓  SEP 测速垂线       SEP <起点距> <测点数n> <相对水深×n> … | SEP ?
 *   ↓  SEC 断面           SEC <起点距 高程 …> | SEC ?
 *   ↓  NWL 最新水位       NWL <水位>
 *   ↓  RNFB 铅鱼出回      RNFB <起点距>
 *   ↓  RNUD 铅鱼升降      RNUD <入水深,负值=上升>
 *   ↓  RNE 停车           RNE <1>
 *   ↓  RNP 行进报告查询   RNP ?
 *   ↓  V   测速           V ? TML <历时> [DI <起点距> [P <相对水深>]]
 *   ↓  GO  自动运行       GO <1=全新开始 0=恢复>
 *   ↓  TB/TE 下载历史数据 TB <起始时间> TE <结束时间> Q ?
 *   ↑  IDE 连接站号申报   ST <站号> IDE CN 102 xxNN
 *   ↑  RNP 行进报告       RNP <时间> <起点距> <入水深> <行车状态> <测量状态>
 *   ↑  V   测速结果       V <流速> [DI <起点距> [P <相对水深>]]
 *   ↑  SEL/SEP/SEC 回显   与下行同格式
 *   ↑  上传流量           ID <测次> TT <时间> Z01 <水位> Q <流量>
 *                        WA <水道面积> WW <水面宽> MWD <最大水深> AWD <平均水深>
 *                        AFR <平均流速> MFR <最大测点流速> VTD <起点距 水深 流速>×N
 *   ↑  历史数据           ID <测次> TT <时间> Z01 <水位> Q <流量> V <平均流速> …
 *   ↓  SM 测流要素(扩充)  SM <1只转子|2只雷达|3同时>  |  SM ?   （厂家扩充，见说明文档）
 *      未下发 SM 时设备默认按 2（只测雷达）执行
 *
 * 说明：本模块当前**只做解析**（把帧拆成结构化数据并记录日志）,
 *       不参与测流业务流程；如何嵌入（下发→本地动作、上传→组织数据）待确认。
 */

#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include "ringfifo.h"

/* ===== 解析容量（按规约最长报文留余量） ===== */
#define SICHUAN_AMS_FRAME_MAX        1536    /* 单帧最大长度（SEC 断面可能很长） */
#define SICHUAN_AMS_TOKEN_MAX        512     /* 单帧最大字段数 */
#define SICHUAN_AMS_RAW_PREVIEW      256     /* 原始报文日志预览长度 */

#define SICHUAN_AMS_MAX_DEPTH_LINE   128     /* SEL 测深垂线最大条数 */
#define SICHUAN_AMS_MAX_SEP_LINE     64      /* SEP 测速垂线最大条数 */
#define SICHUAN_AMS_MAX_SEP_POINT    8       /* 单条测速垂线最多测点 */
#define SICHUAN_AMS_MAX_SEC_POINT    200     /* SEC 断面最大点数 */
#define SICHUAN_AMS_MAX_VTD_POINT    200     /* VTD 测速点最大个数 */
#define SICHUAN_AMS_MAX_HISTORY      32      /* 历史数据最多条数 */

/* 规约固定字段 */
#define SICHUAN_AMS_START            "ST"
#define SICHUAN_AMS_END_KEY          "CN"
#define SICHUAN_AMS_DEFAULT_PORT     "102"
#define SICHUAN_AMS_TAIL_NN          "NN"

/** 命令类型 */
typedef enum _SICHUAN_AMS_CMD
{
    SICHUAN_AMS_CMD_UNKNOWN = 0,
    SICHUAN_AMS_CMD_IDE,            /* 连接站号申报 */
    SICHUAN_AMS_CMD_TT,             /* 校时 */
    SICHUAN_AMS_CMD_Q_TASK,         /* 建立测流任务 */
    SICHUAN_AMS_CMD_SEL,            /* 测深垂线 */
    SICHUAN_AMS_CMD_SEP,            /* 测速垂线 */
    SICHUAN_AMS_CMD_SEC,            /* 断面 */
    SICHUAN_AMS_CMD_NWL,            /* 最新水位 */
    SICHUAN_AMS_CMD_RNFB,           /* 铅鱼出回 */
    SICHUAN_AMS_CMD_RNUD,           /* 铅鱼升降 */
    SICHUAN_AMS_CMD_RNE,            /* 停车 */
    SICHUAN_AMS_CMD_RNP,            /* 行进报告 */
    SICHUAN_AMS_CMD_V,              /* 测速 */
    SICHUAN_AMS_CMD_GO,             /* 自动运行 */
    SICHUAN_AMS_CMD_HISTORY_REQ,    /* 下载历史数据请求(TB/TE) */
    SICHUAN_AMS_CMD_FLOW,           /* 上传流量(ID…VTD…) */
    SICHUAN_AMS_CMD_HISTORY_DATA,   /* 历史数据上传(ID…V…) */
    SICHUAN_AMS_CMD_CN_ACK,         /* 纯应答帧：ST 站号 CN 102 xxNN */
    SICHUAN_AMS_CMD_SM,             /* 【扩充】测流要素选择：SM <1转子|2雷达|3一起> | SM ? */
    SICHUAN_AMS_CMD_MP,             /* 【扩充】运行到拉偏位置：MP <车cm> <鱼cm> | MP ? */
    SICHUAN_AMS_CMD_PA,             /* 【扩充】暂停测流：PA（继续用 GO 0） */
} SICHUAN_AMS_CMD;

/** 方向（由命令形态推断,双向命令给 UNKNOWN） */
typedef enum _SICHUAN_AMS_DIR
{
    SICHUAN_AMS_DIR_UNKNOWN = 0,
    SICHUAN_AMS_DIR_DOWN,           /* 平台 -> 测站 */
    SICHUAN_AMS_DIR_UP,             /* 测站 -> 平台 */
} SICHUAN_AMS_DIR;

/* ===== 各命令参数字段 ===== */

/* TT 校时 */
typedef struct { bool is_query; char time[16]; } SICHUAN_AMS_TT;

/* Q 建立测流任务 */
typedef struct
{
    float water_level;              /* Z 开始水位 */
    bool  has_add;                  /* 是否带测前参数 */
    char  weather;                  /* S晴 C阴 R雨 */
    float wind_power;               /* 风力 */
    float wind_dir;                 /* 风向 */
    char  section[24];              /* SE 借用断面号 */
} SICHUAN_AMS_QTASK;

/* SEL 测深垂线 */
typedef struct
{
    bool     is_query;
    uint16_t count;
    float    dist[SICHUAN_AMS_MAX_DEPTH_LINE];
} SICHUAN_AMS_SEL;

/* SEP 测速垂线 */
typedef struct
{
    float   start_dist;                         /* 起点距 */
    uint8_t point_num;                          /* 实测点数 */
    float   rel_deep[SICHUAN_AMS_MAX_SEP_POINT];/* 相对水深 */
} SICHUAN_AMS_SEP_LINE;

typedef struct
{
    bool     is_query;
    uint16_t line_count;
    SICHUAN_AMS_SEP_LINE lines[SICHUAN_AMS_MAX_SEP_LINE];
} SICHUAN_AMS_SEP;

/* SEC 断面 */
typedef struct
{
    bool     is_query;
    uint16_t point_count;
    float    dist[SICHUAN_AMS_MAX_SEC_POINT];    /* 起点距 */
    float    height[SICHUAN_AMS_MAX_SEC_POINT];  /* 高程 */
} SICHUAN_AMS_SEC;

/* NWL 最新水位 */
typedef struct { float water_level; } SICHUAN_AMS_NWL;

/* RNFB 铅鱼出回 */
typedef struct { float start_dist; } SICHUAN_AMS_RNFB;

/* RNUD 铅鱼升降（负值=上升） */
typedef struct { float in_water_depth; } SICHUAN_AMS_RNUD;

/* RNE 停车 */
typedef struct { uint8_t stop; } SICHUAN_AMS_RNE;

/* RNP 行进报告 */
typedef struct
{
    bool   is_query;
    char   time[12];        /* hhmmss 或 yymmddhhmmss */
    float  start_dist;
    float  in_water_depth;
    int8_t car_state;       /* 0停 1上提 2下降 3出车 4回车,-1未知 */
    int8_t measure_state;   /* 1测量中 0未测量,-1未知 */
} SICHUAN_AMS_RNP;

/* V 测速 */
typedef struct
{
    bool  is_query;
    float tml;              /* 测速历时 */
    bool  has_di;  float di;/* 起点距 */
    bool  has_p;   float p; /* 相对水深 */
    float velocity;         /* 上行：测点/垂线流速 */
} SICHUAN_AMS_V;

/* 【扩充】SM 测流要素选择 */
typedef struct
{
    bool    is_query;
    uint8_t mode;       /* 1=只转子 2=只雷达 3=转子+雷达 */
} SICHUAN_AMS_SM;

/* 【扩充】运行到拉偏位置 */
typedef struct {
    bool    is_query;
    int32_t car_cm;     /* 小车目标位置(cm) */
    int32_t fish_cm;    /* 铅鱼目标高度(cm) */
} SICHUAN_AMS_MP;

/* GO 自动运行 */
typedef struct { uint8_t start; } SICHUAN_AMS_GO;   /* 1=全新开始 0=恢复 */

/* TB/TE 下载历史数据请求 */
typedef struct
{
    bool is_query;
    char start_time[16];
    char end_time[16];
} SICHUAN_AMS_HISTORY_REQ;

/* VTD 测速点（起点距/水深/流速） */
typedef struct
{
    float start_dist;
    float depth;
    float velocity;
} SICHUAN_AMS_VTD_POINT;

/* 上传流量（ID…VTD…） */
typedef struct
{
    char     id[16];
    char     time[16];
    float    water_level;   /* Z01 */
    float    flow;          /* Q */
    float    water_area;    /* WA  */
    float    water_width;   /* WW  */
    float    max_depth;     /* MWD */
    float    avg_depth;     /* AWD */
    float    avg_velocity;  /* AFR */
    float    max_velocity;  /* MFR */
    uint16_t point_count;
    SICHUAN_AMS_VTD_POINT points[SICHUAN_AMS_MAX_VTD_POINT];
} SICHUAN_AMS_FLOW;

/* 历史数据（多条 ID…V） */
typedef struct
{
    char  id[16];
    char  time[16];
    float water_level;      /* Z01 */
    float flow;             /* Q */
    float avg_velocity;     /* V */
} SICHUAN_AMS_HISTORY_ITEM;

typedef struct
{
    uint16_t count;
    SICHUAN_AMS_HISTORY_ITEM items[SICHUAN_AMS_MAX_HISTORY];
} SICHUAN_AMS_HISTORY_DATA;

/** 一帧的解析结果 */
typedef struct
{
    SICHUAN_AMS_CMD cmd;
    SICHUAN_AMS_DIR dir;
    bool is_query;                      /* 载荷含 '?' */
    char station[16];                   /* 站号 */
    char cmd_key[8];                    /* 原始命令关键字 */
    char port[8];                       /* CN 之后的端口号,通常 "102" */
    char check[8];                      /* 校验(2字符)+NN */
    bool tail_ok;                       /* 是否解析到 CN/端口/校验/NN */
    bool check_ok;                      /* 校验码是否正确 */
    bool check_strict;                  /* true=按规约（含尾空格）校验通过 */
    bool station_ok;                    /* 站号是否与本地 g_RTUID 一致 */
    uint32_t raw_len;                   /* 原始帧长度 */
    char raw[SICHUAN_AMS_RAW_PREVIEW];  /* 原始帧预览（截断） */

    union
    {
        SICHUAN_AMS_TT          tt;
        SICHUAN_AMS_QTASK       qtask;
        SICHUAN_AMS_SEL         sel;
        SICHUAN_AMS_SEP         sep;
        SICHUAN_AMS_SEC         sec;
        SICHUAN_AMS_NWL         nwl;
        SICHUAN_AMS_RNFB        rnfb;
        SICHUAN_AMS_RNUD        rnud;
        SICHUAN_AMS_RNE         rne;
        SICHUAN_AMS_RNP         rnp;
        SICHUAN_AMS_MP          mp;
        SICHUAN_AMS_V           v;
        SICHUAN_AMS_GO          go;
        SICHUAN_AMS_SM          sm;
        SICHUAN_AMS_HISTORY_REQ history_req;
        SICHUAN_AMS_FLOW        flow;
        SICHUAN_AMS_HISTORY_DATA history;
    } body;
} SICHUAN_AMS_FRAME;

/**
 * @brief 解析一帧完整报文（纯函数,不含任何 IO）
 * @param frame 报文内容（可含结尾 CR/LF）
 * @param len   报文长度
 * @param out   解析结果
 * @return SUCCESS=解析完成；ERROR=报文不完整/非法
 */
int SichuanAmsParseFrame(const char *frame, uint32_t len, SICHUAN_AMS_FRAME *out);

/**
 * @brief 从 FIFO 中提取一帧完整报文（以 "ST" 开头、以 NN 结尾）
 * @param fifo      接收缓存
 * @param out       输出缓冲（>= SICHUAN_AMS_FRAME_MAX）
 * @param out_size  输出缓冲大小
 * @param out_len   实际长度（不含结束符）
 * @return SUCCESS=取到完整帧；ERROR=数据不足/需要继续等待
 * @note 帧前噪声会被丢弃；帧不完整时不消费数据,等待后续字节
 */
int SichuanAmsExtractFromFifo(KFIFO_ID fifo, char *out, uint32_t out_size, uint32_t *out_len);

/**
 * @brief 接收缓存处理入口：循环取帧 -> 解析 -> 记录日志（只解析,不执行任何业务动作）
 * @return SUCCESS=至少处理了一帧
 */
int SichuanAms_Dataproc(KFIFO_ID fifo);

/** @brief 打印一帧的解析结果 */
void SichuanAmsLogFrame(const SICHUAN_AMS_FRAME *frame);

/**
 * @brief 按 DB51/T 2997-2023 7.1.3 计算 2 字符校验码
 * @param buf 参与累加的字节（帧首到校验码前,通常包含最后一个分隔空格）
 * @param len buf 长度
 * @param out 输出 2 个字符（'a'..'p'）
 */
void SichuanAmsCalcCheck(const char *buf, uint32_t len, char out[2]);

/** @brief 由本地 g_RTUID 生成 10 位站号字符串（out 至少 11 字节） */
void SichuanAmsLocalStation(char out[11]);

/** @brief 同上,返回内部静态缓冲（供组帧拼接用） */
const char *SichuanAmsLocalStationStr(void);

/** @brief 命令枚举 -> 文本 */
const char *SichuanAmsCmdName(SICHUAN_AMS_CMD cmd);

/** @brief 方向枚举 -> 文本 */
const char *SichuanAmsDirName(SICHUAN_AMS_DIR dir);

/**
 * @brief 按 tyls.conf 配置启动四川协议通道（SICHUAN_ENABLE / SICHUAN_SERVER_IP / SICHUAN_SERVER_PORT）
 * @return SUCCESS=已启动或未启用；ERROR=启动失败
 * @note 当前为"影子模式"：只建链、收帧、解析、打日志,不做任何业务处理。
 */
int SichuanAms_Init(void);

/** @brief 停止四川协议通道（若已启动） */
void SichuanAms_Stop(void);

#endif /* SICHUAN_AMS_H */
