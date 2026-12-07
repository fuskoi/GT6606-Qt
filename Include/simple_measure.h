#ifndef SIMPLE_MEASURE_H
#define SIMPLE_MEASURE_H

/**
 * @file simple_measure.h
 * @brief 简化测流状态机（只面向 传统转子 ROTATOR + 雷达 NCS 两种测量要素）
 *
 * 设计目标：
 *   - 比 MeasureStateMachine 简单：只做"到点 → (测深) / (测速) → 上报 → 下一点"
 *   - 实时取数：转子信号数、水面/触底信号、雷达速度都来自设备实时上报,不查数据库
 *   - 支持 5 点及以上测速（点数上限 SM_MAX_POINTS=8）,不再受 MeasureLine 的 4 点打包限制
 *   - 支持测深垂线（只测深,无测量要素）
 *   - 暂停/继续：停车 + 快照,恢复后从当前状态继续
 *
 * 由 DRIVE 侧的加测入口按配置选择是否启用（MEASURE_ENGINE=1）。
 */

#include <stdint.h>
#include <stdbool.h>
#include "WebSeriver.h"

#define SM_MAX_LINES        64      /* 方案最大测线数 */
#define SM_MAX_POINTS       8       /* 单条测线最大测点数（四川 5 点够用） */
#define SM_MAX_RESULT_POINTS 256    /* 一次测流最大结果点数 */

/* 测点测量要素 */
#define SM_ELEM_DEPTH       0x00    /* 只测深 */
#define SM_ELEM_ROTATOR     0x01    /* 传统转子 */
#define SM_ELEM_NCS         0x02    /* 雷达（非接触） */

/* 测流要素选择（整次任务级）：对应扩充指令 SM */
#define SM_SENSOR_ROTATOR   1       /* 只测转子 */
#define SM_SENSOR_NCS       2       /* 只测雷达（厂家未扩充 SM 前的默认值） */
#define SM_SENSOR_BOTH      3       /* 转子 + 雷达一起测 */

/* 运行状态 */
/**
 * @brief 简化测流状态机（非阻塞）
 *
 * 每个状态在 50ms 定时器里只推进一步，绝不 while 等待；
 * 所有"等待"都靠状态+超时判断完成，与 measurementStateMachine 的思路一致。
 */
typedef enum _SM_STATE
{
    SM_STATE_IDLE = 0,
    SM_STATE_PREPARE,           /* 校验方案/水位,准备开测 */
    SM_STATE_LINE_NEXT,         /* 取下一条测线 */
    SM_STATE_FISH_RETRACT,      /* 铅鱼上提出水(空高),再走车 */
    SM_STATE_MOUNT_CAR,         /* 拉偏：小车到拉偏位置 */
    SM_STATE_MOUNT_FISH,        /* 拉偏：铅鱼到拉偏高度 */
    SM_STATE_MOUNT_RISE,        /* 拉偏：从拉偏位置上升3米 */
    SM_STATE_CAR_HOME,          /* 开测前回原点校准起点距 */
    SM_STATE_CAR_MOVE,          /* 水平移动到测线起点距 */
    SM_STATE_LINE_SETTLE,       /* 只测雷达：到垂线后先静置 1 分钟 */
    SM_STATE_FISH_SURFACE,      /* 下降找水面(水面信号) */
    SM_STATE_POINT_DESCEND,     /* 从水面下降到测点(水深×相对水深) */
    SM_STATE_POINT_STABLE,      /* 下放到测点后稳定 20 秒 */
    SM_STATE_POINT_START,       /* 起测 */
    SM_STATE_POINT_WAIT,        /* 等测量历时 */
    SM_STATE_POINT_STOP,        /* 停测 */
    SM_STATE_POINT_SETTLE,      /* 等数据结算 */
    SM_STATE_POINT_CALC,        /* 算流速、上报该点 */
    SM_STATE_LINE_DONE,         /* 本条测线结束 */
    SM_STATE_FINISH,            /* 收鱼、收车回原点 */
    SM_STATE_DONE,              /* 结束上报 */
} SM_STATE;

/* 一条测线 */
typedef struct _SM_LINE
{
    int32_t start_cm;                   /* 起点距(cm) */
    uint8_t is_depth_only;              /* 1=测深垂线（只测深） */
    uint8_t point_num;                  /* 测点数（测深线为0） */
    uint8_t pct[SM_MAX_POINTS];         /* 各测点相对水深×100（50=0.5H） */
} SM_LINE;

/* 测流方案 */
typedef struct _SM_PLAN
{
    uint16_t line_num;
    uint32_t water_level_cm;            /* 测流水位(cm) */
    uint16_t measure_sec;               /* 单点测速历时(秒),0=用默认 */
    uint8_t  sensor_mode;               /* SM_SENSOR_*：1只转子 2只雷达 3一起测 */
    SM_LINE  lines[SM_MAX_LINES];
} SM_PLAN;

/* 单个测点结果 */
typedef struct _SM_POINT
{
    int32_t start_cm;                   /* 起点距(cm) */
    uint8_t pct;                        /* 相对水深×100；测深线填 0xFF */
    uint8_t element;                    /* SM_ELEM_* */
    float   depth_m;                    /* 垂线水深(m)：测深线=实测,测速线=该垂线水深 */
    float   point_depth_m;              /* 测点水深(m)=相对水深×垂线水深(雷达点为0) */
    float   speed_mps;                  /* 测点流速(m/s),测深线为 0 */
    uint16_t signal_num;                /* 转子信号数（雷达为0） */
    uint16_t duration_s;                /* 测量历时(s) */
} SM_POINT;

/* 测点完成回调（每测完一个点调用一次,用于实时上报 V 帧） */
typedef void (*SM_POINT_CB)(const SM_POINT *pt);
/* 测流结束回调（code: 0=正常完成 其它=错误码） */
typedef void (*SM_RESULT_CB)(uint8_t code, const SM_POINT *pts, uint16_t cnt);

/** @brief 初始化（清方案/回调） */
void SimpleMeasure_Init(void);

/** @brief 设置测流方案（四川 SEL/SEP/SEC 生成后调用；也可由当前自动测量方案转换） */
int SimpleMeasure_SetPlan(const SM_PLAN *plan);

/** @brief 设置测流要素(SM)：1只转子 2只雷达 3一起测；会持久化，未设置时默认雷达 */
void SimpleMeasure_SetSensorMode(uint8_t mode);
/** @brief 读取当前测流要素 */
uint8_t SimpleMeasure_GetSensorMode(void);

/** @brief 读取当前方案 */
void SimpleMeasure_GetPlan(SM_PLAN *out);

/** @brief 用当前自动测量方案(automeasure 模式0)生成一份方案,便于新旧引擎共用配置 */
int SimpleMeasure_BuildPlanFromAutoMeasure(void);

void SimpleMeasure_SetPointCallback(SM_POINT_CB cb);
void SimpleMeasure_SetResultCallback(SM_RESULT_CB cb);

/**
 * @brief 加测入口（与 Add_measure_task 同签名,便于 task_queue_add）
 * @param arg CommandProcParam*（可为 NULL）,pData 前 4 字节可带水位(cm)
 */
void SimpleMeasureTask(void *arg);

void SimpleMeasure_Pause(void);
void SimpleMeasure_Resume(void);
void SimpleMeasure_Stop(void);
/* 紧急停止：直接停机并复位，不做收尾(收鱼/回车) */
void SimpleMeasure_Abort(void);

/**
 * @brief 直接运行到拉偏位置（收起铅鱼 -> 小车到拉偏位置 -> 铅鱼到拉偏高度）
 *        非阻塞：内部只启动状态机，动作由 50ms 定时器推进。
 */
void SimpleMeasure_GotoMount(int32_t car_cm, int32_t fish_cm);

bool SimpleMeasure_IsRunning(void);
/* 当前测线目标起点距(cm)，未在测线上时返回 -1 */
int32_t SimpleMeasure_CurrentLineDist(void);
bool SimpleMeasure_IsPaused(void);
uint8_t SimpleMeasure_GetState(void);
const char *SimpleMeasure_StateName(uint8_t state);

/* ============================================================
 *  内部通信报文（RTU <-> DRIVE）
 * ============================================================ */

/* RTU -> DRIVE：下发四川测流方案 */
typedef struct _SICHUAN_MEA_PLAN_PKT
{
    SeriverCommandHead stCommandHead;
    SM_PLAN plan;
} SICHUAN_MEA_PLAN_PKT;

/* RTU -> DRIVE：测流要素（SM）单独同步，触摸屏加测时按此选择测哪些要素 */
typedef struct _SICHUAN_MEA_SM_PKT
{
    SeriverCommandHead stCommandHead;
    uint8_t  sensor_mode;       /* SM_SENSOR_*：1只转子 2只雷达 3一起测 */
} SICHUAN_MEA_SM_PKT;

/* DRIVE -> RTU：单个测点结果（RTU 实时上报 V 帧） */
typedef struct _SICHUAN_MEA_POINT_PKT
{
    SeriverCommandHead stCommandHead;
    SM_POINT point;
} SICHUAN_MEA_POINT_PKT;

/* DRIVE -> RTU：测流结束（RTU 汇总上报 VTD 帧） */
typedef struct _SICHUAN_MEA_DONE_PKT
{
    SeriverCommandHead stCommandHead;
    uint8_t  u8Code;            /* 0=正常完成 其它=错误码 */
    uint16_t u16Count;          /* 本测次测点数 */
    uint32_t u32WaterLevel;     /* 测流水位(cm) */
} SICHUAN_MEA_DONE_PKT;

/* ============================================================
 *  四川上报接口（由 sichuan_ams_link.c 实现,RTU 侧调用）
 * ============================================================ */

/** @brief 收到 DRIVE 的测点结果：缓存 + 实时上报 V 帧 */
void SichuanAmsOnPoint(const SM_POINT *pt);

/** @brief 收到 DRIVE 的测流结束：汇总并上报 VTD 帧 */
void SichuanAmsOnMeasureDone(uint8_t code, uint16_t count, uint32_t water_level_cm);

/** @brief TB/TE 历史数据补发（tb/te 为 mmddhhnn 或 yymmddhhmm） */
void SichuanAmsReportHistory(const char *tb, const char *te);

/** @brief DRIVE 侧收到雷达数据时调用（测点同时取雷达流速） */
void SimpleMeasure_NotifyRadarSample(float speed_mps);

/** @brief 开始/结束一次四川测流会话（GO 时打开） */
void SichuanAms_BeginSession(uint32_t water_level_cm);
void SichuanAms_EndSession(void);

#endif /* SIMPLE_MEASURE_H */
