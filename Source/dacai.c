#include <sys/reboot.h>
#include <pthread.h>
#include "dacai.h"
#include "log.h"
#include "WebSeriver.h"
#include "zigbee_Data_proc.h"
#include "task_queue.h"
#include "Delta_Motor.h"
#include "Relay.h"
#include "Encoder.h"
#include "CRC.h"
#include "send_queue.h"
#include "MeasurementDataStore.h"
#include "traditional_rotator.h"
#include "Radar_Speed.h"
#include "sensor_proc.h"
#include "simple_measure.h"

// 手动雷达测量计时
int g_radar_measuring = 0;           // 0:未测量, 1:测量中
static int g_radar_elapsed_seconds = 0;     // 测流历时（秒）
static pthread_t g_radar_timer_thread = 0;
static int g_radar_timer_running = 0;
bool bDriver_state_on = false;  // 驱动器上电？0:关闭, 1:打开
// ==================== 线程任务包装 ====================
typedef struct {
    void (*func)(void *);
    void *arg;
} task_thread_arg_t;

static void* task_thread_wrapper(void *param) {
    task_thread_arg_t *targ = (task_thread_arg_t *)param;
    if (targ->func) targ->func(targ->arg);
    free(targ);
    return NULL;
}

void create_task_thread(void (*func)(void *), void *arg) {
    pthread_t tid;
    task_thread_arg_t *targ = malloc(sizeof(task_thread_arg_t));
    if (!targ) {
        LOG(LOG_ERROR, "Failed to allocate thread argument");
        return;
    }
    targ->func = func;
    targ->arg = arg;
    if (pthread_create(&tid, NULL, task_thread_wrapper, targ) != 0) {
        LOG(LOG_ERROR, "Failed to create thread");
        free(targ);
        return;
    }
    pthread_detach(tid);
}

// ==================== 全局变量 ====================
FinalResutlBddy g_FinalResult[AUTO_MEASUREMENT_TYPE_COUNT];
int g_touchScrenFd = 0;
TouchSrceenInputData g_touchSrceenInputData = {0};

// 手动转子测量状态
static int g_rotator_measuring = 0;
static int g_rotator_elapsed_seconds = 0;
static float g_rotator_start_distance = 0.0;
int g_rotator_signal_num = 0;
float g_rotator_vertical_flow_rate = 0.0;
static pthread_t g_rotator_timer_thread = 0;
static int g_rotator_timer_running = 0;

// 手动界面缺失的全局变量
float g_radar_vertical_flow_rate = 0.0;
float g_radar_angle = 0.0;
int16_t g_radar_signal_strength = 0;
float g_adcp_vertical_flow_rate = 0.0;
float g_sediment_content = 0.0;
// 主页电压值（单位：伏特）
float g_rtu_voltage = 0.0;
float g_car_voltage = 0.0;
// 当前活动画面ID（默认画面1：自动模式）
static uint16_t g_current_screen_id = 1;
// 跳转画面8前记录的原画面ID
static uint16_t g_previous_screen_id = 1;

// 手动水平位置偏移（用于触摸屏输入后,动态偏移）
float g_fCarManualInputOffset = 0.0;   // 单位：厘米,显示值 = 实际位置 - 此偏移

// 手动垂直清零标志（禁止自动水面检测覆盖）
int g_manual_air_height_enable = 0;      // 0:自动检测, 1:使用手动空高
float g_manual_air_height_base = 0.0;   // 垂直手动清零时的基准高度（厘米）
// ==================== 控件信息表 ====================
static const ControlInfo g_control_table[] = {
    // 自动模式 (画面1)
    {CTRL_AUTO_VERTICAL_LINES_GO,     1, 13, CONTROL_TYPE_TEXT,      "垂线数目(往)"},
    {CTRL_AUTO_MIN_WATER_DEPTH_GO,    1, 14, CONTROL_TYPE_TEXT,      "最小水深(往)"},
    {CTRL_AUTO_AVG_FLOW_RATE_GO,      1, 15, CONTROL_TYPE_TEXT,      "平均流速(往)"},
    {CTRL_AUTO_WATER_AREA_GO,         1, 16, CONTROL_TYPE_TEXT,      "过水面积(往)"},
    {CTRL_AUTO_MAX_WATER_DEPTH_GO,    1, 17, CONTROL_TYPE_TEXT,      "最大水深(往)"},
    {CTRL_AUTO_AVG_WATER_DEPTH_GO,    1, 18, CONTROL_TYPE_TEXT,      "平均水深(往)"},
    {CTRL_AUTO_ADCP_FLOW_GO,          1, 21, CONTROL_TYPE_TEXT,      "ADCP流量(往)"},
    {CTRL_AUTO_VERTICAL_LINES_BACK,   1, 48, CONTROL_TYPE_TEXT,      "垂线数目(返)"},
    {CTRL_AUTO_MIN_WATER_DEPTH_BACK,  1, 49, CONTROL_TYPE_TEXT,      "最小水深(返)"},
    {CTRL_AUTO_AVG_FLOW_RATE_BACK,    1, 50, CONTROL_TYPE_TEXT,      "平均流速(返)"},
    {CTRL_AUTO_WATER_AREA_BACK,       1, 51, CONTROL_TYPE_TEXT,      "过水面积(返)"},
    {CTRL_AUTO_MAX_WATER_DEPTH_BACK,  1, 52, CONTROL_TYPE_TEXT,      "最大水深(返)"},
    {CTRL_AUTO_AVG_WATER_DEPTH_BACK,  1, 53, CONTROL_TYPE_TEXT,      "平均水深(返)"},
    {CTRL_AUTO_ADCP_FLOW_BACK,        1, 40, CONTROL_TYPE_TEXT,      "ADCP流量(返)"},
    {CTRL_AUTO_RADAR_FLOW,            1, 19, CONTROL_TYPE_TEXT,      "雷达流量"},
    {CTRL_AUTO_ROTATOR_FLOW,          1, 20, CONTROL_TYPE_TEXT,      "转子流量"},
    {CTRL_AUTO_WATER_LEVEL_INPUT,     1, 22, CONTROL_TYPE_TEXT_INPUT,"测试水位输入"},
    {CTRL_AUTO_SEDIMENT_CONTENT,      1, 23, CONTROL_TYPE_TEXT,      "泥沙含量"},
    {CTRL_AUTO_SINGLE_RADAR_BTN,      1, 34, CONTROL_TYPE_BUTTON,    "单测雷达按钮"},
    {CTRL_AUTO_SINGLE_ROTATOR_BTN,    1, 35, CONTROL_TYPE_BUTTON,    "单测转子按钮"},
    {CTRL_AUTO_SINGLE_ADCP_BTN,       1, 36, CONTROL_TYPE_BUTTON,    "单测ADCP按钮"},
    {CTRL_AUTO_ADD_MEASURE_BTN,       1, 37, CONTROL_TYPE_BUTTON,    "自动加测按钮"},

    // 手动模式 (画面2)
    {CTRL_MANUAL_WATER_LEVEL_INPUT,   2, 12, CONTROL_TYPE_TEXT_INPUT, "测试水位输入"},
    {CTRL_MANUAL_CAR_CURRENT_POS,     2, 15, CONTROL_TYPE_TEXT_INPUT, "行车当前位置"},
    {CTRL_MANUAL_FISH_CURRENT_HEIGHT, 2, 17, CONTROL_TYPE_TEXT,       "铅鱼当前高度"},
    {CTRL_MANUAL_CURRENT_WATER_DEPTH, 2, 19, CONTROL_TYPE_TEXT,       "当前入水深度"},
    {CTRL_MANUAL_CAR_SPEED,           2, 8,  CONTROL_TYPE_TEXT,       "车速"},
    {CTRL_MANUAL_FISH_SPEED,          2, 11, CONTROL_TYPE_TEXT,       "升降速度"},
    {CTRL_MANUAL_AUTO_RETRACT_BTN,    2, 2,  CONTROL_TYPE_BUTTON,     "自动收起按钮"},
    {CTRL_MANUAL_AUTO_RETURN_BTN,     2, 3,  CONTROL_TYPE_BUTTON,     "自动返回按钮"},
    
    {CTRL_MANUAL_RESTART_BTN,         2, 6,  CONTROL_TYPE_BUTTON,     "重启按钮"},
    {CTRL_MANUAL_MOTOR_POWER,         2, 7,  CONTROL_TYPE_BUTTON,     "驱动电源"},

    // 手动雷达 (画面3)
    {CTRL_RADAR_CAR_POSITION,         3, 9,  CONTROL_TYPE_TEXT_INPUT, "行车位置"},
    {CTRL_RADAR_FISH_CURRENT_HEIGHT,  3, 10, CONTROL_TYPE_TEXT,       "铅鱼当前高度"},
    {CTRL_RADAR_WATER_LEVEL_INPUT,    3, 11, CONTROL_TYPE_TEXT_INPUT, "测试水位输入"},
    {CTRL_RADAR_ANGEL_DISPLAY,        3, 12, CONTROL_TYPE_TEXT,       "角度显示"},
    {CTRL_RADAR_VERTICAL_FLOW_RATE,   3, 13, CONTROL_TYPE_TEXT,       "垂线流速"},
    {CTRL_RADAR_SIGNAL_INSTENCE,      3, 14, CONTROL_TYPE_TEXT,       "信号强度"},
    {CTRL_RADAR_MANUAL_ADD_BTN,       3, 2,  CONTROL_TYPE_BUTTON,     "雷达手动加测按钮"},
    {CTRL_RADAR_MEASURE_TIME,         3, 24, CONTROL_TYPE_TEXT,       "雷达测流历时"},
    {CTRL_RADAR_START_DISTENCE,       3, 27, CONTROL_TYPE_TEXT,       "起始距"},
    {CTRL_MANUAL_CAR_POS_CLEAR,       3, 15,  CONTROL_TYPE_BUTTON,    "行车位置清零"},

    // 手动转子 (画面4)
    {CTRL_ROTATOR_WATER_LEVEL_INPUT,  4, 4,  CONTROL_TYPE_TEXT_INPUT, "测试水位输入"},
    {CTRL_ROTATOR_FISH_HEIGHT,        4, 5,  CONTROL_TYPE_TEXT,       "铅鱼高度"},
    {CTRL_ROTATOR_MEASURE_TIME,       4, 6,  CONTROL_TYPE_TEXT,       "测流历时"},
    {CTRL_ROTATOR_START_DISTENCE,     4, 7,  CONTROL_TYPE_TEXT,       "起始距离"},
    {CTRL_ROTATOR_CAR_POSITION,       4, 8,  CONTROL_TYPE_TEXT_INPUT, "行车位置"},
    {CTRL_ROTATOR_WATER_DEPTH,        4, 9,  CONTROL_TYPE_TEXT,       "入水深度"},
    {CTRL_ROTATOR_SIGNAL_NUM,         4, 10, CONTROL_TYPE_TEXT,       "转子信号数"},
    {CTRL_ROTATOR_VERTICAL_FLOW_RATE, 4, 11, CONTROL_TYPE_TEXT,       "垂线流速"},
    // 新增转子参数输入控件
    {CTRL_ROTATOR_A_VALUE,            4, 27, CONTROL_TYPE_TEXT_INPUT, "转子a值"},
    {CTRL_ROTATOR_B_VALUE,            4, 29, CONTROL_TYPE_TEXT_INPUT, "转子b值"},
    {CTRL_ROTATOR_N_VALUE,            4, 32, CONTROL_TYPE_TEXT_INPUT, "转子n值"},


    {CTRL_ROTATOR_MANUAL_START_BTN,   4, 2,  CONTROL_TYPE_BUTTON,     "转子手动开始按钮"},
    {CTRL_ROTATOR_MANUAL_STOP_BTN,    4, 3,  CONTROL_TYPE_BUTTON,     "转子手动停止按钮"},
    {CTRL_MANUAL_CAR_POS_CLEAR,       4, 13,  CONTROL_TYPE_BUTTON,     "行车位置清零"},
    {CTRL_MANUAL_FISH_POS_CLEAR,      4, 14,  CONTROL_TYPE_BUTTON,     "铅鱼位置清零"},

    // 手动ADCP (画面5)
    {CTRL_ADCP_FISH_HEIGHT,           5, 13, CONTROL_TYPE_TEXT,       "铅鱼高度"},
    {CTRL_ADCP_CAR_POSITION,          5, 14, CONTROL_TYPE_TEXT_INPUT, "行车位置"},
    {CTRL_ADCP_WATER_DEPTH,           5, 15, CONTROL_TYPE_TEXT,       "入水深度"},
    {CTRL_ADCP_WATER_LEVEL_INPUT,     5, 16, CONTROL_TYPE_TEXT_INPUT, "测试水位输入"},
    {CTRL_ADCP_VERTICAL_FLOW_RATE,    5, 17, CONTROL_TYPE_TEXT,       "垂线流速"},
    {CTRL_ADCP_MANUAL_START_BTN,      5, 2,  CONTROL_TYPE_BUTTON,     "ADCP手动开始按钮"},
    {CTRL_ADCP_MANUAL_STOP_BTN,       5, 3,  CONTROL_TYPE_BUTTON,     "ADCP手动停止按钮"},

    // 手动泥沙 (画面6)
    {CTRL_SEDIMENT_FISH_HEIGHT,       6, 28, CONTROL_TYPE_TEXT,       "铅鱼高度"},
    {CTRL_SEDIMENT_CAR_POSITION,      6, 29, CONTROL_TYPE_TEXT_INPUT, "行车位置"},
    {CTRL_SEDIMENT_WATER_DEPTH,       6, 30, CONTROL_TYPE_TEXT,       "入水深度"},
    {CTRL_SEDIMENT_WATER_LEVEL_INPUT, 6, 31, CONTROL_TYPE_TEXT_INPUT, "测试水位输入"},
    {CTRL_SEDIMENT_CONTENT,           6, 32, CONTROL_TYPE_TEXT,       "泥沙含量"},
    {CTRL_SEDIMENT_MANUAL_START_BTN,  6, 2,  CONTROL_TYPE_BUTTON,     "手动开始按钮"},
    {CTRL_SEDIMENT_MANUAL_STOP_BTN,   6, 3,  CONTROL_TYPE_BUTTON,     "手动停止按钮"},

    // 紧急停止 (画面7)
    {CTRL_EMERGENCY_STOP_BTN,         7, 4,  CONTROL_TYPE_BUTTON,     "紧急停止按钮"},

    // 画面8：确认对话框
    {CTRL_CONFIRM_BTN,                8, 7,  CONTROL_TYPE_BUTTON,     "确认按钮"},

    // 升降泥沙模式 (画面2)
    {CTRL_SEDIMENT_DEPTH_DISPLAY,     2, 3,  CONTROL_TYPE_TEXT,       "深度显示"},
    {CTRL_SEDIMENT_VALUE_DISPLAY,     2, 4,  CONTROL_TYPE_TEXT,       "泥沙值显示"},
    {CTRL_SEDIMENT_DEPTH_INPUT,       2, 5,  CONTROL_TYPE_TEXT_INPUT, "输入深度"},
    {CTRL_SEDIMENT_START_BTN,         2, 6,  CONTROL_TYPE_BUTTON,     "开始按钮"},

    // 启动模式1 (画面3)
    {CTRL_MODE1_DEPTH1_INPUT,         3, 3,  CONTROL_TYPE_TEXT_INPUT, "输入深度1"},
    {CTRL_MODE1_DEPTH2_INPUT,         3, 4,  CONTROL_TYPE_TEXT_INPUT, "输入深度2"},
    {CTRL_MODE1_DEPTH3_INPUT,         3, 5,  CONTROL_TYPE_TEXT_INPUT, "输入深度3"},
    {CTRL_MODE1_DEPTH4_INPUT,         3, 6,  CONTROL_TYPE_TEXT_INPUT, "输入深度4"},
    {CTRL_MODE1_DEPTH1_VALUE,         3, 8,  CONTROL_TYPE_TEXT,       "深度1泥沙值"},
    {CTRL_MODE1_DEPTH2_VALUE,         3, 9,  CONTROL_TYPE_TEXT,       "深度2泥沙值"},
    {CTRL_MODE1_DEPTH3_VALUE,         3, 10, CONTROL_TYPE_TEXT,       "深度3泥沙值"},
    {CTRL_MODE1_DEPTH4_VALUE,         3, 11, CONTROL_TYPE_TEXT,       "深度4泥沙值"},
    {CTRL_MODE1_AVG_SEDIMENT,         3, 12, CONTROL_TYPE_TEXT,       "泥沙平均值"},
    {CTRL_MODE1_START_BTN,            3, 7,  CONTROL_TYPE_BUTTON,     "开始按钮"},

    // 启动模式2 (画面4)
    {CTRL_MODE2_DEPTHA_INPUT,         4, 3,  CONTROL_TYPE_TEXT_INPUT, "输入深度A"},
    {CTRL_MODE2_DEPTHB_INPUT,         4, 4,  CONTROL_TYPE_TEXT_INPUT, "输入深度B"},
    {CTRL_MODE2_START_BTN,            4, 6,  CONTROL_TYPE_BUTTON,     "开始按钮"},
    {CTRL_MODE2_AVG_SEDIMENT,         4, 5,  CONTROL_TYPE_TEXT,       "泥沙平均值"},

    // 手动升降模式 (画面5)
    {CTRL_MANUAL_DEPTH_DISPLAY,       5, 3,  CONTROL_TYPE_TEXT,       "深度显示"},
    {CTRL_MANUAL_UP_BTN_SEDIMENT,     5, 4,  CONTROL_TYPE_BUTTON,     "上升按钮"},
    {CTRL_MANUAL_DOWN_BTN_SEDIMENT,   5, 5,  CONTROL_TYPE_BUTTON,     "下降按钮"},
    {CTRL_MANUAL_STOP_BTN_SEDIMENT,   5, 6,  CONTROL_TYPE_BUTTON,     "停止按钮"},

    // 主页图标 (画面0)
    {CTRL_HOME_SEDIMENT_STATUS,       0, 2,  CONTROL_TYPE_ICON,       "泥沙状态图标"},
    {CTRL_HOME_MOTOR_STATUS,          0, 5,  CONTROL_TYPE_ICON,       "电机状态图标"},
    {CTRL_HOME_BRAKE_STATUS,          0, 6,  CONTROL_TYPE_ICON,       "刹车状态图标"},
    {CTRL_HOME_DEPTH_SENSOR_STATUS,   0, 7,  CONTROL_TYPE_ICON,       "深度传感器状态图标"},
     // 新增电压显示（文本类型）
     {CTRL_HOME_RTU_VOLTAGE,           0, 6,  CONTROL_TYPE_TEXT,       "RTU电压"},
     {CTRL_HOME_CAR_VOLTAGE,           0, 8,  CONTROL_TYPE_TEXT,       "行车电压"},
};

#define CONTROL_TABLE_SIZE (sizeof(g_control_table) / sizeof(g_control_table[0]))

// ==================== 控件信息查询 ====================
const ControlInfo* GetControlInfo(ControlID control_id) {
    for (size_t i = 0; i < CONTROL_TABLE_SIZE; i++)
        if (g_control_table[i].id == control_id) return &g_control_table[i];
    return NULL;
}

ControlID GetControlID(uint16_t screen_id, uint16_t control_id) {
    for (size_t i = 0; i < CONTROL_TABLE_SIZE; i++)
        if (g_control_table[i].screen_id == screen_id && g_control_table[i].control_id == control_id)
            return g_control_table[i].id;
    return CTRL_MAX_COUNT;
}

const char* GetControlName(ControlID control_id) {
    const ControlInfo* info = GetControlInfo(control_id);
    return info ? info->name : "UNKNOWN";
}


// ==================== 雷达计时器 ====================
static void* radar_timer_thread(void *arg) {
    while (g_radar_timer_running) {
        sleep(1);
        if (g_radar_timer_running) {
            g_radar_elapsed_seconds++;
            // 实时更新雷达界面测流历时显示
            char time_str[16];
            snprintf(time_str, sizeof(time_str), "%d", g_radar_elapsed_seconds);
            ReportToTouchScreen(CTRL_RADAR_MEASURE_TIME, time_str);
        }
    }
    return NULL;
}
static void start_radar_timer(void) {
    // 如果已有计时线程在运行,先停止并等待
    if (g_radar_timer_running) {
        g_radar_timer_running = 0;
        pthread_join(g_radar_timer_thread, NULL);
    }
    // 重置计时变量
    g_radar_elapsed_seconds = 0;
    g_radar_timer_running = 1;
    if (pthread_create(&g_radar_timer_thread, NULL, radar_timer_thread, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to create radar timer thread");
        g_radar_timer_running = 0;
    }
}


// ==================== 发送切换画面指令 ====================
int SendSwitchScreenCommand(uint16_t screen_id) {
    if (g_touchScrenFd < 0) return ERROR;
    uint8_t buffer[9];
    int pos = 0;
    buffer[pos++] = 0xEE;
    buffer[pos++] = 0xB1;
    buffer[pos++] = 0x00;
    buffer[pos++] = 0;
    buffer[pos++] = (uint8_t)screen_id;
    buffer[pos++] = 0xFF;
    buffer[pos++] = 0xFC;
    buffer[pos++] = 0xFF;
    buffer[pos++] = 0xFF;
    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    int ret = write(g_touchScrenFd, buffer, pos);
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    if (ret == pos) {
        LOG(LOG_DEBUG, "Switch screen command sent to %d", screen_id);
        return SUCCESS;
    } else {
        LOG(LOG_ERROR, "Failed to send switch screen command");
        return ERROR;
    }
}
//EE B1 01 FF FC FF FF 
int SendReadScreenIDCommand(void) 
{
    if (g_touchScrenFd < 0) 
    return ERROR;
    uint8_t buffer[9];
    int pos = 0;
    buffer[pos++] = 0xEE;
    buffer[pos++] = 0xB1;
    buffer[pos++] = 0x01;
    buffer[pos++] = 0xFF;
    buffer[pos++] = 0xFC;
    buffer[pos++] = 0xFF;
    buffer[pos++] = 0xFF;
    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    int ret = write(g_touchScrenFd, buffer, pos);
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    if (ret == pos) {
        LOG(LOG_DEBUG, "ReadScreenID command sent to ");
        return SUCCESS;
    } else {
        LOG(LOG_ERROR, "Failed to send ReadScreenID command");
        return ERROR;
    }
}

// ==================== 触摸屏数据处理 ====================
int TouchScreenCommandProc(KFIFO_ID pData) {
    uint8_t tempbuffer[1024];
    uint8_t atail[4] = {0xFF, 0xFC, 0xFF, 0xFF};
    uint32_t u32fifolen = kfifo_len(pData);
    if (u32fifolen < 7) return ERROR;
    if (!uartFindFrameHead(pData, 0xEE, 0xB1)) return ERROR;
    int dwLength = uartGetFrameLenbyTail(pData, atail, sizeof(atail));
    if (dwLength == 0) {
        LOG(LOG_ERROR, "Invalid frame");
        kfifo_get(pData, tempbuffer, 2);
        return ERROR;
    }
    if (kfifo_len(pData) < dwLength) return ERROR;
    if (dwLength > (int)sizeof(tempbuffer))
    {
        /* 帧尾匹配到的长度超过本地缓冲：多为串口噪声/半帧，整段丢弃，避免写穿栈 */
        LOG(LOG_ERROR, "TouchScreen frame too long (%d > %u), drop FIFO noise",
            dwLength, (unsigned)sizeof(tempbuffer));
        kfifo_clear(pData);
        return ERROR;
    }
    kfifo_get(pData, tempbuffer, dwLength);
    LOG_ARRAY(LOG_DEBUG, tempbuffer, dwLength, "%02x");
#ifdef DRIVE_DEVICE
    TouchScreenDataProc(tempbuffer, dwLength);
#endif
    return SUCCESS;
}

int TouchScreenDataProc(uint8_t *tempbuffer, uint16_t dwLength) {
    uint8_t command_type = tempbuffer[1];
    uint8_t sub_command = tempbuffer[2];
    uint16_t screen_id = (tempbuffer[3] << 8) | tempbuffer[4];
    uint16_t control_id = (tempbuffer[5] << 8) | tempbuffer[6];

    // 处理画面切换指令 (EE B1 00 XX XX FF FC FF FF)
    if (command_type == 0xB1 && sub_command == 0x00) {
        g_current_screen_id = screen_id;
        LOG(LOG_DEBUG, "Screen switched to %d by command", g_current_screen_id);
        ReportDeviceStatus(NULL);
        return SUCCESS;
    }

    // 处理当前画面ID通知 (EE B1 01 XX XX FF FC FF FF) - 触摸屏主动告知当前画面
    if (command_type == 0xB1 && sub_command == 0x01 && dwLength == 9) {
        g_current_screen_id = screen_id;
        LOG(LOG_DEBUG, "Screen ID notification received, current screen=%d", g_current_screen_id);
        ReportDeviceStatus(NULL);  // 立即上报当前画面数据
        return SUCCESS;
    }

    // 处理旧的获取画面ID指令（无画面ID,长度为7）,仅记录,不回复
    if (command_type == 0xB1 && sub_command == 0x01 && dwLength == 7) {
        LOG(LOG_DEBUG, "Get screen ID query received, current screen=%d", g_current_screen_id);
        return SUCCESS;
    }

    // 原有控件指令处理...
    ControlID ctrl_id = GetControlID(screen_id, control_id);
    if (ctrl_id == CTRL_MAX_COUNT) {
        LOG(LOG_WARNING, "Unknown control: screen=%d, control=%d", screen_id, control_id);
        return ERROR;
    }
    const ControlInfo* ctrl_info = GetControlInfo(ctrl_id);
    if (!ctrl_info) {
        LOG(LOG_ERROR, "Control info not found: %d", ctrl_id);
        return ERROR;
    }
    LOG(LOG_DEBUG, "TouchScreen Command: %s, type=0x%02X", ctrl_info->name, command_type);

    // 处理按钮指令
    if (ctrl_info->type == CONTROL_TYPE_BUTTON && sub_command == 0x11) {
        // 先执行按钮功能
        ProcessControlCommand(ctrl_id, tempbuffer + 7, (dwLength >= 11) ? (uint16_t)(dwLength - 11) : 0);
        // 如果当前画面不是画面8,并且当前按钮不是画面8的按钮,则记录并跳转
        if (g_current_screen_id != 8 && ctrl_info->screen_id != 8) {
            g_previous_screen_id = g_current_screen_id;
            SendSwitchScreenCommand(8);
            LOG(LOG_DEBUG, "Button %s executed, now switching to screen 8", ctrl_info->name);
        }
        return SUCCESS;
    }

    // 其他非按钮指令（如文本输入）正常处理
    switch (command_type) {
        case 0xB1:
            switch (sub_command) {
                case 0x11:
                    ProcessControlCommand(ctrl_id, tempbuffer + 7, (dwLength >= 11) ? (uint16_t)(dwLength - 11) : 0);
                    break;
                case 0x10:
                    LOG(LOG_DEBUG, "Text update from host for %s, ignore", ctrl_info->name);
                    break;
                default:
                    LOG(LOG_WARNING, "Unknown sub command: 0x%02X for %s", sub_command, ctrl_info->name);
                    break;
            }
            break;
        default:
            LOG(LOG_WARNING, "Unknown command type: 0x%02X for %s", command_type, ctrl_info->name);
            break;
    }
    return SUCCESS;
}

int ProcessControlCommand(ControlID control_id, uint8_t *data, uint16_t data_len) {
    const ControlInfo* info = GetControlInfo(control_id);
    if (!info || data_len < 3) return ERROR;
    if (info->type == CONTROL_TYPE_BUTTON) {
        ProcessButtonCommand(control_id, data[2]);
    } else if (info->type == CONTROL_TYPE_TEXT_INPUT) {
        if (data[0] == 0x11 && data[data_len-1] == 0x00)
            ProcessTextInputCommand(control_id, data, data_len);
    }
    return SUCCESS;
}

int ProcessButtonCommand(ControlID control_id, uint8_t button_status) {
    LOG(LOG_DEBUG, "Button %s %s", GetControlName(control_id),
        button_status == BUTTON_PRESSED ? "PRESSED" : "RELEASED");

    // 处理画面8的确认按钮
    if (control_id == CTRL_CONFIRM_BTN) {
        if (g_previous_screen_id != 0 && g_previous_screen_id != 8) {
            SendSwitchScreenCommand(g_previous_screen_id);
            LOG(LOG_DEBUG, "Confirm button pressed, switching back to screen %d", g_previous_screen_id);
            g_previous_screen_id = 0;  // 清除记录,避免重复使用
        } else {
            LOG(LOG_WARNING, "Invalid previous screen ID: %d", g_previous_screen_id);
        }
        return SUCCESS;
    }

    // 其他按钮的具体功能实现（原有逻辑）
    switch (control_id) {
        case CTRL_AUTO_ADD_MEASURE_BTN: {
            AddMeasureCtrl stMeasureData;
            stMeasureData.stCommandHead.u32Command = ADD_MEASURE;
            stMeasureData.stCommandHead.u32CommandLen = sizeof(AddMeasureCtrl) + sizeof(SeriverCommandTail);
            stMeasureData.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
            memcpy(stMeasureData.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
            stMeasureData.u32WaterLevel = g_u32waterLevel;
            stMeasureData.u8SpeedCtrl = 0;
            CommandProcParam *p = malloc(sizeof(CommandProcParam));
            if (!p) break;
            memset(p, 0, sizeof(CommandProcParam));
            p->u16datalen = sizeof(AddMeasureCtrl) - sizeof(SeriverCommandHead);
            if (p->u16datalen > 0) {
                p->pData = malloc(p->u16datalen);
                if (!p->pData) { free(p); break; }
                memcpy(p->pData, (uint8_t*)&stMeasureData + sizeof(SeriverCommandHead), p->u16datalen);
            }
            p->u8ActionType = START_SIGNAL;
            /* 触摸屏“加测”与平台 ADD_MEASURE 走同一套引擎选择：
               MEASURE_ENGINE=1 时用简化状态机（使用平台下发的测流方案），
               否则仍走原来的 Add_measure_task。 */
            if (g_stTyls_config.u8MeasureEngine == 1)
            {
                LOG(LOG_INFO, "[触摸屏] 自动加测: 使用简化状态机(水位 %u cm)", g_u32waterLevel);
                create_task_thread(SimpleMeasureTask, p);
            }
            else
            {
                LOG(LOG_INFO, "[触摸屏] 自动加测: 使用原状态机(水位 %u cm)", g_u32waterLevel);
                create_task_thread(Add_measure_task, p);
            }
            break;
        }
        case CTRL_MANUAL_AUTO_RETRACT_BTN:
            create_task_thread(AutoRetract, NULL);
            break;
        case CTRL_MANUAL_AUTO_RETURN_BTN:
            create_task_thread(AutoReturn, NULL);
            break;
        case CTRL_MANUAL_RESTART_BTN:
            sync();
            reboot(RB_AUTOBOOT);
            break;
        case CTRL_EMERGENCY_STOP_BTN:
            if (g_stTyls_config.u8MeasureEngine == 1 && SimpleMeasure_IsRunning())
            {
                LOG(LOG_INFO, "[触摸屏] 紧急停止: 同步到简化状态机");
                SimpleMeasure_Stop();
            }
            create_task_thread(EmergencyStop, NULL);
            break;
        case CTRL_MANUAL_MOTOR_POWER:
            if (button_status == BUTTON_PRESSED) Motor_powerOn();
            else Motor_powerOff();
            break;
        case CTRL_MANUAL_CAR_POS_CLEAR:
            // 水平清零：记录当前水平位置（已减去起点距）作为偏移基准
            g_fCarManualZeroOffset = g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes;
            // 同时清除手动输入偏移,使显示恢复实际值
            g_fCarManualInputOffset = 0.0;
            LOG(LOG_DEBUG, "Car manual zero set: offset=%.2f cm, input offset cleared", g_fCarManualZeroOffset);
            break;
        case CTRL_MANUAL_FISH_POS_CLEAR:
            // 垂直清零：将当前铅鱼高度设为新的空高,并启用手动模式
            g_fAirHight = (float)g_i16CarReportEncoderFishHigh;
            g_manual_air_height_enable = 1;
            g_manual_air_height_base = g_fAirHight;
            LOG(LOG_DEBUG, "Fish manual zero: new air height=%.2f cm, manual mode enabled, base=%.2f", 
                g_fAirHight, g_manual_air_height_base);
            break;
        case CTRL_RADAR_MANUAL_ADD_BTN:
            create_task_thread(StartRadarTask, NULL);
            break;
        case CTRL_ROTATOR_MANUAL_START_BTN:
            create_task_thread(StartRotatorTask, NULL);
            break;
        case CTRL_ROTATOR_MANUAL_STOP_BTN:
            create_task_thread(StopRotatorTask, NULL);
            break;
        default:
            break;
    }
    return SUCCESS;
}

int ProcessTextInputCommand(ControlID control_id, uint8_t *data, uint16_t data_len) {
    int text_len = data_len - 2;
    char *text_data = malloc(text_len + 1);
    if (!text_data) return ERROR;
    text_data[text_len] = '\0';
    if (text_len > 0) memcpy(text_data, data + 1, text_len);
    
    switch (control_id) {
        // 原有水位输入等 case ...
        case CTRL_AUTO_WATER_LEVEL_INPUT:
        case CTRL_MANUAL_WATER_LEVEL_INPUT:
        case CTRL_RADAR_WATER_LEVEL_INPUT:
        case CTRL_ROTATOR_WATER_LEVEL_INPUT:
        case CTRL_ADCP_WATER_LEVEL_INPUT:
        case CTRL_SEDIMENT_WATER_LEVEL_INPUT:
            g_touchSrceenInputData.water_level = atof(text_data);
            g_u32waterLevel = (uint32_t)(g_touchSrceenInputData.water_level * 100);
            LOG(LOG_DEBUG, "Set water level: %d", g_u32waterLevel);
            break;
        
        // 新增：行车位置手动输入（设置当前显示位置）
        case CTRL_MANUAL_CAR_CURRENT_POS:
        case CTRL_RADAR_CAR_POSITION:
        case CTRL_ROTATOR_CAR_POSITION:
        case CTRL_SEDIMENT_CAR_POSITION:
        case CTRL_ADCP_CAR_POSITION:
        {
            float input_m = atof(text_data);                // 用户输入的目标位置（米）
            float target_cm = input_m * 100;                // 转换为厘米
            
            // 获取当前实际显示位置（基于编码器、起点距、手动零点偏移）
            float rawCarPos = (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes);
            float actual_display = rawCarPos - g_fCarManualZeroOffset;
            
            // 计算新的偏移量,使显示值变为用户输入值
            // 显示值 = actual_display - old_offset = target_cm  => new_offset = actual_display - target_cm
            g_fCarManualInputOffset = actual_display - target_cm;
            
            LOG(LOG_DEBUG, "Manual car position set to %.6f m, offset adjusted to %.2f cm", input_m, g_fCarManualInputOffset);
            
            // 立即刷新当前画面
            if (g_current_screen_id == 2) {
                ReportManualModeData(NULL);
            }
            break;
        }
        
        // 新增：转子参数 a 值输入
        case CTRL_ROTATOR_A_VALUE:
        {
            float a_val = atof(text_data);
            g_stRotatorConfig.fa_value = a_val;
            if (SetRotatorpara((uint8_t *)&g_stRotatorConfig, &g_stRotatorConfig, sizeof(ROTATOR_CONFIG)) == SUCCESS) {
                LOG(LOG_DEBUG, "Rotator a value updated to %.6f", a_val);
            } else {
                LOG(LOG_ERROR, "Failed to save rotator a value");
            }
            break;
        }
        
        // 新增：转子参数 b 值输入
        case CTRL_ROTATOR_B_VALUE:
        {
            float b_val = atof(text_data);
            g_stRotatorConfig.fb_value = b_val;
            if (SetRotatorpara((uint8_t *)&g_stRotatorConfig, &g_stRotatorConfig, sizeof(ROTATOR_CONFIG)) == SUCCESS) {
                LOG(LOG_DEBUG, "Rotator b value updated to %.6f", b_val);
            } else {
                LOG(LOG_ERROR, "Failed to save rotator b value");
            }
            break;
        }
        
        // 新增：转子参数 n 值输入
        case CTRL_ROTATOR_N_VALUE:
        {
            int n_val = atoi(text_data);
            if (n_val >= 0 && n_val <= 65535) {
                g_stRotatorConfig.u16n_value = (uint16_t)n_val;
                if (SetRotatorpara((uint8_t *)&g_stRotatorConfig, &g_stRotatorConfig, sizeof(ROTATOR_CONFIG)) == SUCCESS) {
                    LOG(LOG_DEBUG, "Rotator n value updated to %d", n_val);
                } else {
                    LOG(LOG_ERROR, "Failed to save rotator n value");
                }
            } else {
                LOG(LOG_WARNING, "Invalid n value: %d (must be 0-65535)", n_val);
            }
            break;
        }
        
        default:
            break;
    }
    free(text_data);
    return SUCCESS;
}

// ==================== 触摸屏上报接口 ====================
int ReportToTouchScreen(ControlID control_id, const char *data) {
    const ControlInfo* info = GetControlInfo(control_id);
    if (!info || g_touchScrenFd < 0) return ERROR;
    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    uint8_t buffer[128];
    int pos = 0;
    buffer[pos++] = 0xEE; buffer[pos++] = 0xB1; buffer[pos++] = 0x10;
    buffer[pos++] = (info->screen_id >> 8) & 0xFF; buffer[pos++] = info->screen_id & 0xFF;
    buffer[pos++] = (info->control_id >> 8) & 0xFF; buffer[pos++] = info->control_id & 0xFF;
    int data_len = strlen(data);
    memcpy(buffer + pos, data, data_len); pos += data_len;
    buffer[pos++] = 0xFF; buffer[pos++] = 0xFC; buffer[pos++] = 0xFF; buffer[pos++] = 0xFF;
    int ret = write(g_touchScrenFd, buffer, pos);
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    return (ret == pos) ? SUCCESS : ERROR;
}

int BatchReportToTouchScreen(uint16_t screen_id, const ControlID *ctrl_ids, const char **values, int count) {
    if (g_touchScrenFd < 0 || count <= 0) return ERROR;
    int max_len = 7 + count * (2 + 2 + 64) + 4;
    uint8_t *buffer = malloc(max_len);
    if (!buffer) return ERROR;
    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    int pos = 0;
    buffer[pos++] = 0xEE; buffer[pos++] = 0xB1; buffer[pos++] = 0x12;
    buffer[pos++] = (screen_id >> 8) & 0xFF; buffer[pos++] = screen_id & 0xFF;
    for (int i = 0; i < count; i++) {
        const ControlInfo *info = GetControlInfo(ctrl_ids[i]);
        if (!info || info->screen_id != screen_id) continue;
        const char *value = values[i] ? values[i] : "";
        int vlen = strlen(value);
        if (vlen > 65535) vlen = 65535;
        buffer[pos++] = (info->control_id >> 8) & 0xFF; buffer[pos++] = info->control_id & 0xFF;
        buffer[pos++] = (vlen >> 8) & 0xFF; buffer[pos++] = vlen & 0xFF;
        memcpy(buffer + pos, value, vlen); pos += vlen;
    }
    buffer[pos++] = 0xFF; buffer[pos++] = 0xFC; buffer[pos++] = 0xFF; buffer[pos++] = 0xFF;
    int ret = write(g_touchScrenFd, buffer, pos);
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    free(buffer);
    return (ret == pos) ? SUCCESS : ERROR;
}


void touchScreenInit() {
    g_touchScrenFd = g_stDevicelist.UartList[g_stDevicelist.touchScreen].i32fd;
}

// ==================== 手动界面数据上报 ====================
int ReportAutoModeData() {
    AutoModeData data;
    memset(&data, 0, sizeof(data));
    float_to_ascii((float)g_u32waterLevel / 100, 2, data.water_level, sizeof(data.water_level));
    float_to_ascii((float)g_discharge_result_GO.cross_sectional_area /10, 2, data.water_area_go, sizeof(data.water_area_go));
    float_to_ascii((float)g_discharge_result_GO.water_depth_min / 100, 2, data.min_water_depth_go, sizeof(data.min_water_depth_go));
    float_to_ascii((float)g_discharge_result_GO.water_depth_max / 100, 2, data.max_water_depth_go, sizeof(data.max_water_depth_go));
    float_to_ascii((float)g_discharge_result_GO.water_depth_average / 100, 2, data.avg_water_depth_go, sizeof(data.avg_water_depth_go));
    float_to_ascii((float)g_discharge_result_GO.total_discharge / 10, 2, data.adcp_flow_go, sizeof(data.adcp_flow_go));
    float_to_ascii((float)g_discharge_result_GO.measurement_count, 2, data.vertical_line_count_go, sizeof(data.vertical_line_count_go));
    float_to_ascii((float)g_discharge_result_GO.average_velocity, 3, data.avg_flow_rate_go, sizeof(data.avg_flow_rate_go));
    float_to_ascii((float)g_discharge_result_BACK.cross_sectional_area /10, 2, data.water_area_back, sizeof(data.water_area_back));
    float_to_ascii((float)g_discharge_result_BACK.water_depth_min / 100, 2, data.min_water_depth_back, sizeof(data.min_water_depth_back));
    float_to_ascii((float)g_discharge_result_BACK.water_depth_max / 100, 2, data.max_water_depth_back, sizeof(data.max_water_depth_back));
    float_to_ascii((float)g_discharge_result_BACK.water_depth_average / 100, 2, data.avg_water_depth_back, sizeof(data.avg_water_depth_back));
    float_to_ascii((float)g_discharge_result_BACK.measurement_count, 2, data.vertical_line_count_back, sizeof(data.vertical_line_count_back));
    float_to_ascii((float)g_discharge_result_BACK.average_velocity, 3, data.avg_flow_rate_back, sizeof(data.avg_flow_rate_back));
    float_to_ascii((float)g_discharge_result_BACK.total_discharge / 10, 2, data.adcp_flow_back, sizeof(data.adcp_flow_back));

    ControlID ctrl_list[] = {
        CTRL_AUTO_VERTICAL_LINES_GO, CTRL_AUTO_AVG_FLOW_RATE_GO, CTRL_AUTO_WATER_AREA_GO,
        CTRL_AUTO_MIN_WATER_DEPTH_GO, CTRL_AUTO_MAX_WATER_DEPTH_GO, CTRL_AUTO_AVG_WATER_DEPTH_GO,
        CTRL_AUTO_ADCP_FLOW_GO, CTRL_AUTO_VERTICAL_LINES_BACK, CTRL_AUTO_AVG_FLOW_RATE_BACK,
        CTRL_AUTO_WATER_AREA_BACK, CTRL_AUTO_MIN_WATER_DEPTH_BACK, CTRL_AUTO_MAX_WATER_DEPTH_BACK,
        CTRL_AUTO_AVG_WATER_DEPTH_BACK, CTRL_AUTO_ADCP_FLOW_BACK, CTRL_AUTO_WATER_LEVEL_INPUT,
        CTRL_AUTO_RADAR_FLOW, CTRL_AUTO_ROTATOR_FLOW, CTRL_AUTO_SEDIMENT_CONTENT
    };
    const char *values[] = {
        data.vertical_line_count_go, data.avg_flow_rate_go, data.water_area_go,
        data.min_water_depth_go, data.max_water_depth_go, data.avg_water_depth_go,
        data.adcp_flow_go, data.vertical_line_count_back, data.avg_flow_rate_back,
        data.water_area_back, data.min_water_depth_back, data.max_water_depth_back,
        data.avg_water_depth_back, data.adcp_flow_back, data.water_level,
        data.radar_flow, data.rotator_flow, data.sediment_content
    };
    return BatchReportToTouchScreen(1, ctrl_list, values, sizeof(ctrl_list)/sizeof(ctrl_list[0]));
}

void ReportManualModeData(void *arg)
{
    ManualModeData data;
    memset(&data, 0, sizeof(data));
    bDriver_state_on = (g_u8Relay_2_state == 1 && g_u8Relay_1_state ==1);
    // 水平位置（优先使用手动输入值）
    // 水平位置：实际编码器位置 - 手动零点偏移 - 手动输入偏移
    float rawCarPos = (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes);
    float carPos = rawCarPos - g_fCarManualZeroOffset - g_fCarManualInputOffset;
    
    // 铅鱼高度（原始值）
    float fishHeight = (float)g_i16CarReportEncoderFishHigh;
    
    // 入水深度（基于空高）
    // 入水深度计算：只有水面信号已触发或手动清零模式启用时,才基于空高计算；否则为0
    int inwater = 0;
    if ((g_stDIStatusFlag.u8UP_WaterSurface_flag == 1) || (g_manual_air_height_enable == 1)) {
        inwater = (int)(fishHeight - g_fAirHight);
        if (inwater < 0) inwater = 0;
    }
    
    float waterLevel = (float)g_u32waterLevel / 100;
    
    float_to_ascii(carPos / 100, (carPos / 100 < 5.0) ? 2 : 1, 
                   data.car_current_pos, sizeof(data.car_current_pos));
    float_to_ascii(fishHeight / 100, 2, data.fish_current_height, sizeof(data.fish_current_height));
    float_to_ascii((float)inwater / 100, 2, data.current_water_depth, sizeof(data.current_water_depth));
    float_to_ascii(waterLevel, 2, data.water_level, sizeof(data.water_level));
    float_to_ascii((float)g_stUpCommandGroup.stBasicState.u16HoriCarSpeed / 100, 2, 
                   data.car_speed, sizeof(data.car_speed));
    float_to_ascii((float)g_stUpCommandGroup.stBasicState.u16VeriUpSpeed / 100, 2, 
                   data.fish_speed, sizeof(data.fish_speed));
    
    ControlID ids[] = {CTRL_MANUAL_CAR_CURRENT_POS, CTRL_MANUAL_FISH_CURRENT_HEIGHT,
                       CTRL_MANUAL_CURRENT_WATER_DEPTH, CTRL_MANUAL_WATER_LEVEL_INPUT,
                       CTRL_MANUAL_CAR_SPEED, CTRL_MANUAL_FISH_SPEED};
    const char *vals[] = {data.car_current_pos, data.fish_current_height, data.current_water_depth,
                          data.water_level, data.car_speed, data.fish_speed};
    BatchReportToTouchScreen(2, ids, vals, 6);
    mSleep(10);
    SetButtonStatus(2,7,bDriver_state_on);//驱动电源状态按钮
}

void ReportRadarManualData(void)
{
    RadarManualData data;
    memset(&data, 0, sizeof(data));
    
    // 水平位置（优先使用手动输入值）
    // 水平位置：实际编码器位置 - 手动零点偏移 - 手动输入偏移
    float rawCarPos = (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes);
    float carPos = rawCarPos - g_fCarManualZeroOffset - g_fCarManualInputOffset;
    
    float fishHeight = (float)g_i16CarReportEncoderFishHigh;  // 原始高度
    float water_level = (float)g_u32waterLevel / 100;
    
    float_to_ascii(water_level, 2, data.water_level, sizeof(data.water_level));
    float_to_ascii(fishHeight / 100, 2, data.fish_height, sizeof(data.fish_height));
    float_to_ascii(carPos / 100, (carPos / 100 < 5.0) ? 2 : 1, 
                   data.car_position, sizeof(data.car_position));
    float_to_ascii(g_stRadar_Manager.fangle, 1, data.radar_angle, sizeof(data.radar_angle));
    float_to_ascii(g_stRadar_Manager.fSpeed, 2, data.vertical_flow_rate, sizeof(data.vertical_flow_rate));
    float_to_ascii(g_stRadar_Manager.fSignalIntensity, 2, data.signal_strength, sizeof(data.signal_strength));
    float_to_ascii(g_measureCtx.i32MeasureStartDistence, g_measureCtx.i32MeasureStartDistence < 5 ? 2 :1, data.start_distance, sizeof(data.signal_strength));
    ControlID ids[] = {CTRL_RADAR_WATER_LEVEL_INPUT, CTRL_RADAR_FISH_CURRENT_HEIGHT,
                       CTRL_RADAR_CAR_POSITION, CTRL_RADAR_ANGEL_DISPLAY,
                       CTRL_RADAR_VERTICAL_FLOW_RATE, CTRL_RADAR_SIGNAL_INSTENCE,CTRL_RADAR_START_DISTENCE};
    const char *vals[] = {data.water_level, data.fish_height, data.car_position,
                          data.radar_angle, data.vertical_flow_rate, data.signal_strength,data.start_distance};
    BatchReportToTouchScreen(3, ids, vals, 6);
    
    char time_str[16];
    snprintf(time_str, sizeof(time_str), "%d", g_radar_elapsed_seconds);
    ReportToTouchScreen(CTRL_RADAR_MEASURE_TIME, time_str);
}

void ReportRotatorManualData(void)
{
    RotatorManualData data;
    memset(&data, 0, sizeof(data));
    

    // 水平位置：实际编码器位置 - 手动零点偏移 - 手动输入偏移
    float rawCarPos = (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes);
    float carPos = rawCarPos - g_fCarManualZeroOffset - g_fCarManualInputOffset;
    
    float fishHeight = (float)g_i16CarReportEncoderFishHigh;  // 原始高度
    float startDistance = g_rotator_start_distance - g_fCarManualZeroOffset / 100;
    //if (startDistance < 0) startDistance = 0;
    
    float water_level = (float)g_u32waterLevel / 100;
    
    // 入水深度基于空高
    // 入水深度计算：只有水面信号已触发或手动清零模式启用时,才基于空高计算；否则为0
    int inwater = 0;
    if ((g_stDIStatusFlag.u8UP_WaterSurface_flag == 1) || (g_manual_air_height_enable == 1)) {
        inwater = (int)(fishHeight - g_fAirHight);
        if (inwater < 0) inwater = 0;
    }
    float water_depth = (float)inwater / 100;
    
    float_to_ascii(water_level, 2, data.water_level, sizeof(data.water_level));
    float_to_ascii(fishHeight / 100, 2, data.fish_height, sizeof(data.fish_height));
    snprintf(data.measure_time, sizeof(data.measure_time), "%d", g_rotator_elapsed_seconds);
    float_to_ascii(startDistance, (startDistance < 5.0) ? 2 : 1, 
                   data.start_distance, sizeof(data.start_distance));
    float_to_ascii(carPos / 100, (carPos / 100 < 5.0) ? 2 : 1, 
                   data.car_position, sizeof(data.car_position));
    float_to_ascii(water_depth, 2, data.water_depth, sizeof(data.water_depth));
    snprintf(data.signal_num, sizeof(data.signal_num), "%d", g_rotator_signal_num);
    float_to_ascii(g_rotator_vertical_flow_rate / 10, 2, 
                   data.vertical_flow_rate, sizeof(data.vertical_flow_rate));
    // 使用高精度格式化,避免精度丢失
    snprintf(data.rotartor_a, sizeof(data.rotartor_a), "%.4f", g_stRotatorConfig.fa_value);
    snprintf(data.rotartor_b, sizeof(data.rotartor_b), "%.4f", g_stRotatorConfig.fb_value);
    snprintf(data.rotartor_n, sizeof(data.rotartor_n), "%d", g_stRotatorConfig.u16n_value);
    ControlID ids[] = {CTRL_ROTATOR_WATER_LEVEL_INPUT, CTRL_ROTATOR_FISH_HEIGHT,
                       CTRL_ROTATOR_MEASURE_TIME, CTRL_ROTATOR_START_DISTENCE,
                       CTRL_ROTATOR_CAR_POSITION, CTRL_ROTATOR_WATER_DEPTH,
                       CTRL_ROTATOR_SIGNAL_NUM, CTRL_ROTATOR_VERTICAL_FLOW_RATE,
                       CTRL_ROTATOR_A_VALUE,CTRL_ROTATOR_B_VALUE,CTRL_ROTATOR_N_VALUE};
    const char *vals[] = {data.water_level, data.fish_height, data.measure_time, data.start_distance,
                          data.car_position, data.water_depth, data.signal_num, data.vertical_flow_rate,data.rotartor_a,data.rotartor_b,data.rotartor_n};
    BatchReportToTouchScreen(4, ids, vals, 11);
}

void ReportADCPManualData(void) {
    ADCPManualData data;
    memset(&data, 0, sizeof(data));
    float water_level = (float)g_u32waterLevel / 100;
    if(is_Motor_UpLimited())
    {
        g_i16CarReportEncoderFishHigh = 0;
    }
    float fish_height = (float)g_i16CarReportEncoderFishHigh / 100;
    // 水平位置：实际编码器位置 - 手动零点偏移 - 手动输入偏移
    float rawCarPos = (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes);
    float carPos = rawCarPos - g_fCarManualZeroOffset - g_fCarManualInputOffset;
    // 入水深度计算：只有水面信号已触发或手动清零模式启用时,才基于空高计算；否则为0
    int inwater = 0;
    if ((g_stDIStatusFlag.u8UP_WaterSurface_flag == 1) || (g_manual_air_height_enable == 1)) {
        inwater = (int)(fish_height - g_fAirHight);
        if (inwater < 0) inwater = 0;
    }
    float water_depth = (float)inwater / 100;
    float_to_ascii(water_level, 2, data.water_level, sizeof(data.water_level));
    float_to_ascii(fish_height, 2, data.fish_height, sizeof(data.fish_height));
    float_to_ascii(carPos, carPos < 5.0? 2 : 1, data.car_position, sizeof(data.car_position));
    float_to_ascii(water_depth, 2, data.water_depth, sizeof(data.water_depth));
    float_to_ascii(g_adcp_vertical_flow_rate, 2, data.vertical_flow_rate, sizeof(data.vertical_flow_rate));

    ControlID ids[] = {CTRL_ADCP_WATER_LEVEL_INPUT, CTRL_ADCP_FISH_HEIGHT,
                       CTRL_ADCP_CAR_POSITION, CTRL_ADCP_WATER_DEPTH,
                       CTRL_ADCP_VERTICAL_FLOW_RATE};
    const char *vals[] = {data.water_level, data.fish_height, data.car_position,
                          data.water_depth, data.vertical_flow_rate};
    BatchReportToTouchScreen(5, ids, vals, 5);
}

void ReportSedimentManualData(void) {
    SedimentManualData data;
    memset(&data, 0, sizeof(data));
    float water_level = (float)g_u32waterLevel / 100;
    if(is_Motor_UpLimited())
    {
        g_i16CarReportEncoderFishHigh = 0;
    }
    float fish_height = (float)g_i16CarReportEncoderFishHigh / 100;
    // 水平位置：实际编码器位置 - 手动零点偏移 - 手动输入偏移
    float rawCarPos = (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes);
    float carPos = rawCarPos - g_fCarManualZeroOffset - g_fCarManualInputOffset;
    uint16_t inwater = 0;
    if (g_stDIStatusFlag.u8UP_WaterSurface_flag)
        inwater = g_i16CarReportEncoderFishHigh - (int)g_fAirHight;
    float water_depth = (float)inwater / 100;
    float_to_ascii(water_level, 2, data.water_level, sizeof(data.water_level));
    float_to_ascii(fish_height, 2, data.fish_height, sizeof(data.fish_height));
    float_to_ascii(carPos, carPos < 5.0? 2 : 1, data.car_position, sizeof(data.car_position));
    float_to_ascii(water_depth, 2, data.water_depth, sizeof(data.water_depth));
    float_to_ascii(g_sediment_content, 2, data.sediment_content, sizeof(data.sediment_content));

    ControlID ids[] = {CTRL_SEDIMENT_WATER_LEVEL_INPUT, CTRL_SEDIMENT_FISH_HEIGHT,
                       CTRL_SEDIMENT_CAR_POSITION, CTRL_SEDIMENT_WATER_DEPTH,
                       CTRL_SEDIMENT_CONTENT};
    const char *vals[] = {data.water_level, data.fish_height, data.car_position,
                          data.water_depth, data.sediment_content};
    BatchReportToTouchScreen(6, ids, vals, 5);
}

// 主页（画面0）数据上报
void ReportHomeScreenData(void) {
    //LOG(LOG_DEBUG, "Reporting manual mode data");
    char rtu_voltage_str[16];
    char car_voltage_str[16];
    g_rtu_voltage = g_fRelay_RtuVoltage;
    float_to_ascii(g_fRelay_RtuVoltage, 1, rtu_voltage_str, sizeof(rtu_voltage_str));
    float_to_ascii((float)g_stReportState.u16CarVol / 10, 1, car_voltage_str, sizeof(car_voltage_str));
    //float_to_ascii((float)g_stReportState.u16FishVol / 10, 1, fish_voltage_str, sizeof(fish_voltage_str));
    // 准备批量上报的控件列表和对应的值
    ControlID ctrl_list[] = {
        CTRL_HOME_RTU_VOLTAGE,
        CTRL_HOME_CAR_VOLTAGE
    };
    const char *values[] = {
        rtu_voltage_str,
        car_voltage_str
    };
    int count = sizeof(ctrl_list) / sizeof(ctrl_list[0]);

    BatchReportToTouchScreen(0, ctrl_list, values, count);

    LOG(LOG_DEBUG, "Home screen voltage data reported: RTU=%.1fV, Car=%.1fV", g_rtu_voltage, g_car_voltage);
}

int ReportDeviceStatus(void *arg) {
    switch (g_current_screen_id) {
        case 0:
            ReportHomeScreenData();
            break;
        case 1:
            ReportAutoModeData();
            break;
        case 2:
            ReportManualModeData(NULL);
            break;
        case 3:
            ReportRadarManualData();
            break;
        case 4:
            ReportRotatorManualData();
            break;
        case 5:
            ReportADCPManualData();
            break;
        case 6:
            ReportSedimentManualData();
            break;
        default:
            LOG(LOG_DEBUG, "Screen %d has no report handler", g_current_screen_id);
            break;
    }
    return SUCCESS;
}

// ==================== 转子计时器 ====================
static void* rotator_timer_thread(void *arg) {
    while (g_rotator_timer_running) {
        sleep(1);
        if (g_rotator_timer_running) {
            g_rotator_elapsed_seconds++;
            // 实时刷新转子界面数据（仅当当前画面为转子画面时）
            if (g_current_screen_id == 4) {
                ReportRotatorManualData();
            }
        }
    }
    return NULL;
}

static void start_rotator_timer(void) {
    // 如果已有计时线程在运行,先停止并等待
    if (g_rotator_timer_running) {
        g_rotator_timer_running = 0;
        pthread_join(g_rotator_timer_thread, NULL);
    }
    // 重置计时变量
    g_rotator_elapsed_seconds = 0;
    g_rotator_timer_running = 1;
    if (pthread_create(&g_rotator_timer_thread, NULL, rotator_timer_thread, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to create rotator timer thread");
        g_rotator_timer_running = 0;
    }
}

static void stop_rotator_timer(void) {
    if (!g_rotator_timer_running) return;
    g_rotator_timer_running = 0;
    pthread_join(g_rotator_timer_thread, NULL);
}

// ==================== 转子测量任务 ====================
void StartRotatorTask(void *arg) {
    // 如果已有正在进行的测量,先停止并清理
    if (g_rotator_measuring) {
        LOG(LOG_WARNING, "Rotator measurement already in progress, stopping previous one");
        // 停止计时线程
        if (g_rotator_timer_running) {
            g_rotator_timer_running = 0;
            pthread_join(g_rotator_timer_thread, NULL);
        }
        // 重置测量状态
        g_rotator_measuring = 0;
        // 可选：通知底层停止转子测量（如果需要）
        SetRotatorMeasureState(ROTATOR_MEASURE_IDLE);
    }
    
    // 重置所有测量相关变量
    g_rotator_measuring = 1;
    g_rotator_elapsed_seconds = 0;
    g_rotator_signal_num = 0;
    g_rotator_vertical_flow_rate = 0.0;
    g_rotator_start_distance = (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes) / 100;
    
    // 启动计时器（内部会重置线程并清零）
    start_rotator_timer();
    
    // 立即刷新转子界面,显示历时为0
    if (g_current_screen_id == 4) {
        ReportRotatorManualData();
    }
    
    // 启动底层转子测量
    SetRotatorMeasureState(ROTATOR_MEASURE_WAIT_START);
    GetTraditional_Rotator_value();
    
    LOG(LOG_INFO, "Manual rotator started, start_distance=%.2f, timer reset", g_rotator_start_distance);
}

void StopRotatorTask(void *arg) {
    if (!g_rotator_measuring) {
        LOG(LOG_WARNING, "No active rotator measurement");
        return;
    }
    // 停止计时线程（不再增加历时）
    stop_rotator_timer();
    
    // 立即刷新转子界面,显示当前历时（即最终历时）
    if (g_current_screen_id == 4) {
        ReportRotatorManualData();
    }
    
    // 通知底层停止测量,等待最终数据
    SetRotatorMeasureState(ROTATOR_MEASURE_WAIT_STOP);
    GetTraditional_Rotator_value();
    LOG(LOG_INFO, "Manual rotator stopped, waiting for end data, duration=%d s", g_rotator_elapsed_seconds);
}

void OnRotatorMeasureComplete(void) {
    uint16_t start_count, end_count;
    struct timeval start_tv, end_tv;
    GetRotatorMeasureStart(&start_count, &start_tv);
    GetRotatorMeasureEnd(&end_count, &end_tv);
    int32_t signal_diff = (int32_t)end_count - (int32_t)start_count;
    if (signal_diff < 0) signal_diff += 65536;
    g_rotator_signal_num = signal_diff;
    double duration = (end_tv.tv_sec - start_tv.tv_sec) + (end_tv.tv_usec - start_tv.tv_usec) / 1000000.0;
    if (duration < 0) duration = 0;
    if (duration > 0) 
    {
        uint16_t speed_raw = GenarateRotatorSpeed(signal_diff, g_stRotatorConfig.fa_value,
            g_stRotatorConfig.fb_value, g_stRotatorConfig.u16n_value, (uint16_t)duration);
        g_rotator_vertical_flow_rate = (float)speed_raw / 100;  // cm/s -> m/s
    } 
    else 
    {
        g_rotator_vertical_flow_rate = 0;
    }
    LOG(LOG_INFO, "Rotator complete: signals=%d, duration=%.2f s, speed=%.2f m/s",g_rotator_signal_num, duration, g_rotator_vertical_flow_rate);
    g_rotator_measuring = 0;
    
    float car_pos = (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes) ;
    float depth = (float)(g_i16CarReportEncoderFishHigh - g_fAirHight) / 10;
    // if(g_measureCtx.u8AutoMeasureFlag == 1)
    // {
    //     car_pos = g_measureCtx.i32MeasureStartDistence;
    //     depth = g_measureCtx.u8MeasureDepth;
    // }
    ReportManuRotatorBody rotator_body;
    rotator_body.u32StartDistance = (uint32_t)car_pos;
    rotator_body.u16Speed = (uint16_t)(g_rotator_vertical_flow_rate); 
    rotator_body.u8Duration = (uint8_t)duration;
    rotator_body.u16SignalNum = g_rotator_signal_num;
    rotator_body.u8Deepth = (uint8_t)depth;
    
    report_manu_Rotator_value(SD_DRIVE_ID, SD_RTU_ID, rotator_body);
    // 测量完成,刷新转子界面显示最终历时和流速
    if (g_current_screen_id == 4) 
    {
        ReportRotatorManualData();
    }
    ClearRotatorMeasureData();
}

// ==================== 其他任务 ====================
void StartRadarTask(void *arg) {
    // 如果已有正在进行的测量,先停止并清理
    if (g_radar_measuring) {
        LOG(LOG_WARNING, "Radar measurement already in progress, stopping previous one");
        if (g_radar_timer_running) 
        {
            g_radar_timer_running = 0;
            pthread_join(g_radar_timer_thread, NULL);
        }
        g_radar_measuring = 0;
        g_radar_elapsed_seconds = 0;
    }
    
    // 开始新的测量
    g_radar_measuring = 1;
    start_radar_timer();   // 内部会重置计时变量并启动线程
    
    // 清空雷达数据缓存
    memset(&g_stRadar_Manager, 0, sizeof(g_stRadar_Manager));
    // 清空测流历时显示
    ReportToTouchScreen(CTRL_RADAR_MEASURE_TIME, "0");
    
    // 启动雷达传感器
    Start_stop_Sensor_Signal stSignal;
    stSignal.u32Element = NCS;
    stSignal.u8Start_stop_signal = START_SIGNAL;
    SendSensorStartStopSignal(SD_DRIVE_ID, SD_CAR_ID, stSignal);
    
    // create_measurement_records_from_element_mask(
    //     g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes, 0, NCS,
    //     g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes,
    //     g_u32waterLevel, &g_measureCtx.measure_time);
}

void AutoRetract(void *arg) { Fish_up(); }
void AutoReturn(void *arg) { Fish_up(); sleep(3); Car_Goback_Home(); }

void EmergencyStop(void *arg) {
    Detla_motor_Stop(MOTOR_CAR, SPEED_1);
    sleep(DEFAULT_SPEED_UP_TIME / 1000);
    Detla_motor_Stop(MOTOR_CAR, SPEED_1);
    Relay_MotorBreak(RELAY_COM0_ADDR);
    usleep(2000);
    Detla_motor_Stop(MOTOR_FISH, SPEED_1);
    sleep(DEFAULT_SPEED_UP_TIME / 1000);
    Detla_motor_Stop(MOTOR_FISH, SPEED_1);
    Relay_MotorBreak(RELAY_COM1_ADDR);
}

void Motor_powerOn(void) {
    Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power, RELAY_COM0_ADDR);
    usleep(50000);
    Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power, RELAY_COM1_ADDR);
}
void Motor_powerOff(void) {
    Relay_MotorDrivePowerOFF(g_stDeviceAddr.u8Relay_2_port_power, RELAY_COM0_ADDR);
    usleep(50000);
    Relay_MotorDrivePowerOFF(g_stDeviceAddr.u8Relay_2_port_power, RELAY_COM1_ADDR);
}

int dacai_init(void) {
    g_previous_screen_id = 0;
    g_current_screen_id = 1;  // 默认画面1,等待触摸屏通知更新
    SendReadScreenIDCommand();
    return SUCCESS;
}





// 停止雷达计时并上报最终历时（供 Radar_Speed.c 调用）
void StopRadarTimerAndReport(void) {
    if (g_radar_measuring) {
        // 停止计时线程
        if (g_radar_timer_running) {
            g_radar_timer_running = 0;
            pthread_join(g_radar_timer_thread, NULL);
        }
        g_radar_measuring = 0;
        // 最后刷新一次雷达界面,显示最终历时
        ReportRadarManualData();
        LOG(LOG_INFO, "Radar measurement completed, duration=%d s", g_radar_elapsed_seconds);
    }
}
//EE B1 10 00 02 00 07 00 FF FC FF FF 
int SetButtonStatus(uint8_t ScreenID,uint8_t ButtonID,uint8_t state)
{
    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    uint8_t pos = 0;
    uint8_t buf[12];
    buf[pos ++] = 0xEE;
    buf[pos ++] = 0xB1;
    buf[pos ++] = 0x10;
    buf[pos ++] = 0x00;
    buf[pos ++] = ScreenID;
    buf[pos ++] = 0x00;
    buf[pos ++] = ButtonID;
    buf[pos ++] = state;
    buf[pos ++] = 0xFF;
    buf[pos ++] = 0xFF;
    buf[pos ++] = 0xFC;
    buf[pos ++] = 0xFF;
    IGNORE_RESULT(write(g_touchScrenFd, buf, pos));
    //LOG(LOG_DEBUG,"SET TOUCH SCREEN STATE %s",state == 0 ? "OFF" : "ON");
    //LOG_ARRAY(LOG_DEBUG, buf, pos, "%02x");
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.touchScreen].logic_mutex);
    return SUCCESS;

}