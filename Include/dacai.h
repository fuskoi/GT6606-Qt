#ifndef DACAI_H
#define DACAI_H

#include "Common.h"
#include "MeasureStateMachine.h"
#include "MeasurementDataStore.h"

#pragma pack(push, 1)

// 控件类型枚举
typedef enum {

    // 自动模式控件 (画面1)
    CTRL_AUTO_VERTICAL_LINES_GO = 0,
    CTRL_AUTO_MIN_WATER_DEPTH_GO,
    CTRL_AUTO_AVG_FLOW_RATE_GO,
    CTRL_AUTO_WATER_AREA_GO,
    CTRL_AUTO_MAX_WATER_DEPTH_GO,
    CTRL_AUTO_AVG_WATER_DEPTH_GO,
    CTRL_AUTO_ADCP_FLOW_GO,
    CTRL_AUTO_VERTICAL_LINES_BACK,
    CTRL_AUTO_MIN_WATER_DEPTH_BACK,
    CTRL_AUTO_AVG_FLOW_RATE_BACK,
    CTRL_AUTO_WATER_AREA_BACK,
    CTRL_AUTO_MAX_WATER_DEPTH_BACK,
    CTRL_AUTO_AVG_WATER_DEPTH_BACK,
    CTRL_AUTO_ADCP_FLOW_BACK,
    CTRL_AUTO_RADAR_FLOW,
    CTRL_AUTO_ROTATOR_FLOW,
    CTRL_AUTO_WATER_LEVEL_INPUT,
    CTRL_AUTO_SEDIMENT_CONTENT,
    CTRL_AUTO_SINGLE_RADAR_BTN,
    CTRL_AUTO_SINGLE_ROTATOR_BTN,
    CTRL_AUTO_SINGLE_ADCP_BTN,
    CTRL_AUTO_ADD_MEASURE_BTN,

    // 手动模式控件 (画面2)
    CTRL_MANUAL_WATER_LEVEL_INPUT,
    CTRL_MANUAL_CAR_CURRENT_POS,
    CTRL_MANUAL_FISH_CURRENT_HEIGHT,
    CTRL_MANUAL_CURRENT_WATER_DEPTH,
    CTRL_MANUAL_CAR_SPEED,
    CTRL_MANUAL_FISH_SPEED,
    CTRL_MANUAL_AUTO_RETRACT_BTN,
    CTRL_MANUAL_AUTO_RETURN_BTN,
    CTRL_MANUAL_CAR_POS_CLEAR,
    CTRL_MANUAL_FISH_POS_CLEAR,
    CTRL_MANUAL_RESTART_BTN,
    CTRL_MANUAL_MOTOR_POWER,

    // 手动雷达控件 (画面3)
    CTRL_RADAR_CAR_POSITION,
    CTRL_RADAR_FISH_CURRENT_HEIGHT,
    CTRL_RADAR_WATER_LEVEL_INPUT,
    CTRL_RADAR_ANGEL_DISPLAY,
    CTRL_RADAR_VERTICAL_FLOW_RATE,
    CTRL_RADAR_SIGNAL_INSTENCE,
    CTRL_RADAR_MEASURE_TIME,   // 新增：雷达测流历时 (控件ID 24)
    CTRL_RADAR_START_DISTENCE,
    CTRL_RADAR_MANUAL_ADD_BTN,

    // 手动转子控件 (画面4)
    CTRL_ROTATOR_WATER_LEVEL_INPUT,
    CTRL_ROTATOR_FISH_HEIGHT,
    CTRL_ROTATOR_MEASURE_TIME,
    CTRL_ROTATOR_START_DISTENCE,
    CTRL_ROTATOR_CAR_POSITION,
    CTRL_ROTATOR_WATER_DEPTH,
    CTRL_ROTATOR_SIGNAL_NUM,
    CTRL_ROTATOR_VERTICAL_FLOW_RATE,
    // 新增转子参数输入控件
    CTRL_ROTATOR_A_VALUE,          // 控件ID 27
    CTRL_ROTATOR_B_VALUE,          // 控件ID 29
    CTRL_ROTATOR_N_VALUE,          // 控件ID 32
    CTRL_ROTATOR_MANUAL_START_BTN,
    CTRL_ROTATOR_MANUAL_STOP_BTN,

    // 手动ADCP控件 (画面5)
    CTRL_ADCP_FISH_HEIGHT,
    CTRL_ADCP_CAR_POSITION,
    CTRL_ADCP_WATER_DEPTH,
    CTRL_ADCP_WATER_LEVEL_INPUT,
    CTRL_ADCP_VERTICAL_FLOW_RATE,
    CTRL_ADCP_MANUAL_START_BTN,
    CTRL_ADCP_MANUAL_STOP_BTN,

    // 手动泥沙控件 (画面6)
    CTRL_SEDIMENT_FISH_HEIGHT,
    CTRL_SEDIMENT_CAR_POSITION,
    CTRL_SEDIMENT_WATER_DEPTH,
    CTRL_SEDIMENT_WATER_LEVEL_INPUT,
    CTRL_SEDIMENT_CONTENT,
    CTRL_SEDIMENT_MANUAL_START_BTN,
    CTRL_SEDIMENT_MANUAL_STOP_BTN,

    // 紧急停止控件 (画面7)
    CTRL_EMERGENCY_STOP_BTN,

    // 画面8：确认对话框
    CTRL_CONFIRM_BTN,                  // 画面8 确认按钮 (控件ID 7)

    // 升降泥沙模式控件
    CTRL_SEDIMENT_DEPTH_DISPLAY,
    CTRL_SEDIMENT_VALUE_DISPLAY,
    CTRL_SEDIMENT_DEPTH_INPUT,
    CTRL_SEDIMENT_START_BTN,

    // 启动模式1
    CTRL_MODE1_DEPTH1_INPUT,
    CTRL_MODE1_DEPTH2_INPUT,
    CTRL_MODE1_DEPTH3_INPUT,
    CTRL_MODE1_DEPTH4_INPUT,
    CTRL_MODE1_DEPTH1_VALUE,
    CTRL_MODE1_DEPTH2_VALUE,
    CTRL_MODE1_DEPTH3_VALUE,
    CTRL_MODE1_DEPTH4_VALUE,
    CTRL_MODE1_AVG_SEDIMENT,
    CTRL_MODE1_START_BTN,

    // 启动模式2
    CTRL_MODE2_DEPTHA_INPUT,
    CTRL_MODE2_DEPTHB_INPUT,
    CTRL_MODE2_START_BTN,
    CTRL_MODE2_AVG_SEDIMENT,

    // 手动升降模式
    CTRL_MANUAL_DEPTH_DISPLAY,
    CTRL_MANUAL_UP_BTN_SEDIMENT,
    CTRL_MANUAL_DOWN_BTN_SEDIMENT,
    CTRL_MANUAL_STOP_BTN_SEDIMENT,

    // 主页图标
    CTRL_HOME_SEDIMENT_STATUS,
    CTRL_HOME_MOTOR_STATUS,
    CTRL_HOME_BRAKE_STATUS,
    CTRL_HOME_DEPTH_SENSOR_STATUS,


    // 新增电压显示
    CTRL_HOME_RTU_VOLTAGE,           // RTU电压 (控件6)
    CTRL_HOME_CAR_VOLTAGE,           // 行车电压 (控件8)

    CTRL_MAX_COUNT
} ControlID;

typedef enum {
    CONTROL_TYPE_TEXT = 0,
    CONTROL_TYPE_TEXT_INPUT,
    CONTROL_TYPE_BUTTON,
    CONTROL_TYPE_ICON
} ControlType;

typedef enum {
    BUTTON_RELEASE = 0x00,
    BUTTON_PRESSED = 0x01
} Button_status_enum;

typedef struct {
    ControlID id;
    uint16_t screen_id;
    uint16_t control_id;
    ControlType type;
    const char *name;
} ControlInfo;

// 自动模式数据结构
typedef struct {
    char vertical_line_count_go[16];
    char avg_flow_rate_go[16];
    char water_area_go[16];
    char min_water_depth_go[16];
    char max_water_depth_go[16];
    char avg_water_depth_go[16];
    char adcp_flow_go[16];
    char vertical_line_count_back[16];
    char avg_flow_rate_back[16];
    char water_area_back[16];
    char min_water_depth_back[16];
    char max_water_depth_back[16];
    char avg_water_depth_back[16];
    char adcp_flow_back[16];
    char radar_flow[16];
    char rotator_flow[16];
    char water_level[16];
    char sediment_content[16];
} AutoModeData;

// 手动模式数据结构
typedef struct {
    char water_level[16];
    char car_current_pos[16];
    char fish_current_height[16];
    char current_water_depth[16];
    char car_speed[16];
    char fish_speed[16];
} ManualModeData;

// 雷达手动模式数据结构
typedef struct {
    char water_level[16];
    char fish_height[16];
    char car_position[16];
    char radar_angle[16];
    char vertical_flow_rate[16];
    char signal_strength[16];
    char measure_time[16];   // 新增：测流历时
    char start_distance[16];// 新增：起点距
} RadarManualData;

// 转子手动模式数据结构
typedef struct {
    char water_level[16];
    char fish_height[16];
    char measure_time[16];
    char start_distance[16];
    char car_position[16];
    char water_depth[16];
    char signal_num[16];
    char vertical_flow_rate[16];
    char rotartor_a[16];
    char rotartor_b[16];
    char rotartor_n[16];
    
} RotatorManualData;

// ADCP手动模式数据结构
typedef struct {
    char water_level[16];
    char fish_height[16];
    char car_position[16];
    char water_depth[16];
    char vertical_flow_rate[16];
} ADCPManualData;

// 泥沙手动模式数据结构
typedef struct {
    char water_level[16];
    char fish_height[16];
    char car_position[16];
    char water_depth[16];
    char sediment_content[16];
} SedimentManualData;

typedef struct _TouchSrceenInputData {
    float water_level;
    float car_target_pos;
    float fish_target_height;
    float target_water_depth;
} TouchSrceenInputData;

extern TouchSrceenInputData g_touchSrceenInputData;
extern FinalResutlBddy g_FinalResult[AUTO_MEASUREMENT_TYPE_COUNT];
extern int g_radar_measuring;

extern float g_rtu_voltage;   // RTU电压 (V)
extern float g_car_voltage;   // 行车电压 (V)
extern float g_fCarManualInputOffset;   // 手动水平位置偏移（厘米）
extern int g_manual_air_height_enable;   // 1: 使用手动空高,禁止自动更新；0: 允许自动水面检测更新
extern float g_manual_air_height_base;
extern float g_rotator_vertical_flow_rate;
extern int g_rotator_signal_num;
extern float g_adcp_vertical_flow_rate;
extern float g_sediment_content;
// 函数声明
ControlID GetControlID(uint16_t screen_id, uint16_t control_id);
int GetScreenControls(uint16_t screen_id, ControlID *controls, int max_count);
int TouchScreenCommandProc(KFIFO_ID pData);
int TouchScreenDataProc(uint8_t *tempbuffer, uint16_t dwLength);
int ProcessControlCommand(ControlID control_id, uint8_t *data, uint16_t data_len);
int ProcessButtonCommand(ControlID control_id, uint8_t button_status);
int ProcessTextInputCommand(ControlID control_id, uint8_t *data, uint16_t data_len);
int ReportToTouchScreen(ControlID control_id, const char *data);
void touchScreenInit();
int ReportAutoModeData();
int ReportDeviceStatus(void *arg);
void ReportManualModeData(void *arg);
void ReportRadarManualData(void);
void ReportRotatorManualData(void);
void ReportADCPManualData(void);
void ReportSedimentManualData(void);
void AutoRetract(void *arg);
void AutoReturn(void *arg);
void EmergencyStop(void *arg);
int dacai_init();
void StartRadarTask(void *arg);
void StartRotatorTask(void *arg);
void StopRotatorTask(void *arg);
void OnRotatorMeasureComplete(void);
void Motor_powerOn(void);
void Motor_powerOff(void);
int BatchReportToTouchScreen(uint16_t screen_id, const ControlID *ctrl_ids, const char **values, int count);
void create_task_thread(void (*func)(void *), void *arg);
int SendSwitchScreenCommand(uint16_t screen_id);  // 发送切换画面指令
int SendReadScreenIDCommand(void);
void StopRadarTimerAndReport(void);
int SetButtonStatus(uint8_t ScreenID, uint8_t ButtonID, uint8_t state);
void ReportHomeScreenData(void);
#pragma pack(pop)

#endif