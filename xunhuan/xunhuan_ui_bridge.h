#ifndef XUNHUAN_UI_BRIDGE_H
#define XUNHUAN_UI_BRIDGE_H

#ifdef __cplusplus
extern "C" {
#endif

/* RTU 主机屏：显示大彩全部主画面数据；按钮经协议转发到 DRIVE */

#ifndef XUNHUAN_UI_SECTION_MAX
#define XUNHUAN_UI_SECTION_MAX 128
#endif

typedef struct XunhuanUiScreenSnapshot {
    char station_id[32];
    float water_level_m;

    /* 自动测流（往/返）——有则显示，无则为 0 */
    float vertical_lines_go;
    float avg_flow_go;
    float area_go;
    float min_depth_go_m;
    float max_depth_go_m;
    float avg_depth_go_m;
    float adcp_flow_go;
    float vertical_lines_back;
    float avg_flow_back;
    float area_back;
    float min_depth_back_m;
    float max_depth_back_m;
    float avg_depth_back_m;
    float adcp_flow_back;

    /* 基本状态（来自 DRIVE 上报，传感器页共用） */
    float car_pos_m;
    float fish_height_m;
    float inwater_m;
    float car_speed_mps;
    float fish_speed_mps;
    float rtu_voltage;
    float car_voltage;
    float fish_voltage;
    int measure_state;
    int soc;
    int drive_tcp_ok;
    int drive_sim;           /* 1=无真实 DRIVE，本地模拟中 */
    int center_tcp_ok;
    int sichuan_enabled;

    /* 传感器专有量（大彩各手动页同源） */
    float radar_speed_mps;       /* 雷达垂线流速 */
    float radar_angle_deg;       /* 雷达角度 */
    float radar_signal;          /* 雷达信号强度 */
    float radar_flow;            /* 雷达最终流量 */
    float rotator_speed_mps;     /* 转子垂线流速 */
    int rotator_signal_num;      /* 转子信号数 */
    float rotator_flow;          /* 转子最终流量 */
    float adcp_vert_speed_mps;   /* ADCP 垂线流速 */
    float sediment_content;      /* 泥沙含量 */

    /* 断面（起点距/河底高程，单位 m；由本地断面参数填充） */
    int section_seri;
    int section_num;
    float section_dist_m[XUNHUAN_UI_SECTION_MAX];
    float section_bed_m[XUNHUAN_UI_SECTION_MAX];
} XunhuanUiScreenSnapshot;

void XunhuanUi_GetSnapshot(XunhuanUiScreenSnapshot *out);
void XunhuanUi_SetWaterLevelMeters(float meters);

/* 与大彩按键对应：RTU 组包后转发 DRIVE */
void XunhuanUi_CmdAddMeasure(void);
void XunhuanUi_CmdEmergencyStop(void);
void XunhuanUi_CmdAutoRetract(void);   /* UP_FISH 收起 */
void XunhuanUi_CmdAutoReturn(void);    /* VERI_CTRI_BACK_NOW 回仓 */
/* 手动点动：相对当前位置下发绝对目标（cm），有符号 */
void XunhuanUi_CmdJogCarCm(int delta_cm);
void XunhuanUi_CmdJogFishCm(int delta_cm);
void XunhuanUi_Reboot(void);

#ifdef __cplusplus
}
#endif

#endif /* XUNHUAN_UI_BRIDGE_H */
