#include "xunhuan_ui_bridge.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/reboot.h>

#include "Common.h"
#include "WebSeriver.h"
#include "MeasurementDataStore.h"
#include "Radar_Speed.h"
#include "Relay.h"
#include "dacai.h"
#include "tcp_interface.h"
#include "send_queue.h"
#include "log.h"

extern uint32_t g_u32CommansSeri;

/* 无真实 DRIVE 时本地模拟；默认关闭，单机调试可改为 1 */
#ifndef XUNHUAN_UI_SIM_DRIVE
#define XUNHUAN_UI_SIM_DRIVE 0
#endif

typedef struct {
    int inited;
    int32_t car_cm;
    int32_t fish_cm;
    uint16_t inwater_cm;
    uint8_t measure_state;
    float car_speed;
    float fish_speed;
    float car_vol;
    float fish_vol;
    int soc;
    /* 往/返测流结果 */
    float lines_go, avg_go, area_go, dmin_go, dmax_go, davg_go, adcp_go;
    float lines_bk, avg_bk, area_bk, dmin_bk, dmax_bk, davg_bk, adcp_bk;
    float radar_spd, radar_ang, radar_sig, radar_flow;
    float rot_spd, rot_flow;
    int rot_sig;
    float adcp_spd;
    float sediment;
} DriveSimState;

static DriveSimState s_sim;

static void sim_init_if_needed(void)
{
    if (s_sim.inited)
        return;
    s_sim.inited = 1;
    s_sim.car_cm = 750;          /* 7.50 m */
    s_sim.fish_cm = 90;          /* 0.90 m */
    s_sim.inwater_cm = 55;       /* 0.55 m */
    s_sim.measure_state = 0;
    s_sim.car_speed = 0.15f;
    s_sim.fish_speed = 0.08f;
    s_sim.car_vol = 24.6f;
    s_sim.fish_vol = 12.4f;
    s_sim.soc = 86;
    s_sim.lines_go = 7;
    s_sim.avg_go = 0.842f;
    s_sim.area_go = 18.6f;
    s_sim.dmin_go = 0.85f;
    s_sim.dmax_go = 1.35f;
    s_sim.davg_go = 1.12f;
    s_sim.adcp_go = 15.7f;
    s_sim.lines_bk = 7;
    s_sim.avg_bk = 0.801f;
    s_sim.area_bk = 18.4f;
    s_sim.dmin_bk = 0.82f;
    s_sim.dmax_bk = 1.30f;
    s_sim.davg_bk = 1.08f;
    s_sim.adcp_bk = 14.9f;
    s_sim.radar_spd = 0.76f;
    s_sim.radar_ang = 12.5f;
    s_sim.radar_sig = 68.0f;
    s_sim.radar_flow = 14.2f;
    s_sim.rot_spd = 0.71f;
    s_sim.rot_sig = 42;
    s_sim.rot_flow = 13.5f;
    s_sim.adcp_spd = 0.79f;
    s_sim.sediment = 0.12f;
}

static int sim_active(void)
{
#if XUNHUAN_UI_SIM_DRIVE
    return get_rtu_client_fd() <= 0;
#else
    return 0;
#endif
}

static void sim_apply_snapshot(XunhuanUiScreenSnapshot *out)
{
    static const float kDist[] = {0.f, 2.5f, 5.f, 7.5f, 10.f, 12.5f, 15.5f};
    static const float kBed[]  = {2.5f, 0.f, 0.f, 0.f, 0.f, 0.f, 2.5f};
    int i;

    sim_init_if_needed();

    out->drive_tcp_ok = 1;
    out->drive_sim = 1;

    if (out->water_level_m < 0.05f)
        out->water_level_m = 1.20f;

    out->car_pos_m = s_sim.car_cm / 100.0f;
    out->fish_height_m = s_sim.fish_cm / 100.0f;
    out->inwater_m = s_sim.inwater_cm / 100.0f;
    out->car_speed_mps = s_sim.car_speed;
    out->fish_speed_mps = s_sim.fish_speed;
    out->car_voltage = s_sim.car_vol;
    out->fish_voltage = s_sim.fish_vol;
    out->measure_state = (int)s_sim.measure_state;
    out->soc = s_sim.soc;

    out->vertical_lines_go = s_sim.lines_go;
    out->avg_flow_go = s_sim.avg_go;
    out->area_go = s_sim.area_go;
    out->min_depth_go_m = s_sim.dmin_go;
    out->max_depth_go_m = s_sim.dmax_go;
    out->avg_depth_go_m = s_sim.davg_go;
    out->adcp_flow_go = s_sim.adcp_go;

    out->vertical_lines_back = s_sim.lines_bk;
    out->avg_flow_back = s_sim.avg_bk;
    out->area_back = s_sim.area_bk;
    out->min_depth_back_m = s_sim.dmin_bk;
    out->max_depth_back_m = s_sim.dmax_bk;
    out->avg_depth_back_m = s_sim.davg_bk;
    out->adcp_flow_back = s_sim.adcp_bk;

    out->radar_speed_mps = s_sim.radar_spd;
    out->radar_angle_deg = s_sim.radar_ang;
    out->radar_signal = s_sim.radar_sig;
    out->radar_flow = s_sim.radar_flow;
    out->rotator_speed_mps = s_sim.rot_spd;
    out->rotator_signal_num = s_sim.rot_sig;
    out->rotator_flow = s_sim.rot_flow;
    out->adcp_vert_speed_mps = s_sim.adcp_spd;
    out->sediment_content = s_sim.sediment;

    if (out->section_num < 2) {
        out->section_seri = 1;
        out->section_num = 7;
        for (i = 0; i < 7; ++i) {
            out->section_dist_m[i] = kDist[i];
            out->section_bed_m[i] = kBed[i];
        }
    }

    /* 入水深度随水位/铅鱼粗略联动 */
    {
        float bed0 = 0.f;
        float water = out->water_level_m;
        float fish = out->fish_height_m;
        float inw = water - fish;
        if (inw < 0.f)
            inw = 0.f;
        if (inw > water - bed0)
            inw = water - bed0;
        s_sim.inwater_cm = (uint16_t)(inw * 100.0f + 0.5f);
        out->inwater_m = s_sim.inwater_cm / 100.0f;
    }
}

static void fill_head(SeriverCommandHead *h, uint32_t cmd, uint32_t total_len)
{
    h->u32CommandSeri = g_u32CommansSeri++;
    h->u32CommandLen = total_len;
    h->u32Command = cmd;
    memcpy(h->au8StationID, g_aStationID, sizeof(g_aStationID));
}

static int send_to_drive(void *pkt, uint32_t total_len)
{
    if (get_rtu_client_fd() <= 0) {
        LOG(LOG_WARNING, "[Qt-RTU] DRIVE 未连接,无法下发");
        return -1;
    }
    /* 与现有代码一致：发送长度 = 命令总长 - 尾 4 字节 */
    int ret = SendDataToDes((uint8_t *)pkt, (uint16_t)(total_len - 4), SD_RTU_ID, SD_DRIVE_ID);
    if (ret != 0)
        LOG(LOG_ERROR, "[Qt-RTU] SendDataToDes failed ret=%d", ret);
    return ret;
}

void XunhuanUi_GetSnapshot(XunhuanUiScreenSnapshot *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));

    /* 顶栏站码用本站 StationID（ASCII），不用四川 SICHUAN_STATION */
    {
        char sid[32];
        int i, n = 0;
        memset(sid, 0, sizeof(sid));
        for (i = 0; i < (int)sizeof(g_aStationID) && n < (int)sizeof(sid) - 1; ++i) {
            unsigned char c = g_aStationID[i];
            if (c == 0)
                break;
            if (c >= 32 && c < 127)
                sid[n++] = (char)c;
        }
        if (n > 0) {
            snprintf(out->station_id, sizeof(out->station_id), "%s", sid);
        } else {
            snprintf(out->station_id, sizeof(out->station_id),
                     "%02X%02X%02X%02X",
                     g_aStationID[0], g_aStationID[1], g_aStationID[2], g_aStationID[3]);
        }
    }

    out->water_level_m = (float)g_u32waterLevel / 100.0f;
    if (g_stUpCommandGroup.stBasicState.u32CurWaterLevel > 0)
        out->water_level_m = (float)g_stUpCommandGroup.stBasicState.u32CurWaterLevel / 100.0f;

    out->vertical_lines_go = (float)g_discharge_result_GO.measurement_count;
    out->avg_flow_go = (float)g_discharge_result_GO.average_velocity;
    out->area_go = (float)g_discharge_result_GO.cross_sectional_area / 10.0f;
    out->min_depth_go_m = (float)g_discharge_result_GO.water_depth_min / 100.0f;
    out->max_depth_go_m = (float)g_discharge_result_GO.water_depth_max / 100.0f;
    out->avg_depth_go_m = (float)g_discharge_result_GO.water_depth_average / 100.0f;
    out->adcp_flow_go = (float)g_discharge_result_GO.total_discharge / 10.0f;

    out->vertical_lines_back = (float)g_discharge_result_BACK.measurement_count;
    out->avg_flow_back = (float)g_discharge_result_BACK.average_velocity;
    out->area_back = (float)g_discharge_result_BACK.cross_sectional_area / 10.0f;
    out->min_depth_back_m = (float)g_discharge_result_BACK.water_depth_min / 100.0f;
    out->max_depth_back_m = (float)g_discharge_result_BACK.water_depth_max / 100.0f;
    out->avg_depth_back_m = (float)g_discharge_result_BACK.water_depth_average / 100.0f;
    out->adcp_flow_back = (float)g_discharge_result_BACK.total_discharge / 10.0f;

    out->car_pos_m = (float)g_stUpCommandGroup.stBasicState.i32CarHoriDist / 100.0f;
    out->fish_height_m = (float)g_stUpCommandGroup.stBasicState.i16CarVeriHight / 100.0f;
    out->inwater_m = (float)g_stUpCommandGroup.stBasicState.u16FishInwaterDeep / 100.0f;
    out->car_speed_mps = (float)g_stUpCommandGroup.stBasicState.u16HoriCarSpeed / 100.0f;
    out->fish_speed_mps = (float)g_stUpCommandGroup.stBasicState.u16VeriUpSpeed / 100.0f;
    /* RTU 电压用本机继电器/电源板采样，不依赖 DRIVE 上报 */
    out->rtu_voltage = g_fRelay_RtuVoltage;
    g_stReportState.u16RTUVol = (uint16_t)(g_fRelay_RtuVoltage * 10.0f);
    g_stUpCommandGroup.stBasicState.u16RTUVol = g_stReportState.u16RTUVol;
    out->car_voltage = (float)g_stUpCommandGroup.stBasicState.u16CarVol / 10.0f;
    out->fish_voltage = (float)g_stUpCommandGroup.stBasicState.u16FishVol / 10.0f;
    out->measure_state = (int)g_stUpCommandGroup.stBasicState.u8Measuretate;
    out->soc = (int)g_stUpCommandGroup.stBasicState.u8Soc;

    out->drive_tcp_ok = (get_rtu_client_fd() > 0) ? 1 : 0;
    out->drive_sim = 0;
    /* 与实际上报一致：多目标 conn_state，不用旧的单连接 connected 标志 */
    out->center_tcp_ok = TcpHasAnyConnection() ? 1 : 0;
    out->sichuan_enabled = (g_stTyls_config.u8SichuanEnable != 0) ? 1 : 0;

    /* 雷达 / 转子 / ADCP / 泥沙专有量 */
    out->radar_speed_mps = g_stRadar_Manager.fSpeed;
    out->radar_angle_deg = g_stRadar_Manager.fangle;
    out->radar_signal = g_stRadar_Manager.fSignalIntensity;
    out->radar_flow = (float)g_FinalResult[AUTO_MEASUREMENT_NCS].u32WaterFlow / 10.0f;
    out->rotator_speed_mps = g_rotator_vertical_flow_rate;
    out->rotator_signal_num = g_rotator_signal_num;
    out->rotator_flow = (float)g_FinalResult[AUTO_MEASUREMENT_ROTATOR].u32WaterFlow / 10.0f;
    out->adcp_vert_speed_mps = g_adcp_vertical_flow_rate;
    out->sediment_content = g_sediment_content;

    out->section_seri = (int)g_stSection_new.u16SectionSeri;
    out->section_num = 0;
    {
        int n = (int)g_stSection_new.u16SectionNum;
        int i;
        if (n < 0)
            n = 0;
        if (n > XUNHUAN_UI_SECTION_MAX)
            n = XUNHUAN_UI_SECTION_MAX;
        out->section_num = n;
        for (i = 0; i < n; ++i) {
            out->section_dist_m[i] =
                (float)g_stSection_new.stSection[i].u32StartDestence / 100.0f;
            out->section_bed_m[i] =
                (float)g_stSection_new.stSection[i].u32RiverBedElevation / 100.0f;
        }
    }

    if (sim_active())
        sim_apply_snapshot(out);
}

void XunhuanUi_SetWaterLevelMeters(float meters)
{
    if (meters < 0)
        meters = 0;
    g_u32waterLevel = (uint32_t)(meters * 100.0f + 0.5f);
    g_stUpCommandGroup.stBasicState.u32CurWaterLevel = g_u32waterLevel;
}

void XunhuanUi_CmdAddMeasure(void)
{
    if (sim_active()) {
        sim_init_if_needed();
        s_sim.measure_state = 2; /* 测量中 */
        s_sim.lines_go += 1.f;
        s_sim.avg_go += 0.01f;
        s_sim.adcp_go += 0.2f;
        LOG(LOG_INFO, "[Qt-RTU][SIM] 加测 -> 测量中");
        return;
    }
    AddMeasureCtrl pkt;
    memset(&pkt, 0, sizeof(pkt));
    uint32_t total = (uint32_t)(sizeof(AddMeasureCtrl) + sizeof(SeriverCommandTail));
    fill_head(&pkt.stCommandHead, ADD_MEASURE, total);
    pkt.u32WaterLevel = g_u32waterLevel;
    pkt.u8SpeedCtrl = 0;
    LOG(LOG_INFO, "[Qt-RTU] 下发加测 水位=%u cm", pkt.u32WaterLevel);
    send_to_drive(&pkt, total);
}

void XunhuanUi_CmdEmergencyStop(void)
{
    if (sim_active()) {
        sim_init_if_needed();
        s_sim.measure_state = 0;
        s_sim.car_speed = 0.f;
        s_sim.fish_speed = 0.f;
        LOG(LOG_INFO, "[Qt-RTU][SIM] 紧急停止");
        return;
    }
    SeriverCommandHead pkt;
    memset(&pkt, 0, sizeof(pkt));
    uint32_t total = (uint32_t)(sizeof(SeriverCommandHead) + sizeof(SeriverCommandTail));
    fill_head(&pkt, EMERGENCE_STOP, total);
    LOG(LOG_INFO, "[Qt-RTU] 下发紧急停止");
    send_to_drive(&pkt, total);
}

void XunhuanUi_CmdAutoRetract(void)
{
    if (sim_active()) {
        sim_init_if_needed();
        s_sim.fish_cm = 0;
        s_sim.inwater_cm = 0;
        s_sim.measure_state = 0;
        LOG(LOG_INFO, "[Qt-RTU][SIM] 自动收起");
        return;
    }
    FishBack pkt;
    memset(&pkt, 0, sizeof(pkt));
    uint32_t total = (uint32_t)(sizeof(FishBack) + sizeof(SeriverCommandTail));
    fill_head(&pkt.stCommandHead, UP_FISH, total);
    LOG(LOG_INFO, "[Qt-RTU] 下发自动收起(UP_FISH)");
    send_to_drive(&pkt, total);
}

void XunhuanUi_CmdAutoReturn(void)
{
    if (sim_active()) {
        sim_init_if_needed();
        s_sim.car_cm = 0;
        s_sim.fish_cm = 0;
        s_sim.inwater_cm = 0;
        s_sim.measure_state = 0;
        LOG(LOG_INFO, "[Qt-RTU][SIM] 自动回仓");
        return;
    }
    CarBack pkt;
    memset(&pkt, 0, sizeof(pkt));
    uint32_t total = (uint32_t)(sizeof(CarBack) + sizeof(SeriverCommandTail));
    fill_head(&pkt.stCommandHead, VERI_CTRI_BACK_NOW, total);
    LOG(LOG_INFO, "[Qt-RTU] 下发自动返回(VERI_CTRI_BACK_NOW)");
    send_to_drive(&pkt, total);
}

void XunhuanUi_CmdJogCarCm(int delta_cm)
{
    if (sim_active()) {
        sim_init_if_needed();
        s_sim.car_cm += (int32_t)delta_cm;
        if (s_sim.car_cm < 0)
            s_sim.car_cm = 0;
        if (s_sim.car_cm > 2000)
            s_sim.car_cm = 2000;
        s_sim.car_speed = 0.20f;
        LOG(LOG_INFO, "[Qt-RTU][SIM] 点动行车 %+d -> %d cm", delta_cm, (int)s_sim.car_cm);
        return;
    }
    CarMove pkt;
    int32_t cur = g_stUpCommandGroup.stBasicState.i32CarHoriDist;
    int32_t aim = cur + (int32_t)delta_cm;
    uint32_t total;
    memset(&pkt, 0, sizeof(pkt));
    total = (uint32_t)(sizeof(CarMove) + sizeof(SeriverCommandTail));
    fill_head(&pkt.stCommandHead, CAR_VERI_MOVE, total);
    pkt.i32StartDistence = aim;
    LOG(LOG_INFO, "[Qt-RTU] 点动行车 %d cm -> 目标起点距 %d cm", delta_cm, aim);
    send_to_drive(&pkt, total);
}

void XunhuanUi_CmdJogFishCm(int delta_cm)
{
    if (sim_active()) {
        sim_init_if_needed();
        s_sim.fish_cm += (int32_t)delta_cm;
        if (s_sim.fish_cm < 0)
            s_sim.fish_cm = 0;
        if (s_sim.fish_cm > 500)
            s_sim.fish_cm = 500;
        s_sim.fish_speed = 0.10f;
        LOG(LOG_INFO, "[Qt-RTU][SIM] 点动铅鱼 %+d -> %d cm", delta_cm, (int)s_sim.fish_cm);
        return;
    }
    FishMove pkt;
    int32_t cur = (int32_t)g_stUpCommandGroup.stBasicState.i16CarVeriHight;
    int32_t aim = cur + (int32_t)delta_cm;
    uint32_t total;
    if (aim < 0)
        aim = 0;
    if (aim > 65535)
        aim = 65535;
    memset(&pkt, 0, sizeof(pkt));
    total = (uint32_t)(sizeof(FishMove) + sizeof(SeriverCommandTail));
    fill_head(&pkt.stCommandHead, FISH_HERO_MOVE, total);
    pkt.u16FishPos = (uint16_t)aim;
    LOG(LOG_INFO, "[Qt-RTU] 点动铅鱼 %d cm -> 目标高度 %d cm", delta_cm, (int)aim);
    send_to_drive(&pkt, total);
}

void XunhuanUi_Reboot(void)
{
    sync();
    reboot(RB_AUTOBOOT);
}
