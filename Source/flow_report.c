/**
 * @file flow_report.c
 * @brief 转子流量报表 CSV 本地生成与 U 盘导出
 */
#include "flow_report.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <errno.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/mount.h>
#include <dirent.h>
#include <fcntl.h>

#include "Common.h"
#include "log.h"
#include <limits.h>

#ifdef RTU_DEVICE
#include "sichuan_ams.h"
#endif

static int ensure_dir(const char *path)
{
    struct stat st;
    if (stat(path, &st) == 0) {
        if (S_ISDIR(st.st_mode))
            return 0;
        return -1;
    }
    if (mkdir(path, 0755) == 0)
        return 0;
    if (errno == EEXIST)
        return 0;
    return -1;
}

const char *FlowReport_Dir(void)
{
    return FLOW_REPORT_DIR;
}

static void station_str(char *out, size_t n)
{
#ifdef RTU_DEVICE
    const char *s = SichuanAmsLocalStationStr();
    if (s && s[0]) {
        snprintf(out, n, "%s", s);
        return;
    }
#endif
    /* g_aStationID 可能含不可打印字符，尽量拼十进制数字 */
    size_t i, j = 0;
    for (i = 0; i < sizeof(g_aStationID) && j + 1 < n; i++) {
        unsigned char c = g_aStationID[i];
        if (c >= '0' && c <= '9')
            out[j++] = (char)c;
        else if (c != 0)
            break;
    }
    out[j] = '\0';
    if (j == 0)
        snprintf(out, n, "%02X%02X%02X%02X%02X",
                 g_aStationID[0], g_aStationID[1], g_aStationID[2],
                 g_aStationID[3], g_aStationID[4]);
}

int FlowReport_SaveRotatorCsv(const SM_POINT *pts, uint16_t count,
                              uint32_t water_level_cm,
                              float flow_m3s, float area_m2, float width_m,
                              float max_depth_m, float avg_depth_m,
                              float avg_vel_mps, float max_vel_mps,
                              uint16_t serial,
                              time_t t_start, time_t t_end)
{
    char path[320];
    char station[64];
    time_t now = time(NULL);
    struct tm tm_s, tm_e, tm_now;
    FILE *fp;
    uint16_t i, rot_n = 0, line_n = 0;
    int32_t min_start = INT32_MAX, max_start = INT32_MIN;
    double wl = water_level_cm / 100.0;

    if (pts == NULL || count == 0) {
        LOG(LOG_WARNING, "[流量报表] 无测点，跳过");
        return -1;
    }

    for (i = 0; i < count; i++) {
        if (pts[i].element != SM_ELEM_ROTATOR)
            continue;
        rot_n++;
        if (pts[i].start_cm < min_start)
            min_start = pts[i].start_cm;
        if (pts[i].start_cm > max_start)
            max_start = pts[i].start_cm;
    }
    if (rot_n == 0) {
        LOG(LOG_INFO, "[流量报表] 本测次无转子测点，跳过 CSV");
        return 0;
    }
    if (min_start == INT32_MAX) {
        min_start = 0;
        max_start = 0;
    }

    if (ensure_dir(FLOW_REPORT_DIR) != 0) {
        LOG(LOG_ERROR, "[流量报表] 创建目录失败 %s: %s", FLOW_REPORT_DIR, strerror(errno));
        return -2;
    }

    if (t_end <= 0)
        t_end = now;
    if (t_start <= 0)
        t_start = t_end;
    localtime_r(&t_start, &tm_s);
    localtime_r(&t_end, &tm_e);
    localtime_r(&now, &tm_now);
    station_str(station, sizeof(station));

    snprintf(path, sizeof(path),
             "%s/FlowReport_%04d%02d%02d_%02d%02d%02d.csv",
             FLOW_REPORT_DIR,
             tm_now.tm_year + 1900, tm_now.tm_mon + 1, tm_now.tm_mday,
             tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec);

    fp = fopen(path, "wb");
    if (!fp) {
        LOG(LOG_ERROR, "[流量报表] 打开失败 %s: %s", path, strerror(errno));
        return -3;
    }

    /*
     * 对齐《流量及输沙率测验记载表》样表栏目（CSV 展平；无数据列留空）。
     * 全文 GBK，便于中文 Excel/WPS 双击打开。
     */

    /* ---- 表头区 ---- */
    fprintf(fp,
            "\xc4\xea,\xd5\xbe,\xc1\xf7\xc1\xbf\xbc\xb0\xca\xe4\xc9\xb3\xc2\xca\xb2\xe2\xd1\xe9\xbc\xc7\xd4\xd8\xb1\xed,"
            "\xca\xa9\xb2\xe2\xba\xc5\xca\xfd\xa3\xba\xc1\xf7\xc1\xbf,\xca\xe4\xc9\xb3\xc2\xca,\xb5\xa5\xd1\xf9\xcb\xae\xd1\xf9\n");
    fprintf(fp, "%d,%s,,%.3f,,\n",
            tm_s.tm_year + 1900, station, (double)flow_m3s);

    fprintf(fp,
            "\xca\xa9\xb2\xe2\xca\xb1\xbc\xe4\xc6\xf0,\xca\xa9\xb2\xe2\xca\xb1\xbc\xe4\xd6\xb9,"
            "\xcc\xec\xc6\xf8,\xb6\xcf\xc3\xe6\xc3\xfb\xb3\xc6\xbc\xb0\xce\xbb\xd6\xc3,"
            "\xbd\xe8\xd3\xc3\xb6\xcf\xc3\xe6\xca\xa9\xb2\xe2\xc8\xd5\xc6\xda\n");
    fprintf(fp, "%04d-%02d-%02d %02d:%02d,%04d-%02d-%02d %02d:%02d,,,\n",
            tm_s.tm_year + 1900, tm_s.tm_mon + 1, tm_s.tm_mday, tm_s.tm_hour, tm_s.tm_min,
            tm_e.tm_year + 1900, tm_e.tm_mon + 1, tm_e.tm_mday, tm_e.tm_hour, tm_e.tm_min);

    fprintf(fp,
            "\xc1\xf7\xcb\xd9\xd2\xc7\xd0\xcd\xba\xc5,\xba\xc5\xc2\xeb,\xb9\xab\xca\xbd,"
            "\xb3\xf6\xb3\xa7\xc4\xea\xb7\xdd/\xd7\xee\xbd\xfc\xbc\xec\xb6\xa8\xc4\xea\xb7\xdd,"
            "\xd2\xbb\xb8\xf6\xd0\xc5\xba\xc5\xd7\xaa\xca\xfd\n");
    fprintf(fp, ",,,,\n\n");

    /* ---- 垂线测点表（样表第4~17行栏目） ---- */
    fprintf(fp,
            "\xb2\xe2\xc9\xee\xb4\xb9\xcf\xdf\xba\xc5,\xb2\xe2\xcb\xd9\xb4\xb9\xcf\xdf\xba\xc5,\xc8\xa1\xd1\xf9,"
            "\xc6\xf0\xb5\xe3\xbe\xe0(m),\xb2\xe2\xc9\xee\xb2\xe2\xcb\xd9\xca\xb1\xbc\xe4(h:m),"
            "\xcb\xae\xce\xbb(m),\xcb\xae\xc9\xee(m),\xba\xd3\xb5\xd7\xb8\xdf\xb3\xcc(m),"
            "\xcf\xe0\xb6\xd4\xcb\xae\xc9\xee,\xb2\xe2\xb5\xe3\xc9\xee(m),"
            "\xd0\xc5\xba\xc5\xca\xfd,\xd7\xdc\xd7\xaa\xca\xfd,\xd7\xdc\xc0\xfa\xca\xb1(s),"
            "\xb2\xe2\xb5\xe3\xc1\xf7\xcb\xd9(m/s),\xcf\xb5\xca\xfd,"
            "\xb4\xb9\xcf\xdf\xc6\xbd\xbe\xf9\xc1\xf7\xcb\xd9(m/s),"
            "\xb2\xbf\xb7\xd6\xc6\xbd\xbe\xf9\xc1\xf7\xcb\xd9(m/s),"
            "\xb2\xe2\xc9\xee\xb4\xb9\xcf\xdf\xbc\xe4\xc6\xbd\xbe\xf9\xcb\xae\xc9\xee(m),\xbc\xe4\xbe\xe0(m)\n");

    /* 起点岸 */
    fprintf(fp, "\xc6\xf0\xb5\xe3\xb0\xb6,,,%.2f,,,,,,,,,,,,,,,\n",
            min_start / 100.0);

    {
        int32_t last_start = INT32_MIN;
        for (i = 0; i < count; i++) {
            const SM_POINT *p = &pts[i];
            float rel, pdepth, bed;
            char line_a[16], line_b[16];
            if (p->element != SM_ELEM_ROTATOR)
                continue;
            if (p->start_cm != last_start) {
                line_n++;
                last_start = p->start_cm;
            }
            rel = (p->pct == 0xFF) ? 0.0f : (p->pct / 100.0f);
            pdepth = (p->point_depth_m > 0.0f) ? p->point_depth_m
                     : ((p->depth_m > 0.0f && p->pct != 0xFF)
                            ? (p->depth_m * rel) : 0.0f);
            bed = (float)(wl - (double)p->depth_m); /* 河底高程≈水位-水深 */
            snprintf(line_a, sizeof(line_a), "%u", (unsigned)line_n);
            snprintf(line_b, sizeof(line_b), "%u", (unsigned)line_n);
            /* 测深号,测速号,取样,起点距,时间,水位,水深,河底,相对,测点深,信号,总转数,历时,测点流速,系数,垂线平均,部分平均,间平均水深,间距 */
            fprintf(fp,
                    "%s,%s,,%.2f,%02d:%02d,%.2f,%.2f,%.2f,%.2f,%.2f,%u,,%u,%.3f,1.000,%.3f,,,\n",
                    line_a, line_b,
                    p->start_cm / 100.0,
                    tm_e.tm_hour, tm_e.tm_min,
                    wl,
                    (double)p->depth_m,
                    (double)bed,
                    (double)rel,
                    (double)pdepth,
                    (unsigned)p->signal_num,
                    (unsigned)p->duration_s,
                    (double)p->speed_mps,
                    (double)p->speed_mps);
        }
    }

    /* 终点岸：优先用水面宽推算，否则用最大起点距 */
    {
        double end_m = (width_m > 0.0f)
                           ? (min_start / 100.0 + (double)width_m)
                           : (max_start / 100.0);
        fprintf(fp, "\xd6\xd5\xb5\xe3\xb0\xb6,,,%.2f,,,,,,,,,,,,,,,\n\n", end_m);
    }

    /* ---- 汇总区（样表第18~22行） ---- */
    fprintf(fp, "\xcf\xee\xc4\xbf,\xca\xfd\xd6\xb5,\xb5\xa5\xce\xbb,\xcf\xee\xc4\xbf,\xca\xfd\xd6\xb5,\xb5\xa5\xce\xbb,\xcf\xee\xc4\xbf,\xca\xfd\xd6\xb5,\xb5\xa5\xce\xbb\n");
    fprintf(fp,
            "\xb6\xcf\xc3\xe6\xc1\xf7\xc1\xbf,%.3f,m3/s,\xcb\xae\xc3\xe6\xbf\xed,%.3f,m,\xcb\xae\xc3\xe6\xb1\xc8\xbd\xb5,,x10-4\n",
            (double)flow_m3s, (double)width_m);
    fprintf(fp,
            "\xcb\xae\xb5\xc0\xb6\xcf\xc3\xe6\xc3\xe6\xbb\xfd,%.3f,m2,\xc6\xbd\xbe\xf9\xcb\xae\xc9\xee,%.3f,m,\xb2\xda\xc2\xca,,\n",
            (double)area_m2, (double)avg_depth_m);
    fprintf(fp,
            "\xcb\xc0\xcb\xae\xc3\xe6\xbb\xfd,,m2,\xd7\xee\xb4\xf3\xcb\xae\xc9\xee,%.3f,m,\xb6\xcf\xc3\xe6\xca\xe4\xc9\xb3\xc2\xca,,kg/s\n",
            (double)max_depth_m);
    fprintf(fp,
            "\xc6\xbd\xbe\xf9\xc1\xf7\xcb\xd9,%.3f,m/s,\xcf\xe0\xd3\xa6\xcb\xae\xce\xbb,%.2f,m,\xb6\xcf\xc3\xe6\xc6\xbd\xbe\xf9\xba\xac\xc9\xb3\xc1\xbf,,kg/m3\n",
            (double)avg_vel_mps, wl);
    fprintf(fp,
            "\xd7\xee\xb4\xf3\xb2\xe2\xb5\xe3\xc1\xf7\xcb\xd9,%.3f,m/s,\xb4\xb9\xcf\xdf\xca\xfd/\xb2\xe2\xb5\xe3\xb2\xbc\xd6\xc3,%u,,\xcf\xe0\xd3\xa6\xb5\xa5\xd1\xf9\xba\xac\xc9\xb3\xc1\xbf,,kg/m3\n",
            (double)max_vel_mps, (unsigned)line_n);

    fprintf(fp, "\n\xb2\xe2\xd1\xe9\xd5\xfb\xb1\xe0\xc8\xcb\xd4\xb1,\n");
    fprintf(fp, "\xca\xa9\xb2\xe2\xba\xc5,%u\n", (unsigned)serial);

    fclose(fp);
    LOG(LOG_INFO, "[流量报表] 已保存 %s (流量=%.3f 垂线=%u)", path, (double)flow_m3s, (unsigned)line_n);

    /* 按《流量报表.xls》样表模板生成 Excel（板端 python3） */
    {
        char json_path[340], xlsx_path[340], cmd[800];
        FILE *jf;
        int first_pt = 1;
        double end_m = (width_m > 0.0f)
                           ? (min_start / 100.0 + (double)width_m)
                           : (max_start / 100.0);

        snprintf(json_path, sizeof(json_path), "%s.json", path);
        snprintf(xlsx_path, sizeof(xlsx_path), "%s", path);
        {
            char *dot = strrchr(xlsx_path, '.');
            if (dot)
                strcpy(dot, ".xlsx");
            else
                strncat(xlsx_path, ".xlsx", sizeof(xlsx_path) - strlen(xlsx_path) - 1);
        }

        jf = fopen(json_path, "wb");
        if (jf) {
            fprintf(jf,
                    "{\"year\":%d,\"station\":\"%s\",\"serial\":%u,"
                    "\"flow_m3s\":%.4f,\"width_m\":%.4f,\"area_m2\":%.4f,"
                    "\"avg_depth_m\":%.4f,\"max_depth_m\":%.4f,"
                    "\"avg_vel_mps\":%.4f,\"max_vel_mps\":%.4f,"
                    "\"water_level_m\":%.4f,"
                    "\"t_start\":\"%04d-%02d-%02d %02d:%02d\","
                    "\"t_end\":\"%04d-%02d-%02d %02d:%02d\","
                    "\"bank_start_m\":%.4f,\"bank_end_m\":%.4f,\"points\":[",
                    tm_s.tm_year + 1900, station, (unsigned)serial,
                    (double)flow_m3s, (double)width_m, (double)area_m2,
                    (double)avg_depth_m, (double)max_depth_m,
                    (double)avg_vel_mps, (double)max_vel_mps, wl,
                    tm_s.tm_year + 1900, tm_s.tm_mon + 1, tm_s.tm_mday, tm_s.tm_hour, tm_s.tm_min,
                    tm_e.tm_year + 1900, tm_e.tm_mon + 1, tm_e.tm_mday, tm_e.tm_hour, tm_e.tm_min,
                    min_start / 100.0, end_m);

            {
                int32_t last_start = INT32_MIN;
                uint16_t ln = 0;
                for (i = 0; i < count; i++) {
                    const SM_POINT *p = &pts[i];
                    float rel, pdepth;
                    if (p->element != SM_ELEM_ROTATOR)
                        continue;
                    if (p->start_cm == last_start)
                        continue;
                    last_start = p->start_cm;
                    ln++;
                    if (ln > 5)
                        break;
                    rel = (p->pct == 0xFF) ? 0.0f : (p->pct / 100.0f);
                    pdepth = (p->point_depth_m > 0.0f) ? p->point_depth_m
                             : ((p->depth_m > 0.0f && p->pct != 0xFF)
                                    ? (p->depth_m * rel) : 0.0f);
                    if (!first_pt)
                        fputc(',', jf);
                    first_pt = 0;
                    fprintf(jf,
                            "{\"line\":%u,\"start_m\":%.4f,\"time\":\"%02d:%02d\","
                            "\"depth_m\":%.4f,\"rel\":%.4f,\"point_depth_m\":%.4f,"
                            "\"signal_num\":%u,\"duration_s\":%u,\"speed_mps\":%.4f,"
                            "\"bed_m\":%.4f,\"coef\":1,\"mean_v_mps\":%.4f}",
                            (unsigned)ln, p->start_cm / 100.0,
                            tm_e.tm_hour, tm_e.tm_min,
                            (double)p->depth_m, (double)rel, (double)pdepth,
                            (unsigned)p->signal_num, (unsigned)p->duration_s,
                            (double)p->speed_mps,
                            wl - (double)p->depth_m, (double)p->speed_mps);
                }
            }
            fprintf(jf, "]}");
            fclose(jf);

            snprintf(cmd, sizeof(cmd),
                     "PYTHONPATH=/work/xunhuan/py_vendor "
                     "python3 /work/xunhuan/fill_flow_report.py '%s' '%s' "
                     "/work/xunhuan/flow_report_template.xlsx >/tmp/fill_flow.log 2>&1",
                     json_path, xlsx_path);
            if (system(cmd) == 0)
                LOG(LOG_INFO, "[流量报表] Excel已生成 %s", xlsx_path);
            else
                LOG(LOG_WARNING, "[流量报表] Excel生成失败，见 /tmp/fill_flow.log");
            unlink(json_path);
        }
    }
    return 0;
}

/* ---------- U 盘导出 ---------- */

static int is_mount_point(const char *path)
{
    FILE *f;
    char line[512];
    char mp[256];
    if (!path || !path[0])
        return 0;
    f = fopen("/proc/mounts", "r");
    if (!f)
        return 0;
    while (fgets(line, sizeof(line), f)) {
        if (sscanf(line, "%*s %255s", mp) != 1)
            continue;
        if (strcmp(mp, path) == 0) {
            fclose(f);
            return 1;
        }
    }
    fclose(f);
    return 0;
}

static int path_writable_dir(const char *path)
{
    struct stat st;
    if (!path || !path[0])
        return 0;
    if (stat(path, &st) != 0 || !S_ISDIR(st.st_mode))
        return 0;
    if (access(path, W_OK) != 0)
        return 0;
    if (strcmp(path, "/") == 0 || strcmp(path, "/work") == 0 ||
        strcmp(path, "/home") == 0 || strcmp(path, "/tmp") == 0 ||
        strcmp(path, "/mnt") == 0)
        return 0;
    return 1;
}

/* 必须是已挂载的可写目录，避免把空的 /mnt/usb 目录误当成 U 盘 */
static int path_is_usb_mount(const char *path)
{
    return path_writable_dir(path) && is_mount_point(path);
}

static int try_mount_usb(char *mounted, size_t n)
{
    static const char *devs[] = {
        "/dev/sda1", "/dev/sdb1", "/dev/sdc1",
        "/dev/sda", "/dev/sdb", "/dev/sdc",
        NULL
    };
    int i;
    if (ensure_dir("/mnt/usb") != 0)
        return -1;

    /* 已有别的设备挂在 /mnt/usb 则直接用 */
    if (path_is_usb_mount("/mnt/usb")) {
        snprintf(mounted, n, "%s", "/mnt/usb");
        return 0;
    }

    for (i = 0; devs[i]; i++) {
        char cmd[192];
        if (access(devs[i], F_OK) != 0)
            continue;
        /* 若该块设备已挂到别处，优先用已有挂载点 */
        {
            FILE *f = fopen("/proc/mounts", "r");
            char line[512], dev[128], mp[256];
            int found = 0;
            if (f) {
                while (fgets(line, sizeof(line), f)) {
                    if (sscanf(line, "%127s %255s", dev, mp) != 2)
                        continue;
                    if (strcmp(dev, devs[i]) == 0 && path_writable_dir(mp)) {
                        snprintf(mounted, n, "%s", mp);
                        found = 1;
                        break;
                    }
                }
                fclose(f);
            }
            if (found)
                return 0;
        }
        /* 未挂载则挂到 /mnt/usb；显式尝试 vfat（常见 U 盘） */
        umount("/mnt/usb"); /* 清掉失败残留，忽略错误 */
        snprintf(cmd, sizeof(cmd),
                 "mount -o rw,sync,utf8 %s /mnt/usb 2>/dev/null || "
                 "mount -t vfat -o rw,sync,utf8,codepage=936,iocharset=utf8 %s /mnt/usb 2>/dev/null || "
                 "mount -o rw,sync %s /mnt/usb 2>/dev/null",
                 devs[i], devs[i], devs[i]);
        IGNORE_RESULT(system(cmd));
        if (path_is_usb_mount("/mnt/usb")) {
            snprintf(mounted, n, "%s", "/mnt/usb");
            LOG(LOG_INFO, "[流量报表] 已挂载 %s -> /mnt/usb", devs[i]);
            return 0;
        }
    }
    return -1;
}

static int find_usb_root(char *out, size_t n)
{
    static const char *cands[] = {
        "/mnt/usb",
        "/mnt/udisk",
        "/media/usb",
        "/media/udisk",
        NULL
    };
    DIR *d;
    struct dirent *ent;
    int i;

    /* 优先真正挂载 U 盘（不要把空目录当 U 盘） */
    if (try_mount_usb(out, n) == 0)
        return 0;

    for (i = 0; cands[i]; i++) {
        if (path_is_usb_mount(cands[i])) {
            snprintf(out, n, "%s", cands[i]);
            return 0;
        }
    }

    d = opendir("/media");
    if (d) {
        while ((ent = readdir(d)) != NULL) {
            char p[256];
            if (ent->d_name[0] == '.')
                continue;
            snprintf(p, sizeof(p), "/media/%s", ent->d_name);
            if (path_is_usb_mount(p)) {
                snprintf(out, n, "%s", p);
                closedir(d);
                return 0;
            }
        }
        closedir(d);
    }

    d = opendir("/run/media/root");
    if (d) {
        while ((ent = readdir(d)) != NULL) {
            char p[256];
            if (ent->d_name[0] == '.')
                continue;
            snprintf(p, sizeof(p), "/run/media/root/%s", ent->d_name);
            if (path_is_usb_mount(p)) {
                snprintf(out, n, "%s", p);
                closedir(d);
                return 0;
            }
        }
        closedir(d);
    }

    return -1;
}

static int copy_file(const char *src, const char *dst)
{
    char buf[8192];
    FILE *in, *out;
    size_t n;
    in = fopen(src, "rb");
    if (!in) {
        LOG(LOG_WARNING, "[流量报表] 打开源失败 %s: %s", src, strerror(errno));
        return -1;
    }
    out = fopen(dst, "wb");
    if (!out) {
        LOG(LOG_WARNING, "[流量报表] 打开目标失败 %s: %s", dst, strerror(errno));
        fclose(in);
        return -2;
    }
    while ((n = fread(buf, 1, sizeof(buf), in)) > 0) {
        if (fwrite(buf, 1, n, out) != n) {
            LOG(LOG_WARNING, "[流量报表] 写入失败 %s: %s", dst, strerror(errno));
            fclose(in);
            fclose(out);
            return -3;
        }
    }
    fclose(in);
    fclose(out);
    return 0;
}

static int is_report_file(const char *name)
{
    size_t L = strlen(name);
    if (L > 5 && strcmp(name + L - 5, ".xlsx") == 0)
        return 1;
    if (L > 4 && strcmp(name + L - 4, ".xls") == 0)
        return 1;
    if (L > 4 && strcmp(name + L - 4, ".csv") == 0)
        return 1;
    return 0;
}

static int parse_name_time(const char *name, char *disp, size_t disp_n, time_t *mtime_hint)
{
    /* FlowReport_YYYYMMDD_HHMMSS.xlsx/.csv */
    int y, mo, d, h, mi, s;
    struct tm tmv;
    const char *p = name;
    if (strncmp(p, "FlowReport_", 11) == 0)
        p += 11;
    if (sscanf(p, "%4d%2d%2d_%2d%2d%2d", &y, &mo, &d, &h, &mi, &s) != 6)
        return -1;
    snprintf(disp, disp_n, "%04d-%02d-%02d %02d:%02d:%02d", y, mo, d, h, mi, s);
    memset(&tmv, 0, sizeof(tmv));
    tmv.tm_year = y - 1900;
    tmv.tm_mon = mo - 1;
    tmv.tm_mday = d;
    tmv.tm_hour = h;
    tmv.tm_min = mi;
    tmv.tm_sec = s;
    tmv.tm_isdst = -1;
    if (mtime_hint)
        *mtime_hint = mktime(&tmv);
    return 0;
}

int FlowReport_List(FlowReportItem *out, int max_n)
{
    DIR *d;
    struct dirent *ent;
    int n = 0;
    int i, j;

    if (!out || max_n <= 0)
        return -1;
    if (ensure_dir(FLOW_REPORT_DIR) != 0)
        return -2;

    d = opendir(FLOW_REPORT_DIR);
    if (!d)
        return -3;

    while ((ent = readdir(d)) != NULL && n < max_n) {
        size_t L = strlen(ent->d_name);
        char full[384];
        char xlsx_peer[384];
        struct stat st;
        time_t mt = 0;
        if (!is_report_file(ent->d_name))
            continue;
        /* 同测次已有 xlsx 时不再列出 csv */
        if (L > 4 && strcmp(ent->d_name + L - 4, ".csv") == 0) {
            snprintf(xlsx_peer, sizeof(xlsx_peer), "%s/%.*s.xlsx",
                     FLOW_REPORT_DIR, (int)(L - 4), ent->d_name);
            if (access(xlsx_peer, F_OK) == 0)
                continue;
        }
        if (L >= sizeof(out[n].name))
            continue;
        snprintf(full, sizeof(full), "%s/%s", FLOW_REPORT_DIR, ent->d_name);
        if (stat(full, &st) == 0)
            mt = st.st_mtime;
        memset(&out[n], 0, sizeof(out[n]));
        snprintf(out[n].name, sizeof(out[n].name), "%s", ent->d_name);
        if (parse_name_time(ent->d_name, out[n].display, sizeof(out[n].display), &mt) != 0) {
            struct tm tmv;
            localtime_r(&mt, &tmv);
            snprintf(out[n].display, sizeof(out[n].display),
                     "%04d-%02d-%02d %02d:%02d:%02d",
                     tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                     tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
        }
        out[n].mtime = mt;
        n++;
    }
    closedir(d);

    /* 新→旧 */
    for (i = 0; i < n; i++) {
        for (j = i + 1; j < n; j++) {
            if (out[j].mtime > out[i].mtime) {
                FlowReportItem tmp = out[i];
                out[i] = out[j];
                out[j] = tmp;
            }
        }
    }
    return n;
}

int FlowReport_ExportNamedToUsb(const char *const *names, int n,
                                char *out_msg, size_t msg_len)
{
    char usb[256];
    char src[384], dst[384];
    int copied = 0;
    int i;

    if (out_msg && msg_len)
        out_msg[0] = '\0';

    if (ensure_dir(FLOW_REPORT_DIR) != 0) {
        if (out_msg && msg_len)
            snprintf(out_msg, msg_len, "本地报表目录不可用");
        return -1;
    }

    if (names == NULL || n <= 0) {
        /* 全部导出：先列出再拷 */
        FlowReportItem list[FLOW_REPORT_LIST_MAX];
        const char *ptrs[FLOW_REPORT_LIST_MAX];
        int cnt = FlowReport_List(list, FLOW_REPORT_LIST_MAX);
        if (cnt <= 0) {
            if (out_msg && msg_len)
                snprintf(out_msg, msg_len, "暂无报表可导出");
            return 0;
        }
        for (i = 0; i < cnt; i++)
            ptrs[i] = list[i].name;
        return FlowReport_ExportNamedToUsb(ptrs, cnt, out_msg, msg_len);
    }

    if (find_usb_root(usb, sizeof(usb)) != 0) {
        if (out_msg && msg_len)
            snprintf(out_msg, msg_len, "未检测到 U 盘，请插入后重试");
        return 0;
    }

    for (i = 0; i < n; i++) {
        const char *bn = names[i];
        if (!bn || !bn[0] || strchr(bn, '/') || strchr(bn, '\\'))
            continue;
        snprintf(src, sizeof(src), "%s/%s", FLOW_REPORT_DIR, bn);
        snprintf(dst, sizeof(dst), "%s/%s", usb, bn);
        if (copy_file(src, dst) == 0)
            copied++;
        else
            LOG(LOG_WARNING, "[流量报表] 拷贝失败 %s -> %s", src, dst);
    }

    {
        char sync_cmd[128];
        snprintf(sync_cmd, sizeof(sync_cmd), "sync; sync");
        IGNORE_RESULT(system(sync_cmd));
    }

    if (out_msg && msg_len) {
        if (copied > 0)
            snprintf(out_msg, msg_len, "已导出 %d 个报表到 %s", copied, usb);
        else
            snprintf(out_msg, msg_len, "导出失败（U盘可能只读）");
    }
    LOG(LOG_INFO, "[流量报表] 导出完成 copied=%d usb=%s", copied, usb);
    return copied;
}

int FlowReport_ExportToUsb(char *out_msg, size_t msg_len)
{
    return FlowReport_ExportNamedToUsb(NULL, 0, out_msg, msg_len);
}
