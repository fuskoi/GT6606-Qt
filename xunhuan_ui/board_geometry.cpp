#include "board_geometry.h"

#include <QFile>
#include <QGuiApplication>
#include <QScreen>
#include <QString>
#include <QStringList>
#include <QtGlobal>

#include <cstdio>

#ifndef BOARD_WIDTH
#define BOARD_WIDTH 1280
#endif
#ifndef BOARD_HEIGHT
#define BOARD_HEIGHT 800
#endif

namespace {

int g_w = BOARD_WIDTH;
int g_h = BOARD_HEIGHT;
double g_scale = 1.0;
bool g_inited = false;

bool parseVirtualSize(int *outW, int *outH)
{
    static const char *paths[] = {
        "/sys/class/graphics/fb0/virtual_size",
        "/sys/class/graphics/fb0/screen_size",
        0
    };
    for (int i = 0; paths[i]; ++i) {
        QFile f(QString::fromLatin1(paths[i]));
        if (!f.open(QIODevice::ReadOnly))
            continue;
        const QByteArray raw = f.readAll().trimmed();
        f.close();
        /* virtual_size: "1024,600" ; screen_size 有时是 "1024x600" */
        QString s = QString::fromLatin1(raw);
        s.replace(QLatin1Char('x'), QLatin1Char(','));
        s.replace(QLatin1Char('X'), QLatin1Char(','));
        const QStringList parts = s.split(QLatin1Char(','));
        if (parts.size() < 2)
            continue;
        bool okW = false, okH = false;
        const int w = parts.at(0).trimmed().toInt(&okW);
        const int h = parts.at(1).trimmed().toInt(&okH);
        if (okW && okH && w >= 640 && h >= 480 && w <= 4096 && h <= 4096) {
            *outW = w;
            *outH = h;
            return true;
        }
    }
    return false;
}

bool parseQScreen(int *outW, int *outH)
{
    QScreen *scr = QGuiApplication::primaryScreen();
    if (!scr)
        return false;
    const QSize sz = scr->size();
    if (sz.width() < 640 || sz.height() < 480)
        return false;
    *outW = sz.width();
    *outH = sz.height();
    return true;
}

void snapCommonPanels(int *w, int *h)
{
    /* 常见两档：优先贴齐，避免虚拟缓冲略大（如 1280,4096）误判 */
    if (*w >= 1200 && *w <= 1366 && *h >= 700 && *h <= 900) {
        *w = 1280;
        *h = 800;
        return;
    }
    if (*w >= 960 && *w <= 1100 && *h >= 560 && *h <= 680) {
        *w = 1024;
        *h = 600;
        return;
    }
    /* fb 有时上报 virtual_y 很大：用 xres 推断 */
    if (*w == 1280 && *h > 900) {
        *h = 800;
        return;
    }
    if (*w == 1024 && *h > 700) {
        *h = 600;
        return;
    }
}

} /* namespace */

namespace BoardGeometry {

void init(void)
{
    int w = BOARD_WIDTH;
    int h = BOARD_HEIGHT;
    const char *src = "compile-default";

    if (parseVirtualSize(&w, &h)) {
        src = "fb0";
    } else if (parseQScreen(&w, &h)) {
        src = "QScreen";
    }

    snapCommonPanels(&w, &h);
    g_w = w;
    g_h = h;
    g_scale = ((double)g_w / 1024.0 + (double)g_h / 600.0) * 0.5;
    if (g_scale < 0.5)
        g_scale = 0.5;
    if (g_scale > 2.5)
        g_scale = 2.5;
    g_inited = true;

    std::fprintf(stderr, "[UI] screen %dx%d scale=%.3f source=%s\n",
                 g_w, g_h, g_scale, src);
}

int width(void)
{
    if (!g_inited)
        init();
    return g_w;
}

int height(void)
{
    if (!g_inited)
        init();
    return g_h;
}

double scale(void)
{
    if (!g_inited)
        init();
    return g_scale;
}

int s(int designPx)
{
    return qMax(1, (int)qRound(designPx * scale()));
}

} /* namespace BoardGeometry */
