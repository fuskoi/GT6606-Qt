#include "board_display.h"
#include "board_geometry.h"

#include <QApplication>
#include <QString>
#include <QWidget>

namespace {

QWidget *g_cover = 0;
bool g_blanked = false;

QWidget *ensureCover()
{
    if (!g_cover) {
        g_cover = new QWidget(0, Qt::FramelessWindowHint | Qt::WindowStaysOnTopHint | Qt::Tool);
        g_cover->setObjectName(QStringLiteral("screenIdleCover"));
        g_cover->setStyleSheet(QStringLiteral("background-color:#000000;"));
        g_cover->setGeometry(0, 0, BoardGeometry::width(), BoardGeometry::height());
        g_cover->setAttribute(Qt::WA_AcceptTouchEvents, true);
    } else {
        g_cover->setGeometry(0, 0, BoardGeometry::width(), BoardGeometry::height());
    }
    return g_cover;
}

} /* namespace */

namespace BoardDisplay {

bool isBlanked(void)
{
    return g_blanked;
}

void blank(void)
{
    QWidget *w = ensureCover();
    w->show();
    w->raise();
    g_blanked = true;
}

void unblank(void)
{
    if (g_cover)
        g_cover->hide();
    g_blanked = false;
}

}
