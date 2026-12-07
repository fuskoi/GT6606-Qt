#include <QApplication>
#include <QProxyStyle>
#include <QStyle>
#include <QStyleOption>
#include <QTextCodec>
#include <QTimer>

#include "board_buzzer.h"
#include "button_beep_filter.h"
#include "screen_idle_filter.h"
#include "xunhuan_mainwindow.h"

/* 去掉控件焦点虚线框，按下改为样式表实线高亮 */
class NoFocusRectStyle : public QProxyStyle
{
public:
    explicit NoFocusRectStyle(QStyle *base)
        : QProxyStyle(base)
    {
    }

    void drawPrimitive(PrimitiveElement element, const QStyleOption *option,
                       QPainter *painter, const QWidget *widget) const
    {
        if (element == PE_FrameFocusRect)
            return;
        QProxyStyle::drawPrimitive(element, option, painter, widget);
    }
};

#include <signal.h>
#include <pthread.h>
#include <unistd.h>

extern "C" {
#include "build_version.h"
}

#ifndef BOARD_WIDTH
#define BOARD_WIDTH 1280
#endif
#ifndef BOARD_HEIGHT
#define BOARD_HEIGHT 800
#endif

static void onPosixSignal(int)
{
    BoardBuzzer::forceOff();
    ::_exit(0);
}

int main(int argc, char *argv[])
{
    signal(SIGINT, onPosixSignal);
    signal(SIGTERM, onPosixSignal);

    /* 业务定时器使用 SIGALRM；主线程屏蔽，避免打断 Qt 事件循环 */
    {
        sigset_t set;
        sigemptyset(&set);
        sigaddset(&set, SIGALRM);
        pthread_sigmask(SIG_BLOCK, &set, NULL);
    }

    QApplication app(argc, argv);
    app.setApplicationName(QStringLiteral("Xunhuan RTU GT6606"));
    app.setApplicationVersion(QString::fromLatin1(XUNHUAN_APP_VERSION));
    app.setStyle(new NoFocusRectStyle(app.style()));
    {
        QTextCodec *utf8 = QTextCodec::codecForName("UTF-8");
        if (utf8)
            QTextCodec::setCodecForLocale(utf8);
    }

    BoardBuzzer::instance()->openDevice();
    app.installEventFilter(new ButtonBeepFilter(&app));

    XunhuanMainWindow w;
    w.setWindowFlags(Qt::FramelessWindowHint);
    w.setFixedSize(BOARD_WIDTH, BOARD_HEIGHT);
    w.setGeometry(0, 0, BOARD_WIDTH, BOARD_HEIGHT);
    w.show();
    w.showFullScreen();
    w.setFixedSize(BOARD_WIDTH, BOARD_HEIGHT);
    w.move(0, 0);
    app.processEvents();

    ScreenIdleFilter *idle = new ScreenIdleFilter(&app);
    idle->setIdleMinutes(0); /* 后续可从 tyls.conf 读取 */
    app.installEventFilter(idle);

    QTimer::singleShot(50, &w, SLOT(onStartBusiness()));

    return app.exec();
}
