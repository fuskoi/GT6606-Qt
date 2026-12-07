#include "button_beep_filter.h"
#include "board_buzzer.h"

#include <QAbstractButton>
#include <QDateTime>
#include <QEvent>
#include <QMouseEvent>
#include <QWidget>

/* 构造：初始化上次蜂鸣时间戳。 */
ButtonBeepFilter::ButtonBeepFilter(QObject *parent)
    : QObject(parent)
    , m_lastPulseMs(0)
{
}

/* 仅当鼠标按下落在 QAbstractButton（或其直接子控件）上时蜂鸣。
 * 不处理 TouchBegin：触摸会合成 MouseButtonPress，避免全屏乱响/连响。 */
bool ButtonBeepFilter::eventFilter(QObject *watched, QEvent *event)
{
    if (event->type() != QEvent::MouseButtonPress)
        return false;

    QAbstractButton *btn = qobject_cast<QAbstractButton *>(watched);
    if (!btn) {
        QWidget *w = qobject_cast<QWidget *>(watched);
        if (!w)
            return false;
        /* QPushButton 内部子控件（如样式子项）最多上溯到按钮本身 */
        btn = qobject_cast<QAbstractButton *>(w->parentWidget());
        if (!btn)
            return false;
    }

    /* 灰显/禁用/业务锁定按钮不响 */
    if (!btn->isEnabled() || btn->property("bizLocked").toBool())
        return false;

    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (now - m_lastPulseMs < 120)
        return false;
    m_lastPulseMs = now;
    BoardBuzzer::instance()->pulse(35);
    return false;
}
