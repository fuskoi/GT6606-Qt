#include "numeric_keypad.h"
#include "board_buzzer.h"
#include "board_geometry.h"

#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QVariant>
#include <QVBoxLayout>

NumericKeypadDialog::NumericKeypadDialog(const QString &title,
                                         const QString &initial,
                                         QWidget *parent)
    : QDialog(parent, Qt::FramelessWindowHint | Qt::Dialog)
    , m_display(0)
    , m_text(initial.trimmed())
{
    setModal(true);
    /* 设计稿约 820×720（相对 1280 屏）；按 BoardGeometry 缩放适配 1024/1280 */
    const int kpW = BoardGeometry::s(656); /* 820 * 1024/1280 */
    const int kpH = BoardGeometry::s(540); /* 720 * 1024/1280 */
    setFixedSize(kpW, kpH);
    setStyleSheet(QStringLiteral(
        "QDialog{background:#eef2f7;border:1px solid #cfd8e3;border-radius:%1px;}"
        "QLabel#kpTitle{color:#1f6fb2;font-size:%2px;font-weight:800;}"
        "QLabel#kpDisplay{"
        "background:#ffffff;border:1px solid #b9c6d4;border-radius:%3px;"
        "color:#2c3e50;font-size:%4px;font-weight:700;padding:%5px %6px;"
        "}"
        "QPushButton{"
        "background:#ffffff;color:#1f4e79;border:1px solid #b9c6d4;"
        "border-radius:%3px;min-height:%7px;"
        "font-size:%8px;font-weight:800;outline:none;"
        "}"
        "QPushButton:pressed{background:#e6ebf2;}"
        "QPushButton[role='warn']{background:#f0a04b;color:#ffffff;border:1px solid #d98935;}"
        "QPushButton[role='danger']{background:#e74c3c;color:#ffffff;border:1px solid #c0392b;}"
        "QPushButton[role='primary']{background:#3498db;color:#ffffff;border:1px solid #2980b9;}")
                      .arg(BoardGeometry::s(12))
                      .arg(BoardGeometry::s(24))
                      .arg(BoardGeometry::s(8))
                      .arg(BoardGeometry::s(32))
                      .arg(BoardGeometry::s(12))
                      .arg(BoardGeometry::s(16))
                      .arg(BoardGeometry::s(64))
                      .arg(BoardGeometry::s(26)));

    QVBoxLayout *lay = new QVBoxLayout(this);
    lay->setContentsMargins(BoardGeometry::s(26), BoardGeometry::s(22),
                            BoardGeometry::s(26), BoardGeometry::s(22));
    lay->setSpacing(BoardGeometry::s(16));

    QLabel *t = new QLabel(title, this);
    t->setObjectName(QStringLiteral("kpTitle"));
    lay->addWidget(t);

    m_display = new QLabel(this);
    m_display->setObjectName(QStringLiteral("kpDisplay"));
    m_display->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    m_display->setMinimumHeight(BoardGeometry::s(64));
    lay->addWidget(m_display);
    refreshDisplay();

    QGridLayout *g = new QGridLayout();
    g->setHorizontalSpacing(BoardGeometry::s(16));
    g->setVerticalSpacing(BoardGeometry::s(16));

    const char *digits[9] = {"1", "2", "3", "4", "5", "6", "7", "8", "9"};
    for (int i = 0; i < 9; ++i) {
        QPushButton *b = makeKey(QString::fromLatin1(digits[i]));
        connect(b, SIGNAL(clicked()), this, SLOT(onDigit()));
        g->addWidget(b, i / 3, i % 3);
    }
    QPushButton *dot = makeKey(QStringLiteral("."));
    QPushButton *zero = makeKey(QStringLiteral("0"));
    QPushButton *bs = makeKey(QStringLiteral("⌫"), "warn");
    connect(dot, SIGNAL(clicked()), this, SLOT(onDot()));
    connect(zero, SIGNAL(clicked()), this, SLOT(onDigit()));
    connect(bs, SIGNAL(clicked()), this, SLOT(onBackspace()));
    g->addWidget(dot, 3, 0);
    g->addWidget(zero, 3, 1);
    g->addWidget(bs, 3, 2);
    lay->addLayout(g);

    QHBoxLayout *row = new QHBoxLayout();
    row->setSpacing(16);
    QPushButton *clr = makeKey(QStringLiteral("清空"), "warn");
    QPushButton *cancel = makeKey(QStringLiteral("取消"), "danger");
    QPushButton *ok = makeKey(QStringLiteral("确定"), "primary");
    connect(clr, SIGNAL(clicked()), this, SLOT(onClear()));
    connect(cancel, SIGNAL(clicked()), this, SLOT(onCancel()));
    connect(ok, SIGNAL(clicked()), this, SLOT(onOk()));
    row->addWidget(clr, 1);
    row->addWidget(cancel, 1);
    row->addWidget(ok, 2);
    lay->addLayout(row);
}

QString NumericKeypadDialog::value() const
{
    return m_text;
}

QPushButton *NumericKeypadDialog::makeKey(const QString &text, const char *role)
{
    QPushButton *b = new QPushButton(text, this);
    b->setProperty("role", QVariant(QString::fromLatin1(role)));
    b->setFocusPolicy(Qt::NoFocus);
    b->setAutoDefault(false);
    b->setDefault(false);
    return b;
}

void NumericKeypadDialog::refreshDisplay()
{
    if (!m_display)
        return;
    m_display->setText(m_text.isEmpty() ? QStringLiteral("0") : m_text);
}

void NumericKeypadDialog::onDigit()
{
    QPushButton *b = qobject_cast<QPushButton *>(sender());
    if (!b)
        return;
    BoardBuzzer::instance()->pulse(25);
    if (m_text == QStringLiteral("0"))
        m_text.clear();
    if (m_text.length() >= 10)
        return;
    m_text += b->text();
    refreshDisplay();
}

void NumericKeypadDialog::onDot()
{
    BoardBuzzer::instance()->pulse(25);
    if (m_text.contains(QLatin1Char('.')))
        return;
    if (m_text.isEmpty())
        m_text = QStringLiteral("0");
    m_text += QLatin1Char('.');
    refreshDisplay();
}

void NumericKeypadDialog::onBackspace()
{
    BoardBuzzer::instance()->pulse(25);
    if (!m_text.isEmpty())
        m_text.chop(1);
    refreshDisplay();
}

void NumericKeypadDialog::onClear()
{
    BoardBuzzer::instance()->pulse(25);
    m_text.clear();
    refreshDisplay();
}

void NumericKeypadDialog::onOk()
{
    BoardBuzzer::instance()->pulse(35);
    if (m_text.isEmpty() || m_text == QStringLiteral(".") || m_text == QStringLiteral("0.")) {
        m_text.clear();
    }
    accept();
}

void NumericKeypadDialog::onCancel()
{
    BoardBuzzer::instance()->pulse(25);
    reject();
}
