#include "xunhuan_mainwindow.h"
#include "board_geometry.h"
#include "numeric_keypad.h"
#include "section_view.h"

#include <QAbstractItemView>
#include <QAbstractItemView>
#include <QApplication>
#include <QDateTime>
#include <QDialog>
#include <QEvent>
#include <QFile>
#include <QVector>
#include <QVector>
#include <QFont>
#include <QFrame>
#include <QGridLayout>
#include <QHash>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMouseEvent>
#include <QPushButton>
#include <QScrollArea>
#include <QSizePolicy>
#include <QStackedWidget>
#include <QStyle>
#include <QTabWidget>
#include <QTextCursor>
#include <QTextEdit>
#include <QTextStream>
#include <QTimer>
#include <QtGlobal>
#include <QVBoxLayout>
#include <QRegExp>

#include <cstring>

extern "C" {
#include "XunhuanApp.h"
#include "xunhuan_ui_bridge.h"
#include "flow_report.h"
#include "build_version.h"
}

/* 设计基准 7 寸 1024×600；运行时按实际屏缩放（见 BoardGeometry） */
static inline int uiS(int px)
{
    return BoardGeometry::s(px);
}

enum {
    PAGE_HOME = 0,
    PAGE_MENU,
    PAGE_AUTO,
    PAGE_MANUAL,
    PAGE_SENSOR,
    PAGE_CONFIG,
    PAGE_SYSTEM
};

/* 水位合理范围（米） */
static const float kWaterMinM = 0.01f;
static const float kWaterMaxM = 99.99f;

static QString fmtF(float v, int prec)
{
    return QString::number((double)v, 'f', prec);
}

static QString measureText(int s)
{
    if (s == 1) return QStringLiteral("开始测量");
    if (s == 2) return QStringLiteral("测量中");
    return QStringLiteral("空闲");
}

/* 状态色（对齐 style.qss 浅色蓝灰）：中性 / 正常 / 警示 / 异常 */
static QString measureColor(int s)
{
    if (s == 1) return QStringLiteral("#e67e22");
    if (s == 2) return QStringLiteral("#27ae60");
    return QStringLiteral("#7f8c8d");
}

static QString linkColor(bool ok)
{
    return ok ? QStringLiteral("#27ae60") : QStringLiteral("#e74c3c");
}

static QString voltageColor(float v)
{
    if (v <= 0.05f)
        return QStringLiteral("#2c3e50");
    if (v < 11.0f)
        return QStringLiteral("#e74c3c");
    if (v < 12.0f)
        return QStringLiteral("#e67e22");
    return QStringLiteral("#27ae60");
}

/* tyls.conf：按 key 读写（保留原注释行；无则追加） */
static QString confGetValue(const QString &text, const QString &key)
{
    const QRegExp re(QStringLiteral("^\\s*%1\\s*=\\s*(.*)$").arg(QRegExp::escape(key)));
    const QStringList lines = text.split(QChar('\n'));
    for (int i = 0; i < lines.size(); ++i) {
        QString line = lines.at(i);
        if (line.endsWith(QChar('\r')))
            line.chop(1);
        if (re.exactMatch(line))
            return re.cap(1).trimmed();
    }
    return QString();
}

static QString confSetValue(const QString &text, const QString &key, const QString &value)
{
    const QRegExp re(QStringLiteral("^(\\s*)%1\\s*=\\s*.*$").arg(QRegExp::escape(key)));
    QStringList lines = text.split(QChar('\n'));
    bool found = false;
    for (int i = 0; i < lines.size(); ++i) {
        QString line = lines.at(i);
        const bool cr = line.endsWith(QChar('\r'));
        if (cr)
            line.chop(1);
        if (re.exactMatch(line)) {
            lines[i] = re.cap(1) + key + QStringLiteral(" = ") + value
                       + (cr ? QStringLiteral("\r") : QString());
            found = true;
            break;
        }
    }
    if (!found) {
        if (!lines.isEmpty() && lines.last().isEmpty())
            lines.removeLast();
        lines.append(key + QStringLiteral(" = ") + value);
        lines.append(QString());
    }
    return lines.join(QChar('\n'));
}

XunhuanMainWindow::XunhuanMainWindow(QWidget *parent)
    : QMainWindow(parent)
    , m_root(0)
    , m_stack(0)
    , m_sectionView(0)
    , m_lblBrand(0)
    , m_lblClock(0)
    , m_lblStation(0)
    , m_lblDrive(0)
    , m_lblCenter(0)
    , m_lblSichuan(0)
    , m_homeWater(0)
    , m_homeMeasure(0)
    , m_homeCar(0)
    , m_homeFish(0)
    , m_homeVolRtu(0)
    , m_homeVolDrive(0)
    , m_editWater(0)
    , m_waterHint(0)
    , m_valWater(0)
    , m_valMeasure(0)
    , m_manCar(0)
    , m_manFish(0)
    , m_manIn(0)
    , m_manCarSpd(0)
    , m_manFishSpd(0)
    , m_senCar(0)
    , m_senFish(0)
    , m_senIn(0)
    , m_senRadarSpeed(0)
    , m_senRadarAngle(0)
    , m_senRadarSignal(0)
    , m_senRadarFlow(0)
    , m_senRotSpeed(0)
    , m_senRotSignal(0)
    , m_senRotFlow(0)
    , m_senAdcpVert(0)
    , m_senAdcpGo(0)
    , m_senAdcpBack(0)
    , m_senSediment(0)
    , m_log(0)
    , m_fileLog(0)
    , m_logPath(0)
    , m_logTabs(0)
    , m_btnReloadLog(0)
    , m_cfgStack(0)
    , m_cfgActStack(0)
    , m_cfgTabs(0)
    , m_cfgView(0)
    , m_cfgPath(0)
    , m_toast(0)
    , m_toastTimer(0)
    , m_timer(0)
    , m_bizOk(false)
    , m_driveOk(false)
    , m_actionsAllowed(true) /* 先置 true，随后 update 会强制刷成灰显 */
{
    memset(m_go, 0, sizeof(m_go));
    memset(m_back, 0, sizeof(m_back));
    buildUi();
    m_timer = new QTimer(this);
    connect(m_timer, SIGNAL(timeout()), this, SLOT(onRefresh()));
    m_timer->start(500);
    m_toastTimer = new QTimer(this);
    m_toastTimer->setSingleShot(true);
    connect(m_toastTimer, SIGNAL(timeout()), this, SLOT(onHideToast()));
    setBizEnabled(false);
}

XunhuanMainWindow::~XunhuanMainWindow()
{
}

void XunhuanMainWindow::setMetric(QLabel *box, const QString &value, const QString &valueColor)
{
    if (!box)
        return;
    const QString color = valueColor.isEmpty() ? QStringLiteral("#2c3e50") : valueColor;
    /* 自动测流表：纯数值单元格，避免双行 HTML 在矮行里叠压 */
    if (box->property("plainValue").toBool()) {
        box->setText(value);
        return;
    }
    /* 单行紧凑：标题淡色 + 数值加粗，避免矮高度里双行叠字 */
    if (box->property("compactMetric").toBool()) {
        const QString title = box->property("title").toString();
        box->setText(QStringLiteral(
            "<span style='color:#5a6b7c;font-size:%1px;'>%2</span>"
            "&nbsp;&nbsp;<span style='color:%3;font-size:%4px;font-weight:700;'>%5</span>")
                         .arg(uiS(12))
                         .arg(title)
                         .arg(color)
                         .arg(uiS(18))
                         .arg(value));
        box->setStyleSheet(QStringLiteral(
            "QLabel{background:#ffffff;border:1px solid #d8dee6;"
            "border-radius:%1px;padding:%2px %3px;}")
                               .arg(uiS(6))
                               .arg(uiS(8))
                               .arg(uiS(10)));
        return;
    }
    const QString title = box->property("title").toString();
    box->setText(QStringLiteral(
        "<div style='color:#5a6b7c;font-size:%1px;letter-spacing:1px;'>%2</div>"
        "<div style='color:%3;font-size:%4px;font-weight:700;margin-top:2px;'>%5</div>")
                     .arg(uiS(15))
                     .arg(title)
                     .arg(color)
                     .arg(uiS(28))
                     .arg(value));
}

void XunhuanMainWindow::registerBizAction(QWidget *w)
{
    if (w)
        m_bizActions.append(w);
}

void XunhuanMainWindow::updateBizActionGates()
{
    /* 业务就绪且 DRIVE 已连接才放开。
     * 锁定时仍保持可点（不 setEnabled(false)），以便弹出原因提示。 */
    const bool allow = m_bizOk && m_driveOk;
    if (allow == m_actionsAllowed)
        return;
    m_actionsAllowed = allow;

    const QString lockedBtn = QStringLiteral(
        "QPushButton,QPushButton:pressed,QPushButton:focus{"
        "background:#e6ebf2;color:#95a5a6;"
        "border:1px solid #d8dee6;border-radius:%1px;"
        "min-height:%2px;padding:%3px %4px;"
        "font-size:%5px;font-weight:700;outline:none;"
        "}")
                                  .arg(uiS(8))
                                  .arg(uiS(58))
                                  .arg(uiS(10))
                                  .arg(uiS(16))
                                  .arg(uiS(18));
    const QString lockedDanger = QStringLiteral(
        "QPushButton,QPushButton:pressed,QPushButton:focus{"
        "background:#f5d5d5;color:#c0392b;"
        "border:1px solid #e8b4b4;border-radius:%1px;"
        "min-height:%2px;padding:%3px %4px;"
        "font-size:%5px;font-weight:700;outline:none;"
        "}")
                                     .arg(uiS(8))
                                     .arg(uiS(58))
                                     .arg(uiS(10))
                                     .arg(uiS(16))
                                     .arg(uiS(18));
    const QString lockedWarn = QStringLiteral(
        "QPushButton,QPushButton:pressed,QPushButton:focus{"
        "background:#f8e4cc;color:#b9770e;"
        "border:1px solid #e8c9a0;border-radius:%1px;"
        "min-height:%2px;padding:%3px %4px;"
        "font-size:%5px;font-weight:700;outline:none;"
        "}")
                                   .arg(uiS(8))
                                   .arg(uiS(58))
                                   .arg(uiS(10))
                                   .arg(uiS(16))
                                   .arg(uiS(18));
    const QString lockedEdit = QStringLiteral(
        "QLineEdit{"
        "background:#eef2f7;color:#95a5a6;"
        "border:1px solid #d8dee6;border-radius:%1px;"
        "padding:%2px %3px;font-size:%4px;min-height:%5px;"
        "}")
                                   .arg(uiS(8))
                                   .arg(uiS(10))
                                   .arg(uiS(14))
                                   .arg(uiS(20))
                                   .arg(uiS(52));

    for (int i = 0; i < m_bizActions.size(); ++i) {
        QWidget *w = m_bizActions[i];
        if (!w)
            continue;
        w->setProperty("bizLocked", !allow);
        if (qobject_cast<QPushButton *>(w)) {
            if (allow) {
                w->setStyleSheet(QString());
            } else {
                const QString role = w->property("role").toString();
                if (role == QLatin1String("danger"))
                    w->setStyleSheet(lockedDanger);
                else if (role == QLatin1String("warn"))
                    w->setStyleSheet(lockedWarn);
                else
                    w->setStyleSheet(lockedBtn);
            }
        } else if (qobject_cast<QLineEdit *>(w)) {
            w->setStyleSheet(allow ? QString() : lockedEdit);
        }
        w->update();
    }
}

bool XunhuanMainWindow::ensureActionsAllowed()
{
    if (m_actionsAllowed)
        return true;
    if (!m_bizOk)
        showToast(QStringLiteral("业务未就绪，暂不可操作"));
    else
        showToast(QStringLiteral("DRIVE 未连接，暂不可操作"));
    return false;
}

void XunhuanMainWindow::showToast(const QString &msg)
{
    if (!m_toast || !m_root)
        return;
    m_toast->setText(msg);
    m_toast->adjustSize();
    const int w = qMin(560, m_root->width() - 40);
    m_toast->setFixedWidth(w);
    m_toast->adjustSize();
    m_toast->move((m_root->width() - m_toast->width()) / 2,
                  m_root->height() - m_toast->height() - 90);
    m_toast->show();
    m_toast->raise();
    if (m_toastTimer)
        m_toastTimer->start(2200);
}

void XunhuanMainWindow::onHideToast()
{
    if (m_toast)
        m_toast->hide();
}

QString XunhuanMainWindow::fatScrollStyle() const
{
    return QStringLiteral(
        "QScrollBar:vertical{"
        "  background:#e6ebf2;width:28px;margin:4px 3px 4px 0;"
        "  border:none;border-radius:10px;"
        "}"
        "QScrollBar::handle:vertical{"
        "  background:#3498db;min-height:48px;border-radius:10px;margin:2px;"
        "}"
        "QScrollBar::handle:vertical:pressed{background:#1f6fb2;}"
        "QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical{"
        "  height:0;border:none;background:transparent;"
        "}"
        "QScrollBar::add-page:vertical,QScrollBar::sub-page:vertical{"
        "  background:transparent;"
        "}"
        "QScrollBar:horizontal{"
        "  background:#e6ebf2;height:24px;margin:0 4px 3px 4px;"
        "  border:none;border-radius:8px;"
        "}"
        "QScrollBar::handle:horizontal{"
        "  background:#3498db;min-width:48px;border-radius:8px;margin:2px;"
        "}"
        "QScrollBar::add-line:horizontal,QScrollBar::sub-line:horizontal{"
        "  width:0;border:none;background:transparent;"
        "}"
        "QScrollBar::add-page:horizontal,QScrollBar::sub-page:horizontal{"
        "  background:transparent;"
        "}");
}

QLabel *XunhuanMainWindow::makeVal(QWidget *parent, const QString &title)
{
    QLabel *box = new QLabel(parent);
    box->setMinimumHeight(uiS(64));
    box->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    box->setWordWrap(true);
    box->setProperty("title", title);
    box->setStyleSheet(QStringLiteral(
        "QLabel{"
        "background:#ffffff;"
        "border:1px solid #d8dee6;"
        "border-radius:%1px;"
        "padding:%2px %3px;"
        "}")
                           .arg(uiS(8))
                           .arg(uiS(12))
                           .arg(uiS(16)));
    setMetric(box, QStringLiteral("--"));
    return box;
}

QPushButton *XunhuanMainWindow::makeActionBtn(QWidget *parent, const QString &text, const char *role)
{
    QPushButton *b = new QPushButton(text, parent);
    b->setMinimumHeight(uiS(58));
    b->setMinimumWidth(uiS(140));
    b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    b->setProperty("role", QString::fromLatin1(role));
    b->setCursor(Qt::PointingHandCursor);
    /* 触屏无键盘焦点：去掉点击后的虚线框 */
    b->setFocusPolicy(Qt::NoFocus);
    b->setAutoDefault(false);
    b->setDefault(false);
    return b;
}

QPushButton *XunhuanMainWindow::makeMenuTile(QWidget *parent, const QString &text, int pageIndex)
{
    QPushButton *b = new QPushButton(text, parent);
    b->setMinimumHeight(uiS(108));
    b->setProperty("page", pageIndex);
    b->setCursor(Qt::PointingHandCursor);
    b->setFocusPolicy(Qt::NoFocus);
    b->setAutoDefault(false);
    b->setDefault(false);
    b->setStyleSheet(QStringLiteral(
        "QPushButton{"
        "background:#3498db;color:#ffffff;border:none;"
        "border-radius:%1px;font-size:%2px;font-weight:700;"
        "outline:none;"
        "}"
        "QPushButton:focus{outline:none;background:#2980b9;}"
        "QPushButton:pressed{background:#1f6fb2;}")
                         .arg(uiS(8))
                         .arg(uiS(24)));
    connect(b, SIGNAL(clicked()), this, SLOT(onShowPage()));
    return b;
}

void XunhuanMainWindow::goPage(int pageIndex)
{
    if (m_stack)
        m_stack->setCurrentIndex(pageIndex);
}

void XunhuanMainWindow::applyCjkFont(QWidget *w)
{
    QFont f = w->font();
    f.setFamily(QStringLiteral("Noto Sans CJK SC"));
    f.setPointSize(14);
    w->setFont(f);
}

QWidget *XunhuanMainWindow::wrapWithBack(QWidget *body, const QString &title)
{
    QWidget *page = new QWidget;
    QVBoxLayout *lay = new QVBoxLayout(page);
    lay->setContentsMargins(4, 4, 4, 4);
    lay->setSpacing(8);

    QLabel *t = new QLabel(title, page);
    t->setObjectName(QStringLiteral("pageTitle"));
    lay->addWidget(t);
    lay->addWidget(body, 1);

    QHBoxLayout *nav = new QHBoxLayout();
    nav->setSpacing(12);
    QPushButton *back = makeActionBtn(page, QStringLiteral("← 返回菜单"), "primary");
    QPushButton *home = makeActionBtn(page, QStringLiteral("⌂ 首页"), "primary");
    back->setMinimumHeight(uiS(58));
    home->setMinimumHeight(uiS(58));
    connect(back, SIGNAL(clicked()), this, SLOT(onBackToMenu()));
    connect(home, SIGNAL(clicked()), this, SLOT(onBackToHome()));
    nav->addWidget(back, 1);
    nav->addWidget(home, 1);
    lay->addLayout(nav);
    return page;
}

void XunhuanMainWindow::buildUi()
{
    m_root = new QWidget(this);
    setCentralWidget(m_root);
    applyCjkFont(m_root);
    m_root->setObjectName(QStringLiteral("xunhuanRoot"));
    /* 对齐 style.qss：浅灰底 + 蓝主色；尺寸按 BOARD 相对 1024×600 缩放 */
    m_root->setStyleSheet(QStringLiteral(
        "QWidget#xunhuanRoot{"
        "background:#f0f2f5;"
        "color:#2c3e50;"
        "font-family:'Microsoft YaHei','Noto Sans CJK SC',sans-serif;"
        "}"
        "QPushButton{"
        "background:#3498db;color:#ffffff;border:none;"
        "border-radius:%1px;min-height:%2px;padding:%3px %4px;"
        "font-size:%5px;font-weight:700;"
        "outline:none;"
        "}"
        "QPushButton:focus{outline:none;background:#2980b9;}"
        "QPushButton:pressed{background:#1f6fb2;}"
        "QPushButton[role='danger']{background:#e74c3c;}"
        "QPushButton[role='danger']:focus{background:#c0392b;}"
        "QPushButton[role='danger']:pressed{background:#a93226;}"
        "QPushButton[role='warn']{background:#f0a04b;}"
        "QPushButton[role='warn']:focus{background:#e67e22;}"
        "QPushButton[role='warn']:pressed{background:#d68910;}"
        "QPushButton[role='primary']{background:#3498db;}"
        "QPushButton[role='primary']:focus{background:#2980b9;}"
        "QPushButton[role='primary']:pressed{background:#1f6fb2;}"
        "QPushButton:disabled,"
        "QPushButton[role='primary']:disabled,"
        "QPushButton[role='warn']:disabled,"
        "QPushButton[role='danger']:disabled{"
        "background:#e6ebf2;color:#95a5a6;border:1px solid #d8dee6;"
        "}"
        "QLineEdit{"
        "background:#ffffff;border:1px solid #b9c6d4;border-radius:%1px;"
        "padding:%3px %6px;font-size:%7px;color:#2c3e50;min-height:%8px;"
        "}"
        "QLineEdit:disabled{"
        "background:#eef2f7;color:#95a5a6;border-color:#d8dee6;"
        "}"
        "QLabel#pageTitle{font-size:%9px;font-weight:800;color:#1f6fb2;padding:2px 0;}"
        "QLabel#statusChip{"
        "background:#ffffff;border:1px solid #d8dee6;border-radius:%10px;"
        "padding:%11px %12px;font-size:%13px;color:#34495e;"
        "}"
        "QFrame#panel{"
        "background:#ffffff;border:1px solid #d8dee6;border-radius:%1px;"
        "}")
                              .arg(uiS(8))
                              .arg(uiS(58))
                              .arg(uiS(10))
                              .arg(uiS(16))
                              .arg(uiS(18))
                              .arg(uiS(14))
                              .arg(uiS(20))
                              .arg(uiS(52))
                              .arg(uiS(24))
                              .arg(uiS(6))
                              .arg(uiS(6))
                              .arg(uiS(10))
                              .arg(uiS(15)));

    QVBoxLayout *rootLay = new QVBoxLayout(m_root);
    rootLay->setContentsMargins(uiS(10), uiS(8), uiS(10), uiS(10));
    rootLay->setSpacing(uiS(8));

    QFrame *topBar = new QFrame(m_root);
    topBar->setObjectName(QStringLiteral("panel"));
    QHBoxLayout *top = new QHBoxLayout(topBar);
    top->setContentsMargins(uiS(14), uiS(10), uiS(14), uiS(10));
    top->setSpacing(uiS(10));

    m_lblBrand = new QLabel(QStringLiteral("循环测流 RTU"), topBar);
    m_lblBrand->setStyleSheet(QStringLiteral(
        "font-size:%1px;font-weight:800;color:#1f6fb2;letter-spacing:1px;")
                                  .arg(uiS(26)));
    m_lblBrand->setCursor(Qt::PointingHandCursor);
    m_lblBrand->setToolTip(QStringLiteral("点击返回首页"));
    m_lblBrand->installEventFilter(this);
    m_lblClock = new QLabel(QStringLiteral("--"), topBar);
    m_lblStation = new QLabel(QStringLiteral("站 --"), topBar);
    m_lblDrive = new QLabel(QStringLiteral("DRIVE --"), topBar);
    m_lblCenter = new QLabel(QStringLiteral("4G --"), topBar);
    m_lblSichuan = new QLabel(QStringLiteral("AMS --"), topBar);
    m_lblClock->setObjectName(QStringLiteral("statusChip"));
    m_lblStation->setObjectName(QStringLiteral("statusChip"));
    m_lblDrive->setObjectName(QStringLiteral("statusChip"));
    m_lblCenter->setObjectName(QStringLiteral("statusChip"));
    m_lblSichuan->setObjectName(QStringLiteral("statusChip"));

    top->addWidget(m_lblBrand);
    top->addStretch();
    top->addWidget(m_lblStation);
    top->addWidget(m_lblDrive);
    top->addWidget(m_lblCenter);
    top->addWidget(m_lblSichuan);
    top->addWidget(m_lblClock);
    rootLay->addWidget(topBar);

    m_stack = new QStackedWidget(m_root);
    m_stack->setStyleSheet(QStringLiteral("QStackedWidget{background:transparent;}"));
    rootLay->addWidget(m_stack, 1);

    m_stack->addWidget(buildHomePage());
    m_stack->addWidget(buildMenuPage());

    /* 自动测流页自带底栏返回，不再套顶栏返回 */
    m_stack->addWidget(buildAutoPage());

    QWidget *manBody = buildManualPage();
    m_stack->addWidget(wrapWithBack(manBody, QStringLiteral("手动控制")));

    QWidget *senBody = buildSensorPage();
    m_stack->addWidget(wrapWithBack(senBody, QStringLiteral("传感器")));

    m_stack->addWidget(buildConfigPage());

    QWidget *sysBody = buildSystemPage();
    m_stack->addWidget(wrapWithBack(
        sysBody,
        QStringLiteral("系统  %1").arg(QString::fromLatin1(XUNHUAN_APP_VERSION))));

    m_stack->setCurrentIndex(PAGE_HOME);
    setFixedSize(BoardGeometry::width(), BoardGeometry::height());

    m_toast = new QLabel(m_root);
    m_toast->setAlignment(Qt::AlignCenter);
    m_toast->setWordWrap(true);
    m_toast->setStyleSheet(QStringLiteral(
        "QLabel{background:rgba(44,62,80,230);color:#ffffff;"
        "border:1px solid #1f6fb2;border-radius:%1px;"
        "padding:%2px %3px;font-size:%4px;font-weight:700;}")
                               .arg(uiS(8))
                               .arg(uiS(14))
                               .arg(uiS(18))
                               .arg(uiS(18)));
    m_toast->hide();
}

QWidget *XunhuanMainWindow::buildHomePage()
{
    QWidget *page = new QWidget;
    QVBoxLayout *lay = new QVBoxLayout(page);
    lay->setContentsMargins(0, 2, 0, 0);
    lay->setSpacing(8);

    QHBoxLayout *mid = new QHBoxLayout();
    mid->setSpacing(12);

    m_sectionView = new SectionView(page);
    mid->addWidget(m_sectionView, 5);

    QFrame *side = new QFrame(page);
    side->setObjectName(QStringLiteral("panel"));
    QVBoxLayout *sideLay = new QVBoxLayout(side);
    sideLay->setContentsMargins(uiS(10), uiS(10), uiS(10), uiS(10));
    sideLay->setSpacing(uiS(8));
    /* 主数据四行均分高度；电压单独横排，避免七个框叠在一起挤 */
    auto mkHome = [this](QWidget *parent, const QString &title) -> QLabel * {
        QLabel *box = makeVal(parent, title);
        box->setProperty("compactMetric", true);
        box->setWordWrap(false);
        box->setMinimumHeight(uiS(40));
        box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        box->setAlignment(Qt::AlignVCenter | Qt::AlignLeft);
        setMetric(box, QStringLiteral("--"));
        return box;
    };
    m_homeWater = mkHome(side, QStringLiteral("水位 (m)"));
    m_homeMeasure = mkHome(side, QStringLiteral("测流状态"));
    m_homeCar = mkHome(side, QStringLiteral("行车位置 (m)"));
    m_homeFish = mkHome(side, QStringLiteral("铅鱼高度 (m)"));
    m_homeVolRtu = mkHome(side, QStringLiteral("RTU (V)"));
    m_homeVolDrive = mkHome(side, QStringLiteral("控制主机 (V)"));
    sideLay->addWidget(m_homeWater, 1);
    sideLay->addWidget(m_homeMeasure, 1);
    sideLay->addWidget(m_homeCar, 1);
    sideLay->addWidget(m_homeFish, 1);
    QHBoxLayout *volRow = new QHBoxLayout();
    volRow->setSpacing(uiS(8));
    volRow->addWidget(m_homeVolRtu, 1);
    volRow->addWidget(m_homeVolDrive, 1);
    sideLay->addLayout(volRow, 1);
    mid->addWidget(side, 3);
    lay->addLayout(mid, 1);

    m_editWater = new QLineEdit(page);
    m_editWater->setPlaceholderText(QStringLiteral("点击输入水位 (m)，确定后自动下发"));
    m_editWater->setReadOnly(true); /* 触屏无输入法，点开数字键盘 */
    m_editWater->setFocusPolicy(Qt::NoFocus);
    m_editWater->installEventFilter(this);
    registerBizAction(m_editWater);
    lay->addWidget(m_editWater);

    m_waterHint = new QLabel(QStringLiteral("水位范围 %1 ~ %2 m")
                                 .arg(kWaterMinM, 0, 'f', 2)
                                 .arg(kWaterMaxM, 0, 'f', 2), page);
    m_waterHint->setStyleSheet(QStringLiteral("color:#7f8c8d;font-size:%1px;padding-left:4px;")
                                   .arg(uiS(13)));
    lay->addWidget(m_waterHint);

    QHBoxLayout *act = new QHBoxLayout();
    act->setSpacing(10);
    QPushButton *btnAdd = makeActionBtn(page, QStringLiteral("自动加测"), "primary");
    QPushButton *btnStop = makeActionBtn(page, QStringLiteral("急停"), "danger");
    QPushButton *btnMenu = makeActionBtn(page, QStringLiteral("功能菜单"), "warn");
    btnMenu->setProperty("page", PAGE_MENU);
    connect(btnAdd, SIGNAL(clicked()), this, SLOT(onAddMeasure()));
    connect(btnStop, SIGNAL(clicked()), this, SLOT(onEmergencyStop()));
    connect(btnMenu, SIGNAL(clicked()), this, SLOT(onShowPage()));
    registerBizAction(btnAdd);
    registerBizAction(btnStop);
    act->addWidget(btnAdd, 2);
    act->addWidget(btnStop, 2);
    act->addWidget(btnMenu, 2);
    lay->addLayout(act);
    return page;
}

QWidget *XunhuanMainWindow::buildMenuPage()
{
    QWidget *page = new QWidget;
    QVBoxLayout *lay = new QVBoxLayout(page);
    lay->setContentsMargins(4, 4, 4, 4);
    lay->setSpacing(10);

    QLabel *t = new QLabel(QStringLiteral("功能菜单"), page);
    t->setObjectName(QStringLiteral("pageTitle"));
    lay->addWidget(t);
    lay->addStretch(1);

    QGridLayout *g = new QGridLayout();
    g->setHorizontalSpacing(uiS(12));
    g->setVerticalSpacing(uiS(12));
    g->setColumnStretch(0, 1);
    g->setColumnStretch(1, 1);
    g->setColumnStretch(2, 1);
    QPushButton *tiles[] = {
        makeMenuTile(page, QStringLiteral("自动测流"), PAGE_AUTO),
        makeMenuTile(page, QStringLiteral("手动控制"), PAGE_MANUAL),
        makeMenuTile(page, QStringLiteral("传感器"), PAGE_SENSOR),
        makeMenuTile(page, QStringLiteral("配置文件"), PAGE_CONFIG),
        makeMenuTile(page, QStringLiteral("系统"), PAGE_SYSTEM),
        makeMenuTile(page, QStringLiteral("返回首页"), PAGE_HOME)
    };
    for (int i = 0; i < 6; ++i) {
        tiles[i]->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        tiles[i]->setFixedHeight(uiS(108));
        g->addWidget(tiles[i], i / 3, i % 3);
    }
    lay->addLayout(g);
    return page;
}

QWidget *XunhuanMainWindow::buildAutoPage()
{
    /* 顶栏略收、表格行均分纵向空间，避免「上大下挤」 */
    QWidget *page = new QWidget;
    QVBoxLayout *lay = new QVBoxLayout(page);
    lay->setContentsMargins(uiS(4), uiS(2), uiS(4), uiS(4));
    lay->setSpacing(uiS(6));

    QLabel *title = new QLabel(QStringLiteral("自动测流详情"), page);
    title->setObjectName(QStringLiteral("pageTitle"));
    lay->addWidget(title);

    QHBoxLayout *hero = new QHBoxLayout();
    hero->setSpacing(uiS(10));
    m_valWater = makeVal(page, QStringLiteral("水位 (m)"));
    m_valMeasure = makeVal(page, QStringLiteral("测流状态"));
    m_valWater->setProperty("compactMetric", true);
    m_valMeasure->setProperty("compactMetric", true);
    m_valWater->setMinimumHeight(uiS(64));
    m_valMeasure->setMinimumHeight(uiS(64));
    m_valWater->setMaximumHeight(uiS(72));
    m_valMeasure->setMaximumHeight(uiS(72));
    m_valWater->setWordWrap(false);
    m_valMeasure->setWordWrap(false);
    m_valWater->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    m_valMeasure->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    m_valWater->setAlignment(Qt::AlignVCenter | Qt::AlignLeft);
    m_valMeasure->setAlignment(Qt::AlignVCenter | Qt::AlignLeft);
    setMetric(m_valWater, QStringLiteral("--"));
    setMetric(m_valMeasure, QStringLiteral("--"));
    hero->addWidget(m_valWater, 1);
    hero->addWidget(m_valMeasure, 1);
    lay->addLayout(hero);

    QFrame *table = new QFrame(page);
    table->setObjectName(QStringLiteral("panel"));
    QGridLayout *g = new QGridLayout(table);
    g->setContentsMargins(uiS(10), uiS(8), uiS(10), uiS(8));
    g->setHorizontalSpacing(uiS(8));
    g->setVerticalSpacing(uiS(4));
    g->setColumnStretch(0, 3);
    g->setColumnStretch(1, 2);
    g->setColumnStretch(2, 2);
    g->setRowStretch(0, 0);

    QLabel *h0 = new QLabel(QStringLiteral("项目"), table);
    QLabel *h1 = new QLabel(QStringLiteral("往程"), table);
    QLabel *h2 = new QLabel(QStringLiteral("返程"), table);
    h0->setStyleSheet(QStringLiteral("color:#7f8c8d;font-size:%1px;").arg(uiS(15)));
    h1->setStyleSheet(QStringLiteral("color:#27ae60;font-size:%1px;font-weight:800;").arg(uiS(16)));
    h2->setStyleSheet(QStringLiteral("color:#e74c3c;font-size:%1px;font-weight:800;").arg(uiS(16)));
    h1->setAlignment(Qt::AlignCenter);
    h2->setAlignment(Qt::AlignCenter);
    g->addWidget(h0, 0, 0);
    g->addWidget(h1, 0, 1);
    g->addWidget(h2, 0, 2);

    const QString names[] = {
        QStringLiteral("垂线数"),
        QStringLiteral("平均流速 (m/s)"),
        QStringLiteral("过水面积 (m²)"),
        QStringLiteral("最小水深 (m)"),
        QStringLiteral("最大水深 (m)"),
        QStringLiteral("平均水深 (m)"),
        QStringLiteral("ADCP流量 (m³/s)")
    };
    const QString cellCss = QStringLiteral(
        "QLabel{"
        "background:#f7f9fc;"
        "border:1px solid #d8dee6;"
        "border-radius:%1px;"
        "padding:%2px %3px;"
        "color:#2c3e50;"
        "font-size:%4px;"
        "font-weight:700;"
        "}")
                                 .arg(uiS(6))
                                 .arg(uiS(4))
                                 .arg(uiS(8))
                                 .arg(uiS(18));
    for (int i = 0; i < 7; ++i) {
        QLabel *name = new QLabel(names[i], table);
        name->setStyleSheet(QStringLiteral("color:#5a6b7c;font-size:%1px;padding-left:4px;")
                                .arg(uiS(15)));
        name->setMinimumHeight(uiS(32));
        name->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Expanding);

        m_go[i] = new QLabel(QStringLiteral("--"), table);
        m_back[i] = new QLabel(QStringLiteral("--"), table);
        m_go[i]->setStyleSheet(cellCss);
        m_back[i]->setStyleSheet(cellCss);
        m_go[i]->setAlignment(Qt::AlignCenter);
        m_back[i]->setAlignment(Qt::AlignCenter);
        m_go[i]->setMinimumHeight(uiS(34));
        m_back[i]->setMinimumHeight(uiS(34));
        m_go[i]->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        m_back[i]->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        m_go[i]->setProperty("plainValue", true);
        m_back[i]->setProperty("plainValue", true);

        g->addWidget(name, i + 1, 0);
        g->addWidget(m_go[i], i + 1, 1);
        g->addWidget(m_back[i], i + 1, 2);
        g->setRowStretch(i + 1, 1);
    }
    lay->addWidget(table, 1);

    QHBoxLayout *bottom = new QHBoxLayout();
    bottom->setSpacing(uiS(10));
    QPushButton *back = makeActionBtn(page, QStringLiteral("← 菜单"), "primary");
    QPushButton *home = makeActionBtn(page, QStringLiteral("⌂ 首页"), "primary");
    QPushButton *btnAdd = makeActionBtn(page, QStringLiteral("自动加测"), "primary");
    QPushButton *btnStop = makeActionBtn(page, QStringLiteral("急停"), "danger");
    back->setMinimumHeight(uiS(52));
    home->setMinimumHeight(uiS(52));
    btnAdd->setMinimumHeight(uiS(52));
    btnStop->setMinimumHeight(uiS(52));
    connect(back, SIGNAL(clicked()), this, SLOT(onBackToMenu()));
    connect(home, SIGNAL(clicked()), this, SLOT(onBackToHome()));
    connect(btnAdd, SIGNAL(clicked()), this, SLOT(onAddMeasure()));
    connect(btnStop, SIGNAL(clicked()), this, SLOT(onEmergencyStop()));
    registerBizAction(btnAdd);
    registerBizAction(btnStop);
    bottom->addWidget(back, 1);
    bottom->addWidget(home, 1);
    bottom->addWidget(btnAdd, 1);
    bottom->addWidget(btnStop, 1);
    lay->addLayout(bottom);
    return page;
}

QWidget *XunhuanMainWindow::buildManualPage()
{
    QWidget *page = new QWidget;
    QVBoxLayout *lay = new QVBoxLayout(page);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(10);

    auto mkMan = [this](QWidget *parent, const QString &title) -> QLabel * {
        QLabel *box = makeVal(parent, title);
        box->setProperty("compactMetric", true);
        /* 不要锁死高度：放大后的数值会被 54px 上限裁掉 */
        box->setMinimumHeight(uiS(72));
        box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
        box->setAlignment(Qt::AlignVCenter | Qt::AlignLeft);
        box->setWordWrap(false);
        setMetric(box, QStringLiteral("--"));
        return box;
    };
    auto mkJogGroup = [](QWidget *parent, const QString &title) -> QFrame * {
        QFrame *frame = new QFrame(parent);
        frame->setObjectName(QStringLiteral("panel"));
        frame->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        QVBoxLayout *vl = new QVBoxLayout(frame);
        vl->setContentsMargins(uiS(12), uiS(10), uiS(12), uiS(12));
        vl->setSpacing(uiS(10));
        QLabel *h = new QLabel(title, frame);
        h->setStyleSheet(QStringLiteral("color:#1f6fb2;font-size:%1px;font-weight:800;")
                             .arg(uiS(18)));
        vl->addWidget(h);
        return frame;
    };

    /* 5 项均分：上三下二，下行两格拉满，避免右侧空洞 */
    QGridLayout *g = new QGridLayout();
    g->setHorizontalSpacing(8);
    g->setVerticalSpacing(8);
    g->setColumnStretch(0, 1);
    g->setColumnStretch(1, 1);
    g->setColumnStretch(2, 1);
    m_manCar = mkMan(page, QStringLiteral("行车位置 (m)"));
    m_manFish = mkMan(page, QStringLiteral("铅鱼高度 (m)"));
    m_manIn = mkMan(page, QStringLiteral("入水深度 (m)"));
    m_manCarSpd = mkMan(page, QStringLiteral("车速 (m/s)"));
    m_manFishSpd = mkMan(page, QStringLiteral("升降速度 (m/s)"));
    g->addWidget(m_manCar, 0, 0);
    g->addWidget(m_manFish, 0, 1);
    g->addWidget(m_manIn, 0, 2);
    g->addWidget(m_manCarSpd, 1, 0);
    g->addWidget(m_manFishSpd, 1, 1, 1, 2);
    lay->addLayout(g);

    /* 行车 / 铅鱼分组点动，吃掉中间空白 */
    QHBoxLayout *jogRow = new QHBoxLayout();
    jogRow->setSpacing(10);

    QFrame *carGroup = mkJogGroup(page, QStringLiteral("行车点动  ±0.5 m"));
    QHBoxLayout *carBtns = new QHBoxLayout();
    carBtns->setSpacing(10);
    QPushButton *btnLeft = makeActionBtn(carGroup, QStringLiteral("← 后退"), "primary");
    QPushButton *btnRight = makeActionBtn(carGroup, QStringLiteral("前进 →"), "primary");
    btnLeft->setMinimumHeight(uiS(72));
    btnRight->setMinimumHeight(uiS(72));
    btnLeft->setMinimumWidth(0);
    btnRight->setMinimumWidth(0);
    btnLeft->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    btnRight->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    connect(btnLeft, SIGNAL(clicked()), this, SLOT(onJogCarLeft()));
    connect(btnRight, SIGNAL(clicked()), this, SLOT(onJogCarRight()));
    registerBizAction(btnLeft);
    registerBizAction(btnRight);
    carBtns->addWidget(btnLeft, 1);
    carBtns->addWidget(btnRight, 1);
    qobject_cast<QVBoxLayout *>(carGroup->layout())->addLayout(carBtns, 1);

    QFrame *fishGroup = mkJogGroup(page, QStringLiteral("铅鱼点动  ±0.2 m"));
    QHBoxLayout *fishBtns = new QHBoxLayout();
    fishBtns->setSpacing(10);
    QPushButton *btnUp = makeActionBtn(fishGroup, QStringLiteral("↑ 上升"), "primary");
    QPushButton *btnDown = makeActionBtn(fishGroup, QStringLiteral("下降 ↓"), "primary");
    btnUp->setMinimumHeight(uiS(72));
    btnDown->setMinimumHeight(uiS(72));
    btnUp->setMinimumWidth(0);
    btnDown->setMinimumWidth(0);
    btnUp->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    btnDown->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    connect(btnUp, SIGNAL(clicked()), this, SLOT(onJogFishUp()));
    connect(btnDown, SIGNAL(clicked()), this, SLOT(onJogFishDown()));
    registerBizAction(btnUp);
    registerBizAction(btnDown);
    fishBtns->addWidget(btnUp, 1);
    fishBtns->addWidget(btnDown, 1);
    qobject_cast<QVBoxLayout *>(fishGroup->layout())->addLayout(fishBtns, 1);

    jogRow->addWidget(carGroup, 1);
    jogRow->addWidget(fishGroup, 1);
    lay->addLayout(jogRow, 1);

    QHBoxLayout *act = new QHBoxLayout();
    act->setSpacing(12);
    QPushButton *btnRetract = makeActionBtn(page, QStringLiteral("自动收起"), "primary");
    QPushButton *btnReturn = makeActionBtn(page, QStringLiteral("自动返回"), "warn");
    QPushButton *btnStop = makeActionBtn(page, QStringLiteral("紧急停止"), "danger");
    btnRetract->setMinimumHeight(uiS(56));
    btnReturn->setMinimumHeight(uiS(56));
    btnStop->setMinimumHeight(uiS(56));
    connect(btnRetract, SIGNAL(clicked()), this, SLOT(onAutoRetract()));
    connect(btnReturn, SIGNAL(clicked()), this, SLOT(onAutoReturn()));
    connect(btnStop, SIGNAL(clicked()), this, SLOT(onEmergencyStop()));
    registerBizAction(btnRetract);
    registerBizAction(btnReturn);
    registerBizAction(btnStop);
    act->addWidget(btnRetract, 1);
    act->addWidget(btnReturn, 1);
    act->addWidget(btnStop, 1);
    lay->addLayout(act);
    return page;
}

QWidget *XunhuanMainWindow::buildSensorPage()
{
    QWidget *page = new QWidget;
    QVBoxLayout *lay = new QVBoxLayout(page);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(uiS(10));

    /* 单行紧凑指标；大屏取消死高度上限，让格子纵向撑满 */
    auto mkCompact = [this](QWidget *parent, const QString &title) -> QLabel * {
        QLabel *box = makeVal(parent, title);
        box->setProperty("compactMetric", true);
        box->setMinimumHeight(uiS(56));
        box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        box->setAlignment(Qt::AlignVCenter | Qt::AlignLeft);
        box->setWordWrap(false);
        setMetric(box, QStringLiteral("--"));
        return box;
    };
    auto mkCol = [](QWidget *parent, const QString &title) -> QFrame * {
        QFrame *col = new QFrame(parent);
        col->setObjectName(QStringLiteral("panel"));
        col->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        QVBoxLayout *vl = new QVBoxLayout(col);
        vl->setContentsMargins(uiS(12), uiS(12), uiS(12), uiS(12));
        vl->setSpacing(uiS(10));
        QLabel *h = new QLabel(title, col);
        h->setStyleSheet(QStringLiteral("color:#1f6fb2;font-size:%1px;font-weight:800;")
                             .arg(uiS(20)));
        vl->addWidget(h);
        return col;
    };

    /* 顶栏：共用位置横排铺满 */
    QFrame *sharedBar = new QFrame(page);
    sharedBar->setObjectName(QStringLiteral("panel"));
    QHBoxLayout *shared = new QHBoxLayout(sharedBar);
    shared->setContentsMargins(uiS(12), uiS(10), uiS(12), uiS(10));
    shared->setSpacing(uiS(12));
    QLabel *sharedTag = new QLabel(QStringLiteral("共用"), sharedBar);
    sharedTag->setStyleSheet(QStringLiteral("color:#7f8c8d;font-size:%1px;font-weight:700;")
                                 .arg(uiS(16)));
    m_senCar = mkCompact(sharedBar, QStringLiteral("行车 (m)"));
    m_senFish = mkCompact(sharedBar, QStringLiteral("铅鱼 (m)"));
    m_senIn = mkCompact(sharedBar, QStringLiteral("入水 (m)"));
    shared->addWidget(sharedTag);
    shared->addWidget(m_senCar, 1);
    shared->addWidget(m_senFish, 1);
    shared->addWidget(m_senIn, 1);
    lay->addWidget(sharedBar);

    /* 四列并排；数据框均分纵向空间 */
    QHBoxLayout *cols = new QHBoxLayout();
    cols->setSpacing(uiS(12));

    QFrame *radar = mkCol(page, QStringLiteral("雷达"));
    {
        QVBoxLayout *vl = qobject_cast<QVBoxLayout *>(radar->layout());
        m_senRadarSpeed = mkCompact(radar, QStringLiteral("垂线流速"));
        m_senRadarAngle = mkCompact(radar, QStringLiteral("角度 °"));
        m_senRadarSignal = mkCompact(radar, QStringLiteral("信号强度"));
        m_senRadarFlow = mkCompact(radar, QStringLiteral("最终流量"));
        vl->addWidget(m_senRadarSpeed, 1);
        vl->addWidget(m_senRadarAngle, 1);
        vl->addWidget(m_senRadarSignal, 1);
        vl->addWidget(m_senRadarFlow, 1);
    }
    cols->addWidget(radar, 1);

    QFrame *rot = mkCol(page, QStringLiteral("转子"));
    {
        QVBoxLayout *vl = qobject_cast<QVBoxLayout *>(rot->layout());
        m_senRotSpeed = mkCompact(rot, QStringLiteral("垂线流速"));
        m_senRotSignal = mkCompact(rot, QStringLiteral("信号数"));
        m_senRotFlow = mkCompact(rot, QStringLiteral("最终流量"));
        vl->addWidget(m_senRotSpeed, 1);
        vl->addWidget(m_senRotSignal, 1);
        vl->addWidget(m_senRotFlow, 1);
    }
    cols->addWidget(rot, 1);

    QFrame *adcp = mkCol(page, QStringLiteral("ADCP"));
    {
        QVBoxLayout *vl = qobject_cast<QVBoxLayout *>(adcp->layout());
        m_senAdcpVert = mkCompact(adcp, QStringLiteral("垂线流速"));
        m_senAdcpGo = mkCompact(adcp, QStringLiteral("往程流量"));
        m_senAdcpBack = mkCompact(adcp, QStringLiteral("返程流量"));
        vl->addWidget(m_senAdcpVert, 1);
        vl->addWidget(m_senAdcpGo, 1);
        vl->addWidget(m_senAdcpBack, 1);
    }
    cols->addWidget(adcp, 1);

    QFrame *sed = mkCol(page, QStringLiteral("泥沙"));
    {
        QVBoxLayout *vl = qobject_cast<QVBoxLayout *>(sed->layout());
        m_senSediment = mkCompact(sed, QStringLiteral("泥沙含量"));
        vl->addWidget(m_senSediment, 1);
    }
    cols->addWidget(sed, 1);

    lay->addLayout(cols, 1);
    return page;
}

void XunhuanMainWindow::setStatusChip(QLabel *chip, const QString &text, const QString &color)
{
    if (!chip)
        return;
    chip->setText(text);
    chip->setStyleSheet(QStringLiteral(
        "QLabel{"
        "background:#ffffff;border:1px solid #d8dee6;border-radius:%1px;"
        "padding:%2px %3px;font-size:%4px;font-weight:700;color:%5;"
        "}")
                            .arg(uiS(6))
                            .arg(uiS(6))
                            .arg(uiS(10))
                            .arg(uiS(15))
                            .arg(color));
}

QLineEdit *XunhuanMainWindow::makeCfgEdit(QWidget *parent, const QString &keypadKind)
{
    QLineEdit *e = new QLineEdit(parent);
    e->setReadOnly(true);
    e->setFocusPolicy(Qt::NoFocus);
    e->setProperty("cfgKeypad", keypadKind);
    e->installEventFilter(this);
    e->setMinimumHeight(48);
    e->setStyleSheet(QStringLiteral(
        "QLineEdit{background:#ffffff;border:1px solid #b9c6d4;border-radius:8px;"
        "padding:8px 12px;font-size:18px;color:#2c3e50;}"));
    return e;
}

QWidget *XunhuanMainWindow::makeCfgTabPage()
{
    QScrollArea *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setStyleSheet(QStringLiteral(
        "QScrollArea{background:transparent;border:none;}"
        "QScrollArea > QWidget > QWidget{background:transparent;}")
        + fatScrollStyle());
    if (scroll->viewport())
        scroll->viewport()->setStyleSheet(QStringLiteral("background:transparent;"));

    QFrame *form = new QFrame;
    form->setObjectName(QStringLiteral("panel"));
    form->setStyleSheet(QStringLiteral(
        "QFrame#panel{background:#ffffff;border:1px solid #d8dee6;border-radius:8px;}"));
    QGridLayout *g = new QGridLayout(form);
    g->setContentsMargins(12, 10, 12, 10);
    g->setHorizontalSpacing(12);
    g->setVerticalSpacing(8);
    g->setColumnStretch(0, 2);
    g->setColumnStretch(1, 3);
    scroll->setWidget(form);
    return scroll;
}

static QGridLayout *cfgTabGrid(QWidget *scrollWidget)
{
    QScrollArea *sa = qobject_cast<QScrollArea *>(scrollWidget);
    if (!sa || !sa->widget())
        return 0;
    return qobject_cast<QGridLayout *>(sa->widget()->layout());
}

QLineEdit *XunhuanMainWindow::addCfgRow(QGridLayout *g, QWidget *parent, int row,
                                       const QString &label, const QString &key,
                                       const QString &kind)
{
    QLabel *lb = new QLabel(label + QStringLiteral(" (") + key + QStringLiteral(")"), parent);
    lb->setStyleSheet(QStringLiteral("color:#34495e;font-size:15px;"));
    lb->setWordWrap(true);
    QLineEdit *e = makeCfgEdit(parent, kind);
    e->setProperty("cfgKey", key);
    e->setProperty("cfgTitle", label);
    m_cfgEdits.insert(key, e);
    g->addWidget(lb, row, 0);
    g->addWidget(e, row, 1);
    return e;
}

QPushButton *XunhuanMainWindow::addCfgToggleRow(QGridLayout *g, QWidget *parent, int row,
                                               const QString &label, const QString &key)
{
    QLabel *lb = new QLabel(label + QStringLiteral(" (") + key + QStringLiteral(")"), parent);
    lb->setStyleSheet(QStringLiteral("color:#34495e;font-size:15px;"));
    lb->setWordWrap(true);
    QPushButton *btn = makeActionBtn(parent, QStringLiteral("未启用（点此开启）"), "primary");
    btn->setMinimumHeight(48);
    btn->setProperty("cfgKey", key);
    btn->setProperty("cfgTitle", label);
    btn->setProperty("toggleOn", 0);
    syncCfgToggleBtn(btn);
    connect(btn, SIGNAL(clicked()), this, SLOT(onToggleCfgField()));
    m_cfgToggles.insert(key, btn);
    g->addWidget(lb, row, 0);
    g->addWidget(btn, row, 1);
    return btn;
}

QWidget *XunhuanMainWindow::buildConfigPage()
{
    QWidget *page = new QWidget;
    QVBoxLayout *lay = new QVBoxLayout(page);
    lay->setContentsMargins(4, 4, 4, 4);
    lay->setSpacing(6);

    QLabel *title = new QLabel(QStringLiteral("配置文件"), page);
    title->setObjectName(QStringLiteral("pageTitle"));
    lay->addWidget(title);

    m_cfgPath = new QLabel(QStringLiteral("RTU 配置：tyls.conf_rtu（只读全文）"), page);
    m_cfgPath->setStyleSheet(QStringLiteral("color:#7f8c8d;font-size:13px;"));
    m_cfgPath->setWordWrap(true);
    lay->addWidget(m_cfgPath);

    m_cfgStack = new QStackedWidget(page);
    m_cfgStack->setStyleSheet(QStringLiteral("QStackedWidget{background:transparent;}"));

    /* —— 默认：整文件只读 —— */
    QWidget *viewPage = new QWidget;
    viewPage->setStyleSheet(QStringLiteral("background:transparent;"));
    QVBoxLayout *viewLay = new QVBoxLayout(viewPage);
    viewLay->setContentsMargins(0, 0, 0, 0);
    viewLay->setSpacing(0);
    m_cfgView = new QTextEdit(viewPage);
    m_cfgView->setReadOnly(true);
    m_cfgView->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
    m_cfgView->setStyleSheet(QStringLiteral(
        "QTextEdit{background:#ffffff;color:#2c3e50;border:1px solid #d8dee6;"
        "border-radius:8px;font-family:monospace;font-size:13px;padding:8px;}")
        + fatScrollStyle());
    viewLay->addWidget(m_cfgView, 1);
    m_cfgStack->addWidget(viewPage);

    /* —— 修改：多 Tab 表单 —— */
    m_cfgEdits.clear();
    m_cfgToggles.clear();
    m_cfgTabs = new QTabWidget;
    m_cfgTabs->setStyleSheet(QStringLiteral(
        "QTabWidget::pane{border:1px solid #d8dee6;background:#ffffff;border-radius:8px;top:-1px;}"
        "QTabBar::tab{background:#e6ebf2;color:#34495e;min-width:110px;min-height:42px;"
        "padding:6px 10px;font-size:14px;font-weight:700;border:1px solid #d8dee6;"
        "border-bottom:none;border-top-left-radius:8px;border-top-right-radius:8px;margin-right:3px;}"
        "QTabBar::tab:selected{background:#ffffff;color:#1f6fb2;border-bottom:2px solid #3498db;}"));

    /* 站点与串口 */
    {
        QWidget *tab = makeCfgTabPage();
        QGridLayout *g = cfgTabGrid(tab);
        QWidget *form = g->parentWidget();
        int r = 0;
        addCfgRow(g, form, r++, QStringLiteral("站码"), QStringLiteral("StationID"), QStringLiteral("text"));
        addCfgRow(g, form, r++, QStringLiteral("中心站码"), QStringLiteral("CenterStationID"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("DTU串口(0=板载4G)"), QStringLiteral("DTU"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("继电器串口"), QStringLiteral("Relay"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("水位计串口"), QStringLiteral("WaterLevel"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("ZigBee下行串口"), QStringLiteral("ZigBee_down"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("中心设备串口"), QStringLiteral("Center_Device"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("波特率1"), QStringLiteral("baudrate1"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("波特率2"), QStringLiteral("baudrate2"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("波特率3"), QStringLiteral("baudrate3"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("波特率4"), QStringLiteral("baudrate4"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("波特率5"), QStringLiteral("baudrate5"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("波特率6"), QStringLiteral("baudrate6"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("2口继电器供电地址"), QStringLiteral("Relay_2_port_power_Addr"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("2口继电器通断地址"), QStringLiteral("Relay_2_port_break_Addr"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("8口继电器地址"), QStringLiteral("Relay_8_port_Addr"), QStringLiteral("int"));
        m_cfgTabs->addTab(tab, QStringLiteral("站点与串口"));
    }

    /* 水位计 */
    {
        QWidget *tab = makeCfgTabPage();
        QGridLayout *g = cfgTabGrid(tab);
        QWidget *form = g->parentWidget();
        int r = 0;
        addCfgRow(g, form, r++, QStringLiteral("水位计从机地址"), QStringLiteral("WaterLevel_Addr"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("水位计型号"), QStringLiteral("WaterType"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("水位计基值"), QStringLiteral("WaterBase"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("待机时间(秒)"), QStringLiteral("StandbyTime"), QStringLiteral("int"));
        m_cfgTabs->addTab(tab, QStringLiteral("水位计"));
    }

    /* 网络与平台 */
    {
        QWidget *tab = makeCfgTabPage();
        QGridLayout *g = cfgTabGrid(tab);
        QWidget *form = g->parentWidget();
        int r = 0;
        addCfgRow(g, form, r++, QStringLiteral("TCP模式"), QStringLiteral("TCP_MODE"), QStringLiteral("text"));
        addCfgRow(g, form, r++, QStringLiteral("连接方式(1=IP)"), QStringLiteral("CONNECT_IP_MODE"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("平台服务器IP"), QStringLiteral("TCP_SERVER_IP"), QStringLiteral("ip"));
        addCfgRow(g, form, r++, QStringLiteral("平台服务器端口"), QStringLiteral("TCP_SERVER_PORT"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("本地端口"), QStringLiteral("TCP_LOCAL_PORT"), QStringLiteral("int"));
        addCfgToggleRow(g, form, r++, QStringLiteral("双连接模式"), QStringLiteral("TCP_DUAL_MODE"));
        addCfgRow(g, form, r++, QStringLiteral("第二连接方式"), QStringLiteral("TCP_CONNECT_MODE2"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("第二服务器地址"), QStringLiteral("TCP_SERVER_IP2"), QStringLiteral("text"));
        addCfgRow(g, form, r++, QStringLiteral("第二服务器端口"), QStringLiteral("TCP_SERVER_PORT2"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("TCP超时(秒)"), QStringLiteral("TCP_TIMEOUT_SECONDS"), QStringLiteral("int"));
        m_cfgTabs->addTab(tab, QStringLiteral("网络与平台"));
    }

    /* 四川 AMS */
    {
        QWidget *tab = makeCfgTabPage();
        QGridLayout *g = cfgTabGrid(tab);
        QWidget *form = g->parentWidget();
        int r = 0;
        addCfgToggleRow(g, form, r++, QStringLiteral("四川AMS启用"), QStringLiteral("SICHUAN_ENABLE"));
        addCfgRow(g, form, r++, QStringLiteral("四川服务器IP"), QStringLiteral("SICHUAN_SERVER_IP"), QStringLiteral("ip"));
        addCfgRow(g, form, r++, QStringLiteral("四川服务器端口"), QStringLiteral("SICHUAN_SERVER_PORT"), QStringLiteral("int"));
        addCfgRow(g, form, r++, QStringLiteral("四川站码"), QStringLiteral("SICHUAN_STATION"), QStringLiteral("text"));
        addCfgRow(g, form, r++, QStringLiteral("RNP间隔(秒)"), QStringLiteral("SICHUAN_RNP_INTERVAL"), QStringLiteral("int"));
        m_cfgTabs->addTab(tab, QStringLiteral("四川AMS"));
    }

    /* DRIVE与其它 */
    {
        QWidget *tab = makeCfgTabPage();
        QGridLayout *g = cfgTabGrid(tab);
        QWidget *form = g->parentWidget();
        int r = 0;
        addCfgRow(g, form, r++, QStringLiteral("DRIVE监听端口"), QStringLiteral("RTU_TCP_PORT"), QStringLiteral("int"));
        addCfgToggleRow(g, form, r++, QStringLiteral("DRIVE应用心跳"), QStringLiteral("RTU_TCP_HEARTBEAT"));
        addCfgRow(g, form, r++, QStringLiteral("日志级别"), QStringLiteral("SET_LOG_LEVEL"), QStringLiteral("int"));
        QLabel *hint = new QLabel(
            QStringLiteral("点输入框弹键盘；开关项点一下切换。保存后多数项需重启生效。"),
            form);
        hint->setStyleSheet(QStringLiteral("color:#7f8c8d;font-size:12px;"));
        hint->setWordWrap(true);
        g->addWidget(hint, r, 0, 1, 2);
        m_cfgTabs->addTab(tab, QStringLiteral("DRIVE与其它"));
    }

    m_cfgStack->addWidget(m_cfgTabs);
    lay->addWidget(m_cfgStack, 1);

    /* 底部按钮：查看态 / 编辑态切换 */
    m_cfgActStack = new QStackedWidget(page);

    QWidget *barView = new QWidget;
    QHBoxLayout *actView = new QHBoxLayout(barView);
    actView->setContentsMargins(0, 0, 0, 0);
    actView->setSpacing(8);
    QPushButton *btnBack = makeActionBtn(barView, QStringLiteral("← 菜单"), "primary");
    QPushButton *btnReload = makeActionBtn(barView, QStringLiteral("刷新"), "primary");
    QPushButton *btnEdit = makeActionBtn(barView, QStringLiteral("修改配置"), "primary");
    btnBack->setMinimumHeight(uiS(54));
    btnReload->setMinimumHeight(uiS(54));
    btnEdit->setMinimumHeight(uiS(54));
    connect(btnBack, SIGNAL(clicked()), this, SLOT(onBackToMenu()));
    connect(btnReload, SIGNAL(clicked()), this, SLOT(onReloadConfig()));
    connect(btnEdit, SIGNAL(clicked()), this, SLOT(onEditConfig()));
    actView->addWidget(btnBack, 1);
    actView->addWidget(btnReload, 1);
    actView->addWidget(btnEdit, 1);
    m_cfgActStack->addWidget(barView);

    QWidget *barEdit = new QWidget;
    QHBoxLayout *actEdit = new QHBoxLayout(barEdit);
    actEdit->setContentsMargins(0, 0, 0, 0);
    actEdit->setSpacing(8);
    QPushButton *btnBackView = makeActionBtn(barEdit, QStringLiteral("← 返回"), "primary");
    QPushButton *btnSave = makeActionBtn(barEdit, QStringLiteral("保存"), "primary");
    btnBackView->setMinimumHeight(uiS(54));
    btnSave->setMinimumHeight(uiS(54));
    connect(btnBackView, SIGNAL(clicked()), this, SLOT(onBackConfigView()));
    connect(btnSave, SIGNAL(clicked()), this, SLOT(onSaveConfig()));
    actEdit->addWidget(btnBackView, 1);
    actEdit->addWidget(btnSave, 1);
    m_cfgActStack->addWidget(barEdit);

    lay->addWidget(m_cfgActStack);

    showConfigMode(false);
    loadRtuConfigView();
    return page;
}

QWidget *XunhuanMainWindow::buildSystemPage()
{
    QWidget *page = new QWidget;
    QVBoxLayout *lay = new QVBoxLayout(page);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(8);

    const QString logEditStyle = QStringLiteral(
        "QTextEdit{background:#ffffff;color:#2c3e50;border:1px solid #d8dee6;"
        "border-radius:8px;font-family:monospace;font-size:12px;padding:8px;}")
        + fatScrollStyle();

    m_logTabs = new QTabWidget(page);
    m_logTabs->setStyleSheet(QStringLiteral(
        "QTabWidget::pane{border:1px solid #d8dee6;background:#ffffff;border-radius:8px;top:-1px;}"
        "QTabBar::tab{background:#e6ebf2;color:#34495e;min-width:140px;min-height:40px;"
        "padding:8px 16px;font-size:16px;font-weight:700;border:1px solid #d8dee6;"
        "border-bottom:none;border-top-left-radius:8px;border-top-right-radius:8px;margin-right:4px;}"
        "QTabBar::tab:selected{background:#ffffff;color:#1f6fb2;border-bottom:2px solid #3498db;}"));

    /* 运行日志：界面操作/会话提示，进程内内存，重启即清空 */
    QWidget *runPage = new QWidget;
    QVBoxLayout *runLay = new QVBoxLayout(runPage);
    runLay->setContentsMargins(8, 8, 8, 8);
    runLay->setSpacing(6);
    QLabel *runHint = new QLabel(QStringLiteral("本界面会话提示（重启后清空）"), runPage);
    runHint->setStyleSheet(QStringLiteral("color:#7f8c8d;font-size:13px;"));
    runLay->addWidget(runHint);
    m_log = new QTextEdit(runPage);
    m_log->setReadOnly(true);
    m_log->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
    m_log->setStyleSheet(logEditStyle);
    runLay->addWidget(m_log, 1);
    m_logTabs->addTab(runPage, QStringLiteral("运行日志"));

    /* 本地保存：log.lg 环形文件，业务 LOG() 写入 */
    QWidget *filePage = new QWidget;
    QVBoxLayout *fileLay = new QVBoxLayout(filePage);
    fileLay->setContentsMargins(8, 8, 8, 8);
    fileLay->setSpacing(6);
    m_logPath = new QLabel(QStringLiteral("尚未加载 log.lg"), filePage);
    m_logPath->setWordWrap(true);
    m_logPath->setStyleSheet(QStringLiteral("color:#7f8c8d;font-size:13px;"));
    fileLay->addWidget(m_logPath);
    m_fileLog = new QTextEdit(filePage);
    m_fileLog->setReadOnly(true);
    m_fileLog->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
    m_fileLog->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    m_fileLog->setStyleSheet(logEditStyle);
    m_fileLog->setPlainText(QStringLiteral("切换到本页或点「刷新本地日志」加载。"));
    fileLay->addWidget(m_fileLog, 1);
    m_logTabs->addTab(filePage, QStringLiteral("本地日志"));

    connect(m_logTabs, SIGNAL(currentChanged(int)), this, SLOT(onLogTabChanged(int)));
    lay->addWidget(m_logTabs, 1);

    QHBoxLayout *act = new QHBoxLayout();
    act->setSpacing(10);
    m_btnReloadLog = makeActionBtn(page, QStringLiteral("刷新本地日志"), "primary");
    QPushButton *btnExport = makeActionBtn(page, QStringLiteral("导出报表"), "primary");
    QPushButton *btnReboot = makeActionBtn(page, QStringLiteral("重启设备"), "warn");
    QPushButton *btnExit = makeActionBtn(page, QStringLiteral("退出程序"), "danger");
    m_btnReloadLog->setMinimumHeight(uiS(56));
    btnExport->setMinimumHeight(uiS(56));
    btnReboot->setMinimumHeight(uiS(56));
    btnExit->setMinimumHeight(uiS(56));
    connect(m_btnReloadLog, SIGNAL(clicked()), this, SLOT(onReloadLocalLog()));
    connect(btnExport, SIGNAL(clicked()), this, SLOT(onExportFlowReport()));
    connect(btnReboot, SIGNAL(clicked()), this, SLOT(onRebootDevice()));
    connect(btnExit, SIGNAL(clicked()), this, SLOT(onExit()));
    act->addWidget(m_btnReloadLog, 1);
    act->addWidget(btnExport, 1);
    act->addWidget(btnReboot, 1);
    act->addWidget(btnExit, 1);
    lay->addLayout(act);
    return page;
}

void XunhuanMainWindow::onExportFlowReport()
{
    FlowReportItem items[FLOW_REPORT_LIST_MAX];
    const int count = FlowReport_List(items, FLOW_REPORT_LIST_MAX);
    if (count < 0) {
        showToast(QStringLiteral("报表目录不可用"));
        return;
    }
    if (count == 0) {
        showToast(QStringLiteral("暂无报表（测流完成后才会生成）"));
        return;
    }

    QDialog dlg(this, Qt::FramelessWindowHint | Qt::Dialog);
    dlg.setModal(true);
    dlg.setFixedSize(BoardGeometry::width() - uiS(80),
                     BoardGeometry::height() - uiS(80));
    dlg.setStyleSheet(QStringLiteral(
        "QDialog{background:#ffffff;border:1px solid #d8dee6;border-radius:%1px;}"
        "QLabel#expTitle{color:#1f6fb2;font-size:%2px;font-weight:800;}"
        "QLabel#expHint{color:#7f8c8d;font-size:%3px;}"
        "QListWidget{"
        "background:#f7f9fc;border:1px solid #d8dee6;border-radius:%1px;"
        "font-size:%4px;outline:none;"
        "}"
        "QListWidget::item{min-height:%5px;padding:%6px %7px;}"
        "QListWidget::item:selected{background:#3498db;color:#ffffff;}"
        "QPushButton{"
        "background:#3498db;color:#ffffff;border:none;"
        "border-radius:%1px;min-height:%8px;font-size:%4px;font-weight:800;"
        "outline:none;"
        "}"
        "QPushButton:pressed{background:#1f6fb2;}"
        "QPushButton[role='muted']{background:#95a5a6;}"
        "QPushButton[role='warn']{background:#f39c12;}")
                          .arg(uiS(10))
                          .arg(uiS(22))
                          .arg(uiS(15))
                          .arg(uiS(18))
                          .arg(uiS(52))
                          .arg(uiS(8))
                          .arg(uiS(12))
                          .arg(uiS(56)));

    QVBoxLayout *lay = new QVBoxLayout(&dlg);
    lay->setContentsMargins(uiS(18), uiS(16), uiS(18), uiS(16));
    lay->setSpacing(uiS(10));

    QLabel *title = new QLabel(QStringLiteral("选择要导出的测次报表"), &dlg);
    title->setObjectName(QStringLiteral("expTitle"));
    lay->addWidget(title);

    QLabel *hint = new QLabel(
        QStringLiteral("每次测流完成后自动保存；可多选。共 %1 份").arg(count), &dlg);
    hint->setObjectName(QStringLiteral("expHint"));
    lay->addWidget(hint);

    QListWidget *list = new QListWidget(&dlg);
    list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    list->setFocusPolicy(Qt::NoFocus);
    for (int i = 0; i < count; ++i) {
        const QString text = QStringLiteral("%1    %2")
                                 .arg(QString::fromUtf8(items[i].display))
                                 .arg(QString::fromUtf8(items[i].name));
        QListWidgetItem *it = new QListWidgetItem(text, list);
        it->setData(Qt::UserRole, QString::fromUtf8(items[i].name));
    }
    if (list->count() > 0)
        list->setCurrentRow(0);
    lay->addWidget(list, 1);

    QHBoxLayout *row = new QHBoxLayout();
    row->setSpacing(uiS(10));
    QPushButton *btnCancel = new QPushButton(QStringLiteral("取消"), &dlg);
    QPushButton *btnAll = new QPushButton(QStringLiteral("全部导出"), &dlg);
    QPushButton *btnSel = new QPushButton(QStringLiteral("导出选中"), &dlg);
    btnCancel->setProperty("role", QStringLiteral("muted"));
    btnAll->setProperty("role", QStringLiteral("warn"));
    btnCancel->setFocusPolicy(Qt::NoFocus);
    btnAll->setFocusPolicy(Qt::NoFocus);
    btnSel->setFocusPolicy(Qt::NoFocus);
    row->addWidget(btnCancel, 1);
    row->addWidget(btnAll, 1);
    row->addWidget(btnSel, 1);
    lay->addLayout(row);

    connect(btnCancel, SIGNAL(clicked()), &dlg, SLOT(reject()));

    char msg[256];
    msg[0] = '\0';
    int copied = 0;
    bool did = false;

    connect(btnSel, &QPushButton::clicked, &dlg, [&]() {
        const QList<QListWidgetItem *> sel = list->selectedItems();
        if (sel.isEmpty()) {
            showToast(QStringLiteral("请先选择测次"));
            return;
        }
        QVector<QByteArray> owned;
        QVector<const char *> names;
        owned.reserve(sel.size());
        names.reserve(sel.size());
        for (int i = 0; i < sel.size(); ++i) {
            owned.append(sel.at(i)->data(Qt::UserRole).toString().toUtf8());
            names.append(owned.last().constData());
        }
        msg[0] = '\0';
        copied = FlowReport_ExportNamedToUsb(names.constData(), names.size(),
                                             msg, sizeof(msg));
        did = true;
        dlg.accept();
    });
    connect(btnAll, &QPushButton::clicked, &dlg, [&]() {
        msg[0] = '\0';
        copied = FlowReport_ExportToUsb(msg, sizeof(msg));
        did = true;
        dlg.accept();
    });

    const QPoint c = mapToGlobal(rect().center());
    dlg.move(c.x() - dlg.width() / 2, c.y() - dlg.height() / 2);
    if (dlg.exec() != QDialog::Accepted || !did)
        return;

    const QString tip = msg[0]
                            ? QString::fromUtf8(msg)
                            : (copied > 0 ? QStringLiteral("导出完成")
                                          : QStringLiteral("导出失败"));
    showToast(tip);
    appendUiLog(QStringLiteral("[报表] %1").arg(tip));
}

void XunhuanMainWindow::loadLocalLogView()
{
    if (!m_fileLog)
        return;

    const QString candidates[] = {
        QStringLiteral("/work/xunhuan/log.lg"),
        QStringLiteral("./log.lg"),
        QStringLiteral("log.lg")
    };

    QString used;
    QByteArray raw;
    for (int i = 0; i < 3; ++i) {
        QFile f(candidates[i]);
        if (!f.open(QIODevice::ReadOnly))
            continue;
        raw = f.readAll();
        f.close();
        used = candidates[i];
        break;
    }

    if (used.isEmpty() || raw.size() < (int)sizeof(size_t) * 2) {
        if (m_logPath)
            m_logPath->setText(QStringLiteral("未找到 log.lg"));
        m_fileLog->setPlainText(QStringLiteral("无法打开本地日志文件。\n"
                                               "尝试路径：\n"
                                               "/work/xunhuan/log.lg\n"
                                               "./log.lg"));
        return;
    }

    /* log.lg = LogHeader{head,size} + 环形数据区；按时间顺序展开后只显示最近一段 */
    const size_t headerBytes = sizeof(size_t) * 2;
    size_t head = 0;
    size_t ringSize = 0;
    memcpy(&head, raw.constData(), sizeof(size_t));
    memcpy(&ringSize, raw.constData() + sizeof(size_t), sizeof(size_t));
    if (ringSize == 0 || ringSize > (size_t)(raw.size() - (int)headerBytes))
        ringSize = (size_t)(raw.size() - (int)headerBytes);
    if (head >= ringSize)
        head = 0;

    const char *data = raw.constData() + headerBytes;
    QByteArray chrono;
    chrono.reserve((int)ringSize);
    if (head < ringSize) {
        chrono.append(data + head, (int)(ringSize - head));
        chrono.append(data, (int)head);
    }
    /* 未回绕时 [head..end) 是大段 0x00：必须 O(n) 跳过，禁止逐字节 remove */
    int start = 0;
    while (start < chrono.size() && chrono.at(start) == '\0')
        ++start;
    int end = chrono.size();
    while (end > start && chrono.at(end - 1) == '\0')
        --end;
    if (start > 0 || end < chrono.size())
        chrono = chrono.mid(start, end - start);

    const int maxShow = 180 * 1024; /* ARM 上避免一次塞满 5MB */
    QByteArray show = chrono;
    QString note;
    if (show.size() > maxShow) {
        show = show.right(maxShow);
        int nl = show.indexOf('\n');
        if (nl > 0 && nl < 200)
            show = show.mid(nl + 1);
        note = QStringLiteral("（仅显示最近约 %1 KB / 共 %2 KB）\n\n")
                   .arg(show.size() / 1024)
                   .arg(chrono.size() / 1024);
    } else {
        note = QStringLiteral("（共 %1 KB）\n\n").arg(show.size() / 1024);
    }

    if (m_logPath)
        m_logPath->setText(QStringLiteral("本地日志：") + used
                           + QStringLiteral("  · 写入位置 ") + QString::number((qulonglong)head));

    QString text = QString::fromLocal8Bit(show);
    if (text.trimmed().isEmpty())
        text = QStringLiteral("日志文件为空或尚未写入。");
    m_fileLog->setPlainText(note + text);
    m_fileLog->moveCursor(QTextCursor::End);
}

void XunhuanMainWindow::fillConfigFormFromText(const QString &text)
{
    for (QHash<QString, QLineEdit *>::iterator it = m_cfgEdits.begin();
         it != m_cfgEdits.end(); ++it) {
        if (it.value())
            it.value()->setText(confGetValue(text, it.key()));
    }
    for (QHash<QString, QPushButton *>::iterator it = m_cfgToggles.begin();
         it != m_cfgToggles.end(); ++it) {
        QPushButton *btn = it.value();
        if (!btn)
            continue;
        const int on = confGetValue(text, it.key()).trimmed().toInt();
        btn->setProperty("toggleOn", on ? 1 : 0);
        syncCfgToggleBtn(btn);
    }
}

void XunhuanMainWindow::syncCfgToggleBtn(QPushButton *btn)
{
    if (!btn)
        return;
    const int on = btn->property("toggleOn").toInt();
    btn->setText(on ? QStringLiteral("已启用（点此关闭）")
                    : QStringLiteral("未启用（点此开启）"));
    btn->setProperty("role", QStringLiteral("primary"));
    btn->setStyleSheet(QStringLiteral(
        "QPushButton{background:#ffffff;color:#2c3e50;border:1px solid #b9c6d4;"
        "border-radius:8px;min-height:48px;padding:8px 12px;"
        "font-size:18px;font-weight:400;text-align:left;outline:none;}"
        "QPushButton:pressed{background:#eef2f7;}"));
}

void XunhuanMainWindow::loadRtuConfigView()
{
    const QString candidates[] = {
        QStringLiteral("/work/xunhuan/tyls.conf_rtu"),
        QStringLiteral("./tyls.conf_rtu"),
        QStringLiteral("tyls.conf_rtu"),
        QStringLiteral("/tyls.conf_rtu")
    };

    QString used;
    QString content;
    for (int i = 0; i < 4; ++i) {
        QFile f(candidates[i]);
        if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
            continue;
        QTextStream in(&f);
        in.setCodec("UTF-8");
        content = in.readAll();
        f.close();
        used = candidates[i];
        break;
    }

    m_cfgFilePath.clear();
    if (used.isEmpty()) {
        if (m_cfgPath)
            m_cfgPath->setText(QStringLiteral("未找到 tyls.conf_rtu"));
        if (m_cfgView)
            m_cfgView->setPlainText(QStringLiteral("无法打开 RTU 配置文件。"));
        return;
    }

    m_cfgFilePath = used;
    if (m_cfgPath) {
        const bool editing = m_cfgStack && m_cfgStack->currentIndex() == 1;
        m_cfgPath->setText(QStringLiteral("RTU 配置：") + used
                           + (editing ? QStringLiteral("（分组可改，保存后需重启）")
                                      : QStringLiteral("（只读全文）")));
    }
    fillConfigFormFromText(content);
    if (m_cfgView) {
        m_cfgView->setPlainText(content);
        m_cfgView->moveCursor(QTextCursor::Start);
    }
}

void XunhuanMainWindow::showConfigMode(bool edit)
{
    if (m_cfgStack)
        m_cfgStack->setCurrentIndex(edit ? 1 : 0);
    if (m_cfgActStack)
        m_cfgActStack->setCurrentIndex(edit ? 1 : 0);
    if (m_cfgPath && !m_cfgFilePath.isEmpty()) {
        m_cfgPath->setText(QStringLiteral("RTU 配置：") + m_cfgFilePath
                           + (edit ? QStringLiteral("（分组可改，保存后需重启）")
                                   : QStringLiteral("（只读全文）")));
    }
}

bool XunhuanMainWindow::saveRtuConfigForm()
{
    if (m_cfgFilePath.isEmpty()) {
        showToast(QStringLiteral("未找到配置文件，无法保存"));
        return false;
    }
    QFile f(m_cfgFilePath);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
        showToast(QStringLiteral("无法读取配置文件"));
        return false;
    }
    QTextStream in(&f);
    in.setCodec("UTF-8");
    QString text = in.readAll();
    f.close();

    for (QHash<QString, QLineEdit *>::iterator it = m_cfgEdits.begin();
         it != m_cfgEdits.end(); ++it) {
        if (it.value())
            text = confSetValue(text, it.key(), it.value()->text().trimmed());
    }
    for (QHash<QString, QPushButton *>::iterator it = m_cfgToggles.begin();
         it != m_cfgToggles.end(); ++it) {
        QPushButton *btn = it.value();
        if (!btn)
            continue;
        const int on = btn->property("toggleOn").toInt();
        text = confSetValue(text, it.key(), QString::number(on ? 1 : 0));
    }

    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        showToast(QStringLiteral("无法写入配置文件"));
        return false;
    }
    QTextStream out(&f);
    out.setCodec("UTF-8");
    out << text;
    f.close();

    if (m_cfgView)
        m_cfgView->setPlainText(text);
    appendUiLog(QStringLiteral("已保存配置 ") + m_cfgFilePath);
    return true;
}

void XunhuanMainWindow::appendUiLog(const QString &line)
{
    if (!m_log)
        return;
    m_log->append(QDateTime::currentDateTime().toString(QStringLiteral("hh:mm:ss ")) + line);
}

void XunhuanMainWindow::setBizEnabled(bool on)
{
    m_bizOk = on;
    updateBizActionGates();
}

void XunhuanMainWindow::onStartBusiness()
{
    appendUiLog(QStringLiteral("启动 RTU 业务..."));
    onBusinessReady(Xunhuan_BusinessStart());
}

void XunhuanMainWindow::onBusinessReady(int result)
{
    if (result == 0) {
        setBizEnabled(true);
        appendUiLog(QStringLiteral("RTU 业务启动成功"));
    } else {
        setBizEnabled(false);
        appendUiLog(QStringLiteral("RTU 业务启动失败"));
    }
}

void XunhuanMainWindow::onShowPage()
{
    QObject *s = sender();
    if (!s)
        return;
    bool ok = false;
    int page = s->property("page").toInt(&ok);
    if (!ok)
        return;
    goPage(page);
    if (page == PAGE_CONFIG) {
        showConfigMode(false);
        loadRtuConfigView();
    } else if (page == PAGE_SYSTEM && m_logTabs && m_logTabs->currentIndex() == 1) {
        loadLocalLogView();
    }
}

void XunhuanMainWindow::onReloadConfig()
{
    loadRtuConfigView();
    showToast(QStringLiteral("已从文件刷新配置"));
}

void XunhuanMainWindow::onEditConfig()
{
    loadRtuConfigView();
    showConfigMode(true);
}

void XunhuanMainWindow::onBackConfigView()
{
    showConfigMode(false);
}

void XunhuanMainWindow::onToggleCfgField()
{
    QPushButton *btn = qobject_cast<QPushButton *>(sender());
    if (!btn)
        return;
    const int on = btn->property("toggleOn").toInt() ? 0 : 1;
    btn->setProperty("toggleOn", on);
    syncCfgToggleBtn(btn);
}

void XunhuanMainWindow::openCfgKeypad(QLineEdit *edit)
{
    if (!edit)
        return;
    QString title = edit->property("cfgTitle").toString();
    if (title.isEmpty())
        title = QStringLiteral("输入配置");
    NumericKeypadDialog dlg(title, edit->text(), this);
    const QPoint c = mapToGlobal(rect().center());
    dlg.move(c.x() - dlg.width() / 2, c.y() - dlg.height() / 2);
    if (dlg.exec() != QDialog::Accepted)
        return;
    edit->setText(dlg.value().trimmed());
}

void XunhuanMainWindow::onCfgFieldClicked()
{
    openCfgKeypad(qobject_cast<QLineEdit *>(sender()));
}

void XunhuanMainWindow::onSaveConfig()
{
    if (!confirmAction(QStringLiteral("保存配置"),
                       QStringLiteral("将当前分组表单写入 tyls.conf_rtu。\n"
                                      "多数项仅启动时读取，保存后需重启生效。")))
        return;
    if (!saveRtuConfigForm())
        return;
    showToast(QStringLiteral("配置已保存"));
    showConfigMode(false);
    if (confirmAction(QStringLiteral("重启设备"),
                      QStringLiteral("配置已写入。是否立即重启本机使配置生效？"))) {
        appendUiLog(QStringLiteral("保存配置后重启..."));
        XunhuanUi_Reboot();
    }
}

void XunhuanMainWindow::onReloadLocalLog()
{
    if (m_logTabs)
        m_logTabs->setCurrentIndex(1);
    loadLocalLogView();
}

void XunhuanMainWindow::onLogTabChanged(int index)
{
    if (index == 1)
        loadLocalLogView();
}

void XunhuanMainWindow::onBackToMenu()
{
    goPage(PAGE_MENU);
}

void XunhuanMainWindow::onBackToHome()
{
    goPage(PAGE_HOME);
}

void XunhuanMainWindow::onRefresh()
{
    if (m_lblClock)
        m_lblClock->setText(QDateTime::currentDateTime().toString(QStringLiteral("hh:mm:ss")));
    if (!m_bizOk) {
        if (m_driveOk) {
            m_driveOk = false;
            updateBizActionGates();
        }
        return;
    }

    XunhuanUiScreenSnapshot s;
    XunhuanUi_GetSnapshot(&s);

    const bool driveNow = s.drive_tcp_ok != 0;
    if (m_driveOk != driveNow) {
        m_driveOk = driveNow;
        updateBizActionGates();
    }

    if (s.drive_sim) {
        setStatusChip(m_lblDrive, QStringLiteral("DRIVE 模拟"), QStringLiteral("#e67e22"));
    } else {
        setStatusChip(m_lblDrive,
                      s.drive_tcp_ok ? QStringLiteral("DRIVE 已连") : QStringLiteral("DRIVE 未连"),
                      linkColor(s.drive_tcp_ok));
    }
    setStatusChip(m_lblCenter,
                  s.center_tcp_ok ? QStringLiteral("4G 已连") : QStringLiteral("4G 未连"),
                  linkColor(s.center_tcp_ok));
    setStatusChip(m_lblSichuan,
                  s.sichuan_enabled ? QStringLiteral("AMS 开") : QStringLiteral("AMS 关"),
                  s.sichuan_enabled ? QStringLiteral("#27ae60") : QStringLiteral("#7f8c8d"));

    if (m_sectionView) {
        m_sectionView->setSection(s.section_seri, s.section_dist_m, s.section_bed_m, s.section_num);
        m_sectionView->setWaterLevelM(s.water_level_m);
        m_sectionView->setCarPosM(s.car_pos_m);
        m_sectionView->setFishHeightM(s.fish_height_m);
        m_sectionView->setInwaterM(s.inwater_m);
        m_sectionView->setShowVehicle(s.drive_tcp_ok != 0);
    }

    if (m_lblStation) {
        const QString sid = QString::fromLocal8Bit(s.station_id).trimmed();
        m_lblStation->setText(sid.isEmpty() ? QStringLiteral("站 --")
                                            : (QStringLiteral("站 ") + sid));
    }
    setMetric(m_homeWater, fmtF(s.water_level_m, 2));
    setMetric(m_homeMeasure, measureText(s.measure_state), measureColor(s.measure_state));
    setMetric(m_homeCar, fmtF(s.car_pos_m, 2));
    setMetric(m_homeFish, fmtF(s.fish_height_m, 2));
    setMetric(m_homeVolRtu, fmtF(s.rtu_voltage, 1), voltageColor(s.rtu_voltage));
    setMetric(m_homeVolDrive, fmtF(s.car_voltage, 1), voltageColor(s.car_voltage));

    setMetric(m_valWater, fmtF(s.water_level_m, 2));
    setMetric(m_valMeasure, measureText(s.measure_state), measureColor(s.measure_state));
    setMetric(m_go[0], fmtF(s.vertical_lines_go, 0));
    setMetric(m_go[1], fmtF(s.avg_flow_go, 3));
    setMetric(m_go[2], fmtF(s.area_go, 2));
    setMetric(m_go[3], fmtF(s.min_depth_go_m, 2));
    setMetric(m_go[4], fmtF(s.max_depth_go_m, 2));
    setMetric(m_go[5], fmtF(s.avg_depth_go_m, 2));
    setMetric(m_go[6], fmtF(s.adcp_flow_go, 2));
    setMetric(m_back[0], fmtF(s.vertical_lines_back, 0));
    setMetric(m_back[1], fmtF(s.avg_flow_back, 3));
    setMetric(m_back[2], fmtF(s.area_back, 2));
    setMetric(m_back[3], fmtF(s.min_depth_back_m, 2));
    setMetric(m_back[4], fmtF(s.max_depth_back_m, 2));
    setMetric(m_back[5], fmtF(s.avg_depth_back_m, 2));
    setMetric(m_back[6], fmtF(s.adcp_flow_back, 2));

    if (m_manCar) {
        setMetric(m_manCar, fmtF(s.car_pos_m, 2));
        setMetric(m_manFish, fmtF(s.fish_height_m, 2));
        setMetric(m_manIn, fmtF(s.inwater_m, 2));
        setMetric(m_manCarSpd, fmtF(s.car_speed_mps, 2));
        setMetric(m_manFishSpd, fmtF(s.fish_speed_mps, 2));
    }
    if (m_senCar) {
        setMetric(m_senCar, fmtF(s.car_pos_m, 2));
        setMetric(m_senFish, fmtF(s.fish_height_m, 2));
        setMetric(m_senIn, fmtF(s.inwater_m, 2));
        setMetric(m_senRadarSpeed, fmtF(s.radar_speed_mps, 2));
        setMetric(m_senRadarAngle, fmtF(s.radar_angle_deg, 1));
        setMetric(m_senRadarSignal, fmtF(s.radar_signal, 1));
        setMetric(m_senRadarFlow, fmtF(s.radar_flow, 2));
        setMetric(m_senRotSpeed, fmtF(s.rotator_speed_mps, 2));
        setMetric(m_senRotSignal, QString::number(s.rotator_signal_num));
        setMetric(m_senRotFlow, fmtF(s.rotator_flow, 2));
        setMetric(m_senAdcpVert, fmtF(s.adcp_vert_speed_mps, 2));
        setMetric(m_senAdcpGo, fmtF(s.adcp_flow_go, 2));
        setMetric(m_senAdcpBack, fmtF(s.adcp_flow_back, 2));
        setMetric(m_senSediment, fmtF(s.sediment_content, 2));
    }
}

bool XunhuanMainWindow::confirmAction(const QString &title, const QString &detail)
{
    QDialog dlg(this, Qt::FramelessWindowHint | Qt::Dialog);
    dlg.setModal(true);
    dlg.setFixedSize(uiS(560), uiS(300));
    dlg.setStyleSheet(QStringLiteral(
        "QDialog{background:#ffffff;border:1px solid #d8dee6;border-radius:%1px;}"
        "QLabel#cfmTitle{color:#1f6fb2;font-size:%2px;font-weight:800;}"
        "QLabel#cfmDetail{color:#2c3e50;font-size:%3px;}"
        "QPushButton{"
        "background:#3498db;color:#ffffff;border:none;"
        "border-radius:%1px;min-height:%4px;font-size:%5px;font-weight:800;"
        "outline:none;"
        "}"
        "QPushButton:pressed{background:#1f6fb2;}"
        "QPushButton[role='danger']{background:#e74c3c;}"
        "QPushButton[role='primary']{background:#3498db;}")
                          .arg(uiS(10))
                          .arg(uiS(22))
                          .arg(uiS(18))
                          .arg(uiS(64))
                          .arg(uiS(20)));

    QVBoxLayout *lay = new QVBoxLayout(&dlg);
    lay->setContentsMargins(uiS(20), uiS(20), uiS(20), uiS(20));
    lay->setSpacing(uiS(14));

    QLabel *t = new QLabel(title, &dlg);
    t->setObjectName(QStringLiteral("cfmTitle"));
    lay->addWidget(t);

    QLabel *d = new QLabel(detail, &dlg);
    d->setObjectName(QStringLiteral("cfmDetail"));
    d->setWordWrap(true);
    lay->addWidget(d, 1);

    QHBoxLayout *row = new QHBoxLayout();
    row->setSpacing(12);
    QPushButton *cancel = new QPushButton(QStringLiteral("取消"), &dlg);
    QPushButton *ok = new QPushButton(QStringLiteral("确认"), &dlg);
    cancel->setProperty("role", QStringLiteral("primary"));
    ok->setProperty("role", QStringLiteral("danger"));
    cancel->setFocusPolicy(Qt::NoFocus);
    ok->setFocusPolicy(Qt::NoFocus);
    connect(cancel, SIGNAL(clicked()), &dlg, SLOT(reject()));
    connect(ok, SIGNAL(clicked()), &dlg, SLOT(accept()));
    row->addWidget(cancel, 1);
    row->addWidget(ok, 1);
    lay->addLayout(row);

    const QPoint c = mapToGlobal(rect().center());
    dlg.move(c.x() - dlg.width() / 2, c.y() - dlg.height() / 2);
    return dlg.exec() == QDialog::Accepted;
}

void XunhuanMainWindow::setWaterHint(const QString &text, bool error)
{
    if (!m_waterHint)
        return;
    m_waterHint->setText(text);
    m_waterHint->setStyleSheet(error
        ? QStringLiteral("color:#e74c3c;font-size:%1px;font-weight:700;padding-left:4px;").arg(uiS(14))
        : QStringLiteral("color:#7f8c8d;font-size:%1px;padding-left:4px;").arg(uiS(13)));
}

void XunhuanMainWindow::onExit()
{
    if (!confirmAction(QStringLiteral("退出程序"),
                       QStringLiteral("确认退出循环测流界面？业务进程将结束。")))
        return;
    appendUiLog(QStringLiteral("用户确认退出程序"));
    QApplication::quit();
}

bool XunhuanMainWindow::eventFilter(QObject *watched, QEvent *event)
{
    if (watched == m_lblBrand
        && (event->type() == QEvent::MouseButtonPress
            || event->type() == QEvent::MouseButtonDblClick)) {
        onBackToHome();
        return true;
    }
    if (watched == m_editWater
        && (event->type() == QEvent::MouseButtonPress
            || event->type() == QEvent::MouseButtonDblClick)) {
        onOpenWaterKeypad();
        return true;
    }
    if (event->type() == QEvent::MouseButtonPress
        || event->type() == QEvent::MouseButtonDblClick) {
        QLineEdit *edit = qobject_cast<QLineEdit *>(watched);
        if (edit && edit->property("cfgKeypad").isValid()) {
            openCfgKeypad(edit);
            return true;
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

void XunhuanMainWindow::onOpenWaterKeypad()
{
    if (!m_editWater)
        return;
    if (!ensureActionsAllowed())
        return;
    NumericKeypadDialog dlg(QStringLiteral("输入水位 (m)"), m_editWater->text(), this);
    const QPoint c = mapToGlobal(rect().center());
    dlg.move(c.x() - dlg.width() / 2, c.y() - dlg.height() / 2);
    if (dlg.exec() != QDialog::Accepted)
        return;
    const QString v = dlg.value().trimmed();
    if (v.isEmpty()) {
        setWaterHint(QStringLiteral("未输入水位"), true);
        return;
    }
    m_editWater->setText(v);
    onApplyWaterLevel();
}

void XunhuanMainWindow::onApplyWaterLevel()
{
    if (!ensureActionsAllowed() || !m_editWater)
        return;
    bool ok = false;
    const float v = m_editWater->text().trimmed().toFloat(&ok);
    if (!ok) {
        setWaterHint(QStringLiteral("水位输入无效，请重新输入"), true);
        appendUiLog(QStringLiteral("水位输入无效"));
        return;
    }
    if (v < kWaterMinM || v > kWaterMaxM) {
        setWaterHint(QStringLiteral("水位超出范围 %1 ~ %2 m")
                         .arg(kWaterMinM, 0, 'f', 2)
                         .arg(kWaterMaxM, 0, 'f', 2), true);
        appendUiLog(QStringLiteral("水位超出范围 %1").arg(v, 0, 'f', 2));
        return;
    }
    XunhuanUi_SetWaterLevelMeters(v);
    setWaterHint(QStringLiteral("已下发水位 %1 m").arg(v, 0, 'f', 2), false);
    appendUiLog(QStringLiteral("设置水位 %1 m").arg(v, 0, 'f', 2));
}

void XunhuanMainWindow::onAddMeasure()
{
    if (!ensureActionsAllowed())
        return;
    appendUiLog(QStringLiteral("下发自动加测 -> DRIVE"));
    XunhuanUi_CmdAddMeasure();
}

void XunhuanMainWindow::onEmergencyStop()
{
    /* 急停立即生效，不弹确认 */
    if (!ensureActionsAllowed())
        return;
    appendUiLog(QStringLiteral("下发紧急停止 -> DRIVE"));
    XunhuanUi_CmdEmergencyStop();
}

void XunhuanMainWindow::onAutoRetract()
{
    if (!ensureActionsAllowed())
        return;
    if (!confirmAction(QStringLiteral("自动收起"),
                       QStringLiteral("确认下发自动收起指令到 DRIVE？")))
        return;
    appendUiLog(QStringLiteral("下发自动收起 -> DRIVE"));
    XunhuanUi_CmdAutoRetract();
}

void XunhuanMainWindow::onJogCarLeft()
{
    if (!ensureActionsAllowed())
        return;
    appendUiLog(QStringLiteral("点动行车 -0.5 m"));
    XunhuanUi_CmdJogCarCm(-50);
}

void XunhuanMainWindow::onJogCarRight()
{
    if (!ensureActionsAllowed())
        return;
    appendUiLog(QStringLiteral("点动行车 +0.5 m"));
    XunhuanUi_CmdJogCarCm(50);
}

void XunhuanMainWindow::onJogFishUp()
{
    if (!ensureActionsAllowed())
        return;
    appendUiLog(QStringLiteral("点动铅鱼升高 0.2 m"));
    XunhuanUi_CmdJogFishCm(-20);
}

void XunhuanMainWindow::onJogFishDown()
{
    if (!ensureActionsAllowed())
        return;
    appendUiLog(QStringLiteral("点动铅鱼下降 0.2 m"));
    XunhuanUi_CmdJogFishCm(20);
}

void XunhuanMainWindow::onAutoReturn()
{
    if (!ensureActionsAllowed())
        return;
    if (!confirmAction(QStringLiteral("自动返回"),
                       QStringLiteral("确认下发自动返回（回仓）指令到 DRIVE？")))
        return;
    appendUiLog(QStringLiteral("下发自动返回 -> DRIVE"));
    XunhuanUi_CmdAutoReturn();
}

void XunhuanMainWindow::onRebootDevice()
{
    if (!confirmAction(QStringLiteral("重启设备"),
                       QStringLiteral("确认重启本机？界面将断开，设备约数十秒后重新启动。")))
        return;
    appendUiLog(QStringLiteral("重启设备..."));
    XunhuanUi_Reboot();
}
