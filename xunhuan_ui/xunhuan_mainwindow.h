#ifndef XUNHUAN_MAINWINDOW_H
#define XUNHUAN_MAINWINDOW_H

#include <QMainWindow>
#include <QHash>
#include <QList>

class QGridLayout;
class QLabel;
class QLineEdit;
class QPushButton;
class QStackedWidget;
class QTabWidget;
class QTimer;
class QWidget;
class QTextEdit;
class SectionView;

/*
 * 首页：断面图 + 关键量 + 常用操作
 * 功能菜单：进入各独立功能页
 */
class XunhuanMainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit XunhuanMainWindow(QWidget *parent = 0);
    ~XunhuanMainWindow();

public slots:
    void onStartBusiness();
    void onBusinessReady(int result);

private slots:
    void onRefresh();
    void onShowPage();
    void onBackToMenu();
    void onExit();
    void onApplyWaterLevel();
    void onOpenWaterKeypad();
    void onAddMeasure();
    void onEmergencyStop();
    void onAutoRetract();
    void onAutoReturn();
    void onRebootDevice();
    void onReloadConfig();
    void onEditConfig();
    void onBackConfigView();
    void onSaveConfig();
    void onToggleCfgField();
    void onCfgFieldClicked();
    void onReloadLocalLog();
    void onExportFlowReport();
    void onLogTabChanged(int index);
    void onBackToHome();
    void onHideToast();
    void onJogCarLeft();
    void onJogCarRight();
    void onJogFishUp();
    void onJogFishDown();

protected:
    bool eventFilter(QObject *watched, QEvent *event);

private:
    void buildUi();
    void applyCjkFont(QWidget *w);
    void appendUiLog(const QString &line);
    void setBizEnabled(bool on);
    void registerBizAction(QWidget *w);
    void updateBizActionGates();
    bool ensureActionsAllowed();
    void showToast(const QString &msg);
    void setMetric(QLabel *box, const QString &value, const QString &valueColor = QString());
    void goPage(int pageIndex);
    void loadRtuConfigView();
    bool saveRtuConfigForm();
    void fillConfigFormFromText(const QString &text);
    void showConfigMode(bool edit);
    void syncCfgToggleBtn(QPushButton *btn);
    void openCfgKeypad(QLineEdit *edit);
    void loadLocalLogView();
    bool confirmAction(const QString &title, const QString &detail);
    QLineEdit *makeCfgEdit(QWidget *parent, const QString &keypadKind);
    QWidget *makeCfgTabPage();
    QLineEdit *addCfgRow(QGridLayout *g, QWidget *parent, int row,
                         const QString &label, const QString &key, const QString &kind);
    QPushButton *addCfgToggleRow(QGridLayout *g, QWidget *parent, int row,
                                const QString &label, const QString &key);
    void setWaterHint(const QString &text, bool error);
    QString fatScrollStyle() const;
    QLabel *makeVal(QWidget *parent, const QString &title);
    QPushButton *makeActionBtn(QWidget *parent, const QString &text, const char *role);
    QPushButton *makeMenuTile(QWidget *parent, const QString &text, int pageIndex);
    QWidget *wrapWithBack(QWidget *body, const QString &title);
    QWidget *buildHomePage();
    QWidget *buildMenuPage();
    QWidget *buildAutoPage();
    QWidget *buildManualPage();
    QWidget *buildSensorPage();
    QWidget *buildConfigPage();
    QWidget *buildSystemPage();
    void setStatusChip(QLabel *chip, const QString &text, const QString &color);

    QWidget *m_root;
    QStackedWidget *m_stack;
    SectionView *m_sectionView;
    QLabel *m_lblBrand;
    QLabel *m_lblClock;
    QLabel *m_lblStation;
    QLabel *m_lblDrive;
    QLabel *m_lblCenter;
    QLabel *m_lblSichuan;

    /* 首页关键量 */
    QLabel *m_homeWater;
    QLabel *m_homeMeasure;
    QLabel *m_homeCar;
    QLabel *m_homeFish;
    QLabel *m_homeVolRtu;
    QLabel *m_homeVolDrive;
    QLineEdit *m_editWater;
    QLabel *m_waterHint;

    /* 自动页 */
    QLabel *m_valWater;
    QLabel *m_valMeasure;
    QLabel *m_go[7];
    QLabel *m_back[7];

    /* 手动 */
    QLabel *m_manCar;
    QLabel *m_manFish;
    QLabel *m_manIn;
    QLabel *m_manCarSpd;
    QLabel *m_manFishSpd;

    /* 传感器合并页：共用位置 + 各传感器专有量 */
    QLabel *m_senCar;
    QLabel *m_senFish;
    QLabel *m_senIn;
    QLabel *m_senRadarSpeed;
    QLabel *m_senRadarAngle;
    QLabel *m_senRadarSignal;
    QLabel *m_senRadarFlow;
    QLabel *m_senRotSpeed;
    QLabel *m_senRotSignal;
    QLabel *m_senRotFlow;
    QLabel *m_senAdcpVert;
    QLabel *m_senAdcpGo;
    QLabel *m_senAdcpBack;
    QLabel *m_senSediment;

    QTextEdit *m_log;          /* 运行日志：本界面会话提示 */
    QTextEdit *m_fileLog;      /* 本地保存：log.lg 环形文件 */
    QLabel *m_logPath;
    QTabWidget *m_logTabs;
    QPushButton *m_btnReloadLog;
    QStackedWidget *m_cfgStack;
    QStackedWidget *m_cfgActStack;
    QTabWidget *m_cfgTabs;
    QTextEdit *m_cfgView;
    QLabel *m_cfgPath;
    QString m_cfgFilePath;
    QHash<QString, QLineEdit *> m_cfgEdits;
    QHash<QString, QPushButton *> m_cfgToggles;
    QLabel *m_toast;
    QTimer *m_toastTimer;
    QList<QWidget *> m_bizActions;
    QTimer *m_timer;
    bool m_bizOk;
    bool m_driveOk;
    bool m_actionsAllowed;
};

#endif
