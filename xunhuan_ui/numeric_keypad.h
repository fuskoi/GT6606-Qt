#ifndef NUMERIC_KEYPAD_H
#define NUMERIC_KEYPAD_H

#include <QDialog>
#include <QString>

class QLabel;
class QPushButton;

/* 触屏数字键盘：水位等浮点输入（无系统输入法） */
class NumericKeypadDialog : public QDialog
{
    Q_OBJECT
public:
    explicit NumericKeypadDialog(const QString &title,
                                 const QString &initial,
                                 QWidget *parent = 0);
    QString value() const;

private slots:
    void onDigit();
    void onDot();
    void onBackspace();
    void onClear();
    void onOk();
    void onCancel();

private:
    void refreshDisplay();
    QPushButton *makeKey(const QString &text, const char *role = "primary");

    QLabel *m_display;
    QString m_text;
};

#endif
