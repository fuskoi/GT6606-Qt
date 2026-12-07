#ifndef SECTION_VIEW_H
#define SECTION_VIEW_H

#include <QWidget>
#include <QVector>

/*
 * 首页断面示意：河床 + 有水填色 +（DRIVE 在线时）行车/铅鱼位置。
 * 数值看右侧面板，图上不叠字。
 */
class SectionView : public QWidget
{
    Q_OBJECT
public:
    explicit SectionView(QWidget *parent = 0);

    void setSection(int seri, const float *dist_m, const float *bed_m, int n);
    void setWaterLevelM(float water_m);
    void setCarPosM(float car_m);
    void setFishHeightM(float fish_m);
    void setInwaterM(float inwater_m);
    void setShowVehicle(bool on);

protected:
    void paintEvent(QPaintEvent *event);

private:
    float bedAt(float x) const;
    bool hasWetArea() const;

    int m_seri;
    QVector<float> m_dist;
    QVector<float> m_bed;
    float m_water;
    float m_car;
    float m_fish;
    float m_inwater;
    bool m_hasWater;
    bool m_hasCar;
    bool m_showVehicle;
};

#endif
