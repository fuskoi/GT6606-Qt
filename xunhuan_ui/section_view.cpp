#include "section_view.h"

#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QSizePolicy>
#include <QtGlobal>
#include <QtMath>
#include <algorithm>

SectionView::SectionView(QWidget *parent)
    : QWidget(parent)
    , m_seri(0)
    , m_water(0)
    , m_car(0)
    , m_fish(0)
    , m_inwater(0)
    , m_hasWater(false)
    , m_hasCar(false)
    , m_showVehicle(false)
{
    setMinimumSize(320, 220);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void SectionView::setSection(int seri, const float *dist_m, const float *bed_m, int n)
{
    m_seri = seri;
    m_dist.clear();
    m_bed.clear();
    if (dist_m && bed_m && n > 0) {
        QVector<QPair<float, float> > pts;
        pts.reserve(n);
        for (int i = 0; i < n; ++i)
            pts.append(qMakePair(dist_m[i], bed_m[i]));
        std::sort(pts.begin(), pts.end());
        m_dist.reserve(pts.size());
        m_bed.reserve(pts.size());
        for (int i = 0; i < pts.size(); ++i) {
            if (!m_dist.isEmpty() && qAbs(pts.at(i).first - m_dist.last()) < 1e-4f)
                continue;
            m_dist.append(pts.at(i).first);
            m_bed.append(pts.at(i).second);
        }
    }
    update();
}

void SectionView::setWaterLevelM(float water_m)
{
    m_water = water_m;
    m_hasWater = true;
    update();
}

void SectionView::setCarPosM(float car_m)
{
    m_car = car_m;
    m_hasCar = true;
    update();
}

void SectionView::setFishHeightM(float fish_m)
{
    m_fish = fish_m;
    update();
}

void SectionView::setInwaterM(float inwater_m)
{
    m_inwater = inwater_m;
    update();
}

void SectionView::setShowVehicle(bool on)
{
    if (m_showVehicle == on)
        return;
    m_showVehicle = on;
    update();
}

float SectionView::bedAt(float x) const
{
    if (m_dist.isEmpty())
        return 0;
    if (x <= m_dist.first())
        return m_bed.first();
    if (x >= m_dist.last())
        return m_bed.last();
    for (int i = 0; i + 1 < m_dist.size(); ++i) {
        const float x0 = m_dist.at(i);
        const float x1 = m_dist.at(i + 1);
        if (x >= x0 && x <= x1) {
            const float t = (x1 - x0) > 1e-6f ? (x - x0) / (x1 - x0) : 0;
            return m_bed.at(i) + t * (m_bed.at(i + 1) - m_bed.at(i));
        }
    }
    return m_bed.last();
}

bool SectionView::hasWetArea() const
{
    if (!m_hasWater || m_bed.isEmpty())
        return false;
    for (int i = 0; i < m_bed.size(); ++i) {
        if (m_bed.at(i) < m_water - 0.005f)
            return true;
    }
    return false;
}

static void drawCarIcon(QPainter &p, const QPointF &c)
{
    p.save();
    p.setRenderHint(QPainter::Antialiasing, true);
    p.translate(c);
    p.setPen(QPen(QColor(240, 200, 40), 1.2));
    p.setBrush(QColor(250, 210, 50));
    /* 简易行车：顶梁 + 车体 */
    p.drawRoundedRect(QRectF(-10, -5, 20, 10), 2, 2);
    p.drawRect(QRectF(-12, -8, 24, 3));
    p.setBrush(QColor(30, 40, 50));
    p.setPen(Qt::NoPen);
    p.drawEllipse(QPointF(-6, 5), 2.2, 2.2);
    p.drawEllipse(QPointF(6, 5), 2.2, 2.2);
    p.restore();
}

static void drawFishIcon(QPainter &p, const QPointF &c)
{
    p.save();
    p.translate(c);
    p.setPen(QPen(QColor(240, 200, 40), 1.1));
    p.setBrush(QColor(250, 210, 50));
    QPainterPath body;
    body.moveTo(-11, 0);
    body.quadTo(-2, -6, 8, -3);
    body.quadTo(12, 0, 8, 3);
    body.quadTo(-2, 6, -11, 0);
    p.drawPath(body);
    QPolygonF fin;
    fin << QPointF(-11, 0) << QPointF(-16, -4) << QPointF(-16, 4);
    p.drawPolygon(fin);
    p.setBrush(QColor(30, 40, 50));
    p.setPen(Qt::NoPen);
    p.drawEllipse(QPointF(5, -1), 1.3, 1.3);
    p.restore();
}

/* 平底保持直线；只在坡度明显变化处做圆角过渡 */
static bool nearlyFlat(const QPointF &a, const QPointF &b)
{
    return qAbs(a.y() - b.y()) < 1.5;
}

static QPainterPath smoothThrough(const QVector<QPointF> &pts)
{
    QPainterPath path;
    const int n = pts.size();
    if (n < 1)
        return path;
    path.moveTo(pts.first());
    if (n == 2) {
        path.lineTo(pts.at(1));
        return path;
    }

    /* 仅对坡脚/岸坡尖角做短圆角；平底段保持直线 */
    const qreal roundPx = 12.0;
    for (int i = 1; i < n - 1; ++i) {
        const QPointF &prev = pts.at(i - 1);
        const QPointF &cur = pts.at(i);
        const QPointF &next = pts.at(i + 1);

        QPointF v1 = cur - prev;
        QPointF v2 = next - cur;
        const qreal len1 = qSqrt(v1.x() * v1.x() + v1.y() * v1.y());
        const qreal len2 = qSqrt(v2.x() * v2.x() + v2.y() * v2.y());
        if (len1 < 1e-3 || len2 < 1e-3) {
            path.lineTo(cur);
            continue;
        }
        v1 /= len1;
        v2 /= len2;

        const qreal dot = v1.x() * v2.x() + v1.y() * v2.y();
        const bool flatCorner = nearlyFlat(prev, cur) && nearlyFlat(cur, next);
        if (flatCorner || dot > 0.985) {
            path.lineTo(cur);
            continue;
        }

        const qreal r = qMin(roundPx, qMin(len1, len2) * 0.35);
        path.lineTo(cur - v1 * r);
        path.quadTo(cur, cur + v2 * r);
    }
    path.lineTo(pts.last());
    return path;
}

void SectionView::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event);
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::TextAntialiasing, true);

    /* 与主页卡片同色（style.qss）：白底 / #d8dee6 */
    const QRectF outer = rect();
    p.fillRect(outer, QColor(0xf0, 0xf2, 0xf5));

    const QRectF frame = outer.adjusted(2, 2, -2, -2);
    p.setPen(QPen(QColor(0xd8, 0xde, 0xe6), 1));
    p.setBrush(QColor(0xff, 0xff, 0xff));
    p.drawRoundedRect(frame, 8, 8);

    /* 上方留给缆道/图标，下方留给刻度 */
    const QRectF plot = frame.adjusted(40, 28, -10, -20);

    if (m_dist.size() < 2) {
        p.setPen(QColor(0x7f, 0x8c, 0x8d));
        QFont f = font();
        f.setPointSize(12);
        p.setFont(f);
        p.drawText(plot, Qt::AlignCenter, QStringLiteral("暂无断面参数"));
        return;
    }

    float xmin = m_dist.first();
    float xmax = m_dist.last();
    float ymin = m_bed.first();
    float ymax = m_bed.first();
    for (int i = 0; i < m_dist.size(); ++i) {
        ymin = qMin(ymin, m_bed.at(i));
        ymax = qMax(ymax, m_bed.at(i));
    }
    if (hasWetArea()) {
        ymin = qMin(ymin, m_water);
        ymax = qMax(ymax, m_water);
    }
    /* 给缆道/行车留出顶部视觉空间（高度可高于岸顶） */
    if (m_hasCar && m_fish > ymax)
        ymax = m_fish;
    if (xmax - xmin < 1e-3f)
        xmax = xmin + 1.0f;
    if (ymax - ymin < 1e-3f)
        ymax = ymin + 1.0f;
    const float ypad = (ymax - ymin) * 0.08f;
    ymin -= ypad;
    ymax += ypad * 1.4f;

    auto mapX = [&](float x) -> float {
        return plot.left() + (x - xmin) / (xmax - xmin) * plot.width();
    };
    auto mapY = [&](float y) -> float {
        return plot.bottom() - (y - ymin) / (ymax - ymin) * plot.height();
    };

    p.setPen(QPen(QColor(0xd8, 0xde, 0xe6), 1));
    p.setBrush(Qt::NoBrush);
    p.drawRect(plot);

    p.save();
    p.setClipRect(plot.adjusted(1, 1, -1, -1));

    QVector<QPointF> bedPts;
    bedPts.reserve(m_dist.size());
    for (int i = 0; i < m_dist.size(); ++i)
        bedPts.append(QPointF(mapX(m_dist.at(i)), mapY(m_bed.at(i))));
    const QPainterPath bedCurve = smoothThrough(bedPts);
    const float wy = mapY(m_water);

    /* 先画水（水面到河床），再画土盖住误入河床下的部分 */
    if (hasWetArea()) {
        QPainterPath water;
        water.moveTo(mapX(m_dist.first()), wy);
        water.lineTo(mapX(m_dist.last()), wy);
        for (int i = m_dist.size() - 1; i >= 0; --i) {
            const float elev = qMin(m_bed.at(i), m_water);
            water.lineTo(mapX(m_dist.at(i)), mapY(elev));
        }
        water.closeSubpath();
        p.fillPath(water, QColor(0x34, 0x98, 0xdb, 70));
        p.setPen(QPen(QColor(0x1f, 0x6f, 0xb2), 1.2, Qt::DashLine));
        p.drawLine(QPointF(plot.left(), wy), QPointF(plot.right(), wy));
    }

    /* 河床以下填沙土（盖在水之上，保证水不进土） */
    {
        QPainterPath ground = bedCurve;
        ground.lineTo(mapX(m_dist.last()), plot.bottom());
        ground.lineTo(mapX(m_dist.first()), plot.bottom());
        ground.closeSubpath();
        p.fillPath(ground, QColor(0xc4, 0xa4, 0x6a));
    }

    /* 河床线 + 测点 */
    {
        p.setPen(QPen(QColor(0x2c, 0x3e, 0x50), 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        p.drawPath(bedCurve);
        p.setPen(QPen(QColor(0x1f, 0x6f, 0xb2), 1));
        p.setBrush(QColor(0x34, 0x98, 0xdb));
        for (int i = 0; i < bedPts.size(); ++i)
            p.drawEllipse(bedPts.at(i), 2.8, 2.8);
    }

    /* 顶部缆道 + 行车/铅鱼 */
    {
        const float cableY = plot.top() + 6;
        p.setPen(QPen(QColor(0xb9, 0xc6, 0xd4), 1.2));
        p.drawLine(QPointF(plot.left(), cableY), QPointF(plot.right(), cableY));

        if (m_hasCar) {
            float cx = mapX(m_car);
            cx = qBound((float)(plot.left() + 14), cx, (float)(plot.right() - 14));

            const float bedY = bedAt(m_car);
            float fishElev = bedY;
            if (hasWetArea()) {
                if (m_inwater > 0.01f)
                    fishElev = m_water - m_inwater;
                else if (m_fish > 0.01f)
                    fishElev = qMin(m_water, qMax(bedY, m_water - m_fish));
                else
                    fishElev = (m_water + bedY) * 0.5f;
                fishElev = qBound(bedY, fishElev, m_water);
            } else if (m_fish > 0.01f) {
                fishElev = qMax(bedY, ymax - ypad - m_fish);
            }

            const float carIconY = cableY + 10;
            float fy = mapY(fishElev);
            if (fy < carIconY + 18)
                fy = carIconY + 18;

            p.setPen(QPen(QColor(0x5a, 0x6b, 0x7c), 1));
            p.drawLine(QPointF(cx, cableY), QPointF(cx, fy));

            drawCarIcon(p, QPointF(cx, carIconY));
            drawFishIcon(p, QPointF(cx, fy));
        }
    }

    p.restore();

    /* 轴刻度：更密一些 */
    {
        QFont f = font();
        f.setPixelSize(11);
        p.setFont(f);
        p.setPen(QColor(0x7f, 0x8c, 0x8d));

        const int yTicks = 8;
        for (int i = 0; i <= yTicks; ++i) {
            const float t = i / float(yTicks);
            const float yv = ymax - t * (ymax - ymin);
            const float py = mapY(yv);
            p.drawLine(QPointF(plot.left() - 3, py), QPointF(plot.left(), py));
            p.drawText(QRectF(plot.left() - 34, py - 5, 30, 10),
                       Qt::AlignRight | Qt::AlignVCenter,
                       QStringLiteral("%1").arg(yv, 0, 'f', 1));
        }

        const int xTicks = 10;
        for (int i = 0; i <= xTicks; ++i) {
            const float t = i / float(xTicks);
            const float xv = xmin + t * (xmax - xmin);
            const float px = mapX(xv);
            p.drawLine(QPointF(px, plot.bottom()), QPointF(px, plot.bottom() + 3));
            p.drawText(QRectF(px - 18, plot.bottom() + 2, 36, 10),
                       Qt::AlignHCenter | Qt::AlignVCenter,
                       QStringLiteral("%1").arg(xv, 0, 'f', 1));
        }
    }
}
