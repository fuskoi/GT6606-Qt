#ifndef BOARD_GEOMETRY_H
#define BOARD_GEOMETRY_H

/*
 * 运行时屏幕几何：启动时探测 framebuffer / QScreen。
 * 设计稿基准 1024×600；常见板端 1024×600 与 1280×800。
 */
namespace BoardGeometry {

void init(void);

int width(void);
int height(void);

/** 相对 1024×600 的缩放系数 */
double scale(void);

/** 设计稿像素 → 当前屏像素 */
int s(int designPx);

} /* namespace BoardGeometry */

#endif
