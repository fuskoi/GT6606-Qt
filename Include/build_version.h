#ifndef BUILD_VERSION_H
#define BUILD_VERSION_H

/* 统一版本号：界面顶栏 + 启动日志都会显示。
 * build_xunhuan_arm.sh 每次编译会刷新 BUILD_EPOCH。 */
#ifndef XUNHUAN_APP_VERSION
#define XUNHUAN_APP_VERSION "RTU-Qt-0.2.0"
#endif

#ifndef BUILD_EPOCH
#define BUILD_EPOCH 0
#endif

#endif /* BUILD_VERSION_H */
