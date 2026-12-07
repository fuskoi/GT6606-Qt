#ifndef XUNHUAN_APP_H
#define XUNHUAN_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/* 启动循环测流业务（原 main 的 Init + 定时器/线程）。成功 0，失败 -1。
 * Qt 工程在 UI 就绪后调用；无 Qt 时由 main() 调用后进入 while(1)。 */
int Xunhuan_BusinessStart(void);

#ifdef __cplusplus
}
#endif

#endif /* XUNHUAN_APP_H */
