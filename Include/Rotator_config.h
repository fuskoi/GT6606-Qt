// Include/RotatorConfig.h
#ifndef _ROTATOR_CONFIG_H_
#define _ROTATOR_CONFIG_H_

#include <stdint.h>  // 确保uint16_t等类型可用

// 定义转子参数结构体（原WebSeriver.h中的ROTATOR_CONFIG）
typedef struct _ROTATOR_CONFIG {
    // 根据实际代码补充结构体成员（例如）：
    float fa_value;
    float fb_value;
    uint16_t u16n_value;

} ROTATOR_CONFIG;

#endif  // _ROTATOR_CONFIG_H_