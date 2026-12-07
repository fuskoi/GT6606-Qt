#include "smoothmonitor.h"
#include "log.h"
const float g_alpha = 0.2f;
const float g_beta = 0.05f;

Smooth_state smooth_state = {{0}};  // 初始化

// 初始化函数（自动执行）
static void init_smooth_state() {
    static bool initialized = false;
    if (!initialized) {
        // 指数衰减权重：最新数据权重最高
        int i = 0;
        for (i = 0; i < 8; i++) {
            smooth_state.weights[i] = expf(-0.35f * i);
        }
        smooth_state.stability = 1.0f; // 初始稳定性
        initialized = true;
    }
}

float smooth_orginal_value(float newValue) 
{
    init_smooth_state();
    
    // ===== 1. 智能跳变检测 =====
    if (smooth_state.count > 0) {
        // 动态跳变阈值 = 基础阈值 + 环境稳定性系数
        float base_threshold = 10.0f; // 10cm基础阈值
        float dynamic_threshold = base_threshold * (1.0f + smooth_state.stability);
        
        // 多级检测条件
        float instant_diff = fabsf(newValue - smooth_state.window[(smooth_state.index-1+8)%8]);
        float avg_diff = fabsf(newValue - smooth_state.last_avg);
        float smooth_diff = smooth_state.count > 4 ? 
                          fabsf(newValue - smooth_state.smoothed) : 0;
        
        // 满足任一条件即视为跳变
        if (instant_diff > dynamic_threshold || 
            avg_diff > dynamic_threshold * 0.7f || 
            smooth_diff > dynamic_threshold * 0.5f) {
            
            // 使用智能替代值：混合历史值与当前趋势
            newValue = 0.5f * smooth_state.last_avg + 
                         0.3f * smooth_state.window[(smooth_state.index-1+8)%8] +
                         0.2f * (smooth_state.smoothed + smooth_state.trend/6);
        }
    }

    // ===== 2. 更新环形缓冲区 =====
    // 更新主窗口
    if (smooth_state.count < 8) {
        smooth_state.window[smooth_state.index] = newValue;
        smooth_state.sum += newValue;
        smooth_state.count++;
    } else {
        smooth_state.sum -= smooth_state.window[smooth_state.index];
        smooth_state.sum += newValue;
        smooth_state.window[smooth_state.index] = newValue;
    }
    smooth_state.index = (smooth_state.index + 1) % 8;

    // ===== 3. 自适应加权平均 =====
    float weighted_sum = 0;
    float weight_total = 0;
    int valid_count = smooth_state.count < 8 ? smooth_state.count : 8;
    
    // 时间衰减加权
    int i = 0;
    for (i = 0; i < valid_count; i++) {
        int pos = (smooth_state.index - 1 - i + 8) % 8;
        float w = smooth_state.weights[i];
        weighted_sum += smooth_state.window[pos] * w;
        weight_total += w;
    }
    float avg = weighted_sum / weight_total;
    
    // ===== 4. 趋势计算与响应 =====
    if (smooth_state.count >= 2) {
        // 计算瞬时趋势 (厘米/分钟)
        float instant_trend = (avg - smooth_state.last_avg) * 6.0f;
        
        // 趋势低通滤波
        smooth_state.trend = 0.75f * smooth_state.trend + 0.25f * instant_trend;
        
        // 更新环境稳定性指标 (0-2, 1=正常)
        float stability_change = fminf(fabsf(instant_trend) / 5.0f, 1.0f);
        smooth_state.stability = 0.95f * smooth_state.stability + 0.05f * (2.0f - stability_change);
    }

    // ===== 5. 双模式平滑 =====
    if (smooth_state.count == 1) {
        smooth_state.smoothed = avg;
    } else {
        // 模式选择：根据趋势强度动态调整平滑系数
        float trend_factor = fminf(fabsf(smooth_state.trend) / 10.0f, 1.0f);
        float alpha;
        
        if (trend_factor > 0.3f) {
            // 快速变化模式：弱平滑
            alpha = 0.5f; 
        } else if (trend_factor > 0.1f) {
            // 中等变化模式：中等平滑
            alpha = 0.7f + 0.2f * (0.3f - trend_factor)/0.2f;
        } else {
            // 平稳模式：强平滑
            alpha = 0.9f;
        }
        
        // 应用二次指数平滑
        smooth_state.smoothed = alpha * smooth_state.smoothed + (1 - alpha) * avg;
    }

    // 更新二次窗口（用于稳定性计算）
    smooth_state.sec_window[smooth_state.sec_index] = newValue;
    smooth_state.sec_index = (smooth_state.sec_index + 1) % 4;
    
    smooth_state.last_avg = avg;
    return smooth_state.smoothed;
}


/*第二种平滑方式：双指数滑窗算法*/ 

// 初始化循环缓冲区
void init_buffer(CircularBuffer* buffer) {
    int  i = 0;
    for (i = 0; i < FIVE_MINUTES_ITEM_COUNT; i++) 
    {
        buffer->data[i] = 0.0f;
    }
    buffer->index = 0;
    LOG(LOG_DEBUG, "init_buffer SUCCESS");
}

// 向缓冲区添加新数据并返回最旧数据
float add_to_buffer(CircularBuffer* buffer, float new_value) 
{
    float oldest = buffer->data[buffer->index];
    buffer->data[buffer->index] = new_value;
    buffer->index = (buffer->index + 1) % FIVE_MINUTES_ITEM_COUNT;
    return oldest;
}

// 获取缓冲区中特定位置的数据
float get_buffer_value(const CircularBuffer* buffer, int pos) 
{
    int idx = (buffer->index - 1 - pos + FIVE_MINUTES_ITEM_COUNT) % FIVE_MINUTES_ITEM_COUNT;
    return buffer->data[idx];
}

// 双指数平滑更新函数（带窗口重置）
float holt_update(HoltState* state, float new_value, float alpha, float beta, CircularBuffer* buffer, int data_count) 
{
    // 将新数据添加到窗口
    //float oldest = 
    add_to_buffer(buffer, new_value);
    
    // 每FIVE_MINUTES_ITEM_COUNT个点重置状态（5分钟窗口）
    if (data_count % FIVE_MINUTES_ITEM_COUNT == 0) 
    {
        if (data_count >= 2) 
        {
            // 用窗口中最新的两个点重置状态
            float prev_val = get_buffer_value(buffer, 1);
            state->s = prev_val;
            state->b = new_value - prev_val;
        } 
        else 
        {
            // 前两个点的初始化
            state->s = new_value;
            state->b = 0.0f;
        }
        return new_value;  // 重置点直接返回新值
    }
    
    // 正常双指数平滑更新
    float s_prev = state->s;
    float b_prev = state->b;
    
    state->s = alpha * new_value + (1 - alpha) * (s_prev + b_prev);
    state->b = beta * (state->s - s_prev) + (1 - beta) * b_prev;
    
    return state->s;
}