#ifndef TCP_INTERFACE_H
#define TCP_INTERFACE_H

#include "Common.h"
#include <netinet/tcp.h>
#include <pthread.h>


//增加TCP双发

typedef enum {
    ADDR_MODE_IP = 1,           //IP地址
    ADDR_MODE_DOMAIN = 2        //域名
} AddrMode;

// 目标连接配置
typedef struct {
    char server_addr[64];      // IP或域名
    uint16_t server_port;
    uint8_t addr_mode;         // 1=IP直接连接, 2=域名解析
    uint8_t enabled;           // 是否启用
} TcpTarget;

// 每个连接的运行时状态
typedef struct {
    int sockfd;                 // socket描述符
    bool connected;             // 是否已连接
    time_t last_recv_time;      // 最后接收数据时间
    uint32_t retry_count;       // 当前重试次数
    time_t last_connect_attempt;// 上次连接尝试时间
} TcpConnState;
// TCP工作模式
typedef enum {
    TCP_MODE_NONE = 0,
    TCP_MODE_SERVER,
    TCP_MODE_CLIENT
} TCP_MODE;

// TCP连接状态
typedef enum {
    TCP_STATE_DISCONNECTED = 0,
    TCP_STATE_CONNECTING,
    TCP_STATE_CONNECTED
} TCP_STATE;

// 客户端信息结构（用于服务端模式）
typedef struct {
    int sockfd;                    // 客户端socket描述符
    char client_ip[16];           // 客户端IP地址
    uint16_t client_port;         // 客户端端口
    time_t connect_time;          // 连接时间
    time_t last_activity_time;    // 最后活动时间
    bool authenticated;           // 是否已认证
    uint32_t client_id;           // 客户端ID（可自定义）
    bool active;                  // 是否活跃
    pthread_mutex_t client_mutex; // 客户端互斥锁
} TCP_CLIENT_INFO;

// 客户端重启检测结构
/**
 * @brief 客户端重启检测器结构体
 * 用于跟踪和记录客户端连接状态、崩溃信息以及数据包处理情况
 */
typedef struct {
    time_t last_client_connect_time;        /**< 最后一次客户端连接时间 */
    time_t last_crash_time;                 /**< 最后一次崩溃时间 */
    uint32_t crash_count;                   /**< 崩溃计数器 */
    bool client_recently_restarted;         /**< 客户端最近是否重启过标志 */
    uint32_t packets_discarded;             /**< 丢弃的数据包数量 */
    time_t last_valid_data_time;            /**< 上次有效数据时间 */
} CLIENT_RESTART_DETECTOR;

// 统一的TCP配置结构体
typedef struct {
    TCP_MODE mode;                  // TCP工作模式
    char server_ip[16];            // 服务器IP（客户端模式使用）
    uint16_t server_port;          // 服务器端口
    uint16_t local_port;           // 本地端口（服务端模式监听端口）
    uint16_t reconnect_interval;   // 重连间隔(秒)
    uint16_t heartbeat_interval;   // 心跳间隔(秒)
    uint8_t log_level;             // 日志级别
    
    // 网桥环境专用配置
    uint16_t bridge_timeout_ms;    // 网桥环境超时时间(毫秒)
    uint16_t max_retry_count;      // 最大重试次数
    bool enable_quick_ack;         // 启用快速ACK
    bool enable_keepalive;         // 启用TCP keepalive
    
    // 服务端多客户端配置
    uint16_t max_clients;          // 最大客户端数量
    uint16_t client_timeout_seconds; // 客户端超时时间（秒）
    
    // 内部状态
    int sockfd;                    // Socket描述符（服务端监听/客户端连接）
    TCP_STATE state;               // 连接状态
    bool running;                  // 线程运行标志
    bool connected;                // 连接状态（客户端模式）
    pthread_t thread_id;           // 主线程ID
    pthread_t data_thread_id;      // 数据线程ID
    pthread_t heartbeat_thread_id; // 心跳线程ID
    pthread_t dataprocthread_id;   // 数据处理线程ID
    pthread_mutex_t tcp_mutex;     // TCP互斥锁
    bool tcp_mutex_initialized;    // 互斥锁初始化状态
    KFIFO_ID Recfifo;              // 接收数据FIFO
    KFIFO_ID Sendfifo;             // 发送数据FIFO
    time_t last_connect_time;      // 最后连接时间
    time_t last_heartbeat_time;    // 最后心跳时间
    uint32_t retry_count;          // 当前重试次数
    
    // 新增：5秒超时机制相关字段
    time_t last_recv_time;         // 最后接收数据时间
    uint16_t timeout_seconds;      // 超时秒数（默认5秒）
    
    // 连接状态监控
    uint32_t total_bytes_received; // 总接收字节数
    uint32_t total_packets_received; // 总接收数据包数
    uint32_t error_count;          // 错误计数
    
    // 服务端多客户端管理
    TCP_CLIENT_INFO *clients;      // 客户端数组
    uint16_t current_clients;      // 当前客户端数量
    pthread_mutex_t clients_mutex; // 客户端列表互斥锁
    uint32_t next_client_id;       // 下一个客户端ID
    
    // 客户端模式专有
    char client_id_str[32];        // 客户端标识字符串
    uint8_t connect_ip_mode;        // 连接模式：1-IP直接连接,2-域名解析

    // 多目标配置（最多2个）
    TcpTarget targets[2];
    uint8_t target_count;       // 实际启用目标数

    // 运行时状态
    TcpConnState conn_state[2];
    pthread_mutex_t conn_mutex; // 保护连接状态的锁
    bool conn_mutex_initialized;




} TCP_CONFIG;

extern TCP_CONFIG g_stTcpConfig;
extern CLIENT_RESTART_DETECTOR g_client_restart_detector;

// 函数声明
// 基础TCP函数
int tcp_server_init(int port);
int tcp_client_init(const char* server_ip, int server_port);
int tcp_send_data(int sockfd, const void* data, size_t length);
int tcp_receive_data(int sockfd, void* buffer, size_t buffer_size);

// 高级TCP管理函数
void tcp_recData_task(void *arg);
void TcpDataProc(KFIFO_ID pData);
int TcpSendData(const uint8_t *data, uint32_t len, int client_fd);
int TcpSendDataBroadcast(const uint8_t *data, uint32_t len);
int TcpSendDataCompat(const uint8_t *data, uint32_t len);
int InitTcpCommunication(void);
void StopTcpCommunication(void);
int CheckTcpConnection(void);
void TcpReconnectHandler(void);
void SendCachedData(void);

// 线程函数
void* tcp_server_connection_thread(void* arg);
void* tcp_client_connection_thread(void* arg);
void* tcp_data_thread(void* arg);
void* tcp_heartbeat_thread(void* arg);

// 新增函数声明
int SetSocketBridgeOptions(int sockfd);
void ResetRetryCount(void);
int SafeTcpSendData(const uint8_t *data, uint32_t len);

void SendHeartbeatToServer(void);

void SendHeartbeatToClient(void);

// 客户端重启检测函数
void RecordClientRestartCrash(void);
int CheckTcpTimeout(void);

// 超时机制相关函数
void UpdateLastRecvTime(void);
void ResetLastRecvTime(void);
void CheckAndHandleTimeout(void);

int FindClientSocketByIP(const char *client_ip);

// 新增：统一TCP框架函数
int TcpSendToClient(uint32_t client_id, const uint8_t *data, uint32_t len);
int TcpBroadcast(const uint8_t *data, uint32_t len);
int TcpSendToAll(const uint8_t *data, uint32_t len);
void TcpRemoveClient(uint32_t client_id);
void TcpDisconnectClient(uint32_t client_id);
int TcpGetClientCount(void);
void TcpListClients(void);
int TcpGetClientInfo(uint32_t client_id, char *ip_buf, uint16_t *port, 
                     time_t *connect_time, time_t *last_activity);
bool TcpIsClientConnected(uint32_t client_id);

// 服务端多客户端管理函数
int TcpAddClient(int sockfd, const char *client_ip, uint16_t client_port);
int TcpFindClientBySocket(int sockfd);
int TcpFindClientById(uint32_t client_id);
void TcpCleanupInactiveClients(void);





// 双发连接线程函数声明
void* tcp_multi_client_thread(void* arg);
/**
 * @brief 检查当前是否有至少一个TCP连接在线
 * @return true 有在线连接,false 无连接
 */
bool TcpHasAnyConnection(void);
#endif