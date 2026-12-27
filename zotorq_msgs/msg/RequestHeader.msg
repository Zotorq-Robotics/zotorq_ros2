builtin_interfaces/Time stamp
string frame_id
uint32 seq
uint32 version

int64 id          # 请求 ID，客户端生成（时间戳 + 随机数），用于日志与追踪
int64 api_id      # 接口 ID，区分不同功能调用
int64 lease_id    # 租约 ID，0 表示不带租约
int32 priority
bool  noreply     # true 时客户端不等待响应