# 等级跃迁时发一次（不是每帧发）
# 发布者：nightwatch_behavior

std_msgs/Header header

string  event_id    # uuid，用于 30 分钟去重
uint8   level
string  type        # wander | exit | cross_line | still
uint32  track_id
string  room
uint16  reversals
float32 duration
string  message     # 直接推给手机的一句话
