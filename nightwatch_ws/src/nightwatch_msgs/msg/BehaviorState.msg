# 单条轨迹的实时行为状态
# 发布者：nightwatch_behavior   频率：5 Hz

uint32  track_id
uint8   level       # 0 正常 / 1 关注 / 2 警告 / 3 紧急
string  room
string  zone        # 当前所在区域名
uint16  reversals   # 折返次数
float32 duration    # 已观察时长，s
float32 exit_dwell  # 出口区累计停留，s
uint8   flags       # bit0 未归属 / bit1 基线缺失
