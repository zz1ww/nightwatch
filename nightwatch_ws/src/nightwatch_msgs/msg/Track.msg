# 一个被跟踪的匿名目标（人）
# 发布者：nightwatch_perception   频率：10 Hz

uint32  id          # 匿名轨迹 ID，每晚从 1 开始
float32 x           # map 坐标系，m
float32 y
float32 vx          # m/s
float32 vy
float32 speed       # 标量速度，m/s
float32 heading     # 朝向，rad，逆时针为正
string  room        # 归属房间号，如 "302"；未归属为 ""
