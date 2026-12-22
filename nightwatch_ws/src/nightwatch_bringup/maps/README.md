# 地图目录

把建图保存出来的两个文件放到这里，**文件名默认是 `fishbot_map.yaml` / `fishbot_map.pgm`**：

- `map_saver_cli -t map -f fishbot_map` 会同时生成 `.pgm` 和 `.yaml`；
- `.yaml` 里的 `image:` 是相对路径，**两个文件必须放在同一目录**。

启动方式二选一：

```bash
# 方式 A：用默认路径（放到本目录后重新 colcon build）
ros2 launch nightwatch_bringup bringup_real.launch.py

# 方式 B：直接传绝对路径（改地图不用重新 build）
ros2 launch nightwatch_bringup bringup_real.launch.py map:=$HOME/maps/fishbot_map.yaml
```

> `bringup_real` 会加载 `robot_state_publisher` + `odom2tf` + Nav2（AMCL/map_server）
> + 感知 + 判定 + 巡查 + UI。地图里的空房间、走廊宽度会直接影响 Nav2 规划，
> 建图时尽量把走廊走完整。
