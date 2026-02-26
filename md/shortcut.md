## 启动 map_server 加载地图，启动 lifecycle_manager,添加MAP显示，2D POSE ESTIMATION显示x,y,yaw：

``` bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=/path/to/your_map.yaml
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -p node_names:=['map_server'] -p autostart:=true
```

``` bash
ros2 topic pub /agent/switch std_msgs/String "data: 'True'" --once
ros2 topic pub --once /agent/pubcmd std_msgs/msg/String "data: 'test_switch'"
```

## 语音命令测试工具快捷键

运行脚本:
```bash
cd ~/workspace/PB_RMSimulation
python3 test_audio.py
```

交互模式快捷键:
- **test_switch** / **ts**: 发送 `test_switch` 到 `/agent/pubcmd` (执行切图+电梯模式流程)
- **switch** / **sw**: 发送 `True` 到 `/agent/switch` (仅触发切图信号)


