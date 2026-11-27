# GNSS 定位

`gnss_localizer` 把接收机的经纬高转换为局部 ENU 坐标。启动前在仓库根目录加载 ROS 2 工作区。

```bash
source ./ros2_env.sh
source install/local_setup.bash
ros2 launch gnss_localizer run.launch.xml
```

默认输入为华测 `/chcnav/devpvt`，输出 `/gnss_pose`。使用 `run_new.launch.xml` 可改用 `/gps/fix` 上的 `sensor_msgs/msg/NavSatFix`。两种入口都接受 `ori_lat`、`ori_lon`、`ori_alt`、`load_origin` 和 `save_origin` 参数。使用随参考路径记录的原点坐标，定位器和路径显示工具会读取同一组原点。

可以用 `ros2 bag play <bag目录>` 回放已录制的 ROS 2 数据。卫星地图示例由独立的 `rviz_satellite` 包提供。

定位实现参考了 Autoware-AI。上游定位项目见 [simple_gnss_localizer](https://github.com/chengwei0427/simple_gnss_localizer)。
