# ROS 1 Noetic

本包通过 Python 3、rospy 和 pyserial 连接 DFLink。请在已加载 Noetic 的终端中，从本仓库根目录将包复制到 catkin 工作区。

```sh
mkdir -p ~/dcar_ws/src
cp -R ros1/dcaron_ros1 ~/dcar_ws/src/
cd ~/dcar_ws
rosdep install --from-paths src --ignore-src -y
catkin_make
source devel/setup.bash
roscore
```

另开终端加载环境。默认只订阅 Odom 和 MapOdom，按实际情况更换串口。

```sh
source ~/dcar_ws/devel/setup.bash
rosrun dcaron_ros1 dcar_tasks _port:=/dev/ttyUSB0 _baud:=460800
```

确认场地和车辆状态后，若需运动，在启动命令末尾加 `_enable_motion:=true`。单次发布任务，另开终端用 `rostopic echo /task_status` 查看回包。切勿对同一端口启动多个桥。

```sh
rostopic pub -1 /task std_msgs/String "data: '{\"op\":\"cancel\"}'"
```

[任务格式、连续队列、BDB 和 Odom](../docs/Tasks-BDB.md) · [队列 A/B 与回包](../docs/DFLink-v6.md)
