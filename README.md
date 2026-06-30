
# gv_ros2

ROS2 driver package for GV D100 depth camera devices. It publishes image/depth
streams and optional point clouds using parameters from `config/camera_config.yaml`.

## Dependencies

- ROS2 Galactic or newer
- GV D100 SDK
- `libusb`
- OpenCV

## Build

Place this package in a ROS2 workspace, then build:

```sh
cd ~/ros2_ws
colcon build --packages-select gv_ros2
source install/local_setup.bash
```

## Run

```sh
ros2 launch gv_ros2 gv_camera.launch.py
```

## Configuration

Main parameters are defined in `config/camera_config.yaml`.

```sh
# 开启深度图数据流并发布
depth_stream_switch: true
# 开启 ir 数据流
ir_stream_switch: true
# 开启 ir rect 数据流并发布
ir_rect_stream_switch: false 
# 开启rgb 数据流 并 发布
color_stream_switch: false
# 发布ir 数据流原图
publish_ir_raw_image: false
# 发布pointcloud 
publish_pointcloud: false
# 数据流带宽（决定数据帧率）
band_width: 3060
# ir补光灯的功率
ir_power: 1000 # 1000(default)
# ir补光灯开关
ir_switch: true
# 控制点云距离
max_distance: 4.0
```

## Notes

- IR stream and depth stream should not be enabled at the same time.
- IR stream and color stream should not be enabled at the same time.
