# 一、编译方法

## 前提

1. linux环境
2. 安装好docker并保证能够连上docker hub
3. 建议至少有8G RAM + 8G SWAP，否则编译时系统容易卡死
4. 文件夹**不能**存放于NTFS或FAT32等windows主流文件系统，例如虚拟机共享文件夹、移动硬盘等。路径中不能含有中文。

## ARM架构
1. 拉取docker镜像`ran13245/ros-noetic-mavros:1.9`
2. 参考如下脚本部署测试容器，注意替换路径
```bash
#!/bin/bash
docker run -it --rm \
--net=host --ipc=host \
--pid=host -e HTTP_PROXY=http://10.42.0.1:7890 -e HTTPS_PROXY=http://10.42.0.1:7890 \
--privileged --device /dev/dri \
-v /tmp/.X11-unix:/tmp/.X11-unix \
-e DISPLAY=$DISPLAY \
-v 宿主机环境下的workspace路径:/workspace \
-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule='c 189:* rmw' \
ran13245/ros-noetic-mavros:1.9 /bin/bash
```
3. `. /workspace/src/livox_ros_driver2/build.sh ROS1`，进行第一遍编译，一般会报错
4. `cd /workspace`，`source devel/setup.bash`，`catkin build`进行第二遍编译，完成编译


## x86架构
1. 拉取docker镜像`ran13245/ros-noetic-x86:1.10`
2. 参考如下脚本部署测试容器，注意替换路径
```bash
#!/bin/bash
docker run -it --rm \
--ipc=host --pid=host \
--net=host -e HTTP_PROXY=http://127.0.0.1:7890 -e HTTPS_PROXY=http://127.0.0.1:7890 \
--privileged --device /dev/dri \
-v /tmp/.X11-unix:/tmp/.X11-unix \
-e DISPLAY=$DISPLAY \
-v 宿主机环境下的workspace路径:/workspace \
-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule='c 189:* rmw' \
ran13245/ros-noetic-x86:1.10 /bin/bash
```
3. `src/mavros-acfly/mavros/CMakeLists.txt`文件第三行，`option(ARM "if ARM" ON)`改为`OFF`
4. 后续编译步骤同ARM架构

# 二、文件结构

`launch`文件夹：启动脚本
- `launch_all.sh`，在宿主机注册为开机自启动脚本，不包含程序控制部分
- 其他`launch_*.sh`，在容器内使用，启动对应节点
- `prog_service_*.sh`，程序控制部分节点
- `prog_boot.sh`，启动程序控制

`src/livox_ros_driver*`：雷达驱动程序

`src/mavlink`，`src/mavros-acfly`：飞控接口

`src/lvio`：定位程序

`control`：程序控制代码
- `fsm`：有限状态机，程序控制代码主体
	- `config/config.yaml`：程序控制PID参数等
	- `src/debug`：底层控制层参考程序
	- 其他主要文件见程序结构部分
- `utils`：程序控制使用的第三方附属库，主要包含自定义的消息类型

# 三、程序结构

![alt text](image.png)

# 四、其他
## mid360相关设置
mid360所接网口需要绑定ip为`192.168.1.5`

`src/livox_ros_driver2/config/MID360_config.json`第28行`ip`最后两个数字改为mid360序列号最后两个数字，序列号在接口旁边的二维码下面
