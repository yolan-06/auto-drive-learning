# 驱动使用说明

## 文件更改履历表

| 版本   | 更改说明    | 更改人 | 更改日期   |
| ------ | ----------- | ------ | ---------- |
| V0.4   | 初版        | 吴其荣 | 2023-04-10 |
| V0.4.1 | 更新udp文档 | 吴其荣 | 2023-04-18 |
| V0.4.2 | 更新环境准备文档 | 张小镛 | 2023-08-16 |

## 1-CGI ROS驱动作用

`ROS驱动` 实际上是一个 `ROS程序包`，该程序包作用为：

1. 获取 `CGI设备` 通过 `TCP/串口` 输出的混合协议数据（华测CGI系列自定义协议，NMEA协议），对混合数据进行分类，并把每条协议发布到各自的 `ROS话题中` 供其他ROS程序处理。
2. 对解析得到的 `nmea` 协议进行异或校验，校验通过后发布到 `nmea_sentence` 话题中。
3. 对华测自定义协议中的 `HCINSPVATZCB` 二进制协议进行处理，并发布到 `devpvt` 话题中。
4. 对华测自定义协议中的 `HCRAWIMUIB` 二进制协议进行处理，并发布到 `devimu` 话题中。
5. 可通过串口 `CGI设备` 与 `ntrip服务器`， 以在 `CGI设备无网络` 的情况下接入差分数据完成固定。



## 2-CGI设备设置

`ROS驱动` 目前支持基于 `串口` 以及 `tcp`  的 `华测协议数据源` 的解析处理。

- `华测协议数据源` ：指混合了 `CGI系列华测自定义协议（short header、与 header）` 以及 `以 $ 开头 *xor 校验结尾的 NMEA 协议`。只要输入的数据中包含了任一 `CGI系列华测自定义协议` 或 `NMEA协议` 的内容，都会被解析出并发布到对应话题中。

各个协议类型与 `ROS话题` 对应的关系表如下：

|                             协议                             |      话题       |
| :----------------------------------------------------------: | :-------------: |
|  `NMEA`（`GGA`、`CHC`、`RMC` 等 $ 开头异或校验结尾的数据）   | `nmea_sentence` |
| `华测 CGI 系列自定义协议（header）`（`HCRAWIMUB`、`HCINSPVATB`、`HCINSPVATZCB` 等） |  `hc_sentence`  |
|                        `HCINSPVATZCB`                        |    `devpvt`     |
|                         `HCRAWIMUB`                          |    `devimu`     |

`ROS驱动` 获取到所需的协议数据后便会把解析后的内容发布到对应的话题中。其中：

- `nmea_sentence`: 中为 `NMEA字符串（包含末尾异或校验位，不包含 \r\n）`。话题数据**通过**异或校验。
- `hc_sentence`: 中为 `CGI自定义协议` 二进制串。**未通过** `CRC32校验`。
- `devpvt`: 中为 `HCINSPVATZCB` 二进制串转换成 `ros msg` 后的内容，**通过** `CRC32校验`
- `devimu`: 中为 `HCRAWIMUB` 二进制串转换成 `ros msg` 后的内容，**通过** `CRC32校验`

因此，要使用 `ROS驱动` ，需要对 `CGI设备` 做相应的配置，使其输出 `ROS驱动` 所需的数据。



### 2.1-串口设置

1. 首先连接 `CGI设备` 热点。
2. 进入页面`惯导->选择配置`，在 `串口C设置` 中选择需要开启的协议。

![配置页面](images/配置页面.png)

由于串口的带宽很有限，不需要的协议关闭，如需要多条协议，计算串口带宽与协议频率关系后是当选择协议输出频率。

```shell
# 以460800波特率为例
# 每秒最大输出 460800/10=46080B/s (字节每秒)
```

3. 运行 `ros demo` 推荐协议配置如下，开启 `HCINSPVATZCB-10HZ`, `GPCHC-10HZ`, `GPGGA-1HZ`；`输入类型-无数据`；其余全部关闭。

![串口配置1](images/串口配置1.png)

![串口配置2](images/串口配置2.png)

注：`ros功能包` 可以处理高频率的数据输入，如需要更高频率协议输出可以修改频率，但串口的带宽及缓冲区有限，如果 `串口C` 设置的协议总输出带宽大于串口波特率最大带宽，则会造成数据延时现象（接收到的数据是几秒之前的数据内容）。串口带宽与波特率相关，请合理计算并设置。



### 2.2-tcp端口设置

1. 首先连接 `CGI设备` 热点。

2. 进入页面`I/O设置->I/O设置`，在 `TCP Server/NTRIP Caster4` 中选择需要开启的协议

   ![tcp配置页面](images/tcp配置页面.png)

3. 运行 `ros demo` 推荐协议配置如下，开启 `HCINSPVATZCB-10HZ`, `GPCHC-10HZ`, `GPGGA-1HZ`；`输入类型-无数据`；其余全部关闭。

   ![tcp配置](images/tcp配置.png)

### 2.3-udp端口设置

1. 首先连接 `CGI设备` 热点。

2. 进入页面`I/O设置->I/O设置`，在 `TCP/UDP_Client/NTRIP Server 7 ` 中选择需要开启的协议

   ![tcp配置页面](images/udp配置页面.png)

3. 运行 `ros demo` 推荐协议配置如下，开启 `HCINSPVATZCB-10HZ`, `GPCHC-10HZ`, `GPGGA-1HZ`；`输入类型-无数据`；其余全部关闭。

   ![tcp配置](images/udp配置.png)

4. 其中，端口号随意填写，`ROS PC 机器` 连接 `CGI设备` 热点后，查看IP地址，并将 `PC机器` 的IP地址填充到此处。

   ![udp_ip地址](images/udp_ip地址.png)

## ROS 2 Humble 启动

在仓库根目录构建并加载工作区后运行以下命令。

```bash
source ./ros2_env.sh
source install/local_setup.bash
ros2 launch chcnav demo_9.launch.xml port:=/dev/ttyUSB6 baudrate:=460800
ros2 topic echo /chcnav/devpvt
```

| 启动文件 | 用途 |
| --- | --- |
| `demo_1.launch.xml` | 串口解析 |
| `demo_2.launch.xml` | TCP 解析 |
| `demo_3.launch.xml` | UDP 解析 |
| `demo_4.launch.xml` | 同时解析 TCP 和串口 |
| `demo_5.launch.xml` | 回放华测协议文件，用 `path:=<绝对路径>` 指定输入 |
| `demo_6.launch.xml` | 连接华测 NTRIP 服务并向串口发送差分数据 |
| `demo_7.launch.xml` / `demo_8.launch.xml` | 分别记录 TCP、串口消息时间，用于检查时间均匀度 |
| `demo_9.launch.xml` | 发布华测解算消息，并转换为标准 GNSS 和 IMU 消息 |

记录入口 `demo_5`、`demo_7` 和 `demo_8` 接受 `output_dir` 参数，默认写入当前目录。按 Ctrl+C 退出时关闭记录文件。NTRIP 用 `username`、`password`、`snkey` 和 `app_id` 提供账号参数，默认留空。TCP、UDP 示例的设备地址和端口在对应启动文件中配置。驱动节点使用接收机协议流，ROS 2 bag 可通过 `ros2 bag record` 录制发布后的话题。

| 话题 | ROS 2 类型 |
| --- | --- |
| `/chcnav/nmea_sentence` | `chcnav/msg/String` |
| `/chcnav/hc_sentence` | `chcnav/msg/HcSentence` |
| `/chcnav/devpvt` | `chcnav/msg/HcInspvatzcb` |
| `/chcnav/devimu` | `chcnav/msg/HcRawimub` |
| `/chcnav_fix_demo/fix` | `sensor_msgs/msg/NavSatFix` |
| `/chcnav_fix_demo/imu` | `sensor_msgs/msg/Imu` |

## 记录与时间均匀度

`hc_time_record` 和 `nmea_time_record` 记录解析节点的接收时间，受网络延迟和串口读取时间影响。`devpvt_time_record` 和 `devimu_time_record` 记录由接收机 GPS 时间转换后的消息时间戳，可用相邻记录的时间差检查频率和缺帧。以毫秒计算，平均频率为 `1000 / 平均间隔`。

原厂样例的报文周期为 10 ms，一次间隔扩大到 40 ms，对应三个采样周期没有收到报文。图表见 [时间均匀度结果](images/时间均匀度结果.png) 和 [丢包样例](images/丢包情况.png)。

## 6-算法设计

### 6.1 hc_msg_parser算法

该库路径为 `src/hc_msg_parser_node/hc_msg_parser` ，使用 `有限自动机` 算法，状态图如下：

![自动机状态图](images/自动机状态图.png)

### 6.2 `devpvt` 消息时间戳

`devpvt` 消息中 `header` 中的时间戳使用的是原始二进制协议数据中的 `gps时间`。转换算法如下：



1. ROS时间戳`ros::Time::now()`获取的是自`1970年1月1日0时`到现在时刻的秒数。

2. GPS时间起点是`1980年1月6日0时`，格式为 `GPS周+GPS周内秒`。

3. 计算起点时间秒差：

   ```shell
   # 计算原理: (1980年1月6日0时-1970年1月1日0时)(单位 s) - 18 s (自1980年1月6日0时到2016年的18次闰秒)
   #
   # 计算方式: 先将两个时间起点转换为 Unix 时间戳, 工具网址 https://www.w3cschool.cn/tools/index?name=timestamptrans
   # 然后计算时间戳的差。工具中使用的是北京时间，与Unix时间戳相差八小时，但两者的差结果一致。

   315936000-(-28800) - 18 = 315964800 - 18.0
   ```

4. 将 `gps时间` 转换为 `ros时间`

   ```shell
   # 计算原理:  GPS周 * 7(天) * 24(小时/天) * 3600(秒/小时) + GPS周内秒 + 起点秒数差

   (gps_week * 7.0 * 24.0 * 3600.0 + gps_seconds) + (315964800.0 - 18.0);
   ```



5. 代码实例

   `src/hc_cgi_protocol_process_node.cpp` `msg_deal__hcinspvatzcb函数中`

   ```c++
   devpvt.header.stamp = ros::Time(*((unsigned short *)(&msg->data[22])) * 7.0 * 24.0 * 3600.0 + *((double *)(&msg->data[24])) + 315964800.0 - 18.0);
   ```
