# ht10a-sbus-bridge

基于 **ESP32-C3** 的 **HT-10A 航模遥控器 SBUS 接收机解析器**，  
将 SBUS 信号解析为通道数据，并通过 **UART 串口输出**，方便上位机（PC / ROS / ROS 2）使用。

本项目适用于 **ROS 机器人 / ROS 小车 / 嵌入式机器人平台**，  解决 **SBUS 接收机无法直接接入 PC** 的问题。
HT-10A 遥控器如下图所示：
![ht-10a](./attachments/1766501855723.png)


---

## 系统架构

```
HT-10A 遥控器
        ↓
SBUS 接收机
        ↓  (SBUS)
ESP32-C3
        ↓  (UART / USB)
PC / ROS / ROS 2
```

---

## HT-10A 通道说明（默认无通道映射）

> HT-10A 遥控器 **默认不进行通道映射**，SBUS 输出通道顺序如下：

| 通道 | 输入来源 | 说明 |
|----|----|----|
| CH1 | 右摇杆 左右 | 横向控制（Yaw / Turn） |
| CH2 | 右摇杆 上下 | 前后控制（Throttle / Speed） |
| CH3 | 左摇杆 上下 | 前后 / 升降（视应用） |
| CH4 | 左摇杆 左右 | 横向 / 旋转（视应用） |
| CH5 | SWA | 二档开关（自动回中） |
| CH6 | SWB | 二档开关 |
| CH7 | SWC | 二档开关 |
| CH8 | SWD | 三档开关 |
| CH9 | VRA | 旋钮 |
| CH10 | VRB | 旋钮 |

> 具体语义由**上位系统（ROS）自行映射**

---

##  硬件连接

| SBUS 接收机 | ESP32-C3 |
|----|----|
| SBUS 信号 | GPIO（4） |
| GND | GND |
| VCC | 5V  |

---

准备接收器和ESP32-C3开发板，如下：

![ht-10a-sbus-bridge](./attachments/1766503904323.png)

焊接或者连接引脚，如下：

![ht-10a-sbus-bridge-wiring](./attachments/1766503956298.png)

可以使用热缩管，或者绝缘胶带进行绝缘保护:
![alt text](./attachments/image.png)
##  烧录程序

确保已安装 ESP-IDF 工具链和 ESP-IDF 框架。打开esp32 目录，执行以下命令：

```
idf.py set-target esp32c3
idf.py build flash monitor -p /dev/ttyUSB0
```
这里的-p 参数指定串口设备，例如 /dev/ttyUSB0。

## 串口输出格式（示例）

> 默认以 **一行一帧** 输出 10 个通道值（范围通常为 172~1811）

```
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
CH1:1500 CH2:1500 CH3:1500 CH4:1500 CH5:1500 CH6:2000 CH7:2000 CH8:1500 CH9:2000 CH10:2000
```
---

## 上位机软件

PC 端串口接收器软件，基于 PySide6 开发，支持 Windows / Linux 系统。

```
python sbus_receiver.py
```
使用图形界面串口接收软件说明

- 连接 ESP32-C3 到 PC
- 运行pc目录下的 python sbus_receiver.py 脚本，在软件中选择正确的串口
- 点击 "Connect" 连接设备
- 操作遥控器，观察通道值变化

如下图:

![sbus_receiver_gui](./attachments/1766501708199.png)



## 许可证

MIT License

## T480s 底盘联调

ESP-IDF v5.5.4 已在 ESP32-C3 上验证编译及 USB 输出。进入 software/esp32，使用仓库的 ESP32-C3 sdkconfig。通过 USB 序列号区分 C3 接收器和 S3 底盘控制器。正常行的 CH1～CH10 为映射后的 1000～2000。SBUS 丢帧时输出 `[SBUS] LOST`，失控时输出 `[SBUS] FAILSAFE`。主机应立即丢弃旧值，并在停止收帧时超时停车。

当前 HT-10A 实测 CH5 回弹值为 1500，按住为 2000。CH6 为 1000 或 2000。底盘使用 rose-robot-base/ros2/src/rose_teleop 的接收逻辑，旧 ros2_ws 示例不会处理这些失效条件，不用于实车控制。
