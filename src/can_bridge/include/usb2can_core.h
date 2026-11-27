#pragma once
#ifndef USB2CAN_CORE_H
#define USB2CAN_CORE_H

#include <can_msgs/msg/battery.hpp>
#include <can_msgs/msg/ecu.hpp>
#include <can_msgs/msg/vehicle_status.hpp>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "MsgJD02.h"
#include "MsgNWD.h"
#include "MsgJD01.h"
#include "unistd.h"
#include <cstdlib>
#include <ctime>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <vector>
#include <thread>

namespace USB2CAN
{
struct Param
{
  std::string name;
  int debug_can_port;
  int main_can_port;
  rclcpp::Publisher<can_msgs::msg::Battery>::SharedPtr battery_status_publisher;
  rclcpp::Publisher<can_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_publisher;
  rclcpp::Clock::SharedPtr clock;
};

enum CARTYPE{
  NWD = 0,
  JD03 = 1,
  JD01 = 2,
  JD02 = 3,
  TD = 4

};

enum CanType{
  USB2CAN = 0,
  EthCAN_UDP = 1
};

// static DWORD CAN_device = VCI_USBCAN2; // 如果变量要写到头文件.h中,则最好使用static,以避免multi
//                                        // definitation问题
static DWORD CAN_id = 0; // 默认采用第一个CAN设备, (目前也只有一个CAN设备,即USBCAN2)
// static DWORD CAN_port = 0;

static VCI_BOARD_INFO pInfo; // 获取/存储设备信息
static int count = 0;        // 数据列表中,泳衣存储列表序号

static VCI_INIT_CONFIG config;



static double wheel_radius = 0;  // 车轮半径, 差速底盘中用以通过车轮rpm计算轮速
static double left_wheel_torque, left_wheel_speed, left_wheel_dc;
static double right_wheel_torque, right_wheel_speed, right_wheel_dc;

// void ExitHandler(int sig);

class CAN_app : public rclcpp::Node
{
private:
  rclcpp::Subscription<can_msgs::msg::Ecu>::SharedPtr sub_ecu;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu;
  rclcpp::Publisher<can_msgs::msg::VehicleStatus>::SharedPtr pub_vehicle_status;
  rclcpp::Publisher<can_msgs::msg::Battery>::SharedPtr pub_battery_status;

  CanType canbus_type{static_cast<CanType>(-1)};  // 0: usb2can  1: Eth Can (UDP)
  // 0: usb2can
  int debug_can_port;
  int main_can_port;

  // 1: Eth Can (UDP)
  std::string can1_remote_ip, can2_remote_ip;
  int can1_remote_port, can2_remote_port;
  std::string local_ip;
  int local_port;
  int sock_fd{-1};
  std::string can_eth_card;
  struct sockaddr_in can1_addr_serv, can2_addr_serv;
  int can1_addr_serv_len, can2_addr_serv_len;

  bool param_debug;
  bool param_show_sending_msg;

  double pre_steer;
  double vehicle_weight;

  CARTYPE car_type{static_cast<CARTYPE>(-1)};

  Param usb_parameters;
  std::vector<std::thread> tasks;

  void initROS();

  void ecu_cb(const can_msgs::msg::Ecu::ConstSharedPtr &msg);

  void imu_cb(const sensor_msgs::msg::Imu::ConstSharedPtr &msg);

  void convertStringToType(std::string str);

public:
  CAN_app();
  ~CAN_app();

  void init_usb2can();
  void run_usb2can();

  void init_eth_can();
  void run_eth_can();
  void can_recv_func(int id);

  void run();

  // void ExitHandler(int sig);
};

} // namespace USB2CAN
#endif