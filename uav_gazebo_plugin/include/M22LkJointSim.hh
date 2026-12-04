/*
 * M22 瓴控 CAN 关节电机模拟（Gazebo 侧）
 *
 * 接 ArduPilot SITL 的虚拟 CAN，按《瓴控 CAN通信协议 V2.4》回复。两种传输，和 SITL 的
 * SIM_CAN_TYPEn 对应，两边必须一致：
 *   transport=socketcan（默认，SIM_CAN_TYPEn 2）：Linux SocketCAN 接口 vcan<bus>，要先建好
 *     （sudo ip link add dev vcan0 type vcan && sudo ip link set vcan0 up），可用 candump 看总线
 *   transport=mcast（SIM_CAN_TYPEn 1）：组播 UDP 239.65.82.<bus>:57732，包格式见
 *     ArduPilot libraries/AP_HAL_SITL/CAN_Multicast.cpp
 * 环境变量 M22_LK_TRANSPORT=socketcan/mcast 优先于 SDF。
 * 回复的命令：
 * 0x9A/0x9B 状态 1、0x9C 状态 2、0x92 多圈、0x94 单圈、0x95 设零、0x80/0x81/0x88、
 * 0x40 读参数（减速比等）、0xA3/0xA4 多圈位置。
 *
 * 电机模型：0xA4 的目标经过速度上限（帧里的速度字段和 max_speed 取小）和加速度上限 accel，
 * 生成参考角，交给原来的关节位置 PID（/gazebo/command/tilt1_pos）跟踪。回复里的角度、
 * 速度取 Gazebo 关节的真实值，所以飞控看到的是关节的实际运动。
 *
 * 故障注入（SDF 或环境变量）：上电多圈偏整圈 init_turns、回复丢包率 drop、
 * 丢输入保护 lost_input_ms。
 */
#pragma once

#include <cstdint>
#include <netinet/in.h>
#include <random>
#include <string>
#include <vector>

#include <gazebo/physics/physics.hh>
#include <sdf/sdf.hh>

namespace gazebo {

class M22LkJointSim {
public:
    ~M22LkJointSim();

    // 读 <lk_can> 配置；环境变量 M22_LK_CAN=1 可以强制打开
    void Load(physics::ModelPtr model, sdf::ElementPtr sdf);

    bool Enabled() const { return enabled_; }

    // 每个物理步调用：收发 CAN、推进参考角
    void Update(double sim_time);

    // servo 号由 LK 电机控制时返回 true，rad 为关节参考角
    bool ServoOverride(int servo, double &rad) const;

private:
    struct Joint {
        int node = 0;
        int servo = -1;
        std::string joint_name;
        physics::JointPtr joint;
        double ratio = 10.0;        // 减速比 R
        double zero_motor = 0.0;    // 电机多圈角 M = R*θ + zero_motor（度）
        uint8_t state = 3;          // 3 ON
        uint16_t err = 0;
        bool hold_current = false;  // OFF/停止：参考角跟着实测角
        double tgt = 0.0;           // 目标角（输出端，度）
        double vlim = 0.0;          // 本次目标的速度上限（输出端，度/秒）
        double ref = 0.0;           // 参考角
        double ref_v = 0.0;
        bool started = false;
        double last_cmd_time = -1.0;
    };

    bool OpenSockets();
    bool OpenSocketCan();
    bool OpenMcast();
    bool RecvFrame(uint32_t &id, uint8_t d[8]);
    void SendFrame(uint32_t id, const uint8_t d[8]);
    void HandleFrame(uint32_t id, const uint8_t *d, double sim_time);
    void Reply(const Joint &j, const uint8_t d[8]);
    void State1(const Joint &j, uint8_t cmd, uint8_t out[8]) const;
    void State2(const Joint &j, uint8_t cmd, uint8_t out[8]) const;
    double AngleDeg(const Joint &j) const;
    double SpeedDps(const Joint &j) const;

    bool enabled_ = false;
    int bus_ = 0;
    double accel_ = 3000.0;         // 输出端 度/秒²
    double max_speed_ = 1800.0;     // 输出端 度/秒（电机参数 maxSpeed / R）
    double iq_per_nm_ = 100.0;      // 关节力矩 → Iq 原始值
    double drop_ = 0.0;
    double lost_input_ms_ = 0.0;
    std::vector<Joint> joints_;

    bool socketcan_ = true;         // true: SocketCAN vcan<bus>；false: 组播 UDP
    int can_fd_ = -1;
    int rx_fd_ = -1;
    int tx_fd_ = -1;
    uint16_t tx_port_ = 0;
    struct sockaddr_in group_ {};
    double last_time_ = -1.0;
    std::mt19937 rng_{12345};
    uint64_t rx_count_ = 0;
    uint64_t tx_count_ = 0;
};

}  // namespace gazebo
