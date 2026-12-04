/*
 * M22 瓴控 CAN 关节电机模拟，说明见 M22LkJointSim.hh
 */
#include "M22LkJointSim.hh"

#include <arpa/inet.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <linux/can.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gazebo/common/Console.hh>

namespace gazebo {

namespace {

constexpr uint16_t kMcastPort = 57732;
constexpr uint16_t kMcastMagic = 0x2934;
constexpr uint32_t kFlagEFF = 1U << 31;
constexpr uint32_t kFlagRTR = 1U << 30;
constexpr uint32_t kFlagERR = 1U << 29;

// 和 ArduPilot AP_Math crc16_ccitt 相同（多项式 0x1021，高位在前）
uint16_t Crc16Ccitt(const uint8_t *buf, size_t len, uint16_t crc)
{
    for (size_t i = 0; i < len; i++) {
        crc ^= uint16_t(buf[i]) << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
        }
    }
    return crc;
}

void PutU16(uint8_t *p, uint16_t v)
{
    p[0] = v & 0xFF;
    p[1] = v >> 8;
}

void PutU32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++) {
        p[i] = (v >> (8 * i)) & 0xFF;
    }
}

int16_t ClampS16(double v)
{
    return int16_t(std::max(-32768.0, std::min(32767.0, std::round(v))));
}

double EnvOr(const char *name, double def)
{
    const char *s = std::getenv(name);
    return (s != nullptr && *s != '\0') ? std::atof(s) : def;
}

physics::JointPtr FindJoint(physics::ModelPtr model, const std::string &name)
{
    if (!model) {
        return nullptr;
    }
    physics::JointPtr j = model->GetJoint(name);
    if (j) {
        return j;
    }
    // 嵌套 include 的关节名带前缀（m22_tricopter::m22_tricopter::xxx_joint），按后缀匹配
    const std::string suffix = "::" + name;
    for (const auto &jj : model->GetJoints()) {
        const std::string sn = jj->GetScopedName();
        if (jj->GetName() == name ||
            (sn.size() > suffix.size() && sn.compare(sn.size() - suffix.size(), suffix.size(), suffix) == 0)) {
            return jj;
        }
    }
    for (const auto &m : model->NestedModels()) {
        j = FindJoint(m, name);
        if (j) {
            return j;
        }
    }
    return nullptr;
}

}  // namespace

M22LkJointSim::~M22LkJointSim()
{
    if (rx_fd_ >= 0) {
        close(rx_fd_);
    }
    if (tx_fd_ >= 0) {
        close(tx_fd_);
    }
    if (can_fd_ >= 0) {
        close(can_fd_);
    }
}

void M22LkJointSim::Load(physics::ModelPtr model, sdf::ElementPtr sdf)
{
    sdf::ElementPtr cfg = (sdf && sdf->HasElement("lk_can")) ? sdf->GetElement("lk_can") : nullptr;
    auto get = [&](const char *key, double def) {
        return (cfg && cfg->HasElement(key)) ? cfg->Get<double>(key) : def;
    };

    enabled_ = EnvOr("M22_LK_CAN", get("enable", 0.0)) > 0.5;
    if (!enabled_) {
        return;
    }
    bus_ = int(get("bus", 0.0));
    {
        std::string tr = (cfg && cfg->HasElement("transport")) ? cfg->Get<std::string>("transport") : "socketcan";
        const char *env = std::getenv("M22_LK_TRANSPORT");
        if (env != nullptr && *env != '\0') {
            tr = env;
        }
        if (tr != "socketcan" && tr != "mcast") {
            gzerr << "[M22 LK] unknown transport '" << tr << "', use socketcan or mcast\n";
            enabled_ = false;
            return;
        }
        socketcan_ = (tr == "socketcan");
    }
    accel_ = EnvOr("M22_LK_ACCEL", get("accel", accel_));
    max_speed_ = get("max_speed", max_speed_);
    iq_per_nm_ = get("iq_per_nm", iq_per_nm_);
    drop_ = EnvOr("M22_LK_DROP", get("drop", 0.0));
    lost_input_ms_ = EnvOr("M22_LK_LOST_MS", get("lost_input_ms", 0.0));
    const double ratio = get("ratio", 10.0);
    const double init_turns = EnvOr("M22_LK_INIT_TURNS", get("init_turns", 0.0));

    // <joint><node/><servo/><name/></joint>；没有配置时用 M22 的约定
    if (cfg && cfg->HasElement("joint")) {
        for (sdf::ElementPtr e = cfg->GetElement("joint"); e; e = e->GetNextElement("joint")) {
            Joint j;
            j.node = e->Get<int>("node");
            j.servo = e->Get<int>("servo");
            j.joint_name = e->Get<std::string>("name");
            joints_.push_back(j);
        }
    } else {
        const struct { int node; int servo; const char *name; } def[] = {
            {1, 0, "m22_tricopter_tilt_pitch_r_joint"},
            {2, 2, "m22_tricopter_tilt_pitch_l_joint"},
            {3, 1, "m22_tricopter_tilt_roll_r_joint"},
            {4, 3, "m22_tricopter_tilt_roll_l_joint"},
        };
        for (const auto &d : def) {
            Joint j;
            j.node = d.node;
            j.servo = d.servo;
            j.joint_name = d.name;
            joints_.push_back(j);
        }
    }
    for (auto &j : joints_) {
        j.ratio = ratio;
        j.zero_motor = 360.0 * ratio * init_turns;
        j.joint = FindJoint(model, j.joint_name);
        if (!j.joint) {
            std::string names;
            for (const auto &jj : model->GetJoints()) {
                names += " " + jj->GetScopedName();
            }
            gzerr << "[M22 LK] joint not found: " << j.joint_name << "; model " << model->GetScopedName()
                  << " joints:" << names << "\n";
        }
    }
    if (!OpenSockets()) {
        gzerr << "[M22 LK] failed to open " << (socketcan_ ? "SocketCAN vcan" : "CAN multicast bus ") << bus_
              << ", LK emulation disabled\n";
        enabled_ = false;
        return;
    }
    gzmsg << "[M22 LK] enabled: " << (socketcan_ ? "socketcan vcan" : "mcast bus ") << bus_ << ", "
          << joints_.size() << " joints, R=" << ratio
          << ", accel " << accel_ << " deg/s^2, init_turns " << init_turns << ", drop " << drop_
          << ", lost_input " << lost_input_ms_ << " ms\n";
}

bool M22LkJointSim::OpenSockets()
{
    return socketcan_ ? OpenSocketCan() : OpenMcast();
}

bool M22LkJointSim::OpenSocketCan()
{
    // 和 ArduPilot SITL CAN_SocketCAN 一样：原始套接字绑定 vcan<bus>。
    // 内核默认不把本套接字发出的帧送回给自己（CAN_RAW_RECV_OWN_MSGS=0），不用另外过滤
    can_fd_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    if (can_fd_ < 0) {
        return false;
    }
    struct ifreq ifr {};
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "vcan%d", bus_);
    if (ioctl(can_fd_, SIOCGIFINDEX, &ifr) == -1) {
        gzerr << "[M22 LK] no SocketCAN interface " << ifr.ifr_name
              << " (sudo ip link add dev " << ifr.ifr_name << " type vcan && sudo ip link set "
              << ifr.ifr_name << " up)\n";
        close(can_fd_);
        can_fd_ = -1;
        return false;
    }
    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(can_fd_, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        close(can_fd_);
        can_fd_ = -1;
        return false;
    }
    return true;
}

bool M22LkJointSim::OpenMcast()
{
    char addr[32];
    snprintf(addr, sizeof(addr), "239.65.82.%d", bus_);
    group_.sin_family = AF_INET;
    group_.sin_port = htons(kMcastPort);
    group_.sin_addr.s_addr = inet_addr(addr);

    // 接收：和 ArduPilot 一样绑定在组播地址上，加入组
    rx_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (rx_fd_ < 0) {
        return false;
    }
    int one = 1;
    setsockopt(rx_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (bind(rx_fd_, (struct sockaddr *)&group_, sizeof(group_)) != 0) {
        return false;
    }
    struct ip_mreq mreq {};
    mreq.imr_multiaddr = group_.sin_addr;
    mreq.imr_interface.s_addr = htonl(INADDR_ANY);
    if (setsockopt(rx_fd_, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) != 0) {
        return false;
    }
    fcntl(rx_fd_, F_SETFL, fcntl(rx_fd_, F_GETFL, 0) | O_NONBLOCK);

    // 发送：单独的套接字，用它的端口过滤掉自己发出的包
    tx_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (tx_fd_ < 0) {
        return false;
    }
    struct sockaddr_in any {};
    any.sin_family = AF_INET;
    any.sin_addr.s_addr = htonl(INADDR_ANY);
    any.sin_port = 0;
    if (bind(tx_fd_, (struct sockaddr *)&any, sizeof(any)) != 0) {
        return false;
    }
    socklen_t len = sizeof(any);
    getsockname(tx_fd_, (struct sockaddr *)&any, &len);
    tx_port_ = ntohs(any.sin_port);
    unsigned char loop = 1;
    setsockopt(tx_fd_, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));
    return true;
}

double M22LkJointSim::AngleDeg(const Joint &j) const
{
    return j.joint ? j.joint->Position(0) * 180.0 / M_PI : j.ref;
}

double M22LkJointSim::SpeedDps(const Joint &j) const
{
    return j.joint ? j.joint->GetVelocity(0) * 180.0 / M_PI : j.ref_v;
}

bool M22LkJointSim::ServoOverride(int servo, double &rad) const
{
    if (!enabled_) {
        return false;
    }
    for (const auto &j : joints_) {
        if (j.servo == servo) {
            rad = j.ref * M_PI / 180.0;
            return true;
        }
    }
    return false;
}

void M22LkJointSim::Update(double sim_time)
{
    if (!enabled_) {
        return;
    }
    // 收包
    uint32_t id;
    uint8_t data[8];
    while (RecvFrame(id, data)) {
        rx_count_++;
        HandleFrame(id, data, sim_time);
    }

    // 推进参考角
    const double dt = (last_time_ < 0.0 || sim_time < last_time_) ? 0.0 : std::min(sim_time - last_time_, 0.05);
    last_time_ = sim_time;
    for (auto &j : joints_) {
        const double meas = AngleDeg(j);
        if (lost_input_ms_ > 0.0 && j.state == 3 && j.last_cmd_time >= 0.0 &&
            (sim_time - j.last_cmd_time) * 1000.0 > lost_input_ms_) {
            j.state = 1;
            j.err |= 0x080;
            j.hold_current = true;
        }
        if (!j.started || j.hold_current) {
            j.ref = meas;
            j.ref_v = 0.0;
            continue;
        }
        const double e = j.tgt - j.ref;
        const double v_stop = std::sqrt(2.0 * accel_ * std::fabs(e));
        const double v_des = std::copysign(std::min(j.vlim, v_stop), e);
        const double dv = std::max(-accel_ * dt, std::min(accel_ * dt, v_des - j.ref_v));
        j.ref_v += dv;
        const double step = j.ref_v * dt;
        if (std::fabs(step) >= std::fabs(e) && step * e >= 0.0) {
            j.ref = j.tgt;
            j.ref_v = 0.0;
        } else {
            j.ref += step;
        }
    }
}

void M22LkJointSim::State1(const Joint &j, uint8_t cmd, uint8_t out[8]) const
{
    out[0] = cmd;
    out[1] = 30;                      // 温度
    PutU16(out + 2, 2400);            // 24.00 V
    PutU16(out + 4, 0);               // 母线电流
    out[6] = uint8_t((j.state << 4) | ((j.err >> 8) & 0x0F));
    out[7] = j.err & 0xFF;
}

void M22LkJointSim::State2(const Joint &j, uint8_t cmd, uint8_t out[8]) const
{
    const double theta = AngleDeg(j);
    const double m = j.ratio * theta + j.zero_motor;
    const double range = 360.0 * j.ratio;
    double single = std::fmod(m, range);
    if (single < 0.0) {
        single += range;
    }
    const double torque = j.joint ? j.joint->GetForce(0) : 0.0;
    out[0] = cmd;
    out[1] = 30;
    PutU16(out + 2, uint16_t(ClampS16(torque * iq_per_nm_)));
    PutU16(out + 4, uint16_t(ClampS16(SpeedDps(j) * j.ratio)));
    PutU16(out + 6, uint16_t(uint32_t(single / range * 65536.0) & 0xFFFF));
}

// 收一帧 11 位标准数据帧、DLC 8；没有就返回 false。扩展帧、远程帧、错误帧和其他长度直接丢掉
bool M22LkJointSim::RecvFrame(uint32_t &id, uint8_t d[8])
{
    while (true) {
        if (socketcan_) {
            struct can_frame f;
            const ssize_t n = read(can_fd_, &f, sizeof(f));
            if (n != ssize_t(sizeof(f))) {
                return false;
            }
            if ((f.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0 || f.can_dlc != 8) {
                continue;
            }
            id = f.can_id & CAN_SFF_MASK;
            memcpy(d, f.data, 8);
            return true;
        }
        uint8_t buf[128];
        struct sockaddr_in src {};
        socklen_t slen = sizeof(src);
        const ssize_t n = recvfrom(rx_fd_, buf, sizeof(buf), MSG_DONTWAIT, (struct sockaddr *)&src, &slen);
        if (n < 0) {
            return false;
        }
        if (ntohs(src.sin_port) == tx_port_ || n < 10) {
            continue;
        }
        uint16_t magic, crc;
        uint32_t fid;
        memcpy(&magic, buf, 2);
        memcpy(&crc, buf + 2, 2);
        memcpy(&fid, buf + 6, 4);
        if (magic != kMcastMagic || crc != Crc16Ccitt(buf + 4, size_t(n) - 4, 0xFFFF)) {
            continue;
        }
        if ((fid & (kFlagEFF | kFlagRTR | kFlagERR)) != 0 || n - 10 != 8) {
            continue;
        }
        id = fid & 0x7FF;
        memcpy(d, buf + 10, 8);
        return true;
    }
}

void M22LkJointSim::SendFrame(uint32_t id, const uint8_t d[8])
{
    if (socketcan_) {
        struct can_frame f {};
        f.can_id = id & CAN_SFF_MASK;
        f.can_dlc = 8;
        memcpy(f.data, d, 8);
        if (write(can_fd_, &f, sizeof(f)) == ssize_t(sizeof(f))) {
            tx_count_++;
        }
        return;
    }
    uint8_t pkt[18] {};
    PutU16(pkt, kMcastMagic);
    PutU16(pkt + 4, 0);                               // flags
    PutU32(pkt + 6, id);
    memcpy(pkt + 10, d, 8);
    PutU16(pkt + 2, Crc16Ccitt(pkt + 4, 14, 0xFFFF));
    sendto(tx_fd_, pkt, sizeof(pkt), 0, (struct sockaddr *)&group_, sizeof(group_));
    tx_count_++;
}

void M22LkJointSim::Reply(const Joint &j, const uint8_t d[8])
{
    if (drop_ > 0.0 && std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < drop_) {
        return;
    }
    SendFrame(uint32_t(0x140 + j.node), d);           // 回复 ID 和请求相同
}

void M22LkJointSim::HandleFrame(uint32_t id, const uint8_t *d, double sim_time)
{
    if (id <= 0x140 || id >= 0x180) {
        return;
    }
    const int node = int(id - 0x140);
    for (auto &j : joints_) {
        if (j.node != node) {
            continue;
        }
        uint8_t out[8] {};
        const double theta = AngleDeg(j);
        switch (d[0]) {
        case 0x9A:
            State1(j, 0x9A, out);
            break;
        case 0x9B:  // 清故障：故障态回到 OFF，要再开启
            j.err = 0;
            if (j.state == 1) {
                j.state = 2;
                j.hold_current = true;
            }
            State1(j, 0x9B, out);
            break;
        case 0x9C:
            State2(j, 0x9C, out);
            break;
        case 0x9D:
            out[0] = 0x9D;
            out[1] = 30;
            break;
        case 0x92: {
            const int64_t v = int64_t(std::llround((j.ratio * theta + j.zero_motor) * 100.0));
            out[0] = 0x92;
            for (int k = 0; k < 7; k++) {
                out[1 + k] = (uint64_t(v) >> (8 * k)) & 0xFF;
            }
            break;
        }
        case 0x94: {
            const double range = 360.0 * j.ratio;
            double single = std::fmod(j.ratio * theta + j.zero_motor, range);
            if (single < 0.0) {
                single += range;
            }
            out[0] = 0x94;
            PutU32(out + 4, uint32_t(std::llround(single * 100.0)) % uint32_t(std::llround(range * 100.0)));
            break;
        }
        case 0x93: {  // 清多圈：多圈角变成单圈值
            const double range = 360.0 * j.ratio;
            const double m = j.ratio * theta + j.zero_motor;
            j.zero_motor -= range * std::floor(m / range);
            out[0] = 0x93;
            break;
        }
        case 0x95:  // 当前位置设为零点
            j.zero_motor = -j.ratio * theta;
            out[0] = 0x95;
            break;
        case 0x80:
            j.state = 2;
            j.hold_current = true;
            out[0] = 0x80;
            break;
        case 0x81:
            j.hold_current = true;
            out[0] = 0x81;
            break;
        case 0x88:
            if (j.state == 2) {
                j.state = 3;
                j.tgt = theta;
                j.ref = theta;
                j.ref_v = 0.0;
                j.hold_current = false;
                j.started = true;
            }
            out[0] = 0x88;
            break;
        case 0xA3:
        case 0xA4: {
            if (j.state == 3) {
                int32_t tgt;
                memcpy(&tgt, d + 4, 4);
                const uint16_t spd = uint16_t(d[2] | (d[3] << 8));
                const double vlim = (d[0] == 0xA4 && spd > 0) ? spd / j.ratio : max_speed_;
                j.tgt = (tgt * 0.01 - j.zero_motor) / j.ratio;
                j.vlim = std::min(vlim, max_speed_);
                if (!j.started) {
                    j.ref = theta;
                    j.ref_v = 0.0;
                }
                j.started = true;
                j.hold_current = false;
                j.last_cmd_time = sim_time;
            }
            State2(j, d[0], out);
            break;
        }
        case 0x40: {  // 读参数
            const uint8_t type = d[1] & 0x0F;
            const uint16_t pid = uint16_t(d[2] | (d[3] << 8));
            out[0] = 0x40;
            PutU16(out + 2, pid);
            const double r = j.ratio;
            const bool r_int = std::fabs(r - std::round(r)) < 1e-6;
            if (pid == 0x00BE && type == 3) {
                PutU16(out + 4, uint16_t(r_int ? std::llround(r) : std::llround(r * 100.0)));
                out[1] = type;
            } else if (pid == 0x00BF && type == 3) {
                PutU16(out + 4, r_int ? 1 : 100);
                out[1] = type;
            } else if (pid == 0x008C && type == 4) {
                PutU16(out + 4, 1000);
                out[1] = type;
            } else if (pid == 0x008E && type == 6) {
                PutU32(out + 4, uint32_t(int32_t(std::llround(max_speed_ * r * 100.0))));
                out[1] = type;
            } else if (pid == 0x0000 && type == 1) {
                out[4] = uint8_t(j.node);
                out[1] = type;
            } else {
                out[1] = 0x20;  // 参数 ID 不存在
            }
            break;
        }
        default:
            return;  // 协议外的命令不回复
        }
        Reply(j, out);
        return;
    }
}

}  // namespace gazebo
