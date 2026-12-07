#pragma once

#include <boost/asio.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

// tightly packed layouts
#pragma pack(push, 1)

template <size_t DOF>
struct LeaderToFollowerPacket {
    double jp[DOF];
    double jv[DOF];
    double dyngravcompTorque[DOF];
    double humanTorque[DOF];
    double filteredHumanTorque[DOF];
    double cart_pos[3];   // x, y, z
    double quat[4];   // w, x, y, z
    double reserved_scale[DOF]; // Keep the upstream arm-packet layout.
    double gripper_cmd;
    double reserved_cancel;
    uint64_t timestamp;
};

template <size_t DOF>
struct FollowerToLeaderPacket {
    double jp[DOF];
    double jv[DOF];
    double dyngravcompTorque[DOF];
    double environmentTorque[DOF];
    double filteredEnvironmentTorque[DOF];
    double cart_pos[3];   // x, y, z
    double quat[4];   // w, x, y, z
    double gripper_torque;
    double gripper_pos;
    double gripper_vel;
    uint64_t timestamp;
};

template <size_t DOF>
struct JointTelemetry {
    double jp[DOF];
    double jv[DOF];
    double dyngravcomp_torque[DOF];
    double external_torque[DOF];
    double filtered_external_torque[DOF];
};

struct PoseTelemetry {
    double position[3];
    double quaternion[4]; // w, x, y, z
};

constexpr double gripper_telemetry_tag = 0x524f424f;

struct GripperRecording {
    double tag;
    double command; // -1 open, 0 idle, +1 close
    double feedback_valid;
    double current_a;
    double object_status;
    double fault;
};

// Matches the upstream wire size. Gripper recording uses six former policy values.
template <size_t DOF>
struct StateTelemetryPacket {
    JointTelemetry<DOF> follower;
    JointTelemetry<DOF> leader;
    double reserved_action[7 * DOF - 6];
    GripperRecording gripper;
    PoseTelemetry follower_pose;
    PoseTelemetry leader_pose;
    double gripper_pos;
    double gripper_vel;
    double gripper_torque;
    uint64_t reserved_time[2];
};

#pragma pack(pop)

static_assert(sizeof(LeaderToFollowerPacket<7>) == 416, "Leader packet layout changed");
static_assert(sizeof(FollowerToLeaderPacket<7>) == 368, "Follower packet layout changed");
static_assert(sizeof(StateTelemetryPacket<7>) == 1104, "Recorder packet layout changed");

inline bool teleopSampleIsFresh(uint64_t timestamp, uint64_t now) {
    constexpr uint64_t timeout_ns = 20 * 1000 * 1000;
    return timestamp <= now && now - timestamp <= timeout_ns;
}

template <size_t DOF>
struct LeaderReceivedData {
    Eigen::Matrix<double, DOF, 1> jp;
    Eigen::Matrix<double, DOF, 1> jv;
    Eigen::Matrix<double, DOF, 1> dyngravcompTorque;
    Eigen::Matrix<double, DOF, 1> environmentTorque;
    Eigen::Matrix<double, DOF, 1> filteredEnvironmentTorque;
    Eigen::Matrix<double, 3, 1> cart_pos;
    Eigen::Quaterniond quat;
    double gripper_torque;
    double gripper_pos;
    double gripper_vel;
    uint64_t timestamp;
};

template <size_t DOF>
struct FollowerReceivedData {
    Eigen::Matrix<double, DOF, 1> jp;
    Eigen::Matrix<double, DOF, 1> jv;
    Eigen::Matrix<double, DOF, 1> dyngravcompTorque;
    Eigen::Matrix<double, DOF, 1> humanTorque;
    Eigen::Matrix<double, DOF, 1> filteredHumanTorque;
    Eigen::Matrix<double, 3, 1> cart_pos;
    Eigen::Quaterniond quat;
    double gripper_cmd;
    uint64_t timestamp;
};

template <size_t DOF>
JointTelemetry<DOF> packJointTelemetry(const double* jp, const double* jv,
                                       const double* dynamics, const double* external,
                                       const double* filtered) {
    JointTelemetry<DOF> data;
    std::memcpy(data.jp, jp, sizeof(data.jp));
    std::memcpy(data.jv, jv, sizeof(data.jv));
    std::memcpy(data.dyngravcomp_torque, dynamics, sizeof(data.dyngravcomp_torque));
    std::memcpy(data.external_torque, external, sizeof(data.external_torque));
    std::memcpy(data.filtered_external_torque, filtered, sizeof(data.filtered_external_torque));
    return data;
}

inline PoseTelemetry packPoseTelemetry(const double* position, const Eigen::Quaterniond& rotation) {
    return {{position[0], position[1], position[2]}, {rotation.w(), rotation.x(), rotation.y(), rotation.z()}};
}

// The recorder is a separate UDP destination. Only outbound state uses this socket.
template <size_t DOF>
class TelemetrySender {
public:
    TelemetrySender(const std::string& host, int port);
    ~TelemetrySender();

    void send(const StateTelemetryPacket<DOF>& packet);

private:
    void sendLoop();

    boost::asio::io_context io_context;
    boost::asio::ip::udp::socket socket;
    boost::asio::ip::udp::endpoint destination;
    std::mutex mutex;
    std::condition_variable condition;
    StateTelemetryPacket<DOF> pending{};
    bool has_pending = false;
    bool stopping = false;
    std::thread worker;
};
