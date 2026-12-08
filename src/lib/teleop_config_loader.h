#pragma once
#include <array>
#include <cmath>
#include <vector>
#include <string>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <boost/filesystem.hpp>

struct NetworkConfig {
    std::string leader_host;
    std::string follower_host;
    int teleop_send;
    int teleop_recv;
    std::string telemetry_host;
    int telemetry_port;
};

struct SyncMapping {
    std::vector<double> scales, offsets;
};

struct RobotTeleopConfig {
    std::vector<double> sync_pos;
    bool vertical;
};

struct GripperConfig {
    bool usable;
    std::string driver;
    std::string joystick;
    std::string device;
    int baud;
    int slave_id;
    int open_position;
    int close_position;
    int speed;
    int force;
};

struct PolicyConfig {
    int state_port = 6556;
    int command_port = 6555;
    int timeout_ms = 100;
    double max_speed_rad_s = 0.5;
    double max_error_rad = 0.15;
    std::array<double, 7> min_joint_rad{{-2.6, -2.0, -2.8, -0.9, -4.76, -1.6, -3.0}};
    std::array<double, 7> max_joint_rad{{2.6, 2.0, 2.8, 3.1, 1.24, 1.6, 3.0}};
};

struct TeleopConfig {
    NetworkConfig network;
    SyncMapping sync_mapping;
    RobotTeleopConfig leader, follower;
    GripperConfig gripper;
    PolicyConfig policy;
};

namespace YAML {

template<> struct convert<NetworkConfig> {
    static bool decode(const Node& node, NetworkConfig& c) {
        c.leader_host = node["leader_host"].as<std::string>();
        c.follower_host = node["follower_host"].as<std::string>();
        c.teleop_send = node["teleop_send"].as<int>();
        c.teleop_recv = node["teleop_recv"].as<int>();
        c.telemetry_host = node["telemetry_host"].as<std::string>(
            node["policy_host"].as<std::string>("127.0.0.1"));
        c.telemetry_port = node["telemetry_port"].as<int>(node["policy_send"].as<int>(6554));
        if (c.telemetry_port < 0 || c.telemetry_port > 65535) {
            std::cerr << "Invalid telemetry port: " << c.telemetry_port << std::endl;
            return false;
        }
        return true;
    }
};

template<> struct convert<GripperConfig> {
    static bool decode(const Node& node, GripperConfig& c) {
        c.usable = node["usable"].as<bool>();
        c.driver = node["driver"].as<std::string>("robotiq");
        c.joystick = node["joystick"].as<std::string>("/dev/input/js0");
        c.device = node["device"].as<std::string>("");
        c.baud = node["baud"].as<int>(115200);
        c.slave_id = node["slave_id"].as<int>(9);
        c.open_position = node["open_position"].as<int>(0);
        c.close_position = node["close_position"].as<int>(255);
        c.speed = node["speed"].as<int>(64);
        c.force = node["force"].as<int>(32);
        if (c.usable) {
            if (c.driver != "robotiq") {
                std::cerr << "The installed gripper driver is Robotiq. Configure gripper.driver as robotiq." << std::endl;
                return false;
            }
            const auto is_byte = [](int value) { return value >= 0 && value <= 255; };
            return !c.device.empty() && c.baud > 0 && c.slave_id >= 1 && c.slave_id <= 247 &&
                is_byte(c.open_position) && is_byte(c.close_position) && c.open_position < c.close_position &&
                is_byte(c.speed) && is_byte(c.force);
        }
        return true;
    }
};

template<> struct convert<SyncMapping> {
    static bool decode(const Node& node, SyncMapping& c) {
        c.scales = node["scales"].as<std::vector<double>>();
        c.offsets = node["offsets"].as<std::vector<double>>();
        return true;
    }
};

template<> struct convert<RobotTeleopConfig> {
    static bool decode(const Node& node, RobotTeleopConfig& c) {
        c.sync_pos = node["sync_pos"].as<std::vector<double>>();
        c.vertical = node["vertical"].as<bool>();
        return true;
    }
};

template<> struct convert<TeleopConfig> {
    static bool decode(const Node& node, TeleopConfig& c) {
        c.network = node["network"].as<NetworkConfig>();
        if (!node["network"]["telemetry_port"] && node["policy"] &&
            !node["policy"]["on_follower"].as<bool>(true)) {
            c.network.telemetry_port = 0;
        }
        c.sync_mapping = node["sync_mapping"].as<SyncMapping>();
        c.leader = node["leader"].as<RobotTeleopConfig>();
        c.follower = node["follower"].as<RobotTeleopConfig>();
        c.gripper = node["gripper"].as<GripperConfig>();
        const auto policy = node["policy"];
        if (policy) {
            auto& p = c.policy;
            p.state_port = policy["state_port"].as<int>(p.state_port);
            p.command_port = policy["command_port"].as<int>(p.command_port);
            p.timeout_ms = policy["timeout_ms"].as<int>(p.timeout_ms);
            p.max_speed_rad_s = policy["max_speed_rad_s"].as<double>(p.max_speed_rad_s);
            p.max_error_rad = policy["max_error_rad"].as<double>(p.max_error_rad);
            p.min_joint_rad = policy["min_joint_rad"].as<std::array<double, 7>>(p.min_joint_rad);
            p.max_joint_rad = policy["max_joint_rad"].as<std::array<double, 7>>(p.max_joint_rad);
        }
        return true;
    }
};

} // namespace YAML

inline TeleopConfig load_teleop_config(const std::string& config_dir) {
    try {
        boost::filesystem::path main_config_path = boost::filesystem::path(config_dir) / "teleop_config.yaml";
        YAML::Node main_yaml = YAML::LoadFile(main_config_path.string());

        return main_yaml.as<TeleopConfig>();
    } catch (const YAML::Exception& e) {
        std::cerr << "Error loading from config dir (" << config_dir << "): " << e.what() << std::endl;
        throw;
    }
}
