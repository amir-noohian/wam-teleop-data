#pragma once

#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <thread>

#include <barrett/detail/ca_macro.h>
#include <barrett/systems/abstract/single_io.h>
#include <barrett/thread/abstract/mutex.h>
#include <barrett/units.h>

#include "follower_gripper.h"
#include "follower_udp_handler.h"
#include "teleop_config_loader.h"

template <size_t DOF>
class Follower : public barrett::systems::System {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

public:
    Input<jp_type> wamJPIn;
    Input<jv_type> wamJVIn;
    Input<boost::tuple<cp_type, Eigen::Quaterniond>> wamTPIn;
    Input<jt_type> dyngravcompTorqueIn;
    Input<jt_type> wamGravIn;
    Input<jt_type> wamDynIn;
    Input<jt_type> filteredEnvironmentTorqueIn;

    Output<jt_type> wamJTOutput;
    Output<jp_type> theirJPOutput;

    Follower(barrett::systems::ExecutionManager* em, FollowerGripper* gripper,
             const TeleopConfig& config, const std::string& sysName = "Follower")
        : System(sysName),
          wamJPIn(this), wamJVIn(this), wamTPIn(this), dyngravcompTorqueIn(this),
          wamGravIn(this), wamDynIn(this), filteredEnvironmentTorqueIn(this),
          wamJTOutput(this, &jtOutputValue), theirJPOutput(this, &theirJPOutputValue),
          mapping(config.sync_mapping), gripper(gripper),
          teleop(config.network.leader_host, config.network.teleop_recv, config.network.teleop_send),
          telemetry(config.network.telemetry_host, config.network.telemetry_port) {
        if (em != nullptr) {
            em->startManaging(*this);
        }
        if (gripper != nullptr) {
            io_running.store(true);
            io_thread = std::thread(&Follower::pollGripper, this);
        }
    }

    ~Follower() override {
        io_running.store(false);
        if (io_thread.joinable()) {
            io_thread.join();
        }
        this->mandatoryCleanUp();
    }

    bool inputsValid() override { return true; }
    bool isLinked() const { return linked.load(); }

    void tryLink() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        linked.store(true);
    }

    void unlink() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        linked.store(false);
        gripper_target.store(GripperCommand::idle);
    }

protected:
    void operate() override {
        const auto started = std::chrono::steady_clock::now();
        const auto& jp = wamJPIn.getValue();
        const auto& jv = wamJVIn.getValue();
        const auto& pose = wamTPIn.getValue();
        const auto& gravity = wamGravIn.getValue();
        const auto& dynamics = wamDynIn.getValue();

        const auto peer = teleop.getLatestTeleopReceived();
        const uint64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (peer && teleopSampleIsFresh(peer->timestamp, now_ns)) {
            for (size_t joint = 0; joint < DOF; ++joint) {
                const double scale = mapping.scales[joint];
                theirJp[joint] = peer->jp[joint] * scale + mapping.offsets[joint];
                leader_joints.jp[joint] = theirJp[joint];
                leader_joints.jv[joint] = peer->jv[joint] * scale;
                leader_joints.dyngravcomp_torque[joint] = peer->dyngravcompTorque[joint] * scale;
                leader_joints.external_torque[joint] = peer->humanTorque[joint] * scale;
                leader_joints.filtered_external_torque[joint] = peer->filteredHumanTorque[joint] * scale;
            }
            leader_pose = packPoseTelemetry(peer->cart_pos.data(), peer->quat);
            GripperCommand command = GripperCommand::idle;
            if (isLinked()) {
                if (peer->gripper_cmd == -1.0) command = GripperCommand::open;
                if (peer->gripper_cmd == 1.0) command = GripperCommand::close;
            }
            gripper_target.store(command);
            theirJPOutputValue->setData(&theirJp);
        } else {
            gripper_target.store(GripperCommand::idle);
            if (linked.exchange(false)) {
                std::cout << "Lost teleop link." << std::endl;
            }
        }

        jt_type torque(0.0);
        jt_type filtered(0.0);
        if (dyngravcompTorqueIn.valueDefined()) {
            torque = dyngravcompTorqueIn.getValue();
        }
        if (filteredEnvironmentTorqueIn.valueDefined()) {
            filtered = filteredEnvironmentTorqueIn.getValue();
        }

        // Position tracking supplies joint feedback. Add dynamics beyond built-in gravity compensation.
        if (isLinked()) {
            control = dynamics - gravity;
            control.template tail<3>().setZero();
        } else {
            control.setZero();
        }
        jtOutputValue->setData(&control);

        const auto& position = boost::get<0>(pose);
        const auto& orientation = boost::get<1>(pose);
        const uint64_t timestamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
            started.time_since_epoch()).count();
        {
            std::unique_lock<std::mutex> lock(gripper_feedback_mutex, std::try_to_lock);
            if (lock.owns_lock()) {
                last_gripper_feedback = gripper_feedback;
            }
        }
        const auto& grip = last_gripper_feedback;
        teleop.send(jp, jv, torque, torque, filtered, position, orientation,
                    grip.torque, grip.position, grip.velocity, timestamp);

        StateTelemetryPacket<DOF> packet{};
        packet.follower = packJointTelemetry<DOF>(jp.data(), jv.data(), torque.data(), torque.data(), filtered.data());
        packet.leader = leader_joints;
        packet.follower_pose = packPoseTelemetry(position.data(), orientation);
        packet.leader_pose = leader_pose;
        packet.gripper_pos = grip.position;
        packet.gripper_vel = grip.velocity;
        packet.gripper_torque = grip.torque;
        packet.gripper = {gripper_telemetry_tag, static_cast<double>(gripper_target.load()),
                          grip.valid ? 1.0 : 0.0, grip.current_a,
                          static_cast<double>(grip.object_status), static_cast<double>(grip.fault)};
        telemetry.send(packet);
    }

private:
    DISALLOW_COPY_AND_ASSIGN(Follower);

    void pollGripper() {
        GripperCommand last_command = GripperCommand::idle;
        GripperFeedback last_feedback{};
        while (io_running.load()) {
            const auto command = gripper_target.load();
            const auto state = gripper->update(command);
            if (command != GripperCommand::idle &&
                (command != last_command || state.valid != last_feedback.valid ||
                 state.fault != last_feedback.fault)) {
                std::cout << "Gripper: received "
                          << (command == GripperCommand::open ? "open" : "close");
                if (state.valid) {
                    std::cout << ", Robotiq fault " << state.fault << '\n';
                } else {
                    std::cout << ", Robotiq status unavailable\n";
                }
            }
            last_command = command;
            last_feedback = state;
            {
                std::lock_guard<std::mutex> lock(gripper_feedback_mutex);
                gripper_feedback = state;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        gripper->update(GripperCommand::idle);
    }

    typename Output<jt_type>::Value* jtOutputValue;
    typename Output<jp_type>::Value* theirJPOutputValue;
    jp_type theirJp{0.0};
    jt_type control{0.0};
    JointTelemetry<DOF> leader_joints{};
    PoseTelemetry leader_pose{{0, 0, 0}, {1, 0, 0, 0}};
    SyncMapping mapping;
    FollowerGripper* gripper;
    FollowerUDPHandler<DOF> teleop;
    TelemetrySender<DOF> telemetry;
    std::atomic<bool> linked{false};
    std::atomic<bool> io_running{false};
    std::atomic<GripperCommand> gripper_target{GripperCommand::idle};
    std::mutex gripper_feedback_mutex;
    GripperFeedback gripper_feedback;
    GripperFeedback last_gripper_feedback;
    std::thread io_thread;
};
