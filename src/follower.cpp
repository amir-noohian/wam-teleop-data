/*
 * ex11_master_master.cpp
 *
 *  Created on: Feb 22, 2010
 *      Author: Christopher Dellin
 *      Author: Dan Cody
 *      Author: Brian Zenowich
 */

// A version of 7-DOF follower.

#include <barrett/systems/pid_controller.h>
#include <barrett/systems/tool_torque_to_joint_torques.h>
#include <iostream>
#include <libconfig.h++>
#include <stdexcept>
#include <string>

#include <boost/thread.hpp>

#include <barrett/detail/stl_utils.h>
#include <barrett/os.h>
#include <barrett/products/product_manager.h>
#include <barrett/systems.h>
#include <barrett/units.h>

#define BARRETT_SMF_VALIDATE_ARGS
#include <barrett/standard_main_function.h>

#include "lib/follower.h"
#include "lib/utils.h"
#include "lib/follower_dynamics_4dof.h"
#include "lib/dynamic_external_torque.h"
#include "lib/follower_vertical_dynamics.h"
// #include "lib/trajectory_smoother.h"

using namespace barrett;
using detail::waitForEnter;

static void validate_policy_config(const TeleopConfig& config) {
    const auto& p = config.policy;
    const std::array<int, 5> ports{{p.state_port, p.command_port, config.network.telemetry_port,
                                   config.network.teleop_send, config.network.teleop_recv}};
    const auto valid_port = [&](int port) {
        return port >= 1 && port <= 65535 && std::count(ports.begin(), ports.end(), port) == 1;
    };
    if (!valid_port(p.state_port) || !valid_port(p.command_port) || p.timeout_ms <= 0 ||
        !std::isfinite(p.max_speed_rad_s) || p.max_speed_rad_s <= 0 ||
        !std::isfinite(p.max_error_rad) || p.max_error_rad <= 0) {
        throw std::invalid_argument("Policy needs two unused UDP ports and positive speed, error and timeout limits");
    }
    for (size_t joint = 0; joint < p.min_joint_rad.size(); ++joint) {
        if (!std::isfinite(p.min_joint_rad[joint]) || !std::isfinite(p.max_joint_rad[joint]) ||
            p.min_joint_rad[joint] >= p.max_joint_rad[joint]) {
            throw std::invalid_argument("Invalid policy joint position limits");
        }
    }
}

bool validate_args(int argc, char** argv) {
    const std::string config_dir = get_teleop_config_directory();
    if (config_dir.empty()) {
        throw std::runtime_error("No valid configuration directory found.");
    }

    try {
        TeleopConfig config = load_teleop_config(config_dir);
        validate_policy_config(config);
        print_follower_banner(config);
    } catch (const std::exception& error) {
        std::cerr << "Follower configuration failed: " << error.what() << '\n';
        return false;
    }
    return true;
}

template <size_t DOF> int wam_main(int argc, char **argv, ProductManager &pm, systems::Wam<DOF> &wam) {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

    const std::string config_dir = get_teleop_config_directory();
    if (config_dir.empty()) {
        throw std::runtime_error("No valid configuration directory found.");
    }

    const TeleopConfig config = load_teleop_config(config_dir);

    jp_type SYNC_POS; // the position each WAM should move to before linking
    if (DOF == 7) {
        for (int i = 0; i < 7; ++i) {
            SYNC_POS[i] = config.follower.sync_pos[i];
        }

    } else {
        printf("Error: 7 DOF supported\n");
        return false;
    }

    std::unique_ptr<FollowerGripper> gripper;
    try {
        gripper = FollowerGripper::open(config.gripper);
        if (gripper) {
            std::cout << "Robotiq serial port open: " << config.gripper.device << '\n';
        }
    } catch (const std::exception& error) {
        std::cerr << "Follower gripper unavailable: " << error.what() << '\n';
    }

    barrett::systems::Summer<jt_type, 3> customjtSum;
    pm.getExecutionManager()->startManaging(customjtSum);

    FollowerDynamics<DOF> followerDynamics(pm.getExecutionManager());
    DynamicExternalTorque<DOF> dynamicExternalTorque(pm.getExecutionManager());

    FollowerDynamics<DOF>* horizontalGravity = nullptr;
    FollowerVerticalDynamics<DOF>* followerVerticalDynamics = nullptr;
    if (config.follower.vertical) {
        horizontalGravity = new FollowerDynamics<DOF>(pm.getExecutionManager());
        followerVerticalDynamics = new FollowerVerticalDynamics<DOF>(pm.getExecutionManager());
    }
    
    barrett::systems::FirstOrderFilter<jt_type> extFilter;
    jt_type omega_p(80.0);
    extFilter.setLowPass(omega_p);
    pm.getExecutionManager()->startManaging(extFilter);

    jv_type jv;
    jv.setConstant(0.0);
    systems::Constant<jv_type> zeroVelocity(jv);
    pm.getExecutionManager()->startManaging(zeroVelocity);

    ja_type ja;
    ja.setConstant(0.0);
    systems::Constant<ja_type> zeroAcceleration(ja);
    pm.getExecutionManager()->startManaging(zeroAcceleration);

    Follower<DOF> follower(pm.getExecutionManager(), gripper.get(), config);

    // values needed for dynamics. zero vel and acc is just grav comp.
    systems::connect(wam.jpOutput, followerDynamics.jpInputDynamics);
    systems::connect(wam.jvOutput, followerDynamics.jvInputDynamics);
    systems::connect(zeroAcceleration.output, followerDynamics.jaInputDynamics);

    if (config.follower.vertical) {
        systems::connect(wam.jpOutput, horizontalGravity->jpInputDynamics);
        systems::connect(zeroVelocity.output, horizontalGravity->jvInputDynamics);
        systems::connect(zeroAcceleration.output, horizontalGravity->jaInputDynamics);

        systems::connect(followerDynamics.dynamicsFeedFWD, followerVerticalDynamics->followerDynamicsIn);
        systems::connect(horizontalGravity->dynamicsFeedFWD, followerVerticalDynamics->horizontalGravityIn);
        systems::connect(wam.gravity.output, followerVerticalDynamics->gravityIn);
    }

    // follower info
    systems::connect(wam.jpOutput, follower.wamJPIn);
    systems::connect(wam.jvOutput, follower.wamJVIn);
    systems::connect(dynamicExternalTorque.wamExternalTorqueOut, follower.dyngravcompTorqueIn);
    systems::connect(wam.gravity.output, follower.wamGravIn);
    systems::connect(wam.toolPose.output, follower.wamTPIn);
    systems::connect(extFilter.output, follower.filteredEnvironmentTorqueIn);
    if (config.follower.vertical) {
        systems::connect(followerVerticalDynamics->followerVerticalDynamicsOut, follower.wamDynIn);
    } else {
        systems::connect(followerDynamics.dynamicsFeedFWD, follower.wamDynIn);
    }

    // if using dyn_comp-grav_comp as feedforward then customjtSum will find the the non dynamically compensated ext torque
    systems::connect(follower.wamJTOutput, customjtSum.getInput(0));
    systems::connect(wam.gravity.output, customjtSum.getInput(1));
    systems::connect(wam.supervisoryController.output, customjtSum.getInput(2));
    systems::connect(customjtSum.output, dynamicExternalTorque.wamTorqueSumIn);

    // pass dynamics for other systems
    if (config.follower.vertical) {
        systems::connect(followerVerticalDynamics->followerVerticalDynamicsOut, dynamicExternalTorque.wamDynamicsIn);
    } else {
        systems::connect(followerDynamics.dynamicsFeedFWD, dynamicExternalTorque.wamDynamicsIn);
    }

    systems::connect(dynamicExternalTorque.wamExternalTorqueOut, extFilter.input);

    wam.gravityCompensate();

    std::string line;
    v_type gainTmp;

    bool going = true;

    while (going) {
        printf(">>> ");
        if (!std::getline(std::cin, line)) {
            break;
        }

        switch (line.empty() ? '\0' : line.front()) {
        case 'l':
            follower.disarmPolicy();
            if (follower.isLinked()) {
                follower.unlink();
                printf("unlinked");
            } else {
                wam.moveTo(SYNC_POS, true);

                printf("Press [Enter] to link with the other WAM.");
                waitForEnter();
                follower.tryLink();
                wam.trackReferenceSignal(follower.theirJPOutput);
                systems::connect(follower.wamJTOutput, wam.input);

                btsleep(0.1); // wait an execution cycle or two
                if (follower.isLinked()) {
                    printf("Linked with remote WAM.\n");
                } else {
                    printf("WARNING: Linking was unsuccessful.\n");
                }
            }

            break;

        case 'h':
            if (follower.isLinked()) {
                printf("Unlink before moving to the sync pose.\n");
            } else {
                follower.disarmPolicy();
                wam.moveTo(SYNC_POS, true);
            }
            break;

        case 'g': {
            if (pm.getSafetyModule()->getMode() != SafetyModule::ACTIVE) {
                printf("Set the safety pendant to Active before moving to the policy start.\n");
                break;
            }
            const auto start = follower.policyStartPosition();
            if (!start) {
                printf("Start pose unavailable. Check that the Python runner is running, the pose is within "
                       "policy limits, and the follower is disarmed and unlinked.\n");
                break;
            }
            const jp_type current = wam.getJointPositions();
            if (!current.allFinite()) {
                printf("Current joint position is unavailable.\n");
                break;
            }
            if ((current - *start).cwiseAbs().maxCoeff() > 0.001) {
                printf("Moving to the recorded policy start pose.\n");
                wam.moveTo(current, *start, true, std::min(0.5, config.policy.max_speed_rad_s), 0.5);
            }
            printf("Start-pose move complete. Press 'p' to arm the policy.\n");
            break;
        }

        case 'p':
            if (follower.disarmPolicy()) {
                printf("Policy disarmed. Holding the current joint position.\n");
            } else if (pm.getSafetyModule()->getMode() != SafetyModule::ACTIVE) {
                printf("Set the safety pendant to Active before arming the policy.\n");
            } else if (follower.armPolicy()) {
                wam.trackReferenceSignal(follower.policyJPOutput);
                printf("Policy armed. Waiting for local joint targets.\n");
            } else {
                printf("Could not arm policy. Check teleop link and policy joint limits.\n");
            }
            break;

        case 't':
            size_t jointIndex;
            {
                size_t jointNumber;
                std::cout << "\tJoint: ";
                std::cin >> jointNumber;
                jointIndex = jointNumber - 1;

                if (jointIndex >= DOF) {
                    std::cout << "\tBad joint number: " << jointNumber;
                    break;
                }
            }

            char gainId;
            std::cout << "\tGain identifier (p, i, or d): ";
            std::cin >> line;
            gainId = line[0];

            std::cout << "\tCurrent value: ";
            switch (gainId) {
            case 'p':
                gainTmp = wam.jpController.getKp();
                break;
            case 'i':
                gainTmp = wam.jpController.getKi();
                break;
            case 'd':
                gainTmp = wam.jpController.getKd();
                break;

            default:
                std::cout << "\tBad gain identifier.";
            }
            std::cout << gainTmp[jointIndex] << std::endl;

            std::cout << "\tNew value: ";
            std::cin >> gainTmp[jointIndex];
            switch (gainId) {
            case 'p':
                wam.jpController.setKp(gainTmp);
                break;
            case 'i':
                wam.jpController.setKi(gainTmp);
                break;
            case 'd':
                wam.jpController.setKd(gainTmp);
                break;

            default:
                std::cout << "\tBad gain identifier.";
            }

            break;
        case 'x':
            going = false;
            break;

        default:
            printf("\n");
            printf("    'l'  start/stop teleop linking. press enter for both robots after they are in linking position\n");
            printf("    'h'  move the follower to its configured sync pose\n");
            printf("    'g'  move the follower to the recorded start pose from the Python policy\n");
            printf("    'p'  arm/disarm the local Python policy\n");
            printf("    't'  tune control gains\n");
            printf("    'x'  exit\n");
            printf("\n");

            break;
        }
    }

    follower.unlink();
    follower.disarmPolicy();

    pm.getSafetyModule()->waitForMode(SafetyModule::IDLE);

    return 0;
}
