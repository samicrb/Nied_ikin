#ifndef DRCF_VERSION
#define DRCF_VERSION 2
#endif

#include <chrono>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include "../../include/DRFLEx.h"
#include "util.hpp"

using namespace DRAFramework;

// Controller IP address (update to match your robot controller).
const std::string IP_ADDRESS = "192.168.137.100";
// API instance used for all DRFL calls.
CDRFLEx robot;

// Flags updated by monitoring callbacks.
static bool g_got_access = false;
static bool g_is_standby = false;

// Print a 6-element float array with a label.
static void print6(const char* tag, const float v[6])
{
    std::cout << tag << ": "
        << std::fixed << std::setprecision(6)
        << v[0] << " " << v[1] << " " << v[2] << " "
        << v[3] << " " << v[4] << " " << v[5] << std::endl;
}

// Pretty-print DH parameters stored in ROBOT_LINK_INFO.
static void print_link(const ROBOT_LINK_INFO& x, const char* title)
{
    std::cout << title << std::endl;
    print6("a[m]      ", x.a);
    print6("d[m]      ", x.d);
    print6("alpha[rad]", x.alpha);
    print6("theta[rad]", x.theta);
    print6("offset[rad]", x.offset);
    std::cout << "gradient: " << std::fixed << std::setprecision(6) << x.gradient
        << ", rotation: " << x.rotation << std::endl << std::endl;
}

// Print a joint pose (NUM_JOINT elements) with a label.
static void print_pose(const char* tag, const float v[NUM_JOINT])
{
    std::cout << tag << ": "
        << std::fixed << std::setprecision(6)
        << v[0] << " " << v[1] << " " << v[2] << " "
        << v[3] << " " << v[4] << " " << v[5] << std::endl;
}

// Print an IK response (status + target joints).
static void print_ikin_response(const char* tag, LPINVERSE_KINEMATIC_RESPONSE response)
{
    if (response == NULL) {
        std::cout << tag << ": (null response)" << std::endl;
        return;
    }
    std::cout << tag << " status: " << response->_iStatus << std::endl;
    print_pose("  joints", response->_fTargetPos);
}

// Callback for robot state updates (standby check).
static void OnMonitoringStateCB(const ROBOT_STATE eState)
{
    std::cout << "[STATE] state: " << to_str(eState) << std::endl;
    g_is_standby = (eState == STATE_STANDBY);
}

// Callback for access control updates (monitoring permission).
static void OnMonitroingAccessControlCB(const MONITORING_ACCESS_CONTROL eTrasnsitControl)
{
    std::cout << "[ACCESS] status: " << to_str(eTrasnsitControl) << std::endl;
    g_got_access = (eTrasnsitControl == MONITORING_ACCESS_CONTROL_GRANT);
}

int main()
{
    // Open TCP connection to the controller.
    if (!robot.open_connection(IP_ADDRESS)) {
        std::cout << "[BOOT] connect: FAIL (" << IP_ADDRESS << ")" << std::endl;
        return 1;
    }
    std::cout << "[BOOT] connect: OK (" << IP_ADDRESS << ")" << std::endl;

    // Use monitoring version 1 for compatibility with newer callbacks.
    if (!robot.setup_monitoring_version(1)) {
        std::cout << "[BOOT] monitoring version: FAIL (v1)" << std::endl;
        return 1;
    }
    std::cout << "[BOOT] monitoring version: OK (v1)" << std::endl;

    // Register callbacks for state and access control.
    robot.set_on_monitoring_state(OnMonitoringStateCB);
    robot.set_on_monitoring_access_control(OnMonitroingAccessControlCB);

    // Request monitoring access (required to read monitoring data).
    if (!robot.ManageAccessControl(MANAGE_ACCESS_CONTROL_FORCE_REQUEST)) {
        std::cout << "[BOOT] access: REQUEST FAIL" << std::endl;
        return 1;
    }

    // Wait for access grant and standby state.
    for (int retry = 0; retry < 10; ++retry) {
        if (!g_got_access) {
            robot.ManageAccessControl(MANAGE_ACCESS_CONTROL_FORCE_REQUEST);
        }
        if (!g_is_standby) {
            robot.SetRobotControl(CONTROL_SERVO_ON);
        }
        if (g_got_access && g_is_standby) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }

    if (!(g_got_access && g_is_standby)) {
        std::cout << "[BOOT] access/standby: FAIL" << std::endl;
        return 1;
    }

    // Query and print DH parameters.
    ROBOT_LINK_INFO link;
    if (robot.get_robot_link_info(link, 500)) {
        print_link(link, "=== DH Parameters (Robot Link Info) ===");
    } else {
        std::fprintf(stderr, "[ERR] get_robot_link_info failed\n");
    }

    // Use the current task and joint poses as IK inputs.
    LPROBOT_TASK_POSE current_posx = robot.get_current_posx(COORDINATE_SYSTEM_BASE);
    LPROBOT_POSE current_posj = robot.get_current_posj();
    if (!current_posx || !current_posj) {
        std::cout << "[WARN] Unable to read current pose for ikin calls" << std::endl;
    } else {
        // Build a target pose from the current task pose.
        float target_pos[NUM_TASK];
        for (int i = 0; i < NUM_TASK; ++i) {
            target_pos[i] = current_posx->_fTargetPos[i];
        }

        // Determine solution space from the current joint position.
        unsigned char solution = robot.get_solution_space(current_posj->_fPosition);
        std::cout << "Using solution space: " << static_cast<int>(solution) << std::endl;

        // Basic IK call (returns joint pose directly).
        LPROBOT_POSE ikin_basic = robot.ikin(target_pos, solution, COORDINATE_SYSTEM_BASE);
        if (ikin_basic) {
            print_pose("ikin", ikin_basic->_fPosition);
        } else {
            std::cout << "ikin: (null response)" << std::endl;
        }

        // Extended IK calls with additional options.
        unsigned char ref_pos_opt = 0;
        print_ikin_response("ikin (extension)", robot.ikin(target_pos, solution, COORDINATE_SYSTEM_BASE, ref_pos_opt));

        // IK call with iteration thresholds.
        float iter_threshold[NUMBER_OF_ITER_THRESHOULD];
        iter_threshold[0] = 0.0001f;
        iter_threshold[1] = 0.001f;
        print_ikin_response("ikin (with iteration threshold)", robot.ikin(target_pos, solution, COORDINATE_SYSTEM_BASE, iter_threshold));

        print_ikin_response("ikin_norm", robot.ikin_norm(target_pos, solution, COORDINATE_SYSTEM_BASE, ref_pos_opt));
    }

    // Close connection before exiting.
    robot.close_connection();
    std::cout << "Connection closed" << std::endl;
    return 0;
}
