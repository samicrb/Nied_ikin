#define DRCF_VERSION 2 // Set 2 or 3 according to drcf version.

#include "../../include/DRFLEx.h"

#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

using namespace DRAFramework;

/**
 * This sample connects to the robot controller and prints DH parameters
 * using get_robot_link_info().
 */

const std::string IP_ADDRESS = "192.168.137.100";
CDRFLEx robot;

bool get_control_access = false;
bool is_standby = false;

std::string to_str(const MONITORING_ACCESS_CONTROL x);
std::string to_str(const ROBOT_STATE x);

static void print6(const char* tag, const float v[6])
{
    std::cout << tag << ": "
        << std::fixed << std::setprecision(6)
        << v[0] << " " << v[1] << " " << v[2] << " "
        << v[3] << " " << v[4] << " " << v[5] << std::endl;
}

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

int main(){
    auto OnMonitroingAccessControlCB = [](const MONITORING_ACCESS_CONTROL access) {
        std::cout << "[OnMonitroingAccessControlCB] Control Access : " << to_str(access) << std::endl;
        if (MONITORING_ACCESS_CONTROL_GRANT == access) {
            get_control_access = true;
            std::cout << "Got Control Access !! " << std::endl;
        }
        if (MONITORING_ACCESS_CONTROL_LOSS == access) {
            get_control_access = false;
        }
    };
    robot.set_on_monitoring_access_control(OnMonitroingAccessControlCB);

    auto OnMonitoringStateCB = [] (const ROBOT_STATE state) {
        std::cout << "[OnMonitoringStateCB] Robot State : " << to_str(state) << std::endl;
        if (STATE_STANDBY == state) {
            is_standby = true;
            std::cout << "Successfully Servo on !! " << std::endl;
        } else {
            is_standby = false;
        }
    };
    robot.set_on_monitoring_state(OnMonitoringStateCB);

    bool ret = robot.open_connection(IP_ADDRESS);
    std::cout << "open connection return value " << ret << std::endl;
    if (true != ret) {
        std::cout << "Cannot open connection to robot @ " << IP_ADDRESS << std::endl;
        return 1;
    }

    robot.setup_monitoring_version(1);

    for (size_t retry = 0; retry < 10; ++retry, std::this_thread::sleep_for(std::chrono::milliseconds(1000))) {
        if (!get_control_access) {
            robot.ManageAccessControl(MANAGE_ACCESS_CONTROL_FORCE_REQUEST);
            continue;
        }
        if (!is_standby) {
            robot.set_robot_control(CONTROL_SERVO_ON);
            continue;
        }
        if (get_control_access && is_standby) break;
    }

    if (!(get_control_access && is_standby)) {
        std::cout << "Failed Setting intended states" << std::endl;
        return 1;
    }

    ROBOT_LINK_INFO link{};
    if (robot.get_robot_link_info(link, 500)) {
        print_link(link, "=== DH Parameters (Robot Link Info) ===");
    } else {
        std::cout << "[ERR] get_robot_link_info failed" << std::endl;
    }

    robot.close_connection();
    return 0;
}

std::string to_str(const MONITORING_ACCESS_CONTROL x)
{
    if (x == MONITORING_ACCESS_CONTROL_REQUEST)  return "MONITORING_ACCESS_CONTROL_REQUEST";
    if (x == MONITORING_ACCESS_CONTROL_DENY)  return "MONITORING_ACCESS_CONTROL_DENY";
    if (x == MONITORING_ACCESS_CONTROL_GRANT)  return "MONITORING_ACCESS_CONTROL_GRANT";
    if (x == MONITORING_ACCESS_CONTROL_LOSS)  return "MONITORING_ACCESS_CONTROL_LOSS";
    if (x == MONITORING_ACCESS_CONTROL_LAST)  return "MONITORING_ACCESS_CONTROL_LAST";
    return "to_str err";
}

std::string to_str(const ROBOT_STATE x)
{
    if (x == STATE_INITIALIZING)  return "STATE_INITIALIZING";
    if (x == STATE_STANDBY)  return "STATE_STANDBY";
    if (x == STATE_MOVING)  return "STATE_MOVING";
    if (x == STATE_SAFE_OFF)  return "STATE_SAFE_OFF";
    if (x == STATE_TEACHING)  return "STATE_TEACHING";
    if (x == STATE_SAFE_STOP)  return "STATE_SAFE_STOP";
    if (x == STATE_EMERGENCY_STOP)  return "STATE_EMERGENCY_STOP";
    if (x == STATE_HOMMING)  return "STATE_HOMMING";
    if (x == STATE_RECOVERY)  return "STATE_RECOVERY";
    if (x == STATE_SAFE_STOP2)  return "STATE_SAFE_STOP2";
    if (x == STATE_SAFE_OFF2)  return "STATE_SAFE_OFF2";
    if (x == STATE_RESERVED1)  return "STATE_RESERVED1";
    if (x == STATE_RESERVED2)  return "STATE_RESERVED2";
    if (x == STATE_RESERVED3)  return "STATE_RESERVED3";
    if (x == STATE_RESERVED4)  return "STATE_RESERVED4";
    if (x == STATE_NOT_READY)  return "STATE_NOT_READY";
    if (x == STATE_LAST)  return "STATE_LAST";
    return "to_str err";
}
