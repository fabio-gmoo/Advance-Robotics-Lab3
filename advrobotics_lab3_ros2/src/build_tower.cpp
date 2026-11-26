// build_tower.cpp
// Advanced Robotics - Lab 3 - Section 4.5 "Application: building a tower"
//
// Picks 1 to 4 soft cubes lying on the table and stacks them into a tower at a
// target position. Cartesian positions are converted into joint angles by the
// existing "invkin" service (ik_server node). Joint motions are smoothed with a
// cosine interpolation between the current and the target configuration.
//
// Usage (all values in cm):
//   ros2 run advrobotics_lab3_ros2 build_tower x1 y1 z1 [x2 y2 z2 ... x4 y4 z4] xt yt zt
//     (xi,yi,zi) : position of cube i on the table (1 to 4 cubes, cube 1 is the base)
//     (xt,yt,zt) : position where the tower is built
//   At the end the operator says if the tower is standing; each trial is appended
//   to experiment_results.csv (number of cubes, positions, duration, success).
//
// Example:
//   ros2 run advrobotics_lab3_ros2 build_tower 6 9 0  10 0 0  8 -6 0

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "advrobotics_lab3_interfaces/msg/joints.hpp"
#include "advrobotics_lab3_interfaces/msg/gripper.hpp"
#include "advrobotics_lab3_interfaces/srv/invkin.hpp"

#include "Kinematics.h"   // rad2deg(), deg2rad(), computeForwardKinematics(), LINK1..3

using namespace std::chrono_literals;
using Joints  = advrobotics_lab3_interfaces::msg::Joints;
using Gripper = advrobotics_lab3_interfaces::msg::Gripper;
using Invkin  = advrobotics_lab3_interfaces::srv::Invkin;

// ------------------------- Tunable constants -------------------------------
// Smooth motion (2x faster)
static constexpr float CMD_RATE        = 40.0;   // Hz, intermediate commands per second
static constexpr float MOVE_DURATION   = 1.8;   // s, duration of one joint motion (was 2.5)
static constexpr float HOLD_DURATION   = 0.4;    // s, time to settle at the target (was 1.0)

// Geometry (cm)
static constexpr float CUBE_HEIGHT      = 2.5;  // edge of a soft cube (MEASURE IT)
static constexpr float GRASP_Z_OFFSET   = 0.7;  // grasp/release this much above the given z (avoid hitting the table)
static constexpr float APPROACH_HEIGHT  = 4.0;  // height above a point before going down (empty gripper)
static constexpr float TRANSPORT_HEIGHT = 7.0;  // height above the points while carrying a cube
static constexpr float RELEASE_Z_EXTRA  = 0.3;  // release the cubes on the tower this much higher than the grasp
// Extra release height for each level of the tower (cm). Because of the tilt, the
// corner of the carried cube hits the cube below, so it is released slightly in the
// air and drops onto the tower. The higher the level, the larger the tilt -> larger value.
//                                              level:  0     1     2     3
static constexpr float STACK_RELEASE_EXTRA[4]       = { 0.0f, 0.5f, 1.0f, 1.5f };

// Tilt compensation: the robot has no wrist, so the gripper is tilted by (q2+q3)
// and the released cube lands further from the robot; the higher the level, the
// larger the shift. Each cube is released this much closer to the robot per level.
static constexpr float PLACE_CORR_PER_LEVEL = 0.5;   // cm per level (MEASURE AND TUNE)

// Calibration of the real position of the gripper (from measurements).
// Model: measured_xy = M * commanded_xy + B   ->   commanded_xy = M^-1 * (desired_xy - B)
// Identity (no correction) by default: M = [1 0; 0 1], B = [0 0].
static constexpr float CAL_M11 = 1.0, CAL_M12 = 0.0;
static constexpr float CAL_M21 = 0.0, CAL_M22 = 1.0;
static constexpr float CAL_BX  = 0.0, CAL_BY  = 0.0;   // cm
static constexpr float CAL_DZ  = 0.0;                  // cm, added to every z

// Gripper (deg)
static constexpr float GRIPPER_OPEN     = -40.0;
static constexpr float GRIPPER_CLOSED   = 10.0;
static constexpr float GRIPPER_DURATION = 1.25;  // s, time given to the gripper (was 2.5)

struct Point3
{
  float x, y, z;
};

class TowerBuilder
{
public:
  explicit TowerBuilder(rclcpp::Node::SharedPtr node)
  : node_(node), rate_(CMD_RATE)
  {
    joint_pub_   = node_->create_publisher<Joints>("joint_cmd", 10);
    gripper_pub_ = node_->create_publisher<Gripper>("gripper_cmd", 10);
    ik_client_   = node_->create_client<Invkin>("invkin");

    // Measured joint angles (deg), published by poppy_core
    joint_sub_ = node_->create_subscription<Joints>(
      "joint_position", 10,
      [this](const Joints::SharedPtr msg) {
        measured_ = *msg;
        have_measure_ = true;
      });

    // One line per motion -> used to build the Results section
    log_.open("tower_log.csv");
    log_ << "step,x_target,y_target,z_target,q1_cmd,q2_cmd,q3_cmd,"
            "q1_meas,q2_meas,q3_meas,x_meas,y_meas,z_meas,error_cm\n";
  }

  bool waitForService()
  {
    while (!ik_client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) return false;
      RCLCPP_WARN(node_->get_logger(), "Waiting for IK service 'invkin'...");
    }
    // Wait (max 2 s) for the first measured position: it is the start of the first motion
    const auto t0 = node_->now();
    while (rclcpp::ok() && !have_measure_ && (node_->now() - t0).seconds() < 2.0) {
      rclcpp::spin_some(node_);
      rate_.sleep();
    }
    if (have_measure_) {
      last_cmd_ = measured_;
    }
    return true;
  }

  // ---- Smooth joint motion ----
  // Goes from the last commanded configuration to (q1,q2,q3) in small steps.
  // s(t) = (1 - cos(pi t / T)) / 2 goes from 0 to 1 with zero speed at both ends,
  // so the robot accelerates and decelerates gently instead of jumping.
  void moveJoints(float q1, float q2, float q3)
  {
    const Joints start = last_cmd_;
    const int n_steps = static_cast<int>(MOVE_DURATION * CMD_RATE);
    const int n_hold  = static_cast<int>(HOLD_DURATION * CMD_RATE);

    Joints msg;
    for (int i = 1; rclcpp::ok() && i <= n_steps; ++i) {
      const float s = 0.5f * (1.0f - std::cos(M_PI * i / n_steps));
      msg.q1 = start.q1 + s * (q1 - start.q1);
      msg.q2 = start.q2 + s * (q2 - start.q2);
      msg.q3 = start.q3 + s * (q3 - start.q3);
      joint_pub_->publish(msg);
      rclcpp::spin_some(node_);
      rate_.sleep();
    }
    for (int i = 0; rclcpp::ok() && i < n_hold; ++i) {   // stay at the target
      joint_pub_->publish(msg);
      rclcpp::spin_some(node_);
      rate_.sleep();
    }
    last_cmd_ = msg;
  }

  // ---- Gripper motion ----
  void setGripper(float angle)
  {
    Gripper msg;
    msg.gripper = angle;
    const int n = static_cast<int>(GRIPPER_DURATION * CMD_RATE);
    for (int i = 0; rclcpp::ok() && i < n; ++i) {
      gripper_pub_->publish(msg);
      rclcpp::spin_some(node_);
      rate_.sleep();
    }
  }

  // ---- Calibration: desired real position -> position to send to the IK ----
  static Point3 calibrate(const Point3 & d)
  {
    const float det = CAL_M11 * CAL_M22 - CAL_M12 * CAL_M21;
    const float ex = d.x - CAL_BX;
    const float ey = d.y - CAL_BY;
    return { ( CAL_M22 * ex - CAL_M12 * ey) / det,
             (-CAL_M21 * ex + CAL_M11 * ey) / det,
             d.z + CAL_DZ };
  }

  // ---- Cartesian motion: calibration -> IK service -> smooth joint motion -> log ----
  bool moveCartesian(const Point3 & desired, const std::string & step)
  {
    const Point3 p = calibrate(desired);
    RCLCPP_INFO(node_->get_logger(), "==> %s : desired (%.1f, %.1f, %.1f) -> sent (%.2f, %.2f, %.2f) cm",
                step.c_str(), desired.x, desired.y, desired.z, p.x, p.y, p.z);

    auto request = std::make_shared<Invkin::Request>();
    request->x = p.x;
    request->y = p.y;
    request->z = p.z;

    auto future = ik_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, future) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to call IK service");
      return false;
    }
    auto response = future.get();

    // sol = 0 -> the point is outside the workspace
    if (response->sol == 0) {
      RCLCPP_ERROR(node_->get_logger(), "No IK solution for (%.1f, %.1f, %.1f): out of reach",
                   p.x, p.y, p.z);
      return false;
    }

    // The service returns radians, joint_cmd expects degrees
    const float q1 = rad2deg(response->q1);
    const float q2 = rad2deg(response->q2);
    const float q3 = rad2deg(response->q3);
    RCLCPP_INFO(node_->get_logger(), "    IK -> (q1, q2, q3) = (%.1f, %.1f, %.1f) deg", q1, q2, q3);

    moveJoints(q1, q2, q3);

    // Where did the robot really go? Forward kinematics of the measured joints
    std::vector<float> X = computeForwardKinematics(
      deg2rad(measured_.q1), deg2rad(measured_.q2), deg2rad(measured_.q3),
      LINK1, LINK2, LINK3);
    const float err = std::sqrt((X[0] - p.x) * (X[0] - p.x) +
                                (X[1] - p.y) * (X[1] - p.y) +
                                (X[2] - p.z) * (X[2] - p.z));

    log_ << step << "," << p.x << "," << p.y << "," << p.z << ","
         << q1 << "," << q2 << "," << q3 << ","
         << measured_.q1 << "," << measured_.q2 << "," << measured_.q3 << ","
         << X[0] << "," << X[1] << "," << X[2] << "," << err << "\n";
    log_.flush();
    return true;
  }

  // ---- Pick-and-place of one cube ----
  // from / to are the positions of the cube base; the gripper works GRASP_Z_OFFSET higher.
  // level = 0 for the base of the tower, 1 for the next cube, etc.
  bool pickAndPlace(const Point3 & from, const Point3 & to, int id, int level)
  {
    const std::string c = "cube" + std::to_string(id);

    // Tilt compensation: move the release point towards the robot (radially)
    const float r    = std::sqrt(to.x * to.x + to.y * to.y);
    const float corr = PLACE_CORR_PER_LEVEL * level;
    const float k    = (r > 1e-3f) ? (r - corr) / r : 1.0f;
    const Point3 drop{to.x * k, to.y * k, to.z};

    const Point3 grasp     {from.x, from.y, from.z + GRASP_Z_OFFSET};
    const float stack_extra = STACK_RELEASE_EXTRA[std::min(std::max(level, 0), 3)];
    const Point3 release   {drop.x, drop.y, drop.z + GRASP_Z_OFFSET + RELEASE_Z_EXTRA + stack_extra};
    const Point3 above_pick{from.x, from.y, grasp.z + APPROACH_HEIGHT};

    // While carrying the cube, travel high enough to clear the tower
    const float carry_z = std::max(grasp.z, release.z) + TRANSPORT_HEIGHT;
    const Point3 lift      {from.x, from.y, carry_z};
    const Point3 above_drop{drop.x, drop.y, carry_z};

    return moveCartesian(above_pick, c + "_approach_pick") &&
           moveCartesian(grasp,      c + "_pick") &&
           (closeGripper(), true) &&
           moveCartesian(lift,       c + "_lift") &&
           moveCartesian(above_drop, c + "_approach_place") &&
           moveCartesian(release,    c + "_place") &&
           (logTilt(c, level, corr), true) &&
           (openGripper(), true) &&
           moveCartesian(above_drop, c + "_retreat");
  }

  // Gripper tilt w.r.t. the vertical = q2 + q3 (measured), shown at each release
  void logTilt(const std::string & c, int level, float corr)
  {
    rclcpp::spin_some(node_);
    RCLCPP_INFO(node_->get_logger(),
                "    %s released at level %d: gripper tilt (q2+q3) = %.1f deg, correction = %.2f cm, extra height = %.2f cm",
                c.c_str(), level, measured_.q2 + measured_.q3, corr,
                STACK_RELEASE_EXTRA[std::min(std::max(level, 0), 3)]);
  }

  void openGripper()
  {
    RCLCPP_INFO(node_->get_logger(), "==> opens the gripper");
    setGripper(GRIPPER_OPEN);
  }
  void closeGripper()
  {
    RCLCPP_INFO(node_->get_logger(), "==> closes the gripper");
    setGripper(GRIPPER_CLOSED);
  }
  void goHome()
  {
    RCLCPP_INFO(node_->get_logger(), "==> goes to home position");
    moveJoints(0.0, 0.0, 0.0);
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Rate rate_;
  rclcpp::Publisher<Joints>::SharedPtr joint_pub_;
  rclcpp::Publisher<Gripper>::SharedPtr gripper_pub_;
  rclcpp::Subscription<Joints>::SharedPtr joint_sub_;
  rclcpp::Client<Invkin>::SharedPtr ik_client_;
  Joints measured_;
  Joints last_cmd_;          // last configuration sent (start of the next smooth motion)
  bool have_measure_ = false;
  std::ofstream log_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("build_tower");

  // Arguments: 1 to 4 cubes (3 numbers each) + the tower position (3 numbers)
  const int n_args = argc - 1;
  const int n_cubes = n_args / 3 - 1;
  if (n_args % 3 != 0 || n_cubes < 1 || n_cubes > 4) {
    RCLCPP_INFO(node->get_logger(),
      "usage: ros2 run advrobotics_lab3_ros2 build_tower x1 y1 z1 [... x4 y4 z4] xt yt zt");
    RCLCPP_INFO(node->get_logger(),
      "       (1 to 4 cubes, then the tower position, all in cm)");
    RCLCPP_INFO(node->get_logger(),
      "ex.:   ros2 run advrobotics_lab3_ros2 build_tower 6 9 0 10 0 0 8 -6 0");
    rclcpp::shutdown();
    return 1;
  }

  std::vector<Point3> cubes;
  for (int i = 0; i < n_cubes; ++i) {
    cubes.push_back({(float)atof(argv[1 + 3 * i]),
                     (float)atof(argv[2 + 3 * i]),
                     (float)atof(argv[3 + 3 * i])});
  }
  const int t = 1 + 3 * n_cubes;
  const Point3 base{(float)atof(argv[t]), (float)atof(argv[t + 1]), (float)atof(argv[t + 2])};

  // The robot has no wrist: the gripper fingers are always oriented by the base
  // angle q1 = atan2(y, x). Each cube must be rotated by this angle on the table.
  auto angle = [](const Point3 & p) { return std::atan2(p.y, p.x) * 180.0 / M_PI; };
  RCLCPP_INFO(node->get_logger(), "Tower of %d cube(s). Rotate the cubes on the table (angle w.r.t. the x axis):",
              n_cubes);
  for (int i = 0; i < n_cubes; ++i) {
    RCLCPP_INFO(node->get_logger(), "  cube %d at (%.1f, %.1f): %.0f deg",
                i + 1, cubes[i].x, cubes[i].y, angle(cubes[i]));
  }
  RCLCPP_INFO(node->get_logger(), "  (the tower at (%.1f, %.1f) will be oriented at %.0f deg)",
              base.x, base.y, angle(base));
  RCLCPP_INFO(node->get_logger(), "Press ENTER when the cubes are in place...");
  std::cin.get();

  TowerBuilder robot(node);
  if (!robot.waitForService()) return 1;

  // ---- DV1: duration, measured from ENTER until the robot is back home ----
  const auto t_start = std::chrono::steady_clock::now();

  bool ok = true;
  robot.goHome();
  robot.openGripper();
  for (int i = 0; ok && i < n_cubes; ++i) {
    // cube i is released i cube-heights above the base of the tower
    const Point3 dest{base.x, base.y, base.z + i * CUBE_HEIGHT};
    ok = robot.pickAndPlace(cubes[i], dest, i + 1, i);
  }
  robot.goHome();

  const double duration = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - t_start).count();

  if (ok) {
    RCLCPP_INFO(node->get_logger(), "Robot sequence finished in %.1f s", duration);
  } else {
    RCLCPP_ERROR(node->get_logger(), "Sequence aborted after %.1f s (see errors above)", duration);
  }

  // ---- DV2: success, judged by the operator ----
  std::string standing, comment;
  std::cout << "Is the tower standing with all " << n_cubes << " cube(s)? (y/n): " << std::flush;
  std::getline(std::cin, standing);
  std::cout << "Comment (e.g. why it failed, or just ENTER): " << std::flush;
  std::getline(std::cin, comment);
  const bool success = ok && !standing.empty() && (standing[0] == 'y' || standing[0] == 'Y');

  // One line per trial, appended -> all trials end up in the same file
  const std::string results_file = "experiment_results.csv";
  std::ifstream test(results_file);
  const bool new_file = !test.good();
  test.close();
  std::ofstream res(results_file, std::ios::app);
  if (new_file) {
    res << "n_cubes,tower_x,tower_y,tower_z,cube_positions,duration_s,success,comment\n";
  }
  res << n_cubes << "," << base.x << "," << base.y << "," << base.z << ",\"";
  for (int i = 0; i < n_cubes; ++i) {
    res << (i ? " " : "") << "(" << cubes[i].x << ";" << cubes[i].y << ";" << cubes[i].z << ")";
  }
  res << "\"," << duration << "," << (success ? 1 : 0) << ",\"" << comment << "\"\n";
  res.close();
  RCLCPP_INFO(node->get_logger(), "Trial saved in %s (per-motion log in tower_log.csv)",
              results_file.c_str());

  rclcpp::shutdown();
  return ok ? 0 : 1;
}
