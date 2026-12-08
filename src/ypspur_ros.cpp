/*
 * Copyright (c) 2015-2017, the ypspur_ros authors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <ros/ros.h>

#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/WrenchStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float32MultiArray.h>
#include <trajectory_msgs/JointTrajectory.h>
#include <ypspur_ros/ControlMode.h>
#include <ypspur_ros/DigitalInput.h>
#include <ypspur_ros/DigitalOutput.h>
#include <ypspur_ros/JointPositionControl.h>

#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <signal.h>
#include <string.h>
#include <sys/ipc.h>
#include <sys/msg.h>
#include <sys/types.h>
#include <sys/wait.h>

#include <boost/atomic.hpp>
#include <boost/chrono.hpp>
#include <boost/thread.hpp>
#include <boost/thread/future.hpp>

#include <atomic>
#include <cmath>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <compatibility.h>
#include <ypspur_ros/direct_ypspur.h>
#include <ypspur_ros/joint_index_monitor.h>

namespace YP
{
#include <ypspur/ypspur-coordinator.h>
}  // namespace YP

bool g_shutdown = false;
void sigintHandler(int sig)
{
  g_shutdown = true;
}

constexpr double DEFAULT_INDEX_CHECK_TRAVEL_MARGIN = 1.2;

class YpspurRosNode
{
private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  std::map<std::string, ros::Publisher> pubs_;
  std::map<std::string, ros::Subscriber> subs_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  const tf2::Vector3 z_axis_;

  std::string port_;
  std::string param_file_;
  std::string ypspur_bin_;
  std::map<std::string, std::string> frames_;
  std::map<std::string, double> params_;
  int key_;
  bool simulate_;
  bool wait_convergence_of_joint_trajectory_angle_vel_;

  double tf_time_offset_;

  std::shared_ptr<std::thread> thread_coordinator_;
  std::atomic_bool coordinator_exited_;
  std::atomic_int coordinator_exit_code_;
  std::atomic_bool publish_odometry_next_{true};

  enum OdometryMode
  {
    DIFF,
    NONE
  };
  OdometryMode mode_;
  class JointParams
  {
  public:
    int id_;
    std::string name_;
    double accel_;
    double vel_;
    double angle_ref_;
    double vel_ref_;
    double vel_end_;
    enum control_mode_
    {
      STOP,
      VELOCITY,
      POSITION,
      TRAJECTORY
    };
    control_mode_ control_;
    trajectory_msgs::JointTrajectory cmd_joint_;
    ypspur_ros::JointIndexMonitor index_monitor_;
  };
  std::vector<JointParams> joints_;
  std::map<std::string, int> joint_name_to_num_;

  class AdParams
  {
  public:
    bool enable_;
    std::string name_;
    double gain_;
    double offset_;
  };
  class DioParams
  {
  public:
    bool enable_;
    std::string name_;
    bool input_;
    bool output_;
  };
  bool digital_input_enable_;
  bool digital_input_discrete_;
  std::vector<AdParams> ads_;
  std::vector<DioParams> dios_;
  const int ad_num_ = 8;
  unsigned int dio_output_;
  unsigned int dio_dir_;
  unsigned int dio_output_default_;
  unsigned int dio_dir_default_;
  const int dio_num_ = 8;
  std::map<int, ros::Time> dio_revert_;

  int device_error_state_;
  int device_error_state_prev_;
  ros::Time device_error_state_time_;
  ros::Time last_diag_update_time_;
  std::string joint_index_error_prev_;

  geometry_msgs::Twist::ConstPtr cmd_vel_;
  ros::Time cmd_vel_time_;
  ros::Duration cmd_vel_expire_;

  int control_mode_;

  bool publish_odom_tf_;
  ros::Time previous_odom_stamp_;

  std::mutex mutex_odom_;
  geometry_msgs::TransformStamped odom_trans_;
  nav_msgs::Odometry odom_;
  geometry_msgs::WrenchStamped wrench_;
  std::map<int, geometry_msgs::TransformStamped> joint_trans_;
  sensor_msgs::JointState joint_;

  void cbControlMode(const ypspur_ros::ControlMode::ConstPtr& msg)
  {
    control_mode_ = msg->vehicle_control_mode;
    switch (control_mode_)
    {
      case ypspur_ros::ControlMode::OPEN:
        direct_ypspur::YP_openfree();
        break;
      case ypspur_ros::ControlMode::TORQUE:
        direct_ypspur::YPSpur_free();
        break;
      case ypspur_ros::ControlMode::VELOCITY:
        break;
    }
  }

  void cbCmdVel(const geometry_msgs::Twist::ConstPtr& msg)
  {
    cmd_vel_ = msg;
    cmd_vel_time_ = ros::Time::now();
    if (control_mode_ == ypspur_ros::ControlMode::VELOCITY)
    {
      direct_ypspur::YPSpur_vel(msg->linear.x, msg->angular.z);
    }
  }

  void cbJoint(const trajectory_msgs::JointTrajectory::ConstPtr& msg)
  {
    const ros::Time now = ros::Time::now();

    std_msgs::Header header = msg->header;
    if (header.stamp == ros::Time(0))
      header.stamp = now;

    std::map<std::string, trajectory_msgs::JointTrajectory> new_cmd_joints;
    size_t i = 0;
    for (const std::string& name : msg->joint_names)
    {
      trajectory_msgs::JointTrajectory cmd_joint;
      cmd_joint.header = header;
      cmd_joint.joint_names.resize(1);
      cmd_joint.joint_names[0] = name;
      cmd_joint.points.clear();
      std::string err_msg;
      for (auto& cmd : msg->points)
      {
        if (header.stamp + cmd.time_from_start < now)
        {
          ROS_ERROR(
              "Ignored outdated JointTrajectory command "
              "(joint: %s, now: %0.6lf, stamp: %0.6lf, time_from_start: %0.6lf)",
              name.c_str(), now.toSec(), header.stamp.toSec(), cmd.time_from_start.toSec());
          break;
        }

        trajectory_msgs::JointTrajectoryPoint p;
        p.time_from_start = cmd.time_from_start;
        p.positions.resize(1);
        p.velocities.resize(1);
        if (cmd.velocities.size() <= i)
          p.velocities[0] = 0.0;
        else
          p.velocities[0] = cmd.velocities[i];
        p.positions[0] = cmd.positions[i];

        cmd_joint.points.push_back(p);
      }
      i++;

      if (cmd_joint.points.size() != msg->points.size())
        return;

      new_cmd_joints[name] = cmd_joint;
    }
    // Apply if all JointTrajectoryPoints are valid
    for (auto& new_cmd_joint : new_cmd_joints)
    {
      const int joint_num = joint_name_to_num_[new_cmd_joint.first];
      joints_[joint_num].control_ = JointParams::TRAJECTORY;
      joints_[joint_num].cmd_joint_ = new_cmd_joint.second;
    }
  }

  void cbSetVel(const std_msgs::Float32::ConstPtr& msg, int num)
  {
    // printf("set_vel %d %d %f\n", num, joints_[num].id_, msg->data);
    joints_[num].vel_ = msg->data;
    direct_ypspur::YP_set_joint_vel(joints_[num].id_, joints_[num].vel_);
  }

  void cbSetAccel(const std_msgs::Float32::ConstPtr& msg, int num)
  {
    // printf("set_accel %d %d %f\n", num, joints_[num].id_, msg->data);
    joints_[num].accel_ = msg->data;
    direct_ypspur::YP_set_joint_accel(joints_[num].id_, joints_[num].accel_);
  }

  void cbVel(const std_msgs::Float32::ConstPtr& msg, int num)
  {
    // printf("vel_ %d %d %f\n", num, joints_[num].id_, msg->data);
    joints_[num].vel_ref_ = msg->data;
    joints_[num].control_ = JointParams::VELOCITY;
    direct_ypspur::YP_joint_vel(joints_[num].id_, joints_[num].vel_ref_);
  }

  void cbAngle(const std_msgs::Float32::ConstPtr& msg, int num)
  {
    joints_[num].angle_ref_ = msg->data;
    joints_[num].control_ = JointParams::POSITION;
    direct_ypspur::YP_joint_ang(joints_[num].id_, joints_[num].angle_ref_);
  }

  void cbJointPosition(const ypspur_ros::JointPositionControl::ConstPtr& msg)
  {
    int i = 0;
    for (auto& name : msg->joint_names)
    {
      if (joint_name_to_num_.find(name) == joint_name_to_num_.end())
      {
        ROS_ERROR("Unknown joint name '%s'", name.c_str());
        continue;
      }
      int num = joint_name_to_num_[name];
      // printf("%s %d %d  %f", name.c_str(), num, joints_[num].id_, msg->positions[i]);
      joints_[num].vel_ = msg->velocities[i];
      joints_[num].accel_ = msg->accelerations[i];
      joints_[num].angle_ref_ = msg->positions[i];
      joints_[num].control_ = JointParams::POSITION;

      direct_ypspur::YP_set_joint_vel(joints_[num].id_, joints_[num].vel_);
      direct_ypspur::YP_set_joint_accel(joints_[num].id_, joints_[num].accel_);
      direct_ypspur::YP_joint_ang(joints_[num].id_, joints_[num].angle_ref_);
      i++;
    }
  }

  void cbDigitalOutput(const ypspur_ros::DigitalOutput::ConstPtr& msg, int id_)
  {
    const auto dio_output_prev = dio_output_;
    const auto dio_dir_prev = dio_dir_;
    const unsigned int mask = 1 << id_;

    switch (msg->output)
    {
      case ypspur_ros::DigitalOutput::HIGH_IMPEDANCE:
        dio_output_ &= ~mask;
        dio_dir_ &= ~mask;
        break;
      case ypspur_ros::DigitalOutput::LOW:
        dio_output_ &= ~mask;
        dio_dir_ |= mask;
        break;
      case ypspur_ros::DigitalOutput::HIGH:
        dio_output_ |= mask;
        dio_dir_ |= mask;
        break;
      case ypspur_ros::DigitalOutput::PULL_UP:
        dio_output_ |= mask;
        dio_dir_ &= ~mask;
        break;
      case ypspur_ros::DigitalOutput::PULL_DOWN:
        ROS_ERROR("Digital IO pull down is not supported on this system");
        break;
    }
    if (dio_output_ != dio_output_prev)
      direct_ypspur::YP_set_io_data(dio_output_);
    if (dio_dir_ != dio_dir_prev)
      direct_ypspur::YP_set_io_dir(dio_dir_);

    if (msg->toggle_time > ros::Duration(0))
    {
      dio_revert_[id_] = ros::Time::now() + msg->toggle_time;
    }
  }

  void revertDigitalOutput(int id_)
  {
    const auto dio_output_prev = dio_output_;
    const auto dio_dir_prev = dio_dir_;
    const unsigned int mask = 1 << id_;

    dio_output_ &= ~mask;
    dio_output_ |= dio_output_default_ & mask;
    dio_dir_ &= ~mask;
    dio_dir_ |= dio_output_default_ & mask;

    if (dio_output_ != dio_output_prev)
      direct_ypspur::YP_set_io_data(dio_output_);
    if (dio_dir_ != dio_dir_prev)
      direct_ypspur::YP_set_io_dir(dio_dir_);

    dio_revert_[id_] = ros::Time(0);
  }

  void updateDiagnostics(const ros::Time& now, const bool connection_down = false)
  {
    std::lock_guard<std::mutex> guard(mutex_odom_);

    const int connection_error =
        coordinator_exited_.load() ? coordinator_exit_code_.load() : 0;

    std::string joint_index_error;
    for (const JointParams& j : joints_)
    {
      if (j.index_monitor_.hasError())
      {
        joint_index_error += (joint_index_error.empty() ? "" : ",") + j.name_;
      }
    }

    if (last_diag_update_time_ + ros::Duration(1.0) < now || connection_down ||
        device_error_state_ != device_error_state_prev_ ||
        joint_index_error != joint_index_error_prev_)
    {
      device_error_state_prev_ = device_error_state_;
      joint_index_error_prev_ = joint_index_error;

      diagnostic_msgs::DiagnosticArray msg;
      msg.header.stamp = now;
      msg.status.resize(1);
      msg.status[0].name = "YP-Spur Motor Controller";
      msg.status[0].hardware_id = "ipc-key" + std::to_string(key_);
      if (device_error_state_ == 0 && connection_error == 0 && joint_index_error.empty())
      {
        if (device_error_state_time_.isZero())
        {
          msg.status[0].level = diagnostic_msgs::DiagnosticStatus::OK;
          msg.status[0].message = "Motor controller doesn't "
                                  "provide device error state.";
        }
        else if (device_error_state_time_ + ros::Duration(1.0) < now)
        {
          msg.status[0].level = diagnostic_msgs::DiagnosticStatus::ERROR;
          msg.status[0].message = "Motor controller doesn't "
                                  "update latest device error state.";
        }
        else
        {
          msg.status[0].level = diagnostic_msgs::DiagnosticStatus::OK;
          msg.status[0].message = "Motor controller is running without error.";
        }
      }
      else
      {
        msg.status[0].level = diagnostic_msgs::DiagnosticStatus::ERROR;
        if (connection_error)
          msg.status[0].message +=
              "Connection to ypspur-coordinator is down.";
        if (device_error_state_)
          msg.status[0].message +=
              std::string((msg.status[0].message.size() > 0 ? " " : "")) +
              "Motor controller reported error id " +
              std::to_string(device_error_state_) + ".";
        if (!joint_index_error.empty())
          msg.status[0].message +=
              std::string((msg.status[0].message.size() > 0 ? " " : "")) +
              "Joint index signal is not detected within expected rotation: " +
              joint_index_error + ".";
      }
      msg.status[0].values.resize(3);
      msg.status[0].values[0].key = "connection_error";
      msg.status[0].values[0].value = std::to_string(connection_error);
      msg.status[0].values[1].key = "device_error";
      msg.status[0].values[1].value = std::to_string(device_error_state_);
      msg.status[0].values[2].key = "joint_index_signal_error";
      msg.status[0].values[2].value = joint_index_error;

      pubs_["diag"].publish(msg);
      last_diag_update_time_ = now;
      device_error_state_ = 0;
    }
  }

  void cbOdometryUpdate(const YP::OdometryPtr odom, const YP::ErrorStatePtr err)
  {
    // Called from libypspur-coordinator main thread
    std::lock_guard<std::mutex> guard(mutex_odom_);

    {
      device_error_state_ = 0;
      double latest_err_time = device_error_state_time_.toSec();
      if (mode_ == DIFF)
      {
        for (int i = 0; i < 2; i++)
        {
          device_error_state_ |= err->state[i];
          if (latest_err_time < err->time[i])
          {
            latest_err_time = err->time[i];
          }
        }
      }
      for (const JointParams& j : joints_)
      {
        device_error_state_ |= err->state[j.id_];
        if (latest_err_time < err->time[j.id_])
        {
          latest_err_time = err->time[j.id_];
        }
      }
      device_error_state_time_ = ros::Time(latest_err_time);
    }

    for (JointParams& j : joints_)
    {
      j.index_monitor_.update(odom->wang[j.id_], odom->wang_time[j.id_]);
    }

    // Limit publishing rate by hz parameter
    const bool publish_now = publish_odometry_next_.exchange(false);
    if (!publish_now)
    {
      return;
    }

    const ros::Time current_stamp(odom->time);
    if (current_stamp <= previous_odom_stamp_)
    {
      return;
    }
    previous_odom_stamp_ = current_stamp;

    std::vector<geometry_msgs::TransformStamped> transforms;
    if (mode_ == DIFF)
    {
      odom_.header.stamp = current_stamp;
      odom_.pose.pose.position.x = odom->x;
      odom_.pose.pose.position.y = odom->y;
      odom_.pose.pose.position.z = 0;
      odom_.pose.pose.orientation = tf2::toMsg(tf2::Quaternion(z_axis_, odom->theta));
      odom_.twist.twist.linear.x = odom->v;
      odom_.twist.twist.linear.y = 0;
      odom_.twist.twist.angular.z = odom->w;
      pubs_["odom"].publish(odom_);

      if (publish_odom_tf_)
      {
        odom_trans_.header.stamp = current_stamp + ros::Duration(tf_time_offset_);
        odom_trans_.transform.translation.x = odom_.pose.pose.position.x;
        odom_trans_.transform.translation.y = odom_.pose.pose.position.y;
        odom_trans_.transform.translation.z = 0;
        odom_trans_.transform.rotation = odom_.pose.pose.orientation;
        transforms.push_back(odom_trans_);
      }

      wrench_.header.stamp = current_stamp;
      wrench_.wrench.force.x = odom->torque_trans;
      wrench_.wrench.force.y = 0;
      wrench_.wrench.force.z = 0;
      wrench_.wrench.torque.x = 0;
      wrench_.wrench.torque.y = 0;
      wrench_.wrench.torque.z = odom->torque_angular;
      pubs_["wrench"].publish(wrench_);
    }
    if (joints_.size() > 0)
    {
      for (size_t i = 0; i < joints_.size(); i++)
      {
        const int jid = joints_[i].id_;
        joint_.header.stamp = current_stamp;
        joint_.position[i] = odom->wang[jid];
        joint_.velocity[i] = odom->wvel[jid];
        joint_.effort[i] = odom->wtorque[jid];
      }
      pubs_["joint"].publish(joint_);

      for (size_t i = 0; i < joints_.size(); i++)
      {
        joint_trans_[i].transform.rotation = tf2::toMsg(tf2::Quaternion(z_axis_, joint_.position[i]));
        joint_trans_[i].header.stamp = current_stamp + ros::Duration(tf_time_offset_);
        transforms.push_back(joint_trans_[i]);
      }
    }
    if (transforms.size() > 0)
    {
      tf_broadcaster_.sendTransform(transforms);
    }
    for (int i = 0; i < ad_num_; i++)
    {
      if (ads_[i].enable_)
      {
        std_msgs::Float32 ad;
        ad.data = odom->ad[i] * ads_[i].gain_ + ads_[i].offset_;
        pubs_["ad/" + ads_[i].name_].publish(ad);
      }
    }
    if (digital_input_enable_)
    {
      ypspur_ros::DigitalInput din;

      din.header.stamp = ros::Time::now();
      const int in = odom->ad[15];
      for (int i = 0; i < dio_num_; i++)
      {
        if (!dios_[i].enable_)
        {
          continue;
        }
        if (!digital_input_discrete_)
        {
          din.name.push_back(dios_[i].name_);
          if (in & (1 << i))
          {
            din.state.push_back(true);
          }
          else
          {
            din.state.push_back(false);
          }
        }
        else if (dios_[i].input_)
        {
          std_msgs::Bool di;
          di.data = in & (1 << i);
          pubs_["di/" + dios_[i].name_].publish(di);
        }
      }
      if (!digital_input_discrete_)
        pubs_["din"].publish(din);
    }
  }

  void feedbackLocalization()
  {
    if (mode_ != DIFF)
    {
      return;
    }
    if (frames_["origin"].length() == 0)
    {
      return;
    }
    try
    {
      tf2::Stamped<tf2::Transform> transform;
      geometry_msgs::TransformStamped transform_msg = tf_buffer_.lookupTransform(
          frames_["origin"], frames_["base_link"],
          ros::Time(0));
      tf2::fromMsg(transform_msg, transform);

      tf2Scalar yaw, pitch, roll;
      transform.getBasis().getEulerYPR(yaw, pitch, roll);
      direct_ypspur::YPSpur_adjust_pos(YP::CS_GL, transform.getOrigin().x(),
                                       transform.getOrigin().y(),
                                       yaw);
    }
    catch (tf2::TransformException& ex)
    {
      ROS_ERROR("Failed to feedback localization result to YP-Spur (%s)", ex.what());
    }
  }

  void controlJoints(const ros::Time& now)
  {
    std::lock_guard<std::mutex> guard(mutex_odom_);

    const float dt = 1.0 / params_["hz"];

    for (unsigned int jid = 0; jid < joints_.size(); jid++)
    {
      if (joints_[jid].control_ != JointParams::TRAJECTORY)
        continue;

      auto& cmd_joint_ = joints_[jid].cmd_joint_;
      auto t = now - cmd_joint_.header.stamp;
      if (t < ros::Duration(0))
        continue;

      bool done = true;
      for (auto& cmd : cmd_joint_.points)
      {
        if (cmd.time_from_start < ros::Duration(0))
          continue;
        if (now > cmd_joint_.header.stamp + cmd.time_from_start)
          continue;
        done = false;

        double ang_err = cmd.positions[0] - joint_.position[jid];
        double& vel_end_ = cmd.velocities[0];
        double& vel_start = joint_.velocity[jid];
        auto t_left = cmd.time_from_start - t;

        double v;
        double v_min;
        bool v_found = true;
        while (true)
        {
          // ROS_INFO("st: %0.3f, en: %0.3f, err: %0.3f, t: %0.3f",
          //          vel_start, vel_end_, ang_err, t_left.toSec());
          int s;
          if (vel_end_ > vel_start)
            s = 1;
          else
            s = -1;
          v = (s * (vel_start + vel_end_) * (vel_start - vel_end_) +
               ang_err * joints_[jid].accel_ * 2.0) /
              (2.0 * s * (vel_start - vel_end_) + joints_[jid].accel_ * 2.0 * (t_left.toSec()));

          double err_deacc;
          err_deacc = fabs(vel_end_ * vel_end_ - v * v) / (joints_[jid].accel_ * 2.0);
          // ROS_INFO("v+-: %0.3f", v);
          v_min = fabs(v);
          if ((vel_start * s <= v * s || err_deacc >= fabs(ang_err)) &&
              v * s <= vel_end_ * s)
            break;

          v_min = DBL_MAX;

          auto vf = [](const double& st, const double& en,
                       const double& acc, const double& err, const double& t,
                       const int& sig, const int& sol, double& ret)
          {
            double sq;
            sq = -4.0 * st * st +
                 8.0 * st * en -
                 4.0 * en * en +
                 4.0 * sig * acc * 2 * (t * (st + en) - 2.0 * err) +
                 4.0 * acc * acc * t * t;
            if (sq < 0)
              return false;

            ret = (2.0 * sig * (st + en) + 2.0 * acc * t + sol * sqrt(sq)) / (4.0 * sig);

            return true;
          };

          v_found = false;

          if (vf(vel_start, vel_end_, joints_[jid].accel_, ang_err, t_left.toSec(),
                 1, 1, v))
          {
            // ROS_INFO("v++: sol+ %0.3f", v);
            if (v >= vel_start && v >= vel_end_)
            {
              if (v_min > fabs(v))
                v_min = fabs(v);
              v_found = true;
            }
          }
          if (vf(vel_start, vel_end_, joints_[jid].accel_, ang_err, t_left.toSec(),
                 -1, 1, v))
          {
            // ROS_INFO("v--: sol+ %0.3f", v);
            if (v <= vel_start && v <= vel_end_)
            {
              if (v_min > fabs(v))
                v_min = fabs(v);
              v_found = true;
            }
          }
          if (vf(vel_start, vel_end_, joints_[jid].accel_, ang_err, t_left.toSec(),
                 1, -1, v))
          {
            // ROS_INFO("v++: sol- %0.3f", v);
            if (v >= vel_start && v >= vel_end_)
            {
              if (v_min > fabs(v))
                v_min = fabs(v);
              v_found = true;
            }
          }
          if (vf(vel_start, vel_end_, joints_[jid].accel_, ang_err, t_left.toSec(),
                 -1, -1, v))
          {
            // ROS_INFO("v--: sol- %0.3f", v);
            if (v <= vel_start && v <= vel_end_)
            {
              if (v_min > fabs(v))
                v_min = fabs(v);
              v_found = true;
            }
          }
          break;
        }
        if (v_found)
        {
          // ROS_INFO("v: %0.3f", v_min);
          joints_[jid].angle_ref_ = cmd.positions[0];
          joints_[jid].vel_end_ = vel_end_;
          joints_[jid].vel_ = v_min;

          direct_ypspur::YP_set_joint_vel(joints_[jid].id_, v_min);
          direct_ypspur::YP_set_joint_accel(joints_[jid].id_, joints_[jid].accel_);
          direct_ypspur::YP_joint_ang_vel(joints_[jid].id_, cmd.positions[0], vel_end_);
        }
        else
        {
          ROS_ERROR("Impossible trajectory given");
        }
        break;
      }

      if (done)
      {
        if (!wait_convergence_of_joint_trajectory_angle_vel_ ||
            (joints_[jid].vel_end_ > 0.0 &&
             joints_[jid].angle_ref_ > joint_.position[jid] &&
             joints_[jid].angle_ref_ < joint_.position[jid] + joints_[jid].vel_ref_ * dt) ||
            (joints_[jid].vel_end_ < 0.0 &&
             joints_[jid].angle_ref_ < joint_.position[jid] &&
             joints_[jid].angle_ref_ > joint_.position[jid] + joints_[jid].vel_ref_ * dt))
        {
          joints_[jid].control_ = JointParams::VELOCITY;
          joints_[jid].vel_ref_ = joints_[jid].vel_end_;
          direct_ypspur::YP_joint_vel(joints_[jid].id_, joints_[jid].vel_ref_);
        }
      }
    }
  }

  void updateDIO(const ros::Time& now)
  {
    for (int i = 0; i < dio_num_; i++)
    {
      if (dio_revert_[i] != ros::Time(0))
      {
        if (dio_revert_[i] < now)
        {
          revertDigitalOutput(i);
        }
      }
    }
  }

public:
  YpspurRosNode()
    : nh_()
    , pnh_("~")
    , tf_listener_(tf_buffer_)
    , z_axis_(0, 0, 1)
    , device_error_state_(0)
    , device_error_state_prev_(0)
    , device_error_state_time_(0)
    , publish_odom_tf_(true)
  {
    compat::checkCompatMode();

    if (pnh_.hasParam("avoid_publishing_duplicated_odom"))
    {
      ROS_ERROR("avoid_publishing_duplicated_odom parameter is removed");
    }
    if (pnh_.hasParam("avoid_publishing_duplicated_joints"))
    {
      ROS_ERROR("avoid_publishing_duplicated_joints parameter is removed");
    }
    if (pnh_.hasParam("ypspur_bin"))
    {
      ROS_ERROR("ypspur_bin parameter is removed");
    }

    pnh_.param("port", port_, std::string("/dev/ttyACM0"));
    pnh_.param("ipc_key", key_, 28741);
    pnh_.param("simulate", simulate_, false);
    bool simulate_control;
    pnh_.param("simulate_control", simulate_control, false);
    if (simulate_control)
    {
      ROS_WARN("simulate_control parameter is deprecated. Use simulate parameter instead");
      simulate_ = true;
    }
    pnh_.param(
        "wait_convergence_of_joint_trajectory_angle_vel", wait_convergence_of_joint_trajectory_angle_vel_, true);
    bool exit_on_time_jump;
    pnh_.param("exit_on_time_jump", exit_on_time_jump, false);
    pnh_.param("param_file", param_file_, std::string(""));
    pnh_.param("tf_time_offset", tf_time_offset_, 0.0);
    bool allow_external_libypspur_command;
    pnh_.param("allow_external_libypspur_command", allow_external_libypspur_command, false);

    double cmd_vel_expire_s;
    pnh_.param("cmd_vel_expire", cmd_vel_expire_s, -1.0);
    cmd_vel_expire_ = ros::Duration(cmd_vel_expire_s);

    bool cmd_tcp_nodelay;
    pnh_.param("cmd_tcp_nodelay", cmd_tcp_nodelay, true);
    const auto cmd_transport_hints = ros::TransportHints().tcpNoDelay(cmd_tcp_nodelay);

    std::string ad_mask("");
    ads_.resize(ad_num_);
    for (int i = 0; i < ad_num_; i++)
    {
      pnh_.param(std::string("ad") + std::to_string(i) + std::string("_enable"),
                 ads_[i].enable_, false);
      pnh_.param(std::string("ad") + std::to_string(i) + std::string("_name"),
                 ads_[i].name_, std::string("ad") + std::to_string(i));
      pnh_.param(std::string("ad") + std::to_string(i) + std::string("_gain"),
                 ads_[i].gain_, 1.0);
      pnh_.param(std::string("ad") + std::to_string(i) + std::string("_offset"),
                 ads_[i].offset_, 0.0);
      ad_mask = (ads_[i].enable_ ? std::string("1") : std::string("0")) + ad_mask;
      pubs_["ad/" + ads_[i].name_] = compat::advertise<std_msgs::Float32>(
          nh_, "ad/" + ads_[i].name_,
          pnh_, "ad/" + ads_[i].name_, 1);
    }
    digital_input_enable_ = false;
    pnh_.param("descrete_input", digital_input_discrete_, false);
    if (digital_input_discrete_)
      ROS_INFO("Digital input will be published separatly");
    dio_output_default_ = 0;
    dio_dir_default_ = 0;
    dios_.resize(dio_num_);
    for (int i = 0; i < dio_num_; i++)
    {
      DioParams param;
      pnh_.param(std::string("dio") + std::to_string(i) + std::string("_enable"),
                 param.enable_, false);
      if (param.enable_)
      {
        pnh_.param(std::string("dio") + std::to_string(i) + std::string("_name"),
                   param.name_, std::string(std::string("dio") + std::to_string(i)));

        pnh_.param(std::string("dio") + std::to_string(i) + std::string("_output"),
                   param.output_, true);
        pnh_.param(std::string("dio") + std::to_string(i) + std::string("_input"),
                   param.input_, false);

        if (param.output_)
        {
          subs_[param.name_] = compat::subscribe<ypspur_ros::DigitalOutput>(
              nh_, param.name_,
              pnh_, param.name_, 1,
              boost::bind(&YpspurRosNode::cbDigitalOutput, this, _1, i),
              ros::VoidPtr(), cmd_transport_hints);
        }
        else if (digital_input_discrete_ && param.input_)
        {
          pubs_["di/" + param.name_] = nh_.advertise<std_msgs::Bool>("di/" + param.name_, 1);
        }

        std::string output_default;
        pnh_.param(std::string("dio") + std::to_string(i) + std::string("_default"),
                   output_default, std::string("HIGH_IMPEDANCE"));
        if (output_default.compare("HIGH_IMPEDANCE") == 0)
        {
        }
        else if (output_default.compare("LOW") == 0)
        {
          dio_dir_default_ |= 1 << i;
        }
        else if (output_default.compare("HIGH") == 0)
        {
          dio_dir_default_ |= 1 << i;
          dio_output_default_ |= 1 << i;
        }
        else if (output_default.compare("PULL_UP") == 0)
        {
          dio_output_default_ |= 1 << i;
        }
        else if (output_default.compare("PULL_DOWN") == 0)
        {
          ROS_ERROR("Digital IO pull down is not supported on this system");
        }
        if (param.input_)
          digital_input_enable_ = true;
      }
      dios_[i] = param;
    }
    dio_output_ = dio_output_default_;
    dio_dir_ = dio_dir_default_;
    if (digital_input_enable_ && !digital_input_discrete_)
    {
      pubs_["din"] = compat::advertise<ypspur_ros::DigitalInput>(
          nh_, "digital_input",
          pnh_, "digital_input", 2);
    }

    pnh_.param("odom_id", frames_["odom"], std::string("odom"));
    pnh_.param("base_link_id", frames_["base_link"], std::string("base_link"));
    pnh_.param("origin_id", frames_["origin"], std::string(""));
    pnh_.param("hz", params_["hz"], 200.0);

    std::string mode_name;
    pnh_.param("OdometryMode", mode_name, std::string("diff"));
    if (mode_name.compare("diff") == 0)
    {
      mode_ = DIFF;
      pubs_["wrench"] = compat::advertise<geometry_msgs::WrenchStamped>(
          nh_, "wrench",
          pnh_, "wrench", 1);
      pubs_["odom"] = compat::advertise<nav_msgs::Odometry>(
          nh_, "odom",
          pnh_, "odom", 1);
      subs_["cmd_vel"] = compat::subscribe(
          nh_, "cmd_vel",
          pnh_, "cmd_vel", 1, &YpspurRosNode::cbCmdVel, this, cmd_transport_hints);

      pnh_.param("publish_odom_tf", publish_odom_tf_, true);
    }
    else if (mode_name.compare("none") == 0)
    {
    }
    else
    {
      throw(std::runtime_error("unknown mode: " + mode_name));
    }

    int max_joint_id;
    bool separated_joint;
    pnh_.param("max_joint_id", max_joint_id, 32);
    pnh_.param("separated_joint_control", separated_joint, false);
    int num = 0;
    for (int i = 0; i < max_joint_id; i++)
    {
      std::string name;
      name = std::string("joint") + std::to_string(i);
      if (pnh_.hasParam(name + std::string("_enable")))
      {
        bool en;
        pnh_.param(name + std::string("_enable"), en, false);
        if (en)
        {
          JointParams jp;
          jp.id_ = i;
          pnh_.param(name + std::string("_name"), jp.name_, name);
          pnh_.param(name + std::string("_accel"), jp.accel_, 3.14);
          bool index_check_enable;
          pnh_.param(name + std::string("_index_check_enable"), index_check_enable, false);
          if (index_check_enable)
          {
            double travel;
            pnh_.param(
                name + std::string("_index_check_travel"), travel,
                2.0 * M_PI * DEFAULT_INDEX_CHECK_TRAVEL_MARGIN);
            jp.index_monitor_ = ypspur_ros::JointIndexMonitor(travel);
          }
          joint_name_to_num_[jp.name_] = num;
          joints_.push_back(jp);
          // printf("%s %d %d", jp.name_.c_str(), jp.id_, joint_name_to_num_[jp.name_]);
          if (separated_joint)
          {
            subs_[jp.name_ + std::string("_setVel")] = compat::subscribe<std_msgs::Float32>(
                nh_, jp.name_ + std::string("/set_vel"),
                pnh_, jp.name_ + std::string("_setVel"), 1,
                boost::bind(&YpspurRosNode::cbSetVel, this, _1, num));
            subs_[jp.name_ + std::string("_setAccel")] = compat::subscribe<std_msgs::Float32>(
                nh_, jp.name_ + std::string("/set_accel"),
                pnh_, jp.name_ + std::string("_setAccel"), 1,
                boost::bind(&YpspurRosNode::cbSetAccel, this, _1, num));
            subs_[jp.name_ + std::string("_vel")] = compat::subscribe<std_msgs::Float32>(
                nh_, jp.name_ + std::string("/vel"),
                pnh_, jp.name_ + std::string("_vel"), 1,
                boost::bind(&YpspurRosNode::cbVel, this, _1, num), ros::VoidPtr(), cmd_transport_hints);
            subs_[jp.name_ + std::string("_pos")] = compat::subscribe<std_msgs::Float32>(
                nh_, jp.name_ + std::string("/pos"),
                pnh_, jp.name_ + std::string("_pos"), 1,
                boost::bind(&YpspurRosNode::cbAngle, this, _1, num), ros::VoidPtr(), cmd_transport_hints);
          }
          subs_[std::string("joint_position")] = compat::subscribe(
              nh_, std::string("joint_position"),
              pnh_, std::string("joint_position"), 1, &YpspurRosNode::cbJointPosition, this,
              cmd_transport_hints);
          num++;
        }
      }
    }
    if (joints_.size() > 0)
    {
      pubs_["joint"] = compat::advertise<sensor_msgs::JointState>(
          nh_, "joint_states",
          pnh_, "joint", 2);
      subs_["joint"] = compat::subscribe(
          nh_, "joint_trajectory",
          pnh_, "cmd_joint", joints_.size() * 2, &YpspurRosNode::cbJoint, this,
          cmd_transport_hints);
    }
    subs_["control_mode"] = compat::subscribe(
        nh_, "control_mode",
        pnh_, "control_mode", 1, &YpspurRosNode::cbControlMode, this);
    control_mode_ = ypspur_ros::ControlMode::VELOCITY;

    pubs_["diag"] = nh_.advertise<diagnostic_msgs::DiagnosticArray>(
        "/diagnostics", 1);

    odom_trans_.header.frame_id = frames_["odom"];
    odom_trans_.child_frame_id = frames_["base_link"];

    odom_.header.frame_id = frames_["odom"];
    odom_.child_frame_id = frames_["base_link"];
    wrench_.header.frame_id = frames_["base_link"];

    odom_.pose.pose.position.x = 0;
    odom_.pose.pose.position.y = 0;
    odom_.pose.pose.position.z = 0;
    odom_.pose.pose.orientation = tf2::toMsg(tf2::Quaternion(z_axis_, 0));
    odom_.twist.twist.linear.x = 0;
    odom_.twist.twist.linear.y = 0;
    odom_.twist.twist.angular.z = 0;

    if (joints_.size() > 0)
    {
      joint_.header.frame_id = std::string("");
      joint_.velocity.resize(joints_.size());
      joint_.position.resize(joints_.size());
      joint_.effort.resize(joints_.size());
      for (auto& j : joints_)
        joint_.name.push_back(j.name_);

      for (unsigned int i = 0; i < joints_.size(); i++)
      {
        joint_trans_[i].header.frame_id = joints_[i].name_ + std::string("_in");
        joint_trans_[i].child_frame_id = joints_[i].name_ + std::string("_out");
        joint_.velocity[i] = 0;
        joint_.position[i] = 0;
        joint_.effort[i] = 0;
      }
    }

    std::vector<std::string> args =
        {
            ypspur_bin_,
            "-d",
            port_,
            "--admask",
            ad_mask,
            "--msq-key",
            std::to_string(key_),
        };
    if (digital_input_enable_)
      args.push_back(std::string("--enable-get-digital-io"));
    if (simulate_)
      args.push_back(std::string("--without-device"));
    if (exit_on_time_jump)
      args.push_back(std::string("--exit-on-time-jump"));
    if (!allow_external_libypspur_command)
      args.push_back(std::string("--no-ipc"));
    if (param_file_.size() > 0)
    {
      args.push_back(std::string("-p"));
      args.push_back(param_file_);
    }

    char** argv = new char*[args.size() + 1];
    for (unsigned int i = 0; i < args.size(); i++)
    {
      argv[i] = new char[args[i].size() + 1];
      memcpy(argv[i], args[i].c_str(), args[i].size());
      argv[i][args[i].size()] = 0;
    }
    argv[args.size()] = nullptr;
    int argc = static_cast<int>(args.size());

    ROS_WARN("launching ypspur-coordinator");
    const auto fn_coordinator = [this, argc, argv]
    {
      const int ret = YP::ypsc_main(argc, argv);
      coordinator_exit_code_ = ret;
      coordinator_exited_ = true;

      for (int i = 0; i < argc; i++)
      {
        delete argv[i];
      }
      delete argv;
    };
    previous_odom_stamp_ = ros::Time();
    coordinator_exited_ = false;
    direct_ypspur::registerOdometryHook(
        std::bind(&YpspurRosNode::cbOdometryUpdate, this, std::placeholders::_1, std::placeholders::_2));
    thread_coordinator_.reset(new std::thread(fn_coordinator));

    const ros::Time deadline = ros::Time::now() + ros::Duration(4);
    while (ros::ok() && !coordinator_exited_.load() && ros::Time::now() < deadline)
    {
      {
        std::lock_guard<std::mutex> guard(mutex_odom_);
        if (!previous_odom_stamp_.isZero())
        {
          break;
        }
      }
      ros::Duration(0.1).sleep();
    }
    if (previous_odom_stamp_.isZero())
    {
      if (coordinator_exited_.load())
      {
        thread_coordinator_->join();
        throw(std::runtime_error(
            "ypspur-coordinator dead immediately with exit code " +
            std::to_string(coordinator_exit_code_.load())));
      }
      YP::ypsc_kill();
      thread_coordinator_->join();
      throw(std::runtime_error("ypspur-coordinator is not outputting data"));
    }

    ROS_WARN("ypspur-coordinator launched");
    signal(SIGINT, sigintHandler);

    params_["vel"] = direct_ypspur::YP_get_parameter(YP::YP_PARAM_MAX_VEL);
    params_["acc"] = direct_ypspur::YP_get_parameter(YP::YP_PARAM_MAX_ACC_V);
    params_["angvel"] = direct_ypspur::YP_get_parameter(YP::YP_PARAM_MAX_W);
    params_["angacc"] = direct_ypspur::YP_get_parameter(YP::YP_PARAM_MAX_ACC_W);

    if (!pnh_.hasParam("vel"))
      ROS_WARN("default \"vel\" %0.3f used", (float)params_["vel"]);
    if (!pnh_.hasParam("acc"))
      ROS_WARN("default \"acc\" %0.3f used", (float)params_["acc"]);
    if (!pnh_.hasParam("angvel"))
      ROS_WARN("default \"angvel\" %0.3f used", (float)params_["angvel"]);
    if (!pnh_.hasParam("angacc"))
      ROS_WARN("default \"angacc\" %0.3f used", (float)params_["angacc"]);

    pnh_.param("vel", params_["vel"], params_["vel"]);
    pnh_.param("acc", params_["acc"], params_["acc"]);
    pnh_.param("angvel", params_["angvel"], params_["angvel"]);
    pnh_.param("angacc", params_["angacc"], params_["angacc"]);

    direct_ypspur::YPSpur_set_vel(params_["vel"]);
    direct_ypspur::YPSpur_set_accel(params_["acc"]);
    direct_ypspur::YPSpur_set_angvel(params_["angvel"]);
    direct_ypspur::YPSpur_set_angaccel(params_["angacc"]);

    direct_ypspur::YP_set_io_data(dio_output_);
    direct_ypspur::YP_set_io_dir(dio_dir_);
  }

  ~YpspurRosNode()
  {
    if (!thread_coordinator_ || !thread_coordinator_->joinable())
    {
      return;
    }
    // Kill ypspur-coordinator if the communication is still active.
    const bool active = !coordinator_exited_.load();
    if (active)
    {
      ROS_INFO("stopping ypspur-coordinator");
      YP::ypsc_kill();
    }
    thread_coordinator_->join();
    if (active)
    {
      ROS_INFO("ypspur-coordinator is stopped (exit code: %d)", coordinator_exit_code_.load());
    }
  }

  bool spin()
  {
    ROS_INFO("ypspur_ros main loop started");
    ros::Rate loop(params_["hz"]);

    while (!g_shutdown)
    {
      const auto now = ros::Time::now();

      if (cmd_vel_ && cmd_vel_expire_ > ros::Duration(0))
      {
        if (cmd_vel_time_ + cmd_vel_expire_ < now)
        {
          // cmd_vel is too old and expired
          cmd_vel_ = nullptr;
          if (control_mode_ == ypspur_ros::ControlMode::VELOCITY)
            direct_ypspur::YPSpur_vel(0.0, 0.0);
        }
      }

      publish_odometry_next_ = true;
      feedbackLocalization();
      controlJoints(now);
      updateDIO(now);
      updateDiagnostics(now);

      ros::spinOnce();
      loop.sleep();

      if (coordinator_exited_.load())
      {
        ROS_ERROR("ypspur-coordinator is stopped (exit code: %d)", coordinator_exit_code_.load());
        updateDiagnostics(now, true);
        break;
      }
    }
    direct_ypspur::unregisterOdometryHook();
    ROS_INFO("ypspur_ros main loop terminated");

    if (coordinator_exited_.load())
    {
      ROS_ERROR("ypspur-coordinator is not active");
      return false;
    }
    return true;
  }
};

int main(int argc, char* argv[])
{
  ros::init(argc, argv, "ypspur_ros");
  ros::NodeHandle nh;

  int ret = 0;

  try
  {
    YpspurRosNode yr;
    if (!yr.spin())
      ret = 1;
  }
  catch (std::runtime_error& e)
  {
    ROS_ERROR("%s", e.what());
    ret = 1;
  }

  ros::WallDuration(0.1).sleep();
  return ret;
}
