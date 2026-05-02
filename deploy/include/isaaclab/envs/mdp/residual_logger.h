// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "isaaclab/envs/mdp/command_receiver.h"
#include "isaaclab/envs/manager_based_rl_env.h"
#include "unitree/dds_wrapper/robots/go2/go2.h"

#include <chrono>
#include <cerrno>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <vector>

namespace isaaclab
{
namespace mdp
{

class ResidualLogger
{
public:
    explicit ResidualLogger(ManagerBasedRLEnv* env)
    : env_(env),
      sport_state_(std::make_shared<unitree::robot::go2::subscription::SportModeState>())
    {
        open_file();
    }

    const std::string& path() const
    {
        return csv_path_;
    }

    void log()
    {
        if (!file_.is_open() || env_ == nullptr || env_->robot == nullptr)
        {
            return;
        }

        const auto cmd = CommandReceiver::instance().last_result();
        const double t = now_seconds();

        Eigen::Vector3f position = Eigen::Vector3f::Zero();
        Eigen::Vector3f velocity = Eigen::Vector3f::Zero();
        {
            std::lock_guard<std::mutex> lock(sport_state_->mutex_);
            position = sport_state_->position();
            velocity = sport_state_->velocity();
        }

        file_ << std::fixed << std::setprecision(6)
              << t << ','
              << cmd.vx << ',' << cmd.vy << ',' << cmd.wz << ','
              << cmd.source << ',' << cmd.age_s << ','
              << position[0] << ',' << position[1] << ',' << position[2] << ','
              << velocity[0] << ',' << velocity[1] << ',' << velocity[2];

        const auto joint_count = env_->robot->data.joint_ids_map.size();
        for (size_t i = 0; i < joint_count; ++i)
        {
            file_ << ',' << env_->robot->data.joint_pos[i];
        }
        for (size_t i = 0; i < joint_count; ++i)
        {
            file_ << ',' << env_->robot->data.joint_vel[i];
        }
        file_ << '\n';
    }

private:
    static double now_seconds()
    {
        using clock = std::chrono::system_clock;
        return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
    }

    static void mkdir_if_needed(const std::string& path)
    {
        if (::mkdir(path.c_str(), 0755) != 0 && errno != EEXIST)
        {
            throw std::runtime_error("Failed to create directory: " + path);
        }
    }

    static std::string timestamp_dir_name()
    {
        const auto now = std::chrono::system_clock::now();
        const std::time_t now_time = std::chrono::system_clock::to_time_t(now);
        std::tm tm{};
        localtime_r(&now_time, &tm);

        char buffer[32];
        std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &tm);
        return buffer;
    }

    void open_file()
    {
        const char* home_env = std::getenv("HOME");
        const std::string home = home_env != nullptr ? home_env : "/home/mexxiie";
        const std::string base = home + "/go2_mj/datasets";
        const std::string residual = base + "/go2_residual";
        const std::string run_dir = residual + "/" + timestamp_dir_name();

        mkdir_if_needed(base);
        mkdir_if_needed(residual);
        mkdir_if_needed(run_dir);

        csv_path_ = run_dir + "/trajectory.csv";
        file_.open(csv_path_);
        if (!file_.is_open())
        {
            throw std::runtime_error("Failed to open residual log: " + csv_path_);
        }

        file_ << "time,cmd_vx,cmd_vy,cmd_wz,cmd_source,cmd_age,"
              << "sport_px,sport_py,sport_pz,"
              << "sport_vx,sport_vy,sport_vz";

        const auto joint_count = env_->robot->data.joint_ids_map.size();
        for (size_t i = 0; i < joint_count; ++i)
        {
            file_ << ",joint_pos_" << i;
        }
        for (size_t i = 0; i < joint_count; ++i)
        {
            file_ << ",joint_vel_" << i;
        }
        file_ << '\n';
    }

    ManagerBasedRLEnv* env_;
    std::shared_ptr<unitree::robot::go2::subscription::SportModeState> sport_state_;
    std::ofstream file_;
    std::string csv_path_;
};

}  // namespace mdp
}  // namespace isaaclab
