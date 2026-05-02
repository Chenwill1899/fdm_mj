// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "isaaclab/envs/mdp/command_receiver.h"
#include "isaaclab/envs/manager_based_rl_env.h"

namespace isaaclab
{
namespace mdp
{

REGISTER_OBSERVATION(base_ang_vel)
{
    auto & asset = env->robot;
    auto & data = asset->data.root_ang_vel_b;
    return std::vector<float>(data.data(), data.data() + data.size());
}

REGISTER_OBSERVATION(projected_gravity)
{
    auto & asset = env->robot;
    auto & data = asset->data.projected_gravity_b;
    return std::vector<float>(data.data(), data.data() + data.size());
}

REGISTER_OBSERVATION(joint_pos)
{
    auto & asset = env->robot;
    std::vector<float> data;

    std::vector<int> joint_ids;
    try {
        joint_ids = params["asset_cfg"]["joint_ids"].as<std::vector<int>>();
    } catch(const std::exception& e) {
    }

    if(joint_ids.empty())
    {
        data.resize(asset->data.joint_pos.size());
        for(size_t i = 0; i < asset->data.joint_pos.size(); ++i)
        {
            data[i] = asset->data.joint_pos[i];
        }
    }
    else
    {
        data.resize(joint_ids.size());
        for(size_t i = 0; i < joint_ids.size(); ++i)
        {
            data[i] = asset->data.joint_pos[joint_ids[i]];
        }
    }

    return data;
}

REGISTER_OBSERVATION(joint_pos_rel)
{
    auto & asset = env->robot;
    std::vector<float> data;

    data.resize(asset->data.joint_pos.size());
    for(size_t i = 0; i < asset->data.joint_pos.size(); ++i) {
        data[i] = asset->data.joint_pos[i] - asset->data.default_joint_pos[i];
    }

    try {
        std::vector<int> joint_ids;
        joint_ids = params["asset_cfg"]["joint_ids"].as<std::vector<int>>();
        if(!joint_ids.empty()) {
            std::vector<float> tmp_data;
            tmp_data.resize(joint_ids.size());
            for(size_t i = 0; i < joint_ids.size(); ++i){
                tmp_data[i] = data[joint_ids[i]];
            }
            data = tmp_data;
        }
    } catch(const std::exception& e) {
    
    }

    return data;
}

REGISTER_OBSERVATION(joint_vel_rel)
{
    auto & asset = env->robot;
    auto data = asset->data.joint_vel;

    try {
        const std::vector<int> joint_ids = params["asset_cfg"]["joint_ids"].as<std::vector<int>>();

        if(!joint_ids.empty()) {
            data.resize(joint_ids.size());
            for(size_t i = 0; i < joint_ids.size(); ++i) {
                data[i] = asset->data.joint_vel[joint_ids[i]];
            }
        }
    } catch(const std::exception& e) {
    }
    return std::vector<float>(data.data(), data.data() + data.size());
}

REGISTER_OBSERVATION(last_action)
{
    auto data = env->action_manager->action();
    return std::vector<float>(data.data(), data.data() + data.size());
};

REGISTER_OBSERVATION(velocity_commands)
{
    std::vector<float> obs(3);
    auto & joystick = env->robot->data.joystick;

    std::string command_name = "base_velocity";
    if (params["command_name"].IsDefined() && !params["command_name"].IsNull())
    {
        command_name = params["command_name"].as<std::string>();
    }
    const auto cfg = env->cfg["commands"][command_name]["ranges"];

    const auto force_command = env->cfg["debug"]["force_command"];
    if (force_command.IsDefined() && !force_command.IsNull())
    {
        const auto forced = force_command.as<std::vector<float>>();
        if (forced.size() != 3)
        {
            throw std::runtime_error("debug.force_command must be null or [vx, vy, wz].");
        }
        obs[0] = std::clamp(forced[0], cfg["lin_vel_x"][0].as<float>(), cfg["lin_vel_x"][1].as<float>());
        obs[1] = std::clamp(forced[1], cfg["lin_vel_y"][0].as<float>(), cfg["lin_vel_y"][1].as<float>());
        obs[2] = std::clamp(forced[2], cfg["ang_vel_z"][0].as<float>(), cfg["ang_vel_z"][1].as<float>());
        isaaclab::mdp::VelocityCommandResult cmd;
        cmd.vx = obs[0];
        cmd.vy = obs[1];
        cmd.wz = obs[2];
        cmd.source = "force";
        cmd.age_s = 0.0;
        isaaclab::mdp::CommandReceiver::instance().set_last_result(cmd);
    }
    else
    {
        const std::array<float, 3> joystick_command = {
            joystick->ly(),
            -joystick->lx(),
            -joystick->rx()
        };
        const std::array<float, 3> min_range = {
            cfg["lin_vel_x"][0].as<float>(),
            cfg["lin_vel_y"][0].as<float>(),
            cfg["ang_vel_z"][0].as<float>()
        };
        const std::array<float, 3> max_range = {
            cfg["lin_vel_x"][1].as<float>(),
            cfg["lin_vel_y"][1].as<float>(),
            cfg["ang_vel_z"][1].as<float>()
        };
        const auto cmd = isaaclab::mdp::CommandReceiver::instance().command_or_fallback(
            joystick_command, min_range, max_range, 0.2);
        obs[0] = cmd.vx;
        obs[1] = cmd.vy;
        obs[2] = cmd.wz;
    }

    const auto print_node = env->cfg["debug"]["print_velocity_command"];
    const bool print_velocity_command = print_node.IsDefined() && !print_node.IsNull() && print_node.as<bool>();

    static int vel_cmd_dbg_counter = 0;
    static auto last_print_time = std::chrono::steady_clock::now() - std::chrono::milliseconds(500);
    const auto now = std::chrono::steady_clock::now();
    if (print_velocity_command && (now - last_print_time >= std::chrono::milliseconds(500)))
    {
        const auto cmd = isaaclab::mdp::CommandReceiver::instance().last_result();
        std::fprintf(stderr,
            "[cmd] vx=%.3f vy=%.3f wz=%.3f source=%s age=%.3f\n",
            obs[0], obs[1], obs[2], cmd.source, cmd.age_s);
        std::fflush(stderr);
        last_print_time = now;
    }
    vel_cmd_dbg_counter++;

    return obs;
}

REGISTER_OBSERVATION(gait_phase)
{
    float period = params["period"].as<float>();
    float delta_phase = env->step_dt * (1.0f / period);

    env->global_phase += delta_phase;
    env->global_phase = std::fmod(env->global_phase, 1.0f);

    auto cmd = isaaclab::mdp::velocity_commands(env, params);
    float cmd_norm = std::sqrt(
        cmd[0] * cmd[0] +
        cmd[1] * cmd[1] +
        cmd[2] * cmd[2]
    );

    std::vector<float> obs(2);
    obs[0] = std::sin(env->global_phase * 2 * M_PI);
    obs[1] = std::cos(env->global_phase * 2 * M_PI);

    if (cmd_norm < 0.1f)
    {
        obs[0] = 0.0f;
        obs[1] = 0.0f;
    }

    return obs;
}

}
}
