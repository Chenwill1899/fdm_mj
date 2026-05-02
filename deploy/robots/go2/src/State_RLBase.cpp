#include "FSM/State_RLBase.h"
#include "unitree_articulation.h"
#include "isaaclab/envs/mdp/observations/observations.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "isaaclab/envs/mdp/residual_logger.h"
#include <cstdio>
#include <algorithm>

namespace
{

bool debug_bool(const isaaclab::ManagerBasedRLEnv* env, const char* key, bool default_value = false)
{
    const auto node = env->cfg["debug"][key];
    return node.IsDefined() && !node.IsNull() ? node.as<bool>() : default_value;
}

int debug_int(const isaaclab::ManagerBasedRLEnv* env, const char* key, int default_value)
{
    const auto node = env->cfg["debug"][key];
    return node.IsDefined() && !node.IsNull() ? node.as<int>() : default_value;
}

}  // namespace

State_RLBase::State_RLBase(int state_mode, std::string state_string)
: FSMState(state_mode, state_string)
{
    auto cfg = param::config["FSM"][state_string];
    auto policy_dir = param::parser_policy_dir(cfg["policy_dir"].as<std::string>());

    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        YAML::LoadFile(policy_dir / "params" / "deploy.yaml"),
        std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(FSMState::lowstate)
    );
    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "policy.onnx");
    residual_logger = std::make_shared<isaaclab::mdp::ResidualLogger>(env.get());
    spdlog::info("Residual log: {}", residual_logger->path());

    this->registered_checks.emplace_back(
        std::make_pair(
            [&]()->bool{ return isaaclab::mdp::bad_orientation(env.get(), 1.0); },
            FSMStringMap.right.at("Passive")
        )
    );
}

void State_RLBase::run()
{
    static int dbg_counter = 0;

    auto raw_action = env->action_manager->action();
    auto processed_action = env->action_manager->processed_actions();
    const bool zero_action = debug_bool(env.get(), "zero_action");
    const bool print_action = debug_bool(env.get(), "print_action");
    const bool print_send_map = debug_bool(env.get(), "print_send_map");
    const int print_every = std::max(1, debug_int(env.get(), "print_every", 500));
    const bool do_print = (dbg_counter % print_every) == 0;

    if (do_print && print_action)
    {
        std::fprintf(stderr, "\n[policy_raw_action]");
        for (size_t i = 0; i < raw_action.size(); ++i)
        {
            std::fprintf(stderr, " %.3f", raw_action[i]);
        }
        std::fprintf(stderr, "\n[policy_processed_action]");
        for (size_t i = 0; i < processed_action.size(); ++i)
        {
            std::fprintf(stderr, " %.3f", processed_action[i]);
        }
        std::fprintf(stderr, "\n");
    }

    if (do_print && print_send_map)
    {
        std::fprintf(stderr, "[%s_send_map]\n", zero_action ? "zero_action" : "policy");
    }

    for (size_t i = 0; i < env->robot->data.joint_ids_map.size(); i++)
    {
        int motor_id = static_cast<int>(env->robot->data.joint_ids_map[i]);
        float q_des = zero_action ? env->robot->data.default_joint_pos[i] : processed_action[i];
        lowcmd->msg_.motor_cmd()[motor_id].q() = q_des;

        if (do_print && print_send_map)
        {
            std::fprintf(stderr, "  action_i=%d -> motor_id=%d q_des=%.3f\n",
                         static_cast<int>(i), motor_id, q_des);
        }
    }

    if (residual_logger)
    {
        residual_logger->log();
    }

    if (do_print && (print_action || print_send_map))
    {
        std::fflush(stderr);
    }
    dbg_counter++;
}
