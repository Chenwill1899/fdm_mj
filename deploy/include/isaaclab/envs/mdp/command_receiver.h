// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>

namespace isaaclab
{
namespace mdp
{

struct VelocityCommand
{
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    double sender_timestamp = 0.0;
    std::chrono::steady_clock::time_point received_at{};
    bool valid = false;
};

struct VelocityCommandResult
{
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    const char* source = "joystick";
    double age_s = -1.0;
};

class CommandReceiver
{
public:
    static CommandReceiver& instance()
    {
        static CommandReceiver receiver("127.0.0.1", 31000);
        return receiver;
    }

    CommandReceiver(const std::string& host, int port)
    {
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0)
        {
            throw std::runtime_error("Failed to create UDP command socket.");
        }

        const int flags = ::fcntl(fd_, F_GETFL, 0);
        if (flags < 0 || ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0)
        {
            ::close(fd_);
            fd_ = -1;
            throw std::runtime_error("Failed to set UDP command socket non-blocking.");
        }

        int reuse = 1;
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port));
        if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1)
        {
            ::close(fd_);
            fd_ = -1;
            throw std::runtime_error("Invalid UDP command receiver host.");
        }

        if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
        {
            const std::string message = std::string("Failed to bind UDP command receiver: ") + std::strerror(errno);
            ::close(fd_);
            fd_ = -1;
            throw std::runtime_error(message);
        }
    }

    ~CommandReceiver()
    {
        if (fd_ >= 0)
        {
            ::close(fd_);
        }
    }

    VelocityCommandResult command_or_fallback(
        const std::array<float, 3>& joystick_command,
        const std::array<float, 3>& min_range,
        const std::array<float, 3>& max_range,
        double timeout_s)
    {
        poll();

        VelocityCommandResult result;
        const auto now = std::chrono::steady_clock::now();
        if (!latest_.valid)
        {
            result.vx = joystick_command[0];
            result.vy = joystick_command[1];
            result.wz = joystick_command[2];
            result.source = "joystick";
            result.age_s = -1.0;
        }
        else
        {
            result.age_s = std::chrono::duration<double>(now - latest_.received_at).count();
            if (result.age_s <= timeout_s)
            {
                result.vx = latest_.vx;
                result.vy = latest_.vy;
                result.wz = latest_.wz;
                result.source = "udp";
            }
            else
            {
                result.vx = 0.0f;
                result.vy = 0.0f;
                result.wz = 0.0f;
                result.source = "timeout_zero";
            }
        }

        result.vx = std::clamp(result.vx, min_range[0], max_range[0]);
        result.vy = std::clamp(result.vy, min_range[1], max_range[1]);
        result.wz = std::clamp(result.wz, min_range[2], max_range[2]);
        last_result_ = result;
        return result;
    }

    VelocityCommandResult last_result() const
    {
        return last_result_;
    }

    void set_last_result(const VelocityCommandResult& result)
    {
        last_result_ = result;
    }

private:
    void poll()
    {
        if (fd_ < 0)
        {
            return;
        }

        char buffer[256];
        while (true)
        {
            const ssize_t n = ::recv(fd_, buffer, sizeof(buffer) - 1, 0);
            if (n < 0)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    break;
                }
                break;
            }
            if (n == 0)
            {
                break;
            }

            buffer[n] = '\0';
            std::istringstream iss(buffer);
            VelocityCommand parsed;
            if (iss >> parsed.vx >> parsed.vy >> parsed.wz >> parsed.sender_timestamp)
            {
                parsed.received_at = std::chrono::steady_clock::now();
                parsed.valid = true;
                latest_ = parsed;
            }
        }
    }

    int fd_ = -1;
    VelocityCommand latest_;
    VelocityCommandResult last_result_;
};

}  // namespace mdp
}  // namespace isaaclab
