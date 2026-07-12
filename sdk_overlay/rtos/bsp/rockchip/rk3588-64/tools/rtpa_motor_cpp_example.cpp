/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal C++/Qt-facing example for the RK3588 RTPA MKS CAN motor API.
 *
 * Qt integration boundary:
 * - Put this kind of wrapper in a backend worker object or daemon.
 * - Keep UI code above this layer; UI code should not know the RT-Thread ABI.
 * - Do not operate the RT-owned CAN device from Linux. Commands go through RTPA.
 */

#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

#include "rtpa_motor.h"

namespace {

constexpr std::uint32_t kDefaultBitrate = 500000U;
constexpr std::uint32_t kDefaultRpm = 60U;
constexpr std::uint32_t kDefaultTimeoutMs = 10000U;

void throwOnError(const char *operation, int ret)
{
    if (ret != 0) {
        throw std::runtime_error(std::string(operation) + " failed: " + std::to_string(ret));
    }
}

class RtpaMotorClient {
public:
    explicit RtpaMotorClient(std::uint32_t bitrate = kDefaultBitrate,
                             const char *calibrationJson = nullptr)
    {
        throwOnError("rtpa_motor_open", rtpa_motor_open(&ctx_, nullptr));
        try {
            throwOnError("rtpa_motor_set_can_bitrate", rtpa_motor_set_can_bitrate(ctx_, bitrate));
            if ((calibrationJson != nullptr) && (calibrationJson[0] != '\0')) {
                throwOnError("rtpa_motor_load_calibration_json",
                             rtpa_motor_load_calibration_json(ctx_, calibrationJson));
            }
        } catch (...) {
            rtpa_motor_close(ctx_);
            ctx_ = nullptr;
            throw;
        }
    }

    ~RtpaMotorClient()
    {
        if (ctx_ != nullptr) {
            rtpa_motor_close(ctx_);
        }
    }

    RtpaMotorClient(const RtpaMotorClient &) = delete;
    RtpaMotorClient &operator=(const RtpaMotorClient &) = delete;

    RtpaMotorClient(RtpaMotorClient &&other) noexcept : ctx_(other.ctx_)
    {
        other.ctx_ = nullptr;
    }

    RtpaMotorClient &operator=(RtpaMotorClient &&other) noexcept
    {
        if (this != &other) {
            if (ctx_ != nullptr) {
                rtpa_motor_close(ctx_);
            }
            ctx_ = other.ctx_;
            other.ctx_ = nullptr;
        }
        return *this;
    }

    rtpa_motor_status_snapshot status() const
    {
        rtpa_motor_status_snapshot snapshot {};
        throwOnError("rtpa_motor_get_status", rtpa_motor_get_status(ctx_, &snapshot));
        return snapshot;
    }

    void clearError()
    {
        throwOnError("rtpa_motor_clear_error", rtpa_motor_clear_error(ctx_));
    }

    void enable(std::uint32_t motor)
    {
        throwOnError("rtpa_motor_enable", rtpa_motor_enable(ctx_, motor));
    }

    void setZero(std::uint32_t motor)
    {
        throwOnError("rtpa_motor_set_zero", rtpa_motor_set_zero(ctx_, motor));
    }

    void readPosition(std::uint32_t motor)
    {
        throwOnError("rtpa_motor_read_pos", rtpa_motor_read_pos(ctx_, motor));
    }

    void moveTurntableRelativeMdeg(std::int32_t mdeg,
                                   std::uint32_t rpm = kDefaultRpm,
                                   std::uint32_t timeoutMs = kDefaultTimeoutMs)
    {
        throwOnError("rtpa_motor_move_rel_angle_mdeg",
                     rtpa_motor_move_rel_angle_mdeg(ctx_,
                                                    RTPA_STEPPER_MOTOR_TURNTABLE,
                                                    mdeg,
                                                    rpm,
                                                    timeoutMs));
    }

    void moveLinearRelativeUm(std::int32_t um,
                              std::uint32_t rpm = kDefaultRpm,
                              std::uint32_t timeoutMs = kDefaultTimeoutMs)
    {
        throwOnError("rtpa_motor_move_rel_linear_um",
                     rtpa_motor_move_rel_linear_um(ctx_,
                                                   RTPA_STEPPER_MOTOR_LINEAR,
                                                   um,
                                                   rpm,
                                                   timeoutMs));
    }

    void emergencyStopAll()
    {
        throwOnError("rtpa_motor_stop", rtpa_motor_stop(ctx_, UINT32_MAX));
    }

private:
    rtpa_motor_context *ctx_ = nullptr;
};

bool hasCanErrors(const rtpa_motor_status_snapshot &snapshot)
{
    for (std::uint32_t i = 0; i < RTPA_STEPPER_MOTOR_COUNT; ++i) {
        if (snapshot.motors[i].can_error_count != 0U) {
            return true;
        }
    }
    return false;
}

void printStatus(const rtpa_motor_status_snapshot &snapshot)
{
    std::cout << "heartbeat=" << snapshot.heartbeat
              << " last_result=" << snapshot.last_result
              << " last_error=" << snapshot.last_error << '\n';

    for (std::uint32_t i = 0; i < RTPA_STEPPER_MOTOR_COUNT; ++i) {
        const auto &motor = snapshot.motors[i];
        std::cout << "motor" << motor.motor
                  << " node=" << motor.node_id
                  << " bitrate=" << motor.can_bitrate
                  << " moving=" << motor.is_moving
                  << " actual_mdeg=" << motor.actual_mdeg
                  << " actual_um=" << motor.actual_linear_um
                  << " can_error_count=" << motor.can_error_count << '\n';
    }
}

} // namespace

int main(int argc, char **argv)
{
    bool moveTest = false;
    const char *calibrationJson = nullptr;

    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--move-test") {
            moveTest = true;
        } else if ((arg == "--calibration-json") && ((i + 1) < argc)) {
            calibrationJson = argv[++i];
        } else {
            std::cerr << "usage: " << argv[0] << " [--calibration-json <path>] [--move-test]" << std::endl;
            return 1;
        }
    }

    try {
        RtpaMotorClient motor(kDefaultBitrate, calibrationJson);

        motor.clearError();
        motor.readPosition(RTPA_STEPPER_MOTOR_TURNTABLE);
        motor.readPosition(RTPA_STEPPER_MOTOR_LINEAR);

        auto snapshot = motor.status();
        printStatus(snapshot);
        if (hasCanErrors(snapshot)) {
            std::cerr << "CAN errors are present; refuse to move." << std::endl;
            return 2;
        }

        if (!moveTest) {
            return 0;
        }

        motor.enable(RTPA_STEPPER_MOTOR_TURNTABLE);
        motor.setZero(RTPA_STEPPER_MOTOR_TURNTABLE);
        motor.moveTurntableRelativeMdeg(1000);

        motor.enable(RTPA_STEPPER_MOTOR_LINEAR);
        motor.setZero(RTPA_STEPPER_MOTOR_LINEAR);
        motor.moveLinearRelativeUm(1000);

        motor.emergencyStopAll();
        printStatus(motor.status());
    } catch (const std::exception &exc) {
        std::cerr << exc.what() << std::endl;
        return 1;
    }

    return 0;
}
