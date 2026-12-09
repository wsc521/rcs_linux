#include "communication/rcs_server.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <iostream>
#include <numbers>
#include <vector>

#include "core/rt_clock.hpp"

#if defined(RCS_ENABLE_COMM)
#include <zmq.h>

#include "arm.pb.h"
#include "common.pb.h"
#include "peripherals.pb.h"
#include "rpc.pb.h"
#include "sensors.pb.h"
#endif

namespace rcs::comm {

#if defined(RCS_ENABLE_COMM)
namespace {

rcs::v1::ClockDomain to_proto_clock_domain(ClockDomain d) noexcept {
  switch (d) {
    case ClockDomain::Monotonic:
      return rcs::v1::CLOCK_DOMAIN_MONOTONIC;
    case ClockDomain::Ptp:
      return rcs::v1::CLOCK_DOMAIN_PTP;
    case ClockDomain::Sim:
      return rcs::v1::CLOCK_DOMAIN_SIM;
    case ClockDomain::Unspecified:
    default:
      return rcs::v1::CLOCK_DOMAIN_UNSPECIFIED;
  }
}

rcs::v1::ErrorCode to_proto_error_code(ErrorCode e) noexcept {
  switch (e) {
    case ErrorCode::None:
      return rcs::v1::ERROR_CODE_NONE;
    case ErrorCode::MotorFault:
      return rcs::v1::ERROR_CODE_MOTOR_FAULT;
    case ErrorCode::LimitExceeded:
      return rcs::v1::ERROR_CODE_LIMIT_EXCEEDED;
    case ErrorCode::CommTimeout:
      return rcs::v1::ERROR_CODE_COMM_TIMEOUT;
    case ErrorCode::InvalidCmd:
      return rcs::v1::ERROR_CODE_INVALID_CMD;
    case ErrorCode::FollowingError:
      return rcs::v1::ERROR_CODE_FOLLOWING_ERROR;
    case ErrorCode::NonFiniteInput:
      return rcs::v1::ERROR_CODE_NON_FINITE_INPUT;
    case ErrorCode::LeaseRejected:
      return rcs::v1::ERROR_CODE_LEASE_REJECTED;
    case ErrorCode::NotEnabled:
      return rcs::v1::ERROR_CODE_NOT_ENABLED;
    case ErrorCode::WatchdogTimeout:
      return rcs::v1::ERROR_CODE_WATCHDOG_TIMEOUT;
    case ErrorCode::EthercatFault:
      return rcs::v1::ERROR_CODE_ETHERCAT_FAULT;
    case ErrorCode::BufferOverflow:
      return rcs::v1::ERROR_CODE_BUFFER_OVERFLOW;
  }
  return rcs::v1::ERROR_CODE_INVALID_CMD;
}

rcs::v1::ArmState to_proto_arm_state(ArmState s) noexcept {
  switch (s) {
    case ArmState::Disabled:
      return rcs::v1::ARM_STATE_DISABLED;
    case ArmState::EnableWait:
      return rcs::v1::ARM_STATE_ENABLE_WAIT;
    case ArmState::Idle:
      return rcs::v1::ARM_STATE_IDLE;
    case ArmState::Moving:
      return rcs::v1::ARM_STATE_MOVING;
    case ArmState::Paused:
      return rcs::v1::ARM_STATE_PAUSED;
    case ArmState::Error:
      return rcs::v1::ARM_STATE_ERROR;
  }
  return rcs::v1::ARM_STATE_UNSPECIFIED;
}

rcs::v1::MotionMode to_proto_motion_mode(MotionMode m) noexcept {
  switch (m) {
    case MotionMode::Sequential:
      return rcs::v1::MOTION_MODE_SEQUENTIAL;
    case MotionMode::Override:
      return rcs::v1::MOTION_MODE_OVERRIDE;
    case MotionMode::Streaming:
      return rcs::v1::MOTION_MODE_STREAMING;
    case MotionMode::Buffer:
      return rcs::v1::MOTION_MODE_BUFFER;
    case MotionMode::RingBuffer:
      return rcs::v1::MOTION_MODE_RING_BUFFER;
    case MotionMode::FirmwareRuckig:
      return rcs::v1::MOTION_MODE_FIRMWARE_RUCKIG;
  }
  return rcs::v1::MOTION_MODE_UNSPECIFIED;
}

bool from_proto_motion_mode(rcs::v1::MotionMode m, MotionMode& out) noexcept {
  switch (m) {
    case rcs::v1::MOTION_MODE_UNSPECIFIED:
    case rcs::v1::MOTION_MODE_SEQUENTIAL:
      out = MotionMode::Sequential;
      return true;
    case rcs::v1::MOTION_MODE_OVERRIDE:
      out = MotionMode::Override;
      return true;
    case rcs::v1::MOTION_MODE_STREAMING:
      out = MotionMode::Streaming;
      return true;
    case rcs::v1::MOTION_MODE_BUFFER:
      out = MotionMode::Buffer;
      return true;
    case rcs::v1::MOTION_MODE_RING_BUFFER:
      out = MotionMode::RingBuffer;
      return true;
    case rcs::v1::MOTION_MODE_FIRMWARE_RUCKIG:
      out = MotionMode::FirmwareRuckig;
      return true;
    default:
      return false;
  }
}

TrajectoryType from_proto_traj_type(rcs::v1::TrajectoryType t) noexcept {
  return (t == rcs::v1::TRAJECTORY_TYPE_TRAPEZOIDAL) ? TrajectoryType::Trapezoidal
                                                      : TrajectoryType::SCurve;
}

bool from_proto_arm_action(rcs::v1::ArmCommandAction a, arm::ArmAction& out) noexcept {
  switch (a) {
    case rcs::v1::ARM_COMMAND_ACTION_ENABLE:
      out = arm::ArmAction::Enable;
      return true;
    case rcs::v1::ARM_COMMAND_ACTION_DISABLE:
      out = arm::ArmAction::Disable;
      return true;
    case rcs::v1::ARM_COMMAND_ACTION_RESET_FAULT:
      out = arm::ArmAction::ResetFault;
      return true;
    case rcs::v1::ARM_COMMAND_ACTION_PAUSE:
      out = arm::ArmAction::Pause;
      return true;
    case rcs::v1::ARM_COMMAND_ACTION_RESUME:
      out = arm::ArmAction::Resume;
      return true;
    case rcs::v1::ARM_COMMAND_ACTION_STOP:
      out = arm::ArmAction::Stop;
      return true;
    case rcs::v1::ARM_COMMAND_ACTION_MOVE:
      out = arm::ArmAction::Move;
      return true;
    default:
      return false;
  }
}

rcs::v1::GripperStateEnum to_proto_gripper_state(gripper::GripperState s) noexcept {
  switch (s) {
    case gripper::GripperState::Disabled:
      return rcs::v1::GRIPPER_STATE_DISABLED;
    case gripper::GripperState::Enabling:
      return rcs::v1::GRIPPER_STATE_ENABLING;
    case gripper::GripperState::Idle:
      return rcs::v1::GRIPPER_STATE_IDLE;
    case gripper::GripperState::Opening:
      return rcs::v1::GRIPPER_STATE_OPENING;
    case gripper::GripperState::Closing:
      return rcs::v1::GRIPPER_STATE_CLOSING;
    case gripper::GripperState::Error:
      return rcs::v1::GRIPPER_STATE_ERROR;
  }
  return rcs::v1::GRIPPER_STATE_UNSPECIFIED;
}

bool from_proto_gripper_action(rcs::v1::GripperActionEnum a, gripper::GripperAction& out) noexcept {
  switch (a) {
    case rcs::v1::GRIPPER_ACTION_ENABLE:
      out = gripper::GripperAction::Enable;
      return true;
    case rcs::v1::GRIPPER_ACTION_DISABLE:
      out = gripper::GripperAction::Disable;
      return true;
    case rcs::v1::GRIPPER_ACTION_RESET_FAULT:
      out = gripper::GripperAction::ResetFault;
      return true;
    case rcs::v1::GRIPPER_ACTION_OPEN:
      out = gripper::GripperAction::Open;
      return true;
    case rcs::v1::GRIPPER_ACTION_CLOSE:
      out = gripper::GripperAction::Close;
      return true;
    case rcs::v1::GRIPPER_ACTION_STOP:
      out = gripper::GripperAction::Stop;
      return true;
    default:
      return false;
  }
}

const char* wc_state_name(uint8_t wc_state) noexcept {
  switch (wc_state) {
    case 0U:
      return "ZERO";
    case 1U:
      return "INCOMPLETE";
    case 2U:
      return "COMPLETE";
    default:
      return "UNKNOWN";
  }
}

void fill_proto_header(const MsgHeaderPod& src, const char* device_id, rcs::v1::MsgHeader* dst) {
  dst->set_device_id(device_id);
  dst->set_seq(src.seq);
  dst->set_stamp_ns(src.stamp_ns);
  dst->set_clock_domain(to_proto_clock_domain(src.clock_domain));
  dst->set_valid(src.valid);
}

void fill_proto_ack(const GatewayAck& src, rcs::v1::Ack& dst) {
  dst.set_request_id(src.request_id);
  dst.set_ok(src.ok);
  dst.set_error_code(to_proto_error_code(src.error_code));
  dst.set_message(src.message);
  dst.set_session_id(src.session_id);
  dst.set_server_stamp_ns(src.server_stamp_ns);
}

bool send_multipart_pub(void* pub_sock, const char* topic, const std::string& payload) noexcept {
  const std::size_t topic_len = std::strlen(topic);
  if (zmq_send(pub_sock, topic, topic_len, ZMQ_SNDMORE | ZMQ_DONTWAIT) < 0) {
    return false;
  }
  return zmq_send(pub_sock, payload.data(), payload.size(), ZMQ_DONTWAIT) >= 0;
}

}  // namespace
#endif

bool RcsServer::start() {
  if (running_.load(std::memory_order_acquire)) {
    return true;
  }

#if defined(RCS_ENABLE_COMM)
  zmq_ctx_ = zmq_ctx_new();
  if (zmq_ctx_ == nullptr) {
    return false;
  }

  router_sock_ = zmq_socket(zmq_ctx_, ZMQ_ROUTER);
  pub_sock_ = zmq_socket(zmq_ctx_, ZMQ_PUB);
  pull_sock_ = zmq_socket(zmq_ctx_, ZMQ_PULL);
  if (router_sock_ == nullptr || pub_sock_ == nullptr || pull_sock_ == nullptr) {
    close_sockets();
    return false;
  }

  zmq_setsockopt(router_sock_, ZMQ_LINGER, &config_.linger_ms, sizeof(config_.linger_ms));
  zmq_setsockopt(router_sock_, ZMQ_RCVTIMEO, &config_.rpc_rcvtimeo_ms, sizeof(config_.rpc_rcvtimeo_ms));
  zmq_setsockopt(pub_sock_, ZMQ_LINGER, &config_.linger_ms, sizeof(config_.linger_ms));
  zmq_setsockopt(pub_sock_, ZMQ_SNDHWM, &config_.pub_sndhwm, sizeof(config_.pub_sndhwm));
  zmq_setsockopt(pull_sock_, ZMQ_LINGER, &config_.linger_ms, sizeof(config_.linger_ms));
  zmq_setsockopt(pull_sock_, ZMQ_RCVHWM, &config_.stream_rcvhwm, sizeof(config_.stream_rcvhwm));

  if (zmq_bind(router_sock_, config_.rpc_endpoint.c_str()) != 0 ||
      zmq_bind(pub_sock_, config_.pub_endpoint.c_str()) != 0 ||
      zmq_bind(pull_sock_, config_.stream_endpoint.c_str()) != 0) {
    std::cerr << "[ERROR] RcsServer failed to bind ZeroMQ sockets (" << zmq_strerror(zmq_errno())
              << ").\n";
    close_sockets();
    return false;
  }

  if (config_.telemetry.enabled && !telemetry_pub_.init(config_.telemetry)) {
    close_sockets();
    return false;
  }

  stop_requested_.store(false, std::memory_order_release);
  try {
    io_thread_ = std::thread(&RcsServer::io_loop, this);
  } catch (...) {
    telemetry_pub_.shutdown();
    close_sockets();
    running_.store(false, std::memory_order_release);
    return false;
  }
  running_.store(true, std::memory_order_release);
  return true;
#else
  running_.store(false, std::memory_order_release);
  return false;
#endif
}

void RcsServer::stop() noexcept {
  stop_requested_.store(true, std::memory_order_release);
#if defined(RCS_ENABLE_COMM)
  if (io_thread_.joinable()) {
    io_thread_.join();
  }
  telemetry_pub_.shutdown();
  close_sockets();
#endif
  running_.store(false, std::memory_order_release);
}

#if defined(RCS_ENABLE_COMM)
void RcsServer::close_sockets() noexcept {
  if (router_sock_ != nullptr) {
    zmq_close(router_sock_);
    router_sock_ = nullptr;
  }
  if (pub_sock_ != nullptr) {
    zmq_close(pub_sock_);
    pub_sock_ = nullptr;
  }
  if (pull_sock_ != nullptr) {
    zmq_close(pull_sock_);
    pull_sock_ = nullptr;
  }
  if (zmq_ctx_ != nullptr) {
    zmq_ctx_term(zmq_ctx_);
    zmq_ctx_ = nullptr;
  }
}

void RcsServer::io_loop() {
  std::array<zmq_pollitem_t, 2> items = {{
      {router_sock_, 0, ZMQ_POLLIN, 0},
      {pull_sock_, 0, ZMQ_POLLIN, 0},
  }};

  while (!stop_requested_.load(std::memory_order_acquire)) {
    const int rc = zmq_poll(items.data(), static_cast<int>(items.size()), 1);  // 1 ms poll tick for prompt PUB broadcasts
    if (rc > 0) {
      if ((items[1].revents & ZMQ_POLLIN) != 0) {
        drain_stream_frames();
      }
      if ((items[0].revents & ZMQ_POLLIN) != 0) {
        handle_rpc_frame();
      }
    }
    publish_state_updates();
    if (telemetry_pub_.is_enabled()) {
      (void)telemetry_pub_.poll_and_send(gateway_.bridge(), monotonic_now_ns());
    }
  }
}

void RcsServer::handle_rpc_frame() {
  constexpr std::size_t kMaxRouterFrames = 8;
  std::vector<std::string> frames;
  frames.reserve(4);
  bool overflowed = false;

  while (true) {
    zmq_msg_t msg;
    zmq_msg_init(&msg);
    const int n = zmq_msg_recv(&msg, router_sock_, ZMQ_DONTWAIT);
    if (n < 0) {
      zmq_msg_close(&msg);
      return;
    }
    if (frames.size() < kMaxRouterFrames) {
      frames.emplace_back(static_cast<const char*>(zmq_msg_data(&msg)), static_cast<std::size_t>(n));
    } else {
      overflowed = true;
    }
    const int more = zmq_msg_more(&msg);
    zmq_msg_close(&msg);
    if (more == 0) {
      break;
    }
  }
  if (overflowed || frames.size() < 2) {
    return;
  }

  const uint64_t now_ns = monotonic_now_ns();
  rcs::v1::RpcRequest req;
  GatewayAck ack{};
  ack.server_stamp_ns = now_ns;

  if (!req.ParseFromString(frames.back())) {
    ack.ok = false;
    ack.error_code = ErrorCode::InvalidCmd;
    ack.message = "Malformed RpcRequest protobuf payload.";
  } else {
    switch (req.payload_case()) {
      case rcs::v1::RpcRequest::kLeaseRequest: {
        const auto& lr = req.lease_request();
        ack = gateway_.handle_lease_request(lr.request_id(), lr.client_id(), lr.ttl_ms(),
                                            lr.force_takeover(), now_ns);
        if (ack.ok) {
          std::cout << "[INFO] RcsServer lease acquired: client=" << lr.client_id()
                    << ", session=" << ack.session_id << ".\n";
        }
        break;
      }

      case rcs::v1::RpcRequest::kHeartbeat: {
        const auto& hb = req.heartbeat();
        ack = gateway_.handle_heartbeat(hb.request_id(), hb.session_id(), now_ns);
        break;
      }

      case rcs::v1::RpcRequest::kArmConfig: {
        const auto& ac = req.arm_config();
        if (ac.num_joints() == 0 || ac.num_joints() > kMaxJoints ||
            ac.joints_size() < static_cast<int>(ac.num_joints())) {
          ack.request_id = ac.request_id();
          ack.ok = false;
          ack.error_code = ErrorCode::InvalidCmd;
          ack.message = "ArmConfig num_joints does not match joints list.";
          break;
        }
        ArmConfigRequestPod pod{};
        pod.request_id = ac.request_id();
        pod.params = base_arm_params_;
        pod.params.num_joints = ac.num_joints();
        pod.params.cycle_time_s = ac.cycle_time_s();
        const auto count = static_cast<std::size_t>(ac.num_joints());
        bool valid_joint_cfg = true;
        for (std::size_t i = 0; i < count; ++i) {
          const auto& jp_in = ac.joints(static_cast<int>(i));
          auto& jp = pod.params.joints[i];
          if (jp_in.joint_type() == rcs::v1::JOINT_TYPE_PRISMATIC) {
            jp.type = arm::JointType::Prismatic;
          } else if (jp_in.joint_type() == rcs::v1::JOINT_TYPE_REVOLUTE) {
            jp.type = arm::JointType::Revolute;
          } else {
            valid_joint_cfg = false;
            break;
          }
          if (!std::isfinite(jp_in.max_vel_si_s()) || !std::isfinite(jp_in.max_acc_si_s2()) ||
              !std::isfinite(jp_in.max_dec_si_s2()) || jp_in.max_vel_si_s() < 0.0 ||
              jp_in.max_acc_si_s2() < 0.0 || jp_in.max_dec_si_s2() < 0.0) {
            valid_joint_cfg = false;
            break;
          }
          jp.gear_ratio = jp_in.gear_ratio();
          jp.screw_lead_m = jp_in.screw_lead_m();
          jp.zero_offset_pulses = jp_in.zero_offset_pulses();
          jp.limit_min_si = jp_in.limit_min_si();
          jp.limit_max_si = jp_in.limit_max_si();
          jp.direction = jp_in.direction();
          jp.max_output_effort_si = jp_in.max_output_effort_si();
          jp.encoder_ppr = jp_in.encoder_ppr();
          jp.electronic_gear_ratio = jp_in.electronic_gear_ratio();
          if (jp.type == arm::JointType::Prismatic) {
            if (!std::isfinite(jp.screw_lead_m) || jp.screw_lead_m <= 1e-12) {
              valid_joint_cfg = false;
              break;
            }
            jp.motor_max_rpm = (jp_in.max_vel_si_s() * jp.gear_ratio / jp.screw_lead_m) * 60.0;
            jp.motor_max_acc_rpm_s = (jp_in.max_acc_si_s2() * jp.gear_ratio / jp.screw_lead_m) * 60.0;
            jp.motor_max_dec_rpm_s = (jp_in.max_dec_si_s2() * jp.gear_ratio / jp.screw_lead_m) * 60.0;
          } else {
            jp.motor_max_rpm = (jp_in.max_vel_si_s() * jp.gear_ratio / (2.0 * std::numbers::pi)) * 60.0;
            jp.motor_max_acc_rpm_s =
                (jp_in.max_acc_si_s2() * jp.gear_ratio / (2.0 * std::numbers::pi)) * 60.0;
            jp.motor_max_dec_rpm_s =
                (jp_in.max_dec_si_s2() * jp.gear_ratio / (2.0 * std::numbers::pi)) * 60.0;
          }
        }
        if (!valid_joint_cfg) {
          ack.request_id = ac.request_id();
          ack.ok = false;
          ack.error_code = ErrorCode::InvalidCmd;
          ack.message = "Invalid JointParam type, velocity/acc bounds, or prismatic screw_lead_m.";
          break;
        }
        ack = gateway_.handle_arm_config(ac.session_id(), pod, now_ns);
        if (ack.ok) {
          std::cout << "[INFO] RcsServer applied ArmConfig (num_joints=" << pod.params.num_joints
                    << ", cycle_time_s=" << pod.params.cycle_time_s << ").\n";
        } else {
          std::cerr << "[WARN] RcsServer rejected ArmConfig (num_joints=" << pod.params.num_joints
                    << ", err=" << error_code_name(ack.error_code) << ").\n";
        }
        break;
      }

      case rcs::v1::RpcRequest::kArmCommand: {
        const auto& cmd_pb = req.arm_command();
        arm::ArmCommandPod pod{};
        pod.request_id = cmd_pb.request_id();
        if (!from_proto_arm_action(cmd_pb.action(), pod.action) ||
            !from_proto_motion_mode(cmd_pb.motion_mode(), pod.mode)) {
          ack.request_id = cmd_pb.request_id();
          ack.ok = false;
          ack.error_code = ErrorCode::InvalidCmd;
          ack.message = "Unsupported ArmCommand action or motion_mode.";
          break;
        }
        pod.traj_type = from_proto_traj_type(cmd_pb.traj_type());
        pod.vel_scale_ratio = cmd_pb.vel_scale_ratio();
        const bool needs_targets =
            (pod.action == arm::ArmAction::Move) &&
            (pod.mode != MotionMode::Buffer && pod.mode != MotionMode::RingBuffer);
        const int target_sz = cmd_pb.target_pos_si_size();
        if (needs_targets && (target_sz <= 0 || static_cast<std::size_t>(target_sz) > kMaxJoints)) {
          ack.request_id = cmd_pb.request_id();
          ack.ok = false;
          ack.error_code = ErrorCode::InvalidCmd;
          ack.message = "ArmCommand target_pos_si length invalid.";
          break;
        }
        const std::size_t n =
            std::min<std::size_t>(static_cast<std::size_t>(std::max(target_sz, 0)), kMaxJoints);
        pod.target_count = needs_targets ? static_cast<uint8_t>(n) : 0U;
        for (std::size_t i = 0; i < n; ++i) {
          pod.target_pos_si[i] = cmd_pb.target_pos_si(static_cast<int>(i));
        }
        ack = gateway_.handle_arm_command(cmd_pb.session_id(), pod, now_ns);
        break;
      }

      case rcs::v1::RpcRequest::kTrajectoryChunk: {
        const auto& tc = req.trajectory_chunk();
        std::vector<arm::TrajectoryPointPod> pts;
        pts.reserve(static_cast<std::size_t>(tc.points_size()));
        bool valid_pts = true;
        for (int i = 0; i < tc.points_size(); ++i) {
          arm::TrajectoryPointPod pt{};
          const auto& pb_pt = tc.points(i);
          const int psz = pb_pt.joint_pos_si_size();
          if (psz <= 0 || static_cast<std::size_t>(psz) > kMaxJoints) {
            valid_pts = false;
            break;
          }
          pt.joint_count = static_cast<uint8_t>(psz);
          for (int j = 0; j < psz; ++j) {
            pt.joint_pos_si[static_cast<std::size_t>(j)] = pb_pt.joint_pos_si(j);
          }
          pts.push_back(pt);
        }
        if (!valid_pts) {
          ack.request_id = tc.request_id();
          ack.ok = false;
          ack.error_code = ErrorCode::InvalidCmd;
          ack.message = "TrajectoryPoint joint_pos_si length invalid.";
          break;
        }
        ack = gateway_.handle_trajectory_chunk(
            tc.session_id(), tc.request_id(), tc.start_index(), tc.total_points(),
            tc.is_ring_buffer(), tc.clear_tail(), tc.clear_tail_keep_points(), pts, now_ns);
        break;
      }

      case rcs::v1::RpcRequest::kGripperCommand: {
        const auto& gc = req.gripper_command();
        gripper::GripperCommandPod pod{};
        pod.request_id = gc.request_id();
        if (!from_proto_gripper_action(gc.action(), pod.action)) {
          ack.request_id = gc.request_id();
          ack.ok = false;
          ack.error_code = ErrorCode::InvalidCmd;
          ack.message = "Unsupported GripperCommand action.";
          break;
        }
        if (gc.target_torque_permil() < -gripper::kMaxTorquePermil ||
            gc.target_torque_permil() > gripper::kMaxTorquePermil) {
          ack.request_id = gc.request_id();
          ack.ok = false;
          ack.error_code = ErrorCode::InvalidCmd;
          ack.message = "Gripper target_torque_permil out of range.";
          break;
        }
        pod.target_torque_permil = static_cast<int16_t>(gc.target_torque_permil());
        ack = gateway_.handle_gripper_command(gc.session_id(), pod, now_ns);
        break;
      }

      case rcs::v1::RpcRequest::kGripperConfig: {
        const auto& gcfg = req.gripper_config();
        // Range-check int32 fields before narrowing to int16_t to prevent modulo wraparound.
        const bool valid_pct =
            gcfg.percent_min() >= 0 && gcfg.percent_max() <= 100 &&
            gcfg.percent_min() < gcfg.percent_max();
        const bool valid_open_t =
            gcfg.torque_open_permil() != 0 &&
            gcfg.torque_open_permil() >= -gripper::kMaxTorquePermil &&
            gcfg.torque_open_permil() <= gripper::kMaxTorquePermil;
        const bool valid_close_t =
            gcfg.torque_close_permil() != 0 &&
            gcfg.torque_close_permil() >= -gripper::kMaxTorquePermil &&
            gcfg.torque_close_permil() <= gripper::kMaxTorquePermil;
        const bool opposite_signs =
            (gcfg.torque_open_permil() > 0 && gcfg.torque_close_permil() < 0) ||
            (gcfg.torque_open_permil() < 0 && gcfg.torque_close_permil() > 0);
        if (!valid_pct || !valid_open_t || !valid_close_t || !opposite_signs) {
          ack.request_id = gcfg.request_id();
          ack.ok = false;
          ack.error_code = ErrorCode::InvalidCmd;
          ack.message = "GripperConfig percent or torque field out of valid range.";
          break;
        }
        GripperConfigRequestPod pod{};
        pod.request_id = gcfg.request_id();
        pod.config.up_pulse_closed = gcfg.up_pulse_closed();
        pod.config.up_pulse_open = gcfg.up_pulse_open();
        pod.config.down_pulse_closed = gcfg.down_pulse_closed();
        pod.config.down_pulse_open = gcfg.down_pulse_open();
        pod.config.percent_min = static_cast<int16_t>(gcfg.percent_min());
        pod.config.percent_max = static_cast<int16_t>(gcfg.percent_max());
        pod.config.torque_open_permil = static_cast<int16_t>(gcfg.torque_open_permil());
        pod.config.torque_close_permil = static_cast<int16_t>(gcfg.torque_close_permil());
        ack = gateway_.handle_gripper_config(gcfg.session_id(), pod, now_ns);
        break;
      }

      case rcs::v1::RpcRequest::PAYLOAD_NOT_SET:
      default:
        ack.ok = false;
        ack.error_code = ErrorCode::InvalidCmd;
        ack.message = "Empty RpcRequest payload.";
        break;
    }
  }

  rcs::v1::Ack ack_pb;
  fill_proto_ack(ack, ack_pb);
  if (!ack_pb.SerializeToString(&serialize_buf_)) {
    return;
  }

  // Echo back exact ROUTER routing envelope frames followed by serialized Ack.
  for (std::size_t i = 0; i + 1 < frames.size(); ++i) {
    (void)zmq_send(router_sock_, frames[i].data(), frames[i].size(), ZMQ_SNDMORE);
  }
  (void)zmq_send(router_sock_, serialize_buf_.data(), serialize_buf_.size(), 0);
}

void RcsServer::drain_stream_frames() {
  // Drain-to-latest with a per-tick cap prevents stale backlog AND avoids starving RPC/PUB.
  constexpr std::size_t kMaxStreamDrainPerTick = 128;
  std::string latest_payload;
  bool got_any = false;
  for (std::size_t drained = 0; drained < kMaxStreamDrainPerTick; ++drained) {
    zmq_msg_t msg;
    zmq_msg_init(&msg);
    const int n = zmq_msg_recv(&msg, pull_sock_, ZMQ_DONTWAIT);
    if (n < 0) {
      zmq_msg_close(&msg);
      break;
    }
    const int more = zmq_msg_more(&msg);
    if (more == 0) {
      latest_payload.assign(static_cast<const char*>(zmq_msg_data(&msg)), static_cast<std::size_t>(n));
      got_any = true;
      zmq_msg_close(&msg);
    } else {
      zmq_msg_close(&msg);
      // Discard unexpected multipart frames completely to preserve framing.
      while (true) {
        zmq_msg_t extra;
        zmq_msg_init(&extra);
        const int en = zmq_msg_recv(&extra, pull_sock_, ZMQ_DONTWAIT);
        const int emore = (en >= 0) ? zmq_msg_more(&extra) : 0;
        zmq_msg_close(&extra);
        if (en < 0 || emore == 0) {
          break;
        }
      }
    }
  }
  if (!got_any) {
    return;
  }

  rcs::v1::ArmStreamTarget pb;
  if (!pb.ParseFromString(latest_payload)) {
    return;
  }

  const int sz = pb.target_pos_si_size();
  if (sz <= 0 || static_cast<std::size_t>(sz) > kMaxJoints) {
    return;
  }
  arm::ArmStreamTargetPod pod{};
  pod.seq = pb.header().seq();
  pod.stamp_ns = pb.header().stamp_ns();
  pod.target_count = static_cast<uint8_t>(sz);
  for (int i = 0; i < sz; ++i) {
    pod.target_pos_si[static_cast<std::size_t>(i)] = pb.target_pos_si(i);
  }
  (void)gateway_.handle_stream_target(pb.session_id(), pod, monotonic_now_ns());
}

void RcsServer::publish_state_updates() {
  arm::ArmFeedbackPod arm_snap{};
  if (gateway_.poll_arm_state(arm_snap)) {
    if (!logged_arm_state_ || arm_snap.state != last_logged_arm_state_ ||
        arm_snap.error_code != last_logged_arm_err_) {
      std::cout << "[INFO] Arm state -> " << arm_state_name(arm_snap.state)
                << " (err=" << error_code_name(arm_snap.error_code)
                << ", joints=" << static_cast<unsigned>(arm_snap.num_joints) << ").\n";
      logged_arm_state_ = true;
      last_logged_arm_state_ = arm_snap.state;
      last_logged_arm_err_ = arm_snap.error_code;
    }
    rcs::v1::ArmStateMsg msg;
    fill_proto_header(arm_snap.header, "arm", msg.mutable_header());
    msg.set_state(to_proto_arm_state(arm_snap.state));
    msg.set_active_mode(to_proto_motion_mode(arm_snap.active_mode));
    msg.set_error_code(to_proto_error_code(arm_snap.error_code));
    msg.set_enabled(arm_snap.enabled);
    msg.set_busy(arm_snap.busy);
    msg.set_in_position(arm_snap.in_position);
    msg.set_paused(arm_snap.paused);
    msg.set_stream_starving(arm_snap.stream_starving);
    msg.set_ring_buffer_count(arm_snap.ring_buffer_count);
    const std::size_t num_j =
        std::min<std::size_t>(static_cast<std::size_t>(arm_snap.num_joints), kMaxJoints);
    for (std::size_t i = 0; i < num_j; ++i) {
      msg.add_actual_pos_si(arm_snap.actual_pos_si[i]);
      msg.add_actual_vel_si_s(arm_snap.actual_vel_si_s[i]);
      msg.add_actual_effort_si(arm_snap.actual_effort_si[i]);
    }
    if (msg.SerializeToString(&serialize_buf_)) {
      (void)send_multipart_pub(pub_sock_, "state/arm", serialize_buf_);
    }
  }

  gripper::GripperStatePod grip_snap{};
  if (gateway_.poll_gripper_state(grip_snap)) {
    rcs::v1::GripperState msg;
    fill_proto_header(grip_snap.header, "gripper", msg.mutable_header());
    msg.set_enabled(grip_snap.enabled);
    msg.set_busy(grip_snap.busy);
    msg.set_error_code(to_proto_error_code(grip_snap.error_code));
    msg.set_position_m(grip_snap.position_m);
    msg.set_force_n(grip_snap.force_n);
    msg.set_state(to_proto_gripper_state(grip_snap.state));
    msg.set_fully_open(grip_snap.fully_open);
    msg.set_fully_closed(grip_snap.fully_closed);
    msg.set_open_degree_up_pct(grip_snap.open_degree_up_pct);
    msg.set_open_degree_down_pct(grip_snap.open_degree_down_pct);
    msg.set_actual_torque_up_permil(grip_snap.actual_torque_up_permil);
    msg.set_actual_torque_down_permil(grip_snap.actual_torque_down_permil);
    if (msg.SerializeToString(&serialize_buf_)) {
      (void)send_multipart_pub(pub_sock_, "state/gripper", serialize_buf_);
    }
  }

  sensor::FtStatePod ft_snap{};
  if (gateway_.poll_ft_state(ft_snap)) {
    rcs::v1::FtSensorState msg;
    fill_proto_header(ft_snap.header, "ft_sensor", msg.mutable_header());
    msg.set_fx_sensor_n(ft_snap.wrench_sensor_si[0]);
    msg.set_fy_sensor_n(ft_snap.wrench_sensor_si[1]);
    msg.set_fz_sensor_n(ft_snap.wrench_sensor_si[2]);
    msg.set_mx_sensor_nm(ft_snap.wrench_sensor_si[3]);
    msg.set_my_sensor_nm(ft_snap.wrench_sensor_si[4]);
    msg.set_mz_sensor_nm(ft_snap.wrench_sensor_si[5]);
    if (msg.SerializeToString(&serialize_buf_)) {
      (void)send_multipart_pub(pub_sock_, "state/ft", serialize_buf_);
    }
  }

  sensor::UlStatePod ul_snap{};
  if (gateway_.poll_ul_state(ul_snap)) {
    rcs::v1::UlSensorState msg;
    fill_proto_header(ul_snap.header, "ul_sensor", msg.mutable_header());
    for (std::size_t i = 0; i < kUlChannels; ++i) {
      msg.add_distances_m(ul_snap.distances_m[i]);
    }
    if (msg.SerializeToString(&serialize_buf_)) {
      (void)send_multipart_pub(pub_sock_, "state/ul", serialize_buf_);
    }
  }

  SystemStatePod sys_snap{};
  if (gateway_.poll_sys_state(sys_snap)) {
    const bool bus_diag_changed =
        !sys_snap.sim_mode &&
        (sys_snap.fieldbus.link_up != last_logged_fieldbus_.link_up ||
         sys_snap.fieldbus.slaves_responding != last_logged_fieldbus_.slaves_responding ||
         sys_snap.fieldbus.al_states != last_logged_fieldbus_.al_states ||
         sys_snap.fieldbus.wc_state != last_logged_fieldbus_.wc_state);
    if (!logged_sys_state_ || sys_snap.ethercat_operational != last_logged_ethercat_op_ ||
        bus_diag_changed) {
      std::cout << "[INFO] Fieldbus operational="
                << (sys_snap.ethercat_operational ? "true" : "false")
                << " (sim=" << (sys_snap.sim_mode ? "true" : "false");
      if (!sys_snap.sim_mode) {
        std::cout << ", link=" << (sys_snap.fieldbus.link_up ? "up" : "down")
                  << ", slaves=" << sys_snap.fieldbus.slaves_responding
                  << ", wc_state=" << wc_state_name(sys_snap.fieldbus.wc_state)
                  << ", wc=" << sys_snap.fieldbus.working_counter << ", al_states=0x" << std::hex
                  << static_cast<unsigned>(sys_snap.fieldbus.al_states) << std::dec;
      }
      std::cout << ").\n";
      logged_sys_state_ = true;
      last_logged_ethercat_op_ = sys_snap.ethercat_operational;
      last_logged_fieldbus_ = sys_snap.fieldbus;
    }
    rcs::v1::SystemState msg;
    fill_proto_header(sys_snap.header, "system", msg.mutable_header());
    msg.set_sim_mode(sys_snap.sim_mode);
    msg.set_ethercat_operational(sys_snap.ethercat_operational);
    msg.set_active_session_id(gateway_.lease().active_session_id_at(monotonic_now_ns()));
    msg.set_error_code(to_proto_error_code(sys_snap.error_code));
    msg.set_rt_cycle_time_us(sys_snap.rt_cycle_time_us);
    msg.set_rt_max_jitter_us(sys_snap.rt_max_jitter_us);
    if (msg.SerializeToString(&serialize_buf_)) {
      (void)send_multipart_pub(pub_sock_, "state/sys", serialize_buf_);
    }
  }
}
#endif

}  // namespace rcs::comm
