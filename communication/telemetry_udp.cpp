#include "communication/telemetry_udp.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <iostream>

namespace rcs::comm {

namespace {

double finite_or_zero(double v) noexcept { return std::isfinite(v) ? v : 0.0; }

bool append_fmt(std::string& dst, const char* fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  const int n = std::vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n < 0 || static_cast<std::size_t>(n) >= sizeof(buf)) {
    return false;
  }
  dst.append(buf, static_cast<std::size_t>(n));
  return true;
}

}  // namespace

bool TelemetryUdpPublisher::init(const TelemetryConfig& config) {
  shutdown();
  config_ = config;
  last_send_ns_ = 0;
  last_arm_seq_ = 0;
  last_gripper_seq_ = 0;
  last_ft_seq_ = 0;
  last_ul_seq_ = 0;
  last_sys_seq_ = 0;
  cached_ = TelemetrySnapshot{};

  if (!config_.enabled) {
    enabled_ = false;
    return true;
  }
  if (config_.host.empty() || config_.port == 0 || config_.rate_hz == 0 ||
      config_.rate_hz > 1000U) {
    std::cerr << "[ERROR] Invalid TelemetryConfig (host/port/rate_hz).\n";
    return false;
  }

  min_interval_ns_ = 1'000'000'000ULL / static_cast<uint64_t>(config_.rate_hz);

  std::memset(&dest_addr_, 0, sizeof(dest_addr_));
  dest_addr_.sin_family = AF_INET;
  dest_addr_.sin_port = htons(config_.port);

  if (::inet_pton(AF_INET, config_.host.c_str(), &dest_addr_.sin_addr) != 1) {
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    const int gai_rc = ::getaddrinfo(config_.host.c_str(), nullptr, &hints, &res);
    if (gai_rc != 0 || res == nullptr) {
      std::cerr << "[ERROR] TelemetryUdpPublisher failed to resolve host '" << config_.host
                << "': " << ::gai_strerror(gai_rc) << "\n";
      if (res != nullptr) {
        ::freeaddrinfo(res);
      }
      return false;
    }
    const auto* sin = reinterpret_cast<const sockaddr_in*>(res->ai_addr);
    dest_addr_.sin_addr = sin->sin_addr;
    ::freeaddrinfo(res);
  }

  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    std::cerr << "[ERROR] TelemetryUdpPublisher failed to open UDP socket: "
              << std::strerror(errno) << "\n";
    return false;
  }

  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags >= 0) {
    (void)::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  }

  sock_fd_ = fd;
  enabled_ = true;
  json_buf_.reserve(2048);
  return true;
}

void TelemetryUdpPublisher::shutdown() noexcept {
  if (sock_fd_ >= 0) {
    ::close(sock_fd_);
    sock_fd_ = -1;
  }
  enabled_ = false;
}

bool TelemetryUdpPublisher::poll_and_send(const RtCommBridge& bridge, uint64_t now_ns) {
  if (!is_enabled()) {
    return false;
  }
  if (last_send_ns_ != 0 && now_ns >= last_send_ns_ &&
      (now_ns - last_send_ns_) < min_interval_ns_) {
    return false;
  }

  bool any_updated = false;
  any_updated |= try_read_newer(bridge.arm_state, last_arm_seq_, cached_.arm);
  any_updated |= try_read_newer(bridge.gripper_state, last_gripper_seq_, cached_.gripper);
  any_updated |= try_read_newer(bridge.ft_state, last_ft_seq_, cached_.ft);
  any_updated |= try_read_newer(bridge.ul_state, last_ul_seq_, cached_.ul);
  any_updated |= try_read_newer(bridge.sys_state, last_sys_seq_, cached_.sys);

  if (!any_updated) {
    return false;
  }

  cached_.now_ns = now_ns;
  if (!format_json(cached_, json_buf_)) {
    return false;
  }

  const ssize_t sent = ::sendto(sock_fd_, json_buf_.data(), json_buf_.size(), MSG_DONTWAIT,
                                reinterpret_cast<const sockaddr*>(&dest_addr_),
                                sizeof(dest_addr_));
  if (sent < 0) {
    return false;
  }
  last_send_ns_ = now_ns;
  return true;
}

bool TelemetryUdpPublisher::format_json(const TelemetrySnapshot& snap, std::string& out) {
  out.clear();

  uint64_t stamp_ns = snap.now_ns;
  if (snap.sys.header.valid) {
    stamp_ns = snap.sys.header.stamp_ns;
  } else if (snap.arm.header.valid) {
    stamp_ns = snap.arm.header.stamp_ns;
  }
  const double stamp_s = static_cast<double>(stamp_ns) * 1e-9;

  const std::size_t num_joints =
      std::clamp<std::size_t>(static_cast<std::size_t>(snap.arm.num_joints), 1U, kMaxJoints);

  bool ok = true;
  ok &= append_fmt(out,
                   "{\"stamp_s\":%.9f,"
                   "\"arm\":{\"state\":%u,\"enabled\":%s,\"busy\":%s,\"pos_si\":[",
                   finite_or_zero(stamp_s), static_cast<unsigned>(snap.arm.state),
                   snap.arm.enabled ? "true" : "false", snap.arm.busy ? "true" : "false");

  for (std::size_t i = 0; i < num_joints; ++i) {
    ok &= append_fmt(out, i == 0 ? "%.9g" : ",%.9g", finite_or_zero(snap.arm.actual_pos_si[i]));
  }
  ok &= append_fmt(out, "],\"vel_si_s\":[");
  for (std::size_t i = 0; i < num_joints; ++i) {
    ok &= append_fmt(out, i == 0 ? "%.9g" : ",%.9g",
                     finite_or_zero(snap.arm.actual_vel_si_s[i]));
  }
  ok &= append_fmt(out, "],\"effort_si\":[");
  for (std::size_t i = 0; i < num_joints; ++i) {
    ok &= append_fmt(out, i == 0 ? "%.9g" : ",%.9g",
                     finite_or_zero(snap.arm.actual_effort_si[i]));
  }
  ok &= append_fmt(out, "],\"ring_buffer_count\":%u},", snap.arm.ring_buffer_count);

  ok &= append_fmt(
      out,
      "\"gripper\":{\"state\":%u,\"open_up_pct\":%.6g,\"open_down_pct\":%.6g,"
      "\"torque_up_permil\":%.6g,\"torque_down_permil\":%.6g},",
      static_cast<unsigned>(snap.gripper.state),
      finite_or_zero(snap.gripper.open_degree_up_pct),
      finite_or_zero(snap.gripper.open_degree_down_pct),
      finite_or_zero(snap.gripper.actual_torque_up_permil),
      finite_or_zero(snap.gripper.actual_torque_down_permil));

  ok &= append_fmt(
      out,
      "\"ft\":{\"fx_n\":%.6g,\"fy_n\":%.6g,\"fz_n\":%.6g,"
      "\"mx_nm\":%.6g,\"my_nm\":%.6g,\"mz_nm\":%.6g},",
      finite_or_zero(snap.ft.wrench_sensor_si[0]),
      finite_or_zero(snap.ft.wrench_sensor_si[1]),
      finite_or_zero(snap.ft.wrench_sensor_si[2]),
      finite_or_zero(snap.ft.wrench_sensor_si[3]),
      finite_or_zero(snap.ft.wrench_sensor_si[4]),
      finite_or_zero(snap.ft.wrench_sensor_si[5]));

  ok &= append_fmt(out, "\"ul\":{\"distances_m\":[");
  for (std::size_t i = 0; i < kUlChannels; ++i) {
    ok &= append_fmt(out, i == 0 ? "%.6g" : ",%.6g",
                     finite_or_zero(snap.ul.distances_m[i]));
  }
  ok &= append_fmt(
      out,
      "]},\"sys\":{\"rt_cycle_time_us\":%.6g,\"rt_max_jitter_us\":%.6g,\"error_code\":%u}}",
      finite_or_zero(snap.sys.rt_cycle_time_us),
      finite_or_zero(snap.sys.rt_max_jitter_us),
      static_cast<unsigned>(snap.sys.error_code));

  return ok;
}

}  // namespace rcs::comm
