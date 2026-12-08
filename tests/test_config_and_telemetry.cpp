#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <thread>

#include "app/config_loader.hpp"
#include "comm/comm_types.hpp"
#include "comm/gateway_core.hpp"
#include "comm/telemetry_udp.hpp"
#include "core/types.hpp"
#include "hal/sim_master.hpp"

namespace {

namespace fs = std::filesystem;

int g_failures = 0;

#define EXPECT_TRUE(cond)                                                              \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (" #cond ")\n";       \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

#define EXPECT_EQ(a, b)                                                                \
  do {                                                                                 \
    if ((a) != (b)) {                                                                  \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (" #a " != " #b ")\n";\
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

#define EXPECT_NEAR(a, b, tol)                                                         \
  do {                                                                                 \
    if (std::abs((a) - (b)) > (tol)) {                                                 \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " (|" << (a) << " - "   \
                << (b) << "| > " << (tol) << ")\n";                                    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

void write_text_file(const fs::path& path, const std::string& content) {
  std::ofstream ofs(path);
  ofs << content;
}

void test_load_repo_config_directory() {
  const std::string cfg_dir = std::string(RCS_SOURCE_DIR) + "/config";
  rcs::app::ConfigPaths paths{};
  paths.config_path = cfg_dir;

  rcs::app::AppConfig cfg{};
  std::string err;
  EXPECT_TRUE(rcs::app::load_app_config(paths, true, cfg, err));
  if (!err.empty()) {
    std::cerr << "[INFO] unexpected err: " << err << "\n";
  }

  EXPECT_EQ(cfg.arm_params.num_joints, 7U);
  EXPECT_NEAR(cfg.arm_params.cycle_time_s, 0.001, 1e-12);
  EXPECT_EQ(cfg.arm_params.enable_timeout_cycles, 2000U);
  EXPECT_NEAR(cfg.arm_params.max_following_error_pulses, 10000000.0, 1e-6);
  EXPECT_EQ(cfg.arm_params.joints[0].type, rcs::arm::JointType::Prismatic);
  EXPECT_NEAR(cfg.arm_params.joints[0].screw_lead_m, 0.01, 1e-12);
  EXPECT_EQ(cfg.arm_params.joints[0].direction, -1);
  EXPECT_EQ(cfg.arm_params.joints[1].type, rcs::arm::JointType::Revolute);

  EXPECT_EQ(cfg.watchdog_cfg.stream_timeout_ns, 20'000'000ULL);
  EXPECT_EQ(cfg.watchdog_cfg.override_timeout_ns, 50'000'000ULL);
  EXPECT_EQ(cfg.watchdog_cfg.heartbeat_timeout_ns, 500'000'000ULL);
  EXPECT_EQ(cfg.lease_ttl_ms, 2000U);
  EXPECT_EQ(cfg.endpoint_cfg.default_lease_ttl_ms, 2000U);

  EXPECT_EQ(cfg.endpoint_cfg.rpc_endpoint, "ipc:///tmp/rcs_rpc.sock");
  EXPECT_TRUE(cfg.has_tcp_profile);
  EXPECT_EQ(cfg.tcp_profile_endpoints.rpc_endpoint, "tcp://*:5555");
  EXPECT_EQ(cfg.endpoint_cfg.pub_sndhwm, 64);
  EXPECT_EQ(cfg.endpoint_cfg.stream_rcvhwm, 16);
  EXPECT_EQ(cfg.endpoint_cfg.rpc_rcvtimeo_ms, 100);
  EXPECT_EQ(cfg.endpoint_cfg.linger_ms, 0);
  EXPECT_TRUE(!cfg.endpoint_cfg.telemetry.enabled);
  EXPECT_EQ(cfg.endpoint_cfg.telemetry.port, 9870U);
  EXPECT_EQ(cfg.endpoint_cfg.telemetry.rate_hz, 100U);

  EXPECT_TRUE(cfg.has_ethercat_cfg);
  EXPECT_EQ(cfg.igh_cfg.master_index, 0U);
  EXPECT_EQ(cfg.igh_cfg.arm_slaves[0].alias, 101U);
  EXPECT_TRUE(cfg.igh_cfg.enable_gripper);
  EXPECT_TRUE(cfg.igh_cfg.enable_ft);
  EXPECT_TRUE(cfg.igh_cfg.enable_ul);
  EXPECT_EQ(cfg.igh_cfg.io_model, rcs::hal::IoSlaveModel::Ex1616dn);
}

void test_combined_file_and_invalid_configs() {
  const fs::path tmp_dir =
      fs::temp_directory_path() / ("rcs_cfg_test_" + std::to_string(static_cast<long>(getpid())));
  std::error_code ec;
  fs::remove_all(tmp_dir, ec);
  fs::create_directories(tmp_dir, ec);

  const fs::path combined = tmp_dir / "combined.yaml";
  write_text_file(combined, R"(
arm:
  num_joints: 2
  cycle_time_s: 0.001
  enable_timeout_ms: 1500
  max_following_error_pulses: 500000.0
  encoder_ppr: 10000.0
  joints:
    - name: "P1"
      type: "prismatic"
      gear_ratio: 5.0
      screw_lead_m: 0.01
      zero_offset_pulses: 0.0
      limit_min_si: 0.0
      limit_max_si: 1.5
      motor_max_rpm: 3000.0
      motor_max_acc_rpm_s: 6000.0
      motor_max_dec_rpm_s: 6000.0
      direction: 1
      max_output_effort_si: 1000.0
      electronic_gear_ratio: 1.0
    - name: "J1"
      type: "revolute"
      gear_ratio: 100.0
      screw_lead_m: 0.0
      zero_offset_pulses: 0.0
      limit_min_si: -1.0
      limit_max_si: 1.0
      motor_max_rpm: 3000.0
      motor_max_acc_rpm_s: 6000.0
      motor_max_dec_rpm_s: 6000.0
      direction: -1
      max_output_effort_si: 500.0
      electronic_gear_ratio: 1.0

watchdog:
  stream_timeout_ms: 25
  override_timeout_ms: 60
  heartbeat_timeout_ms: 400
  lease_ttl_ms: 3500

transport_profile: tcp
profiles:
  tcp:
    rpc_endpoint: "tcp://*:6555"
    pub_endpoint: "tcp://*:6556"
    stream_endpoint: "tcp://*:6557"
socket_options:
  pub_sndhwm: 32
  stream_rcvhwm: 8
  rpc_rcvtimeo_ms: 50
  linger_ms: 0
telemetry:
  enabled: true
  host: "127.0.0.1"
  port: 9871
  rate_hz: 200
)");

  rcs::app::ConfigPaths paths{};
  paths.config_path = combined.string();
  rcs::app::AppConfig cfg{};
  std::string err;
  EXPECT_TRUE(rcs::app::load_app_config(paths, false, cfg, err));
  EXPECT_EQ(cfg.arm_params.num_joints, 2U);
  EXPECT_EQ(cfg.arm_params.enable_timeout_cycles, 1500U);
  EXPECT_EQ(cfg.lease_ttl_ms, 3500U);
  EXPECT_EQ(cfg.endpoint_cfg.rpc_endpoint, "tcp://*:6555");
  EXPECT_TRUE(cfg.endpoint_cfg.telemetry.enabled);
  EXPECT_EQ(cfg.endpoint_cfg.telemetry.port, 9871U);
  EXPECT_EQ(cfg.endpoint_cfg.telemetry.rate_hz, 200U);

  // Reject non-existent config path
  rcs::app::ConfigPaths bad_paths{};
  bad_paths.config_path = (tmp_dir / "missing.yaml").string();
  EXPECT_TRUE(!rcs::app::load_app_config(bad_paths, false, cfg, err));
  EXPECT_TRUE(!err.empty());

  // Reject invalid arm configs: NaN, mismatched joints, bad direction, inverted limits
  const fs::path bad_arm = tmp_dir / "bad_arm.yaml";
  write_text_file(bad_arm, R"(
arm:
  num_joints: 1
  cycle_time_s: .nan
  enable_timeout_ms: 1000
  max_following_error_pulses: 1000.0
  encoder_ppr: 10000.0
  joints:
    - name: "P1"
      type: "prismatic"
      gear_ratio: 1.0
      screw_lead_m: 0.01
      zero_offset_pulses: 0.0
      limit_min_si: 0.0
      limit_max_si: 1.0
      motor_max_rpm: 100.0
      motor_max_acc_rpm_s: 100.0
      motor_max_dec_rpm_s: 100.0
      direction: 1
      max_output_effort_si: 10.0
      electronic_gear_ratio: 1.0
)");
  rcs::arm::ArmParameters arm_p{};
  EXPECT_TRUE(!rcs::app::load_arm_config_file(bad_arm.string(), arm_p, err));

  write_text_file(bad_arm, R"(
arm:
  num_joints: 2
  cycle_time_s: 0.001
  enable_timeout_ms: 1000
  max_following_error_pulses: 1000.0
  encoder_ppr: 10000.0
  joints:
    - name: "P1"
      type: "prismatic"
      gear_ratio: 1.0
      screw_lead_m: 0.01
      zero_offset_pulses: 0.0
      limit_min_si: 1.0
      limit_max_si: 0.0
      motor_max_rpm: 100.0
      motor_max_acc_rpm_s: 100.0
      motor_max_dec_rpm_s: 100.0
      direction: 0
      max_output_effort_si: 10.0
      electronic_gear_ratio: 1.0
)");
  EXPECT_TRUE(!rcs::app::load_arm_config_file(bad_arm.string(), arm_p, err));

  // Reject integer narrowing overflow in watchdog & endpoints & ethercat
  const fs::path bad_wd = tmp_dir / "bad_wd.yaml";
  write_text_file(bad_wd, R"(
watchdog:
  stream_timeout_ms: 20
  override_timeout_ms: 50
  heartbeat_timeout_ms: 500
  lease_ttl_ms: 5000000000
)");
  rcs::WatchdogConfig wd{};
  uint32_t ttl = 0;
  EXPECT_TRUE(!rcs::app::load_watchdog_config_file(bad_wd.string(), wd, ttl, err));

  const fs::path bad_ep = tmp_dir / "bad_ep.yaml";
  write_text_file(bad_ep, R"(
transport_profile: tcp
profiles:
  tcp:
    rpc_endpoint: "tcp://*:5555"
    pub_endpoint: "tcp://*:5556"
    stream_endpoint: "tcp://*:5557"
socket_options:
  pub_sndhwm: 64
  stream_rcvhwm: 16
  rpc_rcvtimeo_ms: 100
  linger_ms: 0
telemetry:
  enabled: true
  host: ""
  port: 70000
  rate_hz: 100
)");
  rcs::comm::EndpointConfig ep{};
  EXPECT_TRUE(!rcs::app::load_endpoints_config_file(bad_ep.string(), ep, nullptr, nullptr, err));

  const fs::path bad_ec = tmp_dir / "bad_ec.yaml";
  write_text_file(bad_ec, R"(
master:
  index: 0
  cycle_time_s: 0.001
  dc_sync_enable: true
  dc_sync0_shift_ns: 250000
  sm_watchdog_ms: 70000
slaves:
  arm_joints:
    - name: "P1"
      alias: 101
      position: 0
      vendor_id: 0x0000066F
      product_code: 0x60380007
  io:
    digital_io:
      model: "UNKNOWN_MODEL"
      alias: 203
      position: 0
      vendor_id: 0x00000D37
      product_code: 0x0C710004
)");
  rcs::hal::IghMasterConfig igh{};
  EXPECT_TRUE(!rcs::app::load_ethercat_config_file(bad_ec.string(), 1, igh, err));

  // Verify --telemetry-udp argument parser
  std::string host;
  uint16_t port = 0;
  EXPECT_TRUE(rcs::app::parse_telemetry_udp_arg("127.0.0.1:9870", host, port, err));
  EXPECT_EQ(host, "127.0.0.1");
  EXPECT_EQ(port, 9870U);
  EXPECT_TRUE(!rcs::app::parse_telemetry_udp_arg("127.0.0.1", host, port, err));
  EXPECT_TRUE(!rcs::app::parse_telemetry_udp_arg(":9870", host, port, err));
  EXPECT_TRUE(!rcs::app::parse_telemetry_udp_arg("127.0.0.1:0", host, port, err));
  EXPECT_TRUE(!rcs::app::parse_telemetry_udp_arg("127.0.0.1:70000", host, port, err));
  EXPECT_TRUE(!rcs::app::parse_telemetry_udp_arg("127.0.0.1:abc", host, port, err));

  fs::remove_all(tmp_dir, ec);
}

void test_lease_ttl_wiring_and_sim_master_resize() {
  auto bridge = std::make_unique<rcs::comm::RtCommBridge>();
  rcs::comm::GatewayCore gw(*bridge, 50, 3500);

  // Unit-level ControlLease::acquire with ttl=0 must still fail
  std::string raw_sid;
  EXPECT_TRUE(!gw.lease().acquire("raw", 1000ULL, 0ULL, false, raw_sid));

  // GatewayCore::handle_lease_request with ttl_ms=0 must substitute default_lease_ttl_ms (3500 ms)
  const uint64_t t0 = 1'000'000'000ULL;
  const auto ack = gw.handle_lease_request(1, "client_a", 0, false, t0);
  EXPECT_TRUE(ack.ok);
  EXPECT_TRUE(gw.lease().validate(ack.session_id, t0 + 3'500'000'000ULL));
  EXPECT_TRUE(!gw.lease().validate(ack.session_id, t0 + 3'500'000'001ULL));

  // SimMaster::set_num_drives updates online flags without allocation
  rcs::hal::SimMaster sim;
  EXPECT_TRUE(sim.init(7));
  EXPECT_EQ(sim.num_drives(), 7U);
  EXPECT_TRUE(sim.drive_input(6).online);
  EXPECT_TRUE(!sim.drive_input(7).online);

  sim.set_num_drives(5);
  EXPECT_EQ(sim.num_drives(), 5U);
  EXPECT_TRUE(sim.drive_input(4).online);
  EXPECT_TRUE(!sim.drive_input(5).online);

  sim.set_num_drives(8);
  EXPECT_EQ(sim.num_drives(), 8U);
  EXPECT_TRUE(sim.drive_input(7).online);
  EXPECT_EQ(sim.drive_input(7).status_word, 0x0040U);

  sim.set_num_drives(0);
  EXPECT_EQ(sim.num_drives(), 8U);
  sim.set_num_drives(rcs::kMaxJoints + 1);
  EXPECT_EQ(sim.num_drives(), 8U);
}

void test_telemetry_udp_publisher_and_seqlock_independence() {
  const int rx_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  EXPECT_TRUE(rx_fd >= 0);

  sockaddr_in rx_addr{};
  rx_addr.sin_family = AF_INET;
  rx_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  rx_addr.sin_port = htons(0);
  EXPECT_EQ(::bind(rx_fd, reinterpret_cast<const sockaddr*>(&rx_addr), sizeof(rx_addr)), 0);

  socklen_t rx_len = sizeof(rx_addr);
  EXPECT_EQ(::getsockname(rx_fd, reinterpret_cast<sockaddr*>(&rx_addr), &rx_len), 0);
  const uint16_t rx_port = ntohs(rx_addr.sin_port);
  EXPECT_TRUE(rx_port > 0);

  timeval tv{};
  tv.tv_sec = 0;
  tv.tv_usec = 200000;
  ::setsockopt(rx_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  auto bridge = std::make_unique<rcs::comm::RtCommBridge>();
  rcs::arm::ArmFeedbackPod arm_fb{};
  arm_fb.header.seq = 1;
  arm_fb.header.stamp_ns = 1'234'000'000ULL;
  arm_fb.header.valid = true;
  arm_fb.state = rcs::ArmState::Idle;
  arm_fb.enabled = true;
  arm_fb.num_joints = 7;
  arm_fb.actual_pos_si[0] = 0.25;
  arm_fb.actual_pos_si[1] = std::numeric_limits<double>::quiet_NaN();  // Must sanitize in JSON
  bridge->arm_state.write(arm_fb);

  rcs::gripper::GripperStatePod grip_fb{};
  grip_fb.header.seq = 1;
  grip_fb.header.stamp_ns = 1'234'000'000ULL;
  grip_fb.header.valid = true;
  grip_fb.state = rcs::gripper::GripperState::Idle;
  grip_fb.open_degree_up_pct = 50.0;
  grip_fb.open_degree_down_pct = 52.0;
  bridge->gripper_state.write(grip_fb);

  rcs::sensor::FtStatePod ft_fb{};
  ft_fb.header.seq = 1;
  ft_fb.header.stamp_ns = 1'234'000'000ULL;
  ft_fb.header.valid = true;
  ft_fb.wrench_sensor_si[2] = -12.5;
  bridge->ft_state.write(ft_fb);

  rcs::sensor::UlStatePod ul_fb{};
  ul_fb.header.seq = 1;
  ul_fb.header.stamp_ns = 1'234'000'000ULL;
  ul_fb.header.valid = true;
  ul_fb.distances_m[0] = 0.42;
  bridge->ul_state.write(ul_fb);

  rcs::SystemStatePod sys_fb{};
  sys_fb.header.seq = 1;
  sys_fb.header.stamp_ns = 1'234'000'000ULL;
  sys_fb.header.valid = true;
  sys_fb.rt_cycle_time_us = 12.5;
  sys_fb.rt_max_jitter_us = 3.2;
  bridge->sys_state.write(sys_fb);

  rcs::comm::TelemetryUdpPublisher pub;
  rcs::comm::TelemetryConfig tcfg{};
  tcfg.enabled = true;
  tcfg.host = "127.0.0.1";
  tcfg.port = rx_port;
  tcfg.rate_hz = 100;  // 10 ms min interval
  EXPECT_TRUE(pub.init(tcfg));
  EXPECT_TRUE(pub.is_enabled());

  EXPECT_TRUE(pub.poll_and_send(*bridge, 100'000'000ULL));

  // Rate-limit check: 5 ms later with newer seq must NOT send
  arm_fb.header.seq = 2;
  bridge->arm_state.write(arm_fb);
  EXPECT_TRUE(!pub.poll_and_send(*bridge, 105'000'000ULL));

  // 11 ms later: sends
  EXPECT_TRUE(pub.poll_and_send(*bridge, 111'000'000ULL));

  char buf[4096]{};
  const ssize_t n = ::recv(rx_fd, buf, sizeof(buf) - 1, 0);
  EXPECT_TRUE(n > 0);
  const std::string json(buf, static_cast<std::size_t>(n > 0 ? n : 0));
  EXPECT_TRUE(json.find("\"stamp_s\":1.234000000") != std::string::npos);
  EXPECT_TRUE(json.find("\"arm\":{\"state\":2,\"enabled\":true,\"busy\":false") !=
              std::string::npos);
  EXPECT_TRUE(json.find("\"pos_si\":[0.25,0,") != std::string::npos);
  EXPECT_TRUE(json.find("\"gripper\":{\"state\":2,\"open_up_pct\":50") != std::string::npos);
  EXPECT_TRUE(json.find("\"fz_n\":-12.5") != std::string::npos);
  EXPECT_TRUE(json.find("\"distances_m\":[0.42,") != std::string::npos);
  EXPECT_TRUE(json.find("\"rt_cycle_time_us\":12.5") != std::string::npos);
  EXPECT_TRUE(json.find("nan") == std::string::npos);

  // Verify GatewayCore still sees all 5 updates independently
  rcs::comm::GatewayCore gw(*bridge);
  rcs::arm::ArmFeedbackPod gw_arm{};
  rcs::gripper::GripperStatePod gw_grip{};
  rcs::sensor::FtStatePod gw_ft{};
  rcs::sensor::UlStatePod gw_ul{};
  rcs::SystemStatePod gw_sys{};
  EXPECT_TRUE(gw.poll_arm_state(gw_arm));
  EXPECT_TRUE(gw.poll_gripper_state(gw_grip));
  EXPECT_TRUE(gw.poll_ft_state(gw_ft));
  EXPECT_TRUE(gw.poll_ul_state(gw_ul));
  EXPECT_TRUE(gw.poll_sys_state(gw_sys));

  pub.shutdown();
  ::close(rx_fd);
}

void test_omitted_telemetry_and_missing_sections() {
  const fs::path tmp_dir =
      fs::temp_directory_path() /
      ("rcs_cfg_omitted_tel_" + std::to_string(static_cast<long>(getpid())));
  std::error_code ec;
  fs::remove_all(tmp_dir, ec);
  fs::create_directories(tmp_dir, ec);

  // 1. Standalone endpoints.yaml omitting optional telemetry: section
  const fs::path ep_no_tel = tmp_dir / "endpoints.yaml";
  write_text_file(ep_no_tel, R"(
transport_profile: ipc
profiles:
  ipc:
    rpc_endpoint: "ipc:///tmp/rcs_test_rpc.sock"
    pub_endpoint: "ipc:///tmp/rcs_test_pub.sock"
    stream_endpoint: "ipc:///tmp/rcs_test_stream.sock"
socket_options:
  pub_sndhwm: 64
  stream_rcvhwm: 16
  rpc_rcvtimeo_ms: 100
  linger_ms: 0
)");

  rcs::comm::EndpointConfig ep{};
  rcs::comm::EndpointConfig tcp_ep{};
  bool has_tcp = true;
  std::string err;
  EXPECT_TRUE(
      rcs::app::load_endpoints_config_file(ep_no_tel.string(), ep, &tcp_ep, &has_tcp, err));
  EXPECT_TRUE(err.empty());
  EXPECT_TRUE(!has_tcp);
  EXPECT_TRUE(!ep.telemetry.enabled);
  EXPECT_EQ(ep.telemetry.port, 9870U);
  EXPECT_EQ(ep.telemetry.rate_hz, 100U);

  // 2. Full config directory with omitted telemetry: in endpoints.yaml
  const fs::path src_cfg_dir = fs::path(RCS_SOURCE_DIR) / "config";
  fs::copy_file(src_cfg_dir / "arm.yaml", tmp_dir / "arm.yaml", fs::copy_options::overwrite_existing,
                ec);
  EXPECT_TRUE(!ec);
  fs::copy_file(src_cfg_dir / "watchdog.yaml", tmp_dir / "watchdog.yaml",
                fs::copy_options::overwrite_existing, ec);
  EXPECT_TRUE(!ec);

  rcs::app::ConfigPaths paths{};
  paths.config_path = tmp_dir.string();
  rcs::app::AppConfig cfg{};
  EXPECT_TRUE(rcs::app::load_app_config(paths, false, cfg, err));
  EXPECT_TRUE(err.empty());
  EXPECT_TRUE(!cfg.endpoint_cfg.telemetry.enabled);
  EXPECT_EQ(cfg.endpoint_cfg.rpc_endpoint, "ipc:///tmp/rcs_test_rpc.sock");

  // 3. Missing required map/sequence sections must return false cleanly without throwing
  const fs::path missing_sec_ep = tmp_dir / "missing_profiles.yaml";
  write_text_file(missing_sec_ep, R"(
transport_profile: ipc
socket_options:
  pub_sndhwm: 64
  stream_rcvhwm: 16
  rpc_rcvtimeo_ms: 100
  linger_ms: 0
)");
  EXPECT_TRUE(!rcs::app::load_endpoints_config_file(missing_sec_ep.string(), ep, nullptr, nullptr,
                                                    err));
  EXPECT_TRUE(!err.empty());

  const fs::path missing_joints_arm = tmp_dir / "missing_joints.yaml";
  write_text_file(missing_joints_arm, R"(
arm:
  num_joints: 1
  cycle_time_s: 0.001
  enable_timeout_ms: 1000
  max_following_error_pulses: 1000.0
  encoder_ppr: 10000.0
)");
  rcs::arm::ArmParameters arm_p{};
  EXPECT_TRUE(!rcs::app::load_arm_config_file(missing_joints_arm.string(), arm_p, err));
  EXPECT_TRUE(!err.empty());

  fs::remove_all(tmp_dir, ec);
}

void test_load_repo_2axis_configs() {
  const std::string cfg_dir = std::string(RCS_SOURCE_DIR) + "/config";
  rcs::app::ConfigPaths paths{};
  paths.config_path = cfg_dir;
  paths.arm_config = cfg_dir + "/arm_2axis.yaml";
  paths.ethercat_config = cfg_dir + "/ethercat_2axis.yaml";

  rcs::app::AppConfig cfg{};
  std::string err;
  EXPECT_TRUE(rcs::app::load_app_config(paths, true, cfg, err));
  if (!err.empty()) {
    std::cerr << "[INFO] unexpected 2-axis err: " << err << "\n";
  }

  EXPECT_EQ(cfg.arm_params.num_joints, 2U);
  EXPECT_EQ(cfg.arm_params.joints[0].type, rcs::arm::JointType::Prismatic);
  EXPECT_NEAR(cfg.arm_params.joints[0].zero_offset_pulses, 354372.0, 1e-6);
  EXPECT_NEAR(cfg.arm_params.joints[0].electronic_gear_ratio, 10.0, 1e-9);
  EXPECT_NEAR(cfg.arm_params.joints[0].encoder_ppr, 8388608.0, 1e-6);
  EXPECT_EQ(cfg.arm_params.joints[1].type, rcs::arm::JointType::Revolute);
  EXPECT_NEAR(cfg.arm_params.joints[1].zero_offset_pulses, -17952435.0, 1e-6);

  EXPECT_TRUE(cfg.has_ethercat_cfg);
  EXPECT_EQ(cfg.igh_cfg.arm_slaves[0].alias, 0U);
  EXPECT_EQ(cfg.igh_cfg.arm_slaves[0].position, 0U);
  EXPECT_EQ(cfg.igh_cfg.arm_slaves[1].alias, 0U);
  EXPECT_EQ(cfg.igh_cfg.arm_slaves[1].position, 1U);
  EXPECT_TRUE(!cfg.igh_cfg.enable_gripper);
  EXPECT_TRUE(!cfg.igh_cfg.enable_ft);
  EXPECT_TRUE(!cfg.igh_cfg.enable_ul);
  EXPECT_EQ(cfg.igh_cfg.io_model, rcs::hal::IoSlaveModel::None);

  // Reject cycle_time_s mismatch between arm YAML (1 ms) and EtherCAT YAML (2 ms)
  const fs::path tmp_ec =
      fs::temp_directory_path() / ("rcs_ec_mismatch_" + std::to_string(static_cast<long>(getpid())) + ".yaml");
  write_text_file(tmp_ec, R"(
master:
  index: 0
  cycle_time_s: 0.002
  dc_sync_enable: true
  dc_sync0_shift_ns: 250000
  sm_watchdog_ms: 100
slaves:
  arm_joints:
    - name: "P1"
      alias: 0
      position: 0
      vendor_id: 0x0000066F
      product_code: 0x60380007
    - name: "J1"
      alias: 0
      position: 1
      vendor_id: 0x0000066F
      product_code: 0x60380009
)");
  rcs::app::ConfigPaths bad_paths = paths;
  bad_paths.ethercat_config = tmp_ec.string();
  rcs::app::AppConfig bad_cfg{};
  EXPECT_TRUE(!rcs::app::load_app_config(bad_paths, true, bad_cfg, err));
  EXPECT_TRUE(err.find("Cycle time mismatch") != std::string::npos);
  std::error_code rm_ec;
  fs::remove(tmp_ec, rm_ec);
}

}  // namespace

int main() {
  test_load_repo_config_directory();
  test_load_repo_2axis_configs();
  test_combined_file_and_invalid_configs();
  test_lease_ttl_wiring_and_sim_master_resize();
  test_telemetry_udp_publisher_and_seqlock_independence();
  test_omitted_telemetry_and_missing_sections();

  if (g_failures > 0) {
    std::cerr << "test_config_and_telemetry FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_config_and_telemetry PASSED.\n";
  return 0;
}
