#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <string>

#include "communication/comm_types.hpp"
#include "communication/config/comm_config.hpp"
#include "communication/gateway_core.hpp"
#include "communication/telemetry_udp.hpp"
#include "core/config/watchdog_config.hpp"
#include "core/types.hpp"
#include "hardware/config/ethercat_config.hpp"
#include "hardware/sim_master.hpp"
#include "modules/arm/config/arm_config.hpp"
#include "modules/gripper/config/gripper_config.hpp"
#include "modules/runtime/site_config.hpp"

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

void test_load_site_configs() {
  std::string err;

  // 1. arm_laboratory: explicit hw_7axis mode override
  rcs::runtime::SiteRuntimeConfig lab7{};
  EXPECT_TRUE(rcs::runtime::load_site_config("arm_laboratory", lab7, err, "hw_7axis",
                                             RCS_SOURCE_DIR));
  if (!err.empty()) {
    std::cerr << "[INFO] unexpected lab hw_7axis err: " << err << "\n";
  }
  EXPECT_EQ(lab7.runtime.site_name, "arm_laboratory");
  EXPECT_EQ(lab7.runtime.active_mode, "hw_7axis");
  EXPECT_TRUE(!lab7.runtime.sim_mode);
  EXPECT_TRUE(lab7.runtime.use_tcp);
  EXPECT_EQ(lab7.runtime.rt_prio, 80);
  EXPECT_EQ(lab7.arm_params.num_joints, 7U);
  EXPECT_NEAR(lab7.arm_params.cycle_time_s, 0.001, 1e-12);
  EXPECT_EQ(lab7.arm_params.enable_timeout_cycles, 2000U);
  EXPECT_EQ(lab7.arm_params.joints[0].type, rcs::arm::JointType::Prismatic);
  EXPECT_NEAR(lab7.arm_params.joints[0].screw_lead_m, 0.01, 1e-12);
  EXPECT_EQ(lab7.arm_params.joints[0].direction, -1);
  EXPECT_NEAR(lab7.arm_params.joints[0].zero_offset_pulses, 354372.0, 1e-6);
  EXPECT_NEAR(lab7.arm_params.joints[6].zero_offset_pulses, -89153348.0, 1e-6);
  EXPECT_NEAR(lab7.arm_params.joints[1].limit_max_si, 0.34906585, 1e-6);
  EXPECT_EQ(lab7.gripper_cfg.up_pulse_closed, 5849745);
  EXPECT_EQ(lab7.gripper_cfg.up_pulse_open, 2064782);
  EXPECT_EQ(lab7.gripper_cfg.torque_open_permil, -1000);
  EXPECT_EQ(lab7.gripper_cfg.torque_close_permil, 1000);
  EXPECT_EQ(lab7.watchdog_cfg.stream_timeout_ns, 20'000'000ULL);
  EXPECT_EQ(lab7.lease_ttl_ms, 2000U);
  EXPECT_EQ(lab7.endpoint_cfg.rpc_endpoint, "tcp://*:5555");
  EXPECT_TRUE(lab7.has_ethercat_cfg);
  EXPECT_EQ(lab7.igh_cfg.arm_slaves[0].alias, 101U);
  EXPECT_TRUE(lab7.igh_cfg.enable_gripper);
  EXPECT_EQ(lab7.igh_cfg.io_model, rcs::hal::IoSlaveModel::Ex1616dn);

  // 2. arm_laboratory: default active_mode (hw_2axis) & sim_2axis override
  rcs::runtime::SiteRuntimeConfig lab_default{};
  EXPECT_TRUE(rcs::runtime::load_site_config("arm_laboratory", lab_default, err, "",
                                             RCS_SOURCE_DIR));
  EXPECT_EQ(lab_default.runtime.active_mode, "hw_2axis");
  EXPECT_EQ(lab_default.arm_params.num_joints, 2U);
  EXPECT_NEAR(lab_default.arm_params.joints[0].zero_offset_pulses, 354372.0, 1e-6);
  EXPECT_NEAR(lab_default.arm_params.joints[1].zero_offset_pulses, -17952435.0, 1e-6);
  EXPECT_TRUE(!lab_default.igh_cfg.enable_gripper);
  EXPECT_EQ(lab_default.igh_cfg.io_model, rcs::hal::IoSlaveModel::None);

  rcs::runtime::SiteRuntimeConfig lab_sim{};
  EXPECT_TRUE(rcs::runtime::load_site_config("arm_laboratory", lab_sim, err, "sim_2axis",
                                             RCS_SOURCE_DIR));
  EXPECT_EQ(lab_sim.runtime.active_mode, "sim_2axis");
  EXPECT_TRUE(lab_sim.runtime.sim_mode);
  EXPECT_TRUE(!lab_sim.runtime.enable_server);
  EXPECT_EQ(lab_sim.arm_params.num_joints, 2U);

  // 3. arm_chengjian: default active_mode (hw_7axis) & sim_7axis override
  rcs::runtime::SiteRuntimeConfig cj_default{};
  EXPECT_TRUE(rcs::runtime::load_site_config("arm_chengjian", cj_default, err, "", RCS_SOURCE_DIR));
  EXPECT_EQ(cj_default.runtime.site_name, "arm_chengjian");
  EXPECT_EQ(cj_default.runtime.active_mode, "hw_7axis");
  EXPECT_EQ(cj_default.arm_params.num_joints, 7U);
  EXPECT_NEAR(cj_default.arm_params.joints[0].gear_ratio, 100.0, 1e-9);
  EXPECT_NEAR(cj_default.arm_params.joints[0].electronic_gear_ratio, 8.0, 1e-9);
  EXPECT_EQ(cj_default.arm_params.joints[0].direction, 1);
  EXPECT_EQ(cj_default.gripper_cfg.up_pulse_closed, -464457);
  EXPECT_EQ(cj_default.gripper_cfg.down_pulse_open, 2306334);

  rcs::runtime::SiteRuntimeConfig cj_sim{};
  EXPECT_TRUE(rcs::runtime::load_site_config("arm_chengjian", cj_sim, err, "sim_7axis",
                                             RCS_SOURCE_DIR));
  EXPECT_TRUE(cj_sim.runtime.sim_mode);
  EXPECT_EQ(cj_sim.arm_params.num_joints, 7U);
}

void test_modular_config_validation() {
  const fs::path tmp_dir =
      fs::temp_directory_path() / ("rcs_cfg_test_" + std::to_string(static_cast<long>(getpid())));
  std::error_code ec;
  fs::remove_all(tmp_dir, ec);
  fs::create_directories(tmp_dir, ec);

  std::string err;
  rcs::runtime::SiteRuntimeConfig missing{};
  EXPECT_TRUE(!rcs::runtime::load_site_config("arm_nonexistent", missing, err, "", RCS_SOURCE_DIR));
  EXPECT_TRUE(!err.empty());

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
  EXPECT_TRUE(!rcs::arm::load_arm_config(bad_arm.string(), arm_p, err));

  const fs::path bad_grip = tmp_dir / "bad_gripper.yaml";
  write_text_file(bad_grip, R"(
gripper:
  up_pulse_closed: -1000
  up_pulse_open: 0
  down_pulse_closed: -1000
  down_pulse_open: 0
  percent_min: 5
  percent_max: 90
  torque_open_permil: 1000
  torque_close_permil: 1000
)");
  rcs::gripper::GripperHwConfigPod grip_cfg{};
  EXPECT_TRUE(!rcs::gripper::load_gripper_config(bad_grip.string(), grip_cfg, err));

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
  EXPECT_TRUE(!rcs::config::load_watchdog_config(bad_wd.string(), wd, ttl, err));

  const fs::path bad_ec = tmp_dir / "bad_ec.yaml";
  write_text_file(bad_ec, R"(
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
      product_code: 0x60380007
)");
  const fs::path mismatch_rt = tmp_dir / "run_options.yaml";
  write_text_file(mismatch_rt,
                  "site:\n  name: bad_site\n  active_mode: bad\nmodes:\n  bad:\n"
                  "    sim_mode: false\n    configs:\n"
                  "      arm: \"" +
                      std::string(RCS_SOURCE_DIR) +
                      "/arm_laboratory/config/arm_2axis.yaml\"\n"
                      "      ethercat: \"" +
                      bad_ec.string() +
                      "\"\n"
                      "      endpoints: \"" +
                      std::string(RCS_SOURCE_DIR) +
                      "/arm_laboratory/config/endpoints.yaml\"\n"
                      "      watchdog: \"" +
                      std::string(RCS_SOURCE_DIR) +
                      "/arm_laboratory/config/watchdog.yaml\"\n");
  rcs::runtime::SiteRuntimeConfig bad_cfg{};
  EXPECT_TRUE(!rcs::runtime::load_site_runtime_file(mismatch_rt.string(), bad_cfg, err));
  EXPECT_TRUE(err.find("Cycle time mismatch") != std::string::npos);

  std::string host;
  uint16_t port = 0;
  EXPECT_TRUE(rcs::comm::parse_telemetry_udp_spec("127.0.0.1:9870", host, port, err));
  EXPECT_EQ(host, "127.0.0.1");
  EXPECT_EQ(port, 9870U);
  EXPECT_TRUE(!rcs::comm::parse_telemetry_udp_spec("127.0.0.1:70000", host, port, err));

  fs::remove_all(tmp_dir, ec);
}

void test_lease_ttl_wiring_and_sim_master_resize() {
  auto bridge = std::make_unique<rcs::comm::RtCommBridge>();
  rcs::comm::GatewayCore gw(*bridge, 50, 3500);

  std::string raw_sid;
  EXPECT_TRUE(!gw.lease().acquire("raw", 1000ULL, 0ULL, false, raw_sid));

  const uint64_t t0 = 1'000'000'000ULL;
  const auto ack = gw.handle_lease_request(1, "client_a", 0, false, t0);
  EXPECT_TRUE(ack.ok);
  EXPECT_TRUE(gw.lease().validate(ack.session_id, t0 + 3'500'000'000ULL));
  EXPECT_TRUE(!gw.lease().validate(ack.session_id, t0 + 3'500'000'001ULL));

  rcs::hal::SimMaster sim;
  EXPECT_TRUE(sim.init(7));
  EXPECT_EQ(sim.num_drives(), 7U);
  sim.set_num_drives(5);
  EXPECT_EQ(sim.num_drives(), 5U);
  sim.set_num_drives(8);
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
  arm_fb.actual_pos_si[1] = std::numeric_limits<double>::quiet_NaN();
  bridge->arm_state.write(arm_fb);

  rcs::comm::TelemetryUdpPublisher pub;
  rcs::comm::TelemetryConfig tcfg{};
  tcfg.enabled = true;
  tcfg.host = "127.0.0.1";
  tcfg.port = rx_port;
  tcfg.rate_hz = 100;
  EXPECT_TRUE(pub.init(tcfg));
  EXPECT_TRUE(pub.poll_and_send(*bridge, 100'000'000ULL));

  char buf[4096]{};
  const ssize_t n = ::recv(rx_fd, buf, sizeof(buf) - 1, 0);
  EXPECT_TRUE(n > 0);
  const std::string json(buf, static_cast<std::size_t>(n > 0 ? n : 0));
  EXPECT_TRUE(json.find("\"pos_si\":[0.25,0,") != std::string::npos);
  EXPECT_TRUE(json.find("nan") == std::string::npos);

  pub.shutdown();
  ::close(rx_fd);
}

}  // namespace

int main() {
  test_load_site_configs();
  test_modular_config_validation();
  test_lease_ttl_wiring_and_sim_master_resize();
  test_telemetry_udp_publisher_and_seqlock_independence();

  if (g_failures > 0) {
    std::cerr << "test_config_and_telemetry FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_config_and_telemetry PASSED.\n";
  return 0;
}
