#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "core/types.hpp"
#include "modules/arm/joint_config.hpp"

#if defined(RCS_ENABLE_RUCKIG)
#include <ruckig/ruckig.hpp>
#endif

namespace rcs::arm {

// ---------------------------------------------------------------------------
// Single-axis Trapezoidal velocity profile (SI units: m or rad).
// ---------------------------------------------------------------------------
class TrapezoidalProfile {
 public:
  // [RT]
  void plan(double start_pos_si,
            double end_pos_si,
            double max_vel_si_s,
            double max_acc_si_s2,
            double max_dec_si_s2,
            double start_vel_si_s = 0.0) noexcept {
    start_pos_ = start_pos_si;
    end_pos_ = end_pos_si;
    distance_ = end_pos_si - start_pos_si;
    max_vel_ = max_vel_si_s;
    max_acc_ = max_acc_si_s2;
    max_dec_ = max_dec_si_s2;
    start_vel_ = start_vel_si_s;

    const double dist_abs = std::abs(distance_);
    dir_ = (dist_abs >= 1e-9) ? ((distance_ >= 0.0) ? 1.0 : -1.0)
                              : ((start_vel_ >= 0.0) ? 1.0 : -1.0);
    const double v0 = start_vel_ * dir_;
    has_overshoot_brake_ = false;
    brake_time_ = 0.0;
    brake_dist_ = 0.0;
    phase1_acc_ = max_acc_;

    if (!std::isfinite(start_pos_) || !std::isfinite(end_pos_) || !std::isfinite(max_vel_) ||
        !std::isfinite(max_acc_) || !std::isfinite(max_dec_) || !std::isfinite(start_vel_) ||
        max_acc_ <= 1e-12 || max_dec_ <= 1e-12 || max_vel_ <= 1e-12) {
      total_time_ = acc_time_ = const_time_ = dec_time_ = 0.0;
      vp_ = 0.0;
      return;
    }

    if (dist_abs < 1e-9 && std::abs(v0) < 1e-9) {
      total_time_ = acc_time_ = const_time_ = dec_time_ = 0.0;
      vp_ = 0.0;
      return;
    }

    const double vm = max_vel_;

    // Case 1: Positive initial velocity along dir_ exceeds braking distance -> brake to stop,
    // then return smoothly in -dir_ with a zero-start-velocity trapezoidal profile.
    const double stop_dist = (v0 > 0.0) ? ((v0 * v0) / (2.0 * max_dec_)) : 0.0;
    if (v0 > 0.0 && stop_dist > dist_abs + 1e-12) {
      has_overshoot_brake_ = true;
      brake_time_ = v0 / max_dec_;
      brake_dist_ = stop_dist;
      const double return_dist = stop_dist - dist_abs;

      double t1 = vm / max_acc_;
      double t3 = vm / max_dec_;
      const double s_needed = 0.5 * vm * (t1 + t3);
      double vp = vm;
      double t2 = 0.0;
      if (s_needed <= return_dist) {
        t2 = (return_dist - s_needed) / vm;
      } else {
        const double den = (1.0 / (2.0 * max_acc_)) + (1.0 / (2.0 * max_dec_));
        vp = (den > 1e-12) ? std::sqrt(return_dist / den) : 0.0;
        t1 = vp / max_acc_;
        t3 = vp / max_dec_;
      }
      vp_ = vp;
      phase1_acc_ = max_acc_;
      acc_time_ = t1;
      const_time_ = t2;
      dec_time_ = t3;
      total_time_ = brake_time_ + t1 + t2 + t3;
      return;
    }

    // Case 2: Moving faster than vm along dir_, but able to slow to vm, cruise, and stop.
    if (v0 > vm) {
      const double t1 = (v0 - vm) / max_dec_;
      const double s1 = 0.5 * (v0 + vm) * t1;
      const double t3 = vm / max_dec_;
      const double s3 = 0.5 * vm * t3;
      const double t2 = std::max(0.0, (dist_abs - (s1 + s3)) / vm);
      vp_ = vm;
      phase1_acc_ = -max_dec_;
      acc_time_ = t1;
      const_time_ = t2;
      dec_time_ = t3;
      total_time_ = t1 + t2 + t3;
      return;
    }

    // Case 3: v0 <= vm and stop_dist <= dist_abs; accelerating at +max_acc_ to vp >= v0 is exact.
    double t1 = (vm - v0) / max_acc_;
    const double s1 = (vm + v0) * t1 * 0.5;
    double t3 = vm / max_dec_;
    const double s3 = vm * t3 * 0.5;
    const double s_needed = s1 + s3;

    double vp = vm;
    double t2 = 0.0;
    if (s_needed <= dist_abs) {
      t2 = (dist_abs - s_needed) / vm;
    } else {
      const double num = dist_abs + (v0 * v0) / (2.0 * max_acc_);
      const double den = (1.0 / (2.0 * max_acc_)) + (1.0 / (2.0 * max_dec_));
      vp = (num > 0.0 && den > 1e-12) ? std::sqrt(num / den) : 0.0;
      t1 = std::max(0.0, (vp - v0) / max_acc_);
      t2 = 0.0;
      t3 = vp / max_dec_;
    }

    vp_ = vp;
    phase1_acc_ = max_acc_;
    acc_time_ = t1;
    const_time_ = t2;
    dec_time_ = t3;
    total_time_ = t1 + t2 + t3;
  }

  // [RT]
  void evaluate(double t_s, double& out_pos_si, double& out_vel_si_s) const noexcept {
    if (t_s <= 0.0 || total_time_ <= 1e-12) {
      out_pos_si = (total_time_ <= 1e-12) ? end_pos_ : start_pos_;
      out_vel_si_s = (total_time_ <= 1e-12) ? 0.0 : start_vel_;
      return;
    }
    if (t_s >= total_time_) {
      out_pos_si = end_pos_;
      out_vel_si_s = 0.0;
      return;
    }

    const double v0 = start_vel_ * dir_;
    if (has_overshoot_brake_) {
      if (t_s <= brake_time_) {
        const double s = v0 * t_s - 0.5 * max_dec_ * t_s * t_s;
        const double v = v0 - max_dec_ * t_s;
        out_pos_si = start_pos_ + s * dir_;
        out_vel_si_s = v * dir_;
        return;
      }
      const double u = t_s - brake_time_;
      double s_ret = 0.0;
      double v_ret = 0.0;
      if (u <= acc_time_) {
        s_ret = 0.5 * max_acc_ * u * u;
        v_ret = max_acc_ * u;
      } else if (u <= acc_time_ + const_time_) {
        const double s1 = 0.5 * vp_ * acc_time_;
        s_ret = s1 + vp_ * (u - acc_time_);
        v_ret = vp_;
      } else {
        const double s1 = 0.5 * vp_ * acc_time_;
        const double s2 = vp_ * const_time_;
        const double t_dec = std::min(u - (acc_time_ + const_time_), dec_time_);
        s_ret = s1 + s2 + (vp_ * t_dec - 0.5 * max_dec_ * t_dec * t_dec);
        v_ret = vp_ - max_dec_ * t_dec;
      }
      out_pos_si = start_pos_ + (brake_dist_ - s_ret) * dir_;
      out_vel_si_s = -v_ret * dir_;
      return;
    }

    double s = 0.0;
    double v = 0.0;
    if (t_s <= acc_time_) {
      s = v0 * t_s + 0.5 * phase1_acc_ * t_s * t_s;
      v = v0 + phase1_acc_ * t_s;
    } else if (t_s <= acc_time_ + const_time_) {
      const double s1 = (vp_ + v0) * 0.5 * acc_time_;
      s = s1 + vp_ * (t_s - acc_time_);
      v = vp_;
    } else {
      const double s1 = (vp_ + v0) * 0.5 * acc_time_;
      const double s2 = vp_ * const_time_;
      const double t_dec = std::min(t_s - (acc_time_ + const_time_), dec_time_);
      s = s1 + s2 + (vp_ * t_dec - 0.5 * max_dec_ * t_dec * t_dec);
      v = vp_ - max_dec_ * t_dec;
    }

    out_pos_si = start_pos_ + s * dir_;
    out_vel_si_s = v * dir_;
  }

  // [RT] Stretch total time to synchronize multi-axis arrival (requires zero start velocity).
  void rescale_time(double new_total_time_s) noexcept {
    if (total_time_ < 1e-6 || new_total_time_s <= total_time_ || std::abs(start_vel_) > 1e-6 ||
        has_overshoot_brake_) {
      return;
    }
    const double scale = new_total_time_s / total_time_;
    total_time_ = new_total_time_s;
    acc_time_ *= scale;
    const_time_ *= scale;
    dec_time_ *= scale;
    vp_ /= scale;
    max_acc_ /= (scale * scale);
    max_dec_ /= (scale * scale);
    phase1_acc_ /= (scale * scale);
  }

  // [RT]
  double total_time_s() const noexcept { return total_time_; }

 private:
  double start_pos_ = 0.0;
  double end_pos_ = 0.0;
  double distance_ = 0.0;
  double max_vel_ = 0.0;
  double max_acc_ = 0.0;
  double max_dec_ = 0.0;
  double start_vel_ = 0.0;
  double acc_time_ = 0.0;
  double const_time_ = 0.0;
  double dec_time_ = 0.0;
  double total_time_ = 0.0;
  double dir_ = 1.0;
  double vp_ = 0.0;
  double phase1_acc_ = 0.0;
  double brake_time_ = 0.0;
  double brake_dist_ = 0.0;
  bool has_overshoot_brake_ = false;
};

// ---------------------------------------------------------------------------
// Single-axis C2-continuous 7-segment jerk-limited S-Curve profile (SI units).
// Uses exact time-reversal symmetry for deceleration and supports exact time rescaling.
// Falls back cleanly to TrapezoidalProfile if start_vel != 0.
// ---------------------------------------------------------------------------
class SCurveProfile {
 public:
  // [RT]
  void plan(double start_pos_si,
            double end_pos_si,
            double max_vel_si_s,
            double max_acc_si_s2,
            double max_dec_si_s2,
            double max_jerk_si_s3,
            double start_vel_si_s = 0.0) noexcept {
    start_pos_ = start_pos_si;
    end_pos_ = end_pos_si;
    distance_ = end_pos_si - start_pos_si;
    dir_ = (distance_ >= 0.0) ? 1.0 : -1.0;
    abs_dist_ = std::abs(distance_);
    use_trapezoid_fallback_ = false;

    if (!std::isfinite(start_pos_) || !std::isfinite(end_pos_) || !std::isfinite(max_vel_si_s) ||
        !std::isfinite(max_acc_si_s2) || !std::isfinite(max_dec_si_s2) ||
        !std::isfinite(max_jerk_si_s3) || !std::isfinite(start_vel_si_s) ||
        max_vel_si_s <= 1e-12 || max_acc_si_s2 <= 1e-12 || max_dec_si_s2 <= 1e-12 ||
        max_jerk_si_s3 <= 1e-12) {
      total_time_ = tj_ = ta_ = tv_ = jerk_ = acc_peak_ = vel_peak_ = 0.0;
      return;
    }

    if (std::abs(start_vel_si_s) > 1e-6) {
      use_trapezoid_fallback_ = true;
      fallback_trap_.plan(start_pos_si, end_pos_si, max_vel_si_s, max_acc_si_s2, max_dec_si_s2,
                          start_vel_si_s);
      total_time_ = fallback_trap_.total_time_s();
      return;
    }

    if (abs_dist_ < 1e-9) {
      total_time_ = tj_ = ta_ = tv_ = jerk_ = acc_peak_ = vel_peak_ = 0.0;
      return;
    }

    const double vm = max_vel_si_s;
    const double am = std::min(max_acc_si_s2, max_dec_si_s2);
    const double jm = max_jerk_si_s3;

    // 1. Check if cruise velocity vm is reachable.
    double tj = 0.0;
    double ta = 0.0;
    double tv = 0.0;
    double a_eff = am;
    double v_peak = vm;

    if (vm >= (am * am) / jm) {
      tj = am / jm;
      ta = tj + vm / am;
    } else {
      tj = std::sqrt(vm / jm);
      ta = 2.0 * tj;
      a_eff = jm * tj;
    }

    const double s_acc_dec = vm * ta;
    if (s_acc_dec <= abs_dist_) {
      tv = (abs_dist_ - s_acc_dec) / vm;
    } else {
      // Triangular in velocity (no cruise phase: tv = 0).
      tv = 0.0;
      const double dist_max_no_const_acc = (2.0 * am * am * am) / (jm * jm);
      if (abs_dist_ <= dist_max_no_const_acc) {
        // Pure 4-segment jerk profile (never reaches am or vm).
        tj = std::cbrt(abs_dist_ / (2.0 * jm));
        ta = 2.0 * tj;
        a_eff = jm * tj;
        v_peak = jm * tj * tj;
      } else {
        // Reaches am but not vm: L = am * ta * (ta - tj)
        tj = am / jm;
        ta = 0.5 * (tj + std::sqrt(tj * tj + (4.0 * abs_dist_) / am));
        a_eff = am;
        v_peak = am * (ta - tj);
      }
    }

    tj_ = tj;
    ta_ = ta;
    tv_ = tv;
    jerk_ = jm;
    acc_peak_ = a_eff;
    vel_peak_ = v_peak;
    total_time_ = 2.0 * ta_ + tv_;
  }

  // [RT]
  void evaluate(double t_s, double& out_pos_si, double& out_vel_si_s) const noexcept {
    if (use_trapezoid_fallback_) {
      fallback_trap_.evaluate(t_s, out_pos_si, out_vel_si_s);
      return;
    }
    if (total_time_ <= 1e-12) {
      out_pos_si = end_pos_;
      out_vel_si_s = 0.0;
      return;
    }
    if (t_s <= 0.0) {
      out_pos_si = start_pos_;
      out_vel_si_s = 0.0;
      return;
    }
    if (t_s >= total_time_) {
      out_pos_si = end_pos_;
      out_vel_si_s = 0.0;
      return;
    }

    double s = 0.0;
    double v = 0.0;
    if (t_s <= ta_) {
      eval_accel_phase(t_s, s, v);
    } else if (t_s <= ta_ + tv_) {
      const double s_acc = 0.5 * vel_peak_ * ta_;
      s = s_acc + vel_peak_ * (t_s - ta_);
      v = vel_peak_;
    } else {
      // Exact time-reversal symmetry guarantees C2 continuity and zero endpoint error.
      const double tau = total_time_ - t_s;
      double s_rev = 0.0;
      double v_rev = 0.0;
      eval_accel_phase(tau, s_rev, v_rev);
      s = abs_dist_ - s_rev;
      v = v_rev;
    }

    out_pos_si = start_pos_ + dir_ * s;
    out_vel_si_s = dir_ * v;
  }

  // [RT] Exact time rescaling preserving displacement and C2 continuity.
  void rescale_time(double new_total_time_s) noexcept {
    if (use_trapezoid_fallback_) {
      fallback_trap_.rescale_time(new_total_time_s);
      total_time_ = fallback_trap_.total_time_s();
      return;
    }
    if (total_time_ < 1e-6 || new_total_time_s <= total_time_) {
      return;
    }
    const double scale = new_total_time_s / total_time_;
    tj_ *= scale;
    ta_ *= scale;
    tv_ *= scale;
    total_time_ = new_total_time_s;
    vel_peak_ /= scale;
    acc_peak_ /= (scale * scale);
    jerk_ /= (scale * scale * scale);
  }

  // [RT]
  double total_time_s() const noexcept { return total_time_; }

 private:
  // [RT] Evaluate distance and speed during [0, ta_].
  void eval_accel_phase(double t, double& s, double& v) const noexcept {
    const double t_const_a = std::max(0.0, ta_ - 2.0 * tj_);
    const double v1 = 0.5 * jerk_ * tj_ * tj_;
    const double s1 = (1.0 / 6.0) * jerk_ * tj_ * tj_ * tj_;

    if (t <= tj_) {
      s = (1.0 / 6.0) * jerk_ * t * t * t;
      v = 0.5 * jerk_ * t * t;
      return;
    }
    if (t <= tj_ + t_const_a) {
      const double u = t - tj_;
      s = s1 + v1 * u + 0.5 * acc_peak_ * u * u;
      v = v1 + acc_peak_ * u;
      return;
    }
    const double v2 = v1 + acc_peak_ * t_const_a;
    const double s2 = s1 + v1 * t_const_a + 0.5 * acc_peak_ * t_const_a * t_const_a;
    const double u = std::min(t - (tj_ + t_const_a), tj_);
    s = s2 + v2 * u + 0.5 * acc_peak_ * u * u - (1.0 / 6.0) * jerk_ * u * u * u;
    v = v2 + acc_peak_ * u - 0.5 * jerk_ * u * u;
  }

  double start_pos_ = 0.0;
  double end_pos_ = 0.0;
  double distance_ = 0.0;
  double abs_dist_ = 0.0;
  double dir_ = 1.0;

  double tj_ = 0.0;
  double ta_ = 0.0;
  double tv_ = 0.0;
  double total_time_ = 0.0;
  double jerk_ = 0.0;
  double acc_peak_ = 0.0;
  double vel_peak_ = 0.0;

  bool use_trapezoid_fallback_ = false;
  TrapezoidalProfile fallback_trap_{};
};

// ---------------------------------------------------------------------------
// Multi-axis Synchronized PTP Group Trajectory (Trapezoidal or S-Curve).
// ---------------------------------------------------------------------------
class JointGroupTrajectory {
 public:
  void init(const ArmParameters& params) noexcept {
    params_ = params;
    elapsed_s_ = 0.0;
    total_time_s_ = 0.0;
    active_ = false;
    completed_ = true;
    current_pos_.fill(0.0);
    current_vel_.fill(0.0);
    end_pos_.fill(0.0);
  }

  // [RT]
  void set_profile_type(TrajectoryType type) noexcept { profile_type_ = type; }

  // [RT]
  void sync(const std::array<double, kMaxJoints>& actual_pos_si) noexcept {
    current_pos_ = actual_pos_si;
    end_pos_ = actual_pos_si;
    current_vel_.fill(0.0);
    elapsed_s_ = 0.0;
    total_time_s_ = 0.0;
    active_ = false;
    completed_ = true;
  }

  // [RT] Plan synchronized multi-axis PTP motion in SI units.
  void plan_ptp(const std::array<double, kMaxJoints>& start_pos_si,
                const std::array<double, kMaxJoints>& end_pos_si,
                double vel_scale_ratio,
                const std::array<double, kMaxJoints>* start_vel_si_s = nullptr) noexcept {
    const double scale = std::clamp(vel_scale_ratio, 1e-4, 1.0);
    double max_time = 0.0;
    for (std::size_t i = 0; i < params_.num_joints; ++i) {
      const auto& jp = params_.joints[i];
      const double target = std::clamp(end_pos_si[i], jp.limit_min_si, jp.limit_max_si);
      const double v_max = jp.max_vel_si_s() * scale;
      const double a_max = jp.max_acc_si_s2();
      const double d_max = jp.max_dec_si_s2();
      const double j_max = jp.max_jerk_si_s3();
      const double v0 = (start_vel_si_s != nullptr) ? (*start_vel_si_s)[i] : 0.0;

      end_pos_[i] = target;
      current_pos_[i] = start_pos_si[i];
      current_vel_[i] = v0;

      double t_joint = 0.0;
      if (profile_type_ == TrajectoryType::SCurve) {
        scurves_[i].plan(start_pos_si[i], target, v_max, a_max, d_max, j_max, v0);
        t_joint = scurves_[i].total_time_s();
      } else {
        traps_[i].plan(start_pos_si[i], target, v_max, a_max, d_max, v0);
        t_joint = traps_[i].total_time_s();
      }
      if (t_joint > max_time) {
        max_time = t_joint;
      }
    }

    if (max_time > 1e-6) {
      for (std::size_t i = 0; i < params_.num_joints; ++i) {
        if (profile_type_ == TrajectoryType::SCurve) {
          scurves_[i].rescale_time(max_time);
        } else {
          traps_[i].rescale_time(max_time);
        }
      }
      total_time_s_ = max_time;
      elapsed_s_ = 0.0;
      active_ = true;
      completed_ = false;
    } else {
      current_pos_ = end_pos_;
      current_vel_.fill(0.0);
      total_time_s_ = 0.0;
      elapsed_s_ = 0.0;
      active_ = false;
      completed_ = true;
    }
  }

  // [RT] Advance by dt_s; returns true when motion completes.
  bool update(double dt_s,
              std::array<double, kMaxJoints>& out_pos_si,
              std::array<double, kMaxJoints>& out_vel_si_s) noexcept {
    if (!active_) {
      out_pos_si = current_pos_;
      out_vel_si_s.fill(0.0);
      return true;
    }

    elapsed_s_ += dt_s;
    for (std::size_t i = 0; i < params_.num_joints; ++i) {
      double p = current_pos_[i];
      double v = 0.0;
      if (profile_type_ == TrajectoryType::SCurve) {
        scurves_[i].evaluate(elapsed_s_, p, v);
      } else {
        traps_[i].evaluate(elapsed_s_, p, v);
      }
      current_pos_[i] = p;
      current_vel_[i] = v;
    }

    if (elapsed_s_ >= total_time_s_) {
      current_pos_ = end_pos_;
      current_vel_.fill(0.0);
      active_ = false;
      completed_ = true;
    }

    out_pos_si = current_pos_;
    out_vel_si_s = current_vel_;
    return completed_;
  }

  // [RT]
  bool is_active() const noexcept { return active_; }
  // [RT]
  bool is_completed() const noexcept { return completed_; }
  // [RT]
  double total_time_s() const noexcept { return total_time_s_; }
  // [RT]
  const std::array<double, kMaxJoints>& current_pos() const noexcept { return current_pos_; }
  // [RT]
  const std::array<double, kMaxJoints>& current_vel() const noexcept { return current_vel_; }

 private:
  ArmParameters params_{};
  TrajectoryType profile_type_ = TrajectoryType::SCurve;
  std::array<TrapezoidalProfile, kMaxJoints> traps_{};
  std::array<SCurveProfile, kMaxJoints> scurves_{};
  std::array<double, kMaxJoints> current_pos_{};
  std::array<double, kMaxJoints> current_vel_{};
  std::array<double, kMaxJoints> end_pos_{};
  double elapsed_s_ = 0.0;
  double total_time_s_ = 0.0;
  bool active_ = false;
  bool completed_ = true;
};

// ---------------------------------------------------------------------------
// Online Jerk-Limited Group Trajectory for FirmwareRuckig & Override modes.
// Uses Ruckig<kMaxJoints> when RCS_ENABLE_RUCKIG=1, or a zero-alloc C++20
// discrete-time phase-plane jerk-limited tracker otherwise.
// ---------------------------------------------------------------------------
class OnlineGroupTrajectory {
 public:
  void init(const ArmParameters& params) noexcept {
    params_ = params;
    active_ = false;
    last_error_ = false;
    pos_.fill(0.0);
    vel_.fill(0.0);
    acc_.fill(0.0);
    target_pos_.fill(0.0);

#if defined(RCS_ENABLE_RUCKIG)
    ruckig_.reset();
    ruckig_.delta_time = params_.cycle_time_s;
    for (std::size_t i = 0; i < kMaxJoints; ++i) {
      const bool active_joint = (i < params_.num_joints);
      ruckig_input_.enabled[i] = active_joint;
      ruckig_input_.max_velocity[i] = active_joint ? std::max(params_.joints[i].max_vel_si_s(), 1e-6) : 1.0;
      ruckig_input_.max_acceleration[i] = active_joint ? std::max(params_.joints[i].max_acc_si_s2(), 1e-6) : 1.0;
      ruckig_input_.max_jerk[i] = active_joint ? std::max(params_.joints[i].max_jerk_si_s3(), 1e-5) : 10.0;
      ruckig_input_.current_position[i] = 0.0;
      ruckig_input_.current_velocity[i] = 0.0;
      ruckig_input_.current_acceleration[i] = 0.0;
      ruckig_input_.target_position[i] = 0.0;
      ruckig_input_.target_velocity[i] = 0.0;
      ruckig_input_.target_acceleration[i] = 0.0;
    }
#endif
  }

  // [RT]
  void sync(const std::array<double, kMaxJoints>& current_pos_si,
            const std::array<double, kMaxJoints>& current_vel_si_s,
            const std::array<double, kMaxJoints>* current_acc_si_s2 = nullptr) noexcept {
    pos_ = current_pos_si;
    vel_ = current_vel_si_s;
    if (current_acc_si_s2 != nullptr) {
      acc_ = *current_acc_si_s2;
    } else {
      acc_.fill(0.0);
    }
    target_pos_ = current_pos_si;
    active_ = false;
    last_error_ = false;

#if defined(RCS_ENABLE_RUCKIG)
    ruckig_.reset();
    for (std::size_t i = 0; i < kMaxJoints; ++i) {
      const bool active_joint = (i < params_.num_joints);
      ruckig_input_.current_position[i] = active_joint ? pos_[i] : 0.0;
      ruckig_input_.current_velocity[i] = active_joint ? vel_[i] : 0.0;
      ruckig_input_.current_acceleration[i] = active_joint ? acc_[i] : 0.0;
      ruckig_input_.target_position[i] = active_joint ? pos_[i] : 0.0;
      ruckig_input_.target_velocity[i] = 0.0;
      ruckig_input_.target_acceleration[i] = 0.0;
    }
#endif
  }

  // [RT] Command or override target on-the-fly with dynamic speed scale.
  void set_target(const std::array<double, kMaxJoints>& target_pos_si,
                  double vel_scale_ratio) noexcept {
    vel_scale_ = std::clamp(vel_scale_ratio, 1e-4, 1.0);
    last_error_ = false;
    for (std::size_t i = 0; i < params_.num_joints; ++i) {
      const auto& jp = params_.joints[i];
      target_pos_[i] = std::clamp(target_pos_si[i], jp.limit_min_si, jp.limit_max_si);
#if defined(RCS_ENABLE_RUCKIG)
      ruckig_input_.target_position[i] = target_pos_[i];
      ruckig_input_.target_velocity[i] = 0.0;
      ruckig_input_.target_acceleration[i] = 0.0;
      ruckig_input_.max_velocity[i] = std::max(jp.max_vel_si_s() * vel_scale_, 1e-6);
#endif
    }
    active_ = true;
  }

  // [RT] Advance by dt_s; returns true if finished (check has_error() for planner faults).
  bool update(double dt_s,
              std::array<double, kMaxJoints>& out_pos_si,
              std::array<double, kMaxJoints>& out_vel_si_s) noexcept {
    last_error_ = false;
    if (!active_ || dt_s <= 0.0) {
      out_pos_si = pos_;
      out_vel_si_s = vel_;
      return !active_;
    }

#if defined(RCS_ENABLE_RUCKIG)
    ruckig_.delta_time = dt_s;
    const ruckig::Result res = ruckig_.update(ruckig_input_, ruckig_output_);
    if (res == ruckig::Result::Working || res == ruckig::Result::Finished) {
      bool overshoot_clamped = false;
      for (std::size_t i = 0; i < params_.num_joints; ++i) {
        const auto& jp = params_.joints[i];
        const double env_min = std::min(pos_[i], jp.limit_min_si);
        const double env_max = std::max(pos_[i], jp.limit_max_si);
        const double p_next = ruckig_output_.new_position[i];
        const double v_next = ruckig_output_.new_velocity[i];
        const double a_next = ruckig_output_.new_acceleration[i];
        if (p_next < env_min - 1e-12 || (p_next <= env_min && v_next < -1e-9)) {
          pos_[i] = env_min;
          vel_[i] = (v_next < 0.0) ? 0.0 : v_next;
          acc_[i] = (a_next < 0.0) ? 0.0 : a_next;
          overshoot_clamped = true;
        } else if (p_next > env_max + 1e-12 ||
                   (p_next >= env_max && v_next > 1e-9)) {
          pos_[i] = env_max;
          vel_[i] = (v_next > 0.0) ? 0.0 : v_next;
          acc_[i] = (a_next > 0.0) ? 0.0 : a_next;
          overshoot_clamped = true;
        } else {
          pos_[i] = std::clamp(p_next, env_min, env_max);
          vel_[i] = v_next;
          acc_[i] = a_next;
        }
      }
      if (overshoot_clamped) {
        // Resync Ruckig internal state to the soft-limit boundary so it replans cleanly
        // instead of winding up outside limits and jumping back in with high velocity.
        for (std::size_t i = 0; i < params_.num_joints; ++i) {
          ruckig_input_.current_position[i] = pos_[i];
          ruckig_input_.current_velocity[i] = vel_[i];
          ruckig_input_.current_acceleration[i] = acc_[i];
        }
        ruckig_.reset();
      } else {
        ruckig_output_.pass_to_input(ruckig_input_);
        if (res == ruckig::Result::Finished) {
          active_ = false;
        }
      }
    } else {
      last_error_ = true;
      vel_.fill(0.0);
      acc_.fill(0.0);
      active_ = false;
      ruckig_.reset();
    }
    out_pos_si = pos_;
    out_vel_si_s = vel_;
    return !active_;
#else
    bool all_finished = true;
    for (std::size_t i = 0; i < params_.num_joints; ++i) {
      if (!std::isfinite(pos_[i]) || !std::isfinite(vel_[i]) || !std::isfinite(acc_[i]) ||
          !std::isfinite(target_pos_[i])) {
        last_error_ = true;
        vel_.fill(0.0);
        acc_.fill(0.0);
        active_ = false;
        out_pos_si = pos_;
        out_vel_si_s = vel_;
        return true;
      }
      const auto& jp = params_.joints[i];
      const double v_max = jp.max_vel_si_s() * vel_scale_;
      const double a_max = std::min(jp.max_acc_si_s2(), jp.max_dec_si_s2());
      const double j_max = jp.max_jerk_si_s3();
      if (v_max <= 1e-12 || a_max <= 1e-12) {
        pos_[i] = target_pos_[i];
        vel_[i] = 0.0;
        acc_[i] = 0.0;
        continue;
      }

      const double err = target_pos_[i] - pos_[i];
      const double abs_err = std::abs(err);
      const double abs_vel = std::abs(vel_[i]);

      if (abs_err <= 1e-6 && abs_vel <= 1e-4 && std::abs(acc_[i]) <= a_max * 0.05) {
        pos_[i] = target_pos_[i];
        vel_[i] = 0.0;
        acc_[i] = 0.0;
        continue;
      }

      all_finished = false;
      const double sign_e = (err >= 0.0) ? 1.0 : -1.0;

      // Critically damped jerk-aware phase-plane braking curve:
      // For small errors, linearizes to v_des = e / (2*Tj) with tau_v = Tj/2 -> zeta = 1.0 (zero overshoot).
      const double tj = (j_max > 1e-12) ? (a_max / j_max) : dt_s;
      const double t_eff = std::max(4.0 * dt_s, 4.0 * tj);
      const double tau_v = std::max(dt_s, 0.5 * tj);

      const double v_brake =
          sign_e * 0.5 * a_max * (std::sqrt(t_eff * t_eff + (8.0 * abs_err) / a_max) - t_eff);
      const double v_des = std::clamp(v_brake, -v_max, v_max);

      const double a_des = std::clamp((v_des - vel_[i]) / tau_v, -a_max, a_max);
      const double max_da = (j_max > 1e-12) ? (j_max * dt_s) : (2.0 * a_max);
      const double a_next = std::clamp(acc_[i] + std::clamp(a_des - acc_[i], -max_da, max_da),
                                       -a_max, a_max);

      const double v_next = std::clamp(vel_[i] + 0.5 * (acc_[i] + a_next) * dt_s, -v_max, v_max);
      const double p_next = pos_[i] + 0.5 * (vel_[i] + v_next) * dt_s;

      const double env_min = std::min(pos_[i], jp.limit_min_si);
      const double env_max = std::max(pos_[i], jp.limit_max_si);
      if (p_next <= env_min) {
        pos_[i] = env_min;
        vel_[i] = (v_next < 0.0) ? 0.0 : v_next;
        acc_[i] = (a_next < 0.0) ? 0.0 : a_next;
      } else if (p_next >= env_max) {
        pos_[i] = env_max;
        vel_[i] = (v_next > 0.0) ? 0.0 : v_next;
        acc_[i] = (a_next > 0.0) ? 0.0 : a_next;
      } else {
        pos_[i] = p_next;
        vel_[i] = v_next;
        acc_[i] = a_next;
      }
    }

    if (all_finished) {
      active_ = false;
    }
    out_pos_si = pos_;
    out_vel_si_s = vel_;
    return !active_;
#endif
  }

  // [RT]
  bool is_active() const noexcept { return active_; }
  // [RT]
  bool has_error() const noexcept { return last_error_; }
  // [RT]
  const std::array<double, kMaxJoints>& current_pos() const noexcept { return pos_; }
  // [RT]
  const std::array<double, kMaxJoints>& current_vel() const noexcept { return vel_; }

 private:
  ArmParameters params_{};
  double vel_scale_ = 1.0;
  bool active_ = false;
  bool last_error_ = false;
  std::array<double, kMaxJoints> pos_{};
  std::array<double, kMaxJoints> vel_{};
  std::array<double, kMaxJoints> acc_{};
  std::array<double, kMaxJoints> target_pos_{};

#if defined(RCS_ENABLE_RUCKIG)
  ruckig::Ruckig<kMaxJoints> ruckig_{kCycleTimeS};
  ruckig::InputParameter<kMaxJoints> ruckig_input_{};
  ruckig::OutputParameter<kMaxJoints> ruckig_output_{};
#endif
};

// ---------------------------------------------------------------------------
// Streaming / RingBuffer Linear Interpolator with Synchronized Slew-Rate Limiting.
// Ported from TwinCAT CStreamingManager + CLinearStreamingInterpolator.
// ---------------------------------------------------------------------------
class StreamingManager {
 public:
  static constexpr uint32_t kMaxIntervalCycles = 500;

  void init(const ArmParameters& params, const std::array<double, kMaxJoints>& actual_pos_si) noexcept {
    params_ = params;
    current_pos_ = actual_pos_si;
    current_vel_.fill(0.0);
    start_pos_ = actual_pos_si;
    end_pos_ = actual_pos_si;
    global_interval_ = 0;
    global_counter_ = 0;
    active_ = true;
  }

  // [RT] Push a new streaming/ring-buffer waypoint; updates smoothed arrival interval.
  void push_target(const std::array<double, kMaxJoints>& target_pos_si, double vel_scale_ratio) noexcept {
    if (global_counter_ > 1U) {
      const uint32_t measured = std::clamp(global_counter_, 1U, kMaxIntervalCycles);
      if (global_interval_ == 0U) {
        global_interval_ = measured;
      } else {
        global_interval_ = (global_interval_ * 3U + measured) / 4U;
      }
    }
    start_pos_ = current_pos_;
    for (std::size_t i = 0; i < params_.num_joints; ++i) {
      const auto& jp = params_.joints[i];
      end_pos_[i] = std::clamp(target_pos_si[i], jp.limit_min_si, jp.limit_max_si);
    }
    vel_scale_ = (std::isfinite(vel_scale_ratio) && vel_scale_ratio > 1e-6)
                     ? std::clamp(vel_scale_ratio, 1e-4, 1.0)
                     : 1.0;
    global_counter_ = 0;
  }

  // [RT] Advance by one cycle with linear interpolation and synchronized multi-axis slew limit.
  void update(double dt_s,
              std::array<double, kMaxJoints>& out_pos_si,
              std::array<double, kMaxJoints>& out_vel_si_s) noexcept {
    ++global_counter_;

    std::array<double, kMaxJoints> next_pos = current_pos_;
    if (global_interval_ > 0U) {
      const double progress = std::clamp(
          static_cast<double>(global_counter_) / static_cast<double>(global_interval_), 0.0, 1.0);
      for (std::size_t i = 0; i < params_.num_joints; ++i) {
        next_pos[i] = start_pos_[i] + (end_pos_[i] - start_pos_[i]) * progress;
      }
    } else {
      for (std::size_t i = 0; i < params_.num_joints; ++i) {
        next_pos[i] = end_pos_[i];
      }
    }

    // Synchronized multi-axis slew-rate limiting preserves joint-space path geometry.
    std::array<double, kMaxJoints> diff{};
    double worst_ratio = 0.0;
    for (std::size_t i = 0; i < params_.num_joints; ++i) {
      diff[i] = next_pos[i] - current_pos_[i];
      if (!std::isfinite(diff[i])) {
        diff[i] = 0.0;
        continue;
      }
      const double max_step = params_.joints[i].max_vel_si_s() * dt_s * vel_scale_;
      if (max_step > 1e-12) {
        const double ratio = std::abs(diff[i]) / max_step;
        if (ratio > worst_ratio) {
          worst_ratio = ratio;
        }
      }
    }

    if (worst_ratio > 1.0 && std::isfinite(worst_ratio)) {
      for (std::size_t i = 0; i < params_.num_joints; ++i) {
        diff[i] /= worst_ratio;
      }
    }

    for (std::size_t i = 0; i < params_.num_joints; ++i) {
      const auto& jp = params_.joints[i];
      const double updated = std::clamp(current_pos_[i] + diff[i], jp.limit_min_si, jp.limit_max_si);
      const double applied_delta = updated - current_pos_[i];
      current_pos_[i] = updated;
      current_vel_[i] = (dt_s > 1e-12) ? (applied_delta / dt_s) : 0.0;
    }

    out_pos_si = current_pos_;
    out_vel_si_s = current_vel_;
  }

  // [RT]
  const std::array<double, kMaxJoints>& current_pos() const noexcept { return current_pos_; }
  // [RT]
  const std::array<double, kMaxJoints>& end_pos() const noexcept { return end_pos_; }
  // [RT]
  uint32_t smoothed_interval_cycles() const noexcept { return global_interval_; }

 private:
  ArmParameters params_{};
  std::array<double, kMaxJoints> current_pos_{};
  std::array<double, kMaxJoints> current_vel_{};
  std::array<double, kMaxJoints> start_pos_{};
  std::array<double, kMaxJoints> end_pos_{};
  double vel_scale_ = 1.0;
  uint32_t global_interval_ = 0;
  uint32_t global_counter_ = 0;
  bool active_ = false;
};

}  // namespace rcs::arm
