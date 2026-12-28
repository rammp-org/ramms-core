#pragma once

#include <span>
#include <vector>

#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"

/**
 * How the robot's weight shares out among the wheels carrying it, and what a leg's motors put out
 * to carry its share: plain C++, so each piece can be tested on its own.
 *
 * Signs: a leg's Jacobian is how far (cm) its wheel centre moves per radian of a motor, in the
 * chassis x-z frame (x forward, z up), with the motor's angle in the robot's sense (the sense its
 * commands and readings take). A motor holding its wheel against a ground force F (on the wheel, z
 * up) puts out tau = -J^T F / 100 (N*m from N and cm/rad): carrying N newtons the wheel's motor
 * pushes with -Jz * N / 100.
 */
namespace rammp::curb {

/**
 * How far (cm, x and z) a 4-bar's wheel centre moves per radian of its crank at crank_rad: a
 * central difference over +-0.005 rad, one-sided within that of an end of its range. False where
 * the loop does not close on either side.
 */
bool four_bar_wheel_rate(const linkage::FourBarSpec &spec, double crank_rad, Vec2d &out_cm_per_rad);

/**
 * The torque (N*m) one leg motor needs to press its wheel onto the ground
 * with force_cap_n and drive it along with traction_ratio of that:
 * (|Jz| F + (|Jx| + Reaction) Ratio F) / 100, from its Jacobian column
 * (Jx, Jz; cm/rad) and, for a leg whose motor turns as its wheel drives, the
 * reaction of that drive (reaction_cm_per_rad: the wheel's radius times how far
 * the motor turns per cm the wheel rolls). out_press_sign is the sense (+1 or
 * -1) the motor turns in to press its wheel down. False where the motor has
 * less vertical lever than min_jz_cm_per_rad: it does not carry the wheel, and
 * is left alone.
 */
bool press_torque_cap(double jx_cm_per_rad, double jz_cm_per_rad, double force_cap_n,
                      double traction_ratio, double reaction_cm_per_rad, double min_jz_cm_per_rad,
                      double &out_cap_nm, int &out_press_sign);

/**
 * The share of weight_n each of contacts (horizontal, cm) carries with the centre of mass over com:
 * the statics with every wheel's leg as stiff as the others' (the least-squares shares: W/n plus a
 * plane through the contacts, centred on them), a negative share dropped (its wheel carrying
 * nothing) and the rest solved again. Contacts on one line share along it (the centre of mass must
 * lie within 1 cm of the line). False with fewer than two contacts or with the centre of mass
 * outside them (no share pattern carries it without pulling a wheel down).
 */
bool min_norm_load_shares(std::span<const Vec2d> contacts, const Vec2d &com, double weight_n,
                          std::vector<double> &out_shares);

} // namespace rammp::curb
