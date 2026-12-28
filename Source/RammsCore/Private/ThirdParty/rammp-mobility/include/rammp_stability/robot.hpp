#pragma once

#include <concepts>
#include <cstddef>
#include <iterator>
#include <ranges>
#include <span>
#include <type_traits>

#include "rammp_math/math.hpp"

/**
 * A robot on wheels, as far as standing goes: where its centre of mass is with its legs, and its
 * seat, where they are. The chassis frame is x forward, z up, y across (either way); cm and kg.
 */
namespace rammp::stability {

/** One leg, and the wheel at its end. */
struct Leg {
  /** Across the chassis (cm), where its wheel is. */
  double y = 0.0;
  double radius_cm = 10.0;
  /** How wide its tread touches the ground across its axle (cm). */
  double contact_width_cm = 0.0;
  /** The mass (kg) that moves with the wheel. */
  double moving_mass_kg = 0.0;
  /**
   * The wheel centre (chassis x-z, cm) at the leg's zero pose, whichever that is: the centre of
   * mass is reckoned from there.
   */
  Vec2d zero_pose = Vec2d{};
  /** The direction the wheel rolls in, in the chassis frame (unit x-y). */
  Vec2d roll_direction = Vec2d(1.0, 0.0);
};

/** A seat that moves on the chassis: lumps that go with its platform's pivot. */
struct Seat {
  /** The robot has one that moves: to be said, or the rest of this counts for nothing. */
  bool has = false;
  /**
   * The pivot at the zero pose (chassis x-z, cm): the robot's centre of mass is
   * reckoned with the seat there, level.
   */
  Vec2d zero_pivot = Vec2d{};
  /**
   * The mechanism's lump at the pivot and the rider's payload_offset
   * from it in the platform's frame (kg, cm).
   */
  double mechanism_mass_kg = 0.0;
  double payload_mass_kg = 0.0;
  Vec2d payload_offset = Vec2d{};
  double moving_mass_kg() const { return mechanism_mass_kg + payload_mass_kg; }
};

/** A list in one piece of Leg, or of what is made from one. */
template <typename List>
concept ListOfLegs = requires(const List &list) {
  std::size(list);
  requires std::derived_from<std::remove_cvref_t<decltype(*std::data(list))>, Leg>;
};

/**
 * A robot's legs where they are kept: a std::vector, an array, any list in one piece of Leg, or of
 * what is made from one (a leg that has more to it). They are looked at, not copied: the list has
 * to outlast this, so one that is gone at the end of the line is not taken.
 */
class Legs {
public:
  Legs() = default;
  template <ListOfLegs List>
    requires(!std::ranges::borrowed_range<List>)
  Legs(const List &&) = delete;
  template <ListOfLegs List>
  Legs(const List &legs)
      : stride_(sizeof(*std::data(legs)))
      , size_(std::size(legs)) {
    const Leg *first = std::data(legs);
    first_ = reinterpret_cast<const std::byte *>(first);
  }

  std::size_t size() const { return size_; }
  const Leg &operator[](std::size_t index) const {
    return *reinterpret_cast<const Leg *>(first_ + index * stride_);
  }

private:
  const std::byte *first_ = nullptr;
  std::size_t stride_ = sizeof(Leg);
  std::size_t size_ = 0;
};

/** The robot. */
struct Robot {
  Legs legs;
  Seat seat;
  /**
   * The centre of mass (chassis frame, cm) with every leg at its zero pose -- and the seat, its
   * rider with it, at its zero pose, level.
   */
  Vec3d center_of_mass = Vec3d{};
  /**
   * The whole robot's mass (kg), its rider's with it; 0 leaves the centre of mass
   * fixed at center_of_mass whatever the legs and the seat do.
   */
  double mass_kg = 0.0;
};

/**
 * Where the seat is, as measured or as planned: its pivot (chassis x-z, cm) and the platform's
 * pitch against the chassis (rad, nose up).
 */
struct MeasuredSeat {
  bool valid = false;
  Vec2d pivot = Vec2d{};
  double pitch_rad = 0.0;
};

/**
 * The centre of mass (chassis frame, cm) with each leg's wheel centre at wheel_xz[i] (chassis x-z,
 * cm): the robot's center_of_mass plus, for each leg, moving_mass_kg / mass_kg of how far its wheel
 * is from its zero pose. The seat at its zero pose: a robot with a seat that moves takes the
 * overload below.
 */
Vec3d center_of_mass_at(const Robot &robot, std::span<const Vec2d> wheel_xz);

/**
 * The same with the seat where it is measured: the mechanism's lump moves with the pivot, the
 * rider's with it and round it. A robot without a seat, or an invalid seat, is the plain one.
 */
Vec3d center_of_mass_at(const Robot &robot, std::span<const Vec2d> wheel_xz,
                        const MeasuredSeat &seat);

} // namespace rammp::stability
