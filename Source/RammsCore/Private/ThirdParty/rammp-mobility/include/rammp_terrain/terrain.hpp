#pragma once

#include "rammp_math/math.hpp"

namespace rammp::terrain {

/**
 * One surface of a curb crossing, as a plane over the horizontal: its height at a point p is
 * origin.z() + gradient . (p - origin), the gradient being (dz/dx, dz/dy). World frame, cm.
 *
 * See Terrain, which holds two of them.
 */
struct Plane {

  /** A point on the plane: the middle of the samples it was fitted to. */
  Vec3d origin = Vec3d{};

  /** dz/dx and dz/dy (cm per cm): the plane's slope, world frame. */
  Vec2d gradient = Vec2d{};

  /**
   * RMS distance (cm), vertically, of the samples the plane was fitted to from it -- those within
   * the fit's residual limit.
   */
  float fit_rms_cm = 0.0f;

  /** The largest of those distances (cm). */
  float fit_max_cm = 0.0f;

  /** How many samples the fit kept. */
  int samples = 0;

  /** Height of the plane over the point p (world xy, cm). */
  double height_at(const Vec2d &p) const {
    return origin.z() + gradient.x() * (p.x() - origin.x()) + gradient.y() * (p.y() - origin.y());
  }

  /** The plane's steepest slope (deg). */
  double slope_deg() const { return rad_to_deg(atan(length(gradient))); }
};

/**
 * The ground a curb crossing goes over: a near surface the robot stands on, a far one beyond a
 * straight edge, each a plane, and the edge between them at any angle to the robot's heading. World
 * frame, cm, Z up, Y across either way. rammp_curb's fit_terrain finds it in heights traced ahead.
 *
 * A point p is d(p) = edge_normal . (p - edge_point) past the edge (negative short of it) and u(p)
 * = edge_direction . (p - edge_point) along it. The surface under p is near_side where d < 0 and
 * far_side beyond: the curb face between them is taken to be vertical. The step at u along the edge
 * is far_side less near_side there, which changes linearly along the edge when the two planes slope
 * differently across it.
 */
struct Terrain {

  /** False until a detection (or a plan made without one) has filled it. */
  bool valid = false;

  /**
   * Where the robot's centreline, as it was found, crosses the edge. Its
   * Z is the near surface there.
   */
  Vec3d edge_point = Vec3d{};

  /** Unit vector along the edge (world xy), edge_normal turned 90 deg towards +Y. */
  Vec2d edge_direction = Vec2d(0.0, 1.0);

  /**
   * Unit vector across the edge (world xy), from the near side to the
   * far: the way the robot crosses it.
   */
  Vec2d edge_normal = Vec2d(1.0, 0.0);

  /**
   * The angle (deg) from the robot's heading, as it was found, to edge_normal: 0 square on;
   * positive when the robot's +Y wheels meet the edge first.
   */
  float approach_angle_deg = 0.0f;

  /**
   * How far (cm) the edge points the scan found lie from the straight
   * line fitted through them, at most.
   */
  float edge_fit_residual_cm = 0.0f;

  /** The surface on the robot's side of the edge. */
  Plane near_side;

  /** The surface beyond the edge. */
  Plane far_side;

  /**
   * far_side less near_side at edge_point (cm): positive for a curb to climb,
   * negative for one to descend.
   */
  float step_height_cm = 0.0f;

  /**
   * The least and greatest step (cm, signed as step_height_cm) along the
   * stretch of edge the robot's footprint crosses.
   */
  Vec2d step_height_range_cm = Vec2d{};

  /**
   * How deep (cm, along edge_normal) the far surface was seen to go: to a second edge where one was
   * found (far_depth_observed), else to the end of what the scan could see, so at least this deep;
   * the least of it anywhere across the robot's way. 0: not known, and taken for no end.
   */
  float far_depth_cm = 0.0f;

  /** far_depth_cm ends at a second edge that was seen, not at the end of the scan. */
  bool far_depth_observed = false;

  /** d(p): how far the point p (world xy) is past the edge (cm). */
  double distance_past_edge(const Vec2d &p) const {
    return dot(edge_normal, p - Vec2d(edge_point.x(), edge_point.y()));
  }

  /** u(p): how far along the edge the point p is from edge_point (cm). */
  double along_edge(const Vec2d &p) const {
    return dot(edge_direction, p - Vec2d(edge_point.x(), edge_point.y()));
  }

  /** Height of the surface under p (world xy, cm). */
  double surface_at(const Vec2d &p) const {
    return distance_past_edge(p) < 0.0 ? near_side.height_at(p) : far_side.height_at(p);
  }

  /** The step (cm) at u along the edge from edge_point. */
  double step_at(double u) const {
    const Vec2d p = Vec2d(edge_point.x(), edge_point.y()) + edge_direction * u;
    return far_side.height_at(p) - near_side.height_at(p);
  }
};

} // namespace rammp::terrain
