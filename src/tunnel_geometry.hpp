#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace rm27 {
using Eigen::Vector2d;
using Eigen::Vector3d;

struct Geometry {
  double depth = 0.35, width = 0.80, clearance = 0.25;
  double front = 0.29, rear = 0.29, half_width = 0.29;
  double trigger = 0.4, exit_margin = 0.3;
};

struct Tunnel {
  Vector2d axis = Vector2d::UnitX();
  Vector2d center = Vector2d::Zero();
  double floor_z = 0;
  double depth = 0;
  double width = 0;

  Vector2d side() const { return {-axis.y(), axis.x()}; }
  Vector2d entry() const { return center - axis * (depth / 2); }
  Vector2d exit() const { return center + axis * (depth / 2); }
  double lateral(const Vector2d &p) const { return std::abs((p - center).dot(side())); }
  bool matches(const Tunnel &other) const {
    return (center - other.center).norm() < 0.12 && std::abs(axis.dot(other.axis)) > 0.97 &&
           std::abs(floor_z - other.floor_z) < 0.04;
  }
  bool roof(const Vector3d &p, const Geometry &g) const {
    const double h = p.z() - floor_z;
    return h >= g.clearance - 0.018 && h <= g.clearance + 0.038 && lateral(p.head<2>()) < g.width / 2 &&
           std::abs((p.head<2>() - center).dot(axis)) <= depth / 2 + 0.015;
  }
};

// The long edge of the metal plate spans the opening (RMUL 3-8, RMUC 4-38).
// Fit the short axis on raw points to avoid quantization by the terrain grid.
inline bool fit(const std::vector<Vector3d> &roof, const std::vector<Vector3d> &points,
                const Geometry &g, Tunnel &t) {
  if (roof.size() < 24)
    return false;
  double area = std::numeric_limits<double>::infinity();
  double low_z = roof.front().z(), high_z = low_z;
  for (const auto &p : roof) {
    low_z = std::min(low_z, p.z());
    high_z = std::max(high_z, p.z());
  }
  if (high_z - low_z > 0.06)
    return false;
  for (int i = 0; i < 90; i += 2) {
    const double angle = i * M_PI / 180;
    Vector2d a(std::cos(angle), std::sin(angle)), b(-a.y(), a.x());
    Vector2d lo = Vector2d::Constant(1.e12), hi = -lo;
    for (const auto &p : roof) {
      Vector2d uv(a.dot(p.head<2>()), b.dot(p.head<2>()));
      lo = lo.cwiseMin(uv);
      hi = hi.cwiseMax(uv);
    }
    const Vector2d span = hi - lo;
    if (span.prod() >= area)
      continue;
    area = span.prod();
    t.axis = span.x() < span.y() ? a : b;
    t.center = (a * (lo.x() + hi.x()) + b * (lo.y() + hi.y())) / 2;
    t.depth = span.minCoeff();
    t.width = span.maxCoeff();
  }
  if (t.depth < g.depth - 0.10 || t.depth > g.depth + 0.09 || t.width < g.width - 0.16 ||
      t.width > g.width + 0.22)
    return false;
  // Require returns on the floor below the plate and two vertical supports.
  // Do not infer a tunnel from a tabletop or a single vertical edge.
  int floor_bins[2] = {};
  int wall_bins[2][2] = {};
  double wall_min[2] = {1.e9, 1.e9}, wall_max[2] = {-1.e9, -1.e9};
  double floor_sum = 0;
  const double guess = (high_z + low_z) / 2 - g.clearance - 0.01;
  for (const auto &p : points) {
    const Vector2d delta = p.head<2>() - t.center;
    const double u = delta.dot(t.axis), v = delta.dot(t.side());
    if (std::abs(u) > g.depth / 2 + 0.08)
      continue;
    const double h = p.z() - guess;
    if (std::abs(v) < g.width * 0.4 && std::abs(u) < g.depth / 2 && std::abs(h) < 0.035) {
      floor_bins[v > 0]++;
      floor_sum += p.z();
    }
    if (std::abs(std::abs(v) - g.width / 2) > 0.055 || h < 0.045 || h > g.clearance - 0.04)
      continue;
    const int s = v > 0;
    wall_bins[s][h > g.clearance / 2]++;
    wall_min[s] = std::min(wall_min[s], u);
    wall_max[s] = std::max(wall_max[s], u);
  }
  for (int s = 0; s < 2; ++s) {
    if (floor_bins[s] < 3 || wall_bins[s][0] < 3 || wall_bins[s][1] < 3 ||
        wall_max[s] - wall_min[s] < 0.10)
      return false;
  }
  t.floor_z = floor_sum / (floor_bins[0] + floor_bins[1]);
  if (low_z < t.floor_z + g.clearance - 0.02 || high_z > t.floor_z + g.clearance + 0.04)
    return false;
  t.depth = std::max(g.depth, t.depth);
  t.width = g.width;
  return true;
}
} // namespace rm27
