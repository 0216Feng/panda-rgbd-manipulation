#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <geometric_shapes/shapes.h>

namespace panda_manipulation_cpp
{
inline double intervalPlaneClearance(double lower, double upper)
{
  if (!std::isfinite(lower) || !std::isfinite(upper) || lower > upper) {
    throw std::invalid_argument("invalid plane projection interval");
  }
  if (lower > 0.0) {
    return lower;
  }
  if (upper < 0.0) {
    return -upper;
  }
  return -std::min(-lower, upper);
}

// A two-sided plane has no GJK support function in the installed libccd path.
// Project actual shape geometry instead; do not approximate it with a floor box.
inline double planeClearance(
    const shapes::Shape& shape, const Eigen::Isometry3d& shape_pose,
    const shapes::Plane& plane, const Eigen::Isometry3d& plane_pose)
{
  Eigen::Vector3d normal(plane.a, plane.b, plane.c);
  const double length = normal.norm();
  if (!std::isfinite(length) || length <= 0.0 || !std::isfinite(plane.d) ||
      !shape_pose.matrix().allFinite() || !plane_pose.matrix().allFinite()) {
    throw std::invalid_argument("invalid plane or shape transform");
  }
  normal = plane_pose.linear() * (normal / length);
  const double offset = plane.d / length - normal.dot(plane_pose.translation());
  const Eigen::Vector3d local_normal = shape_pose.linear().transpose() * normal;
  const double center = normal.dot(shape_pose.translation()) + offset;
  double radius = 0.0;
  if (shape.type == shapes::SPHERE) {
    radius = static_cast<const shapes::Sphere&>(shape).radius;
  } else if (shape.type == shapes::BOX) {
    const auto& box = static_cast<const shapes::Box&>(shape);
    for (int axis = 0; axis < 3; ++axis) {
      if (!std::isfinite(box.size[axis]) || box.size[axis] <= 0.0) {
        throw std::invalid_argument("invalid box dimension");
      }
      radius += std::abs(local_normal[axis]) * box.size[axis] * 0.5;
    }
  } else if (shape.type == shapes::MESH) {
    const auto& mesh = static_cast<const shapes::Mesh&>(shape);
    if (mesh.vertex_count == 0 || mesh.triangle_count == 0 ||
        mesh.vertices == nullptr || mesh.triangles == nullptr) {
      throw std::invalid_argument("empty collision mesh");
    }
    std::vector<double> projections;
    projections.reserve(mesh.vertex_count);
    double nearest = std::numeric_limits<double>::infinity();
    double lower = nearest;
    double upper = -nearest;
    for (unsigned int index = 0; index < mesh.vertex_count; ++index) {
      const Eigen::Vector3d vertex(
          mesh.vertices[3 * index], mesh.vertices[3 * index + 1],
          mesh.vertices[3 * index + 2]);
      if (!vertex.allFinite()) {
        throw std::invalid_argument("nonfinite collision mesh vertex");
      }
      const double projection = local_normal.dot(vertex) + center;
      projections.push_back(projection);
      nearest = std::min(nearest, std::abs(projection));
      lower = std::min(lower, projection);
      upper = std::max(upper, projection);
    }
    bool intersects = false;
    for (unsigned int index = 0; index < mesh.triangle_count; ++index) {
      double triangle_lower = std::numeric_limits<double>::infinity();
      double triangle_upper = -triangle_lower;
      for (unsigned int corner = 0; corner < 3; ++corner) {
        const auto vertex = mesh.triangles[3 * index + corner];
        if (vertex >= mesh.vertex_count) {
          throw std::invalid_argument("invalid collision mesh triangle index");
        }
        triangle_lower = std::min(triangle_lower, projections[vertex]);
        triangle_upper = std::max(triangle_upper, projections[vertex]);
      }
      intersects = intersects || (triangle_lower <= 0.0 && triangle_upper >= 0.0);
    }
    // Disconnected mesh components can lie on opposite sides without contact.
    return intersects ? intervalPlaneClearance(lower, upper) : nearest;
  } else {
    throw std::invalid_argument("unsupported robot shape in plane clearance");
  }
  if (!std::isfinite(radius) || radius <= 0.0) {
    throw std::invalid_argument("invalid shape radius");
  }
  return intervalPlaneClearance(center - radius, center + radius);
}
}  // namespace panda_manipulation_cpp
