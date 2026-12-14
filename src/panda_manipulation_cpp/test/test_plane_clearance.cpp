#include <limits>
#include <memory>

#include <gtest/gtest.h>

#include "panda_manipulation_cpp/plane_clearance.hpp"

using panda_manipulation_cpp::intervalPlaneClearance;
using panda_manipulation_cpp::planeClearance;

namespace
{
Eigen::Isometry3d translation(double x, double y, double z)
{
  auto pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, z);
  return pose;
}

std::unique_ptr<shapes::Mesh> triangle(double z0, double z1, double z2)
{
  auto mesh = std::make_unique<shapes::Mesh>(3, 1);
  const double vertices[] = {0., 0., z0, 1., 0., z1, 0., 1., z2};
  std::copy(vertices, vertices + 9, mesh->vertices);
  mesh->triangles[0] = 0;
  mesh->triangles[1] = 1;
  mesh->triangles[2] = 2;
  return mesh;
}
}  // namespace

TEST(PlaneClearance, IntervalIsTwoSidedAndSignedOnlyWhenIntersecting)
{
  EXPECT_DOUBLE_EQ(intervalPlaneClearance(0.1, 0.2), 0.1);
  EXPECT_DOUBLE_EQ(intervalPlaneClearance(-0.2, -0.1), 0.1);
  EXPECT_DOUBLE_EQ(intervalPlaneClearance(-0.2, 0.3), -0.2);
  EXPECT_DOUBLE_EQ(intervalPlaneClearance(0., 0.3), 0.);
  EXPECT_THROW(intervalPlaneClearance(1., 0.), std::invalid_argument);
  EXPECT_THROW(intervalPlaneClearance(0., std::numeric_limits<double>::infinity()), std::invalid_argument);
}

TEST(PlaneClearance, SphereMatchesPositiveNegativeAndPenetratingDistances)
{
  const shapes::Sphere sphere(0.01);
  const shapes::Plane floor(0., 0., 1., 0.);
  const auto identity = Eigen::Isometry3d::Identity();
  EXPECT_NEAR(planeClearance(sphere, translation(0., 0., 0.05), floor, identity), 0.04, 1e-12);
  EXPECT_NEAR(planeClearance(sphere, translation(0., 0., -0.05), floor, identity), 0.04, 1e-12);
  EXPECT_NEAR(planeClearance(sphere, translation(0., 0., 0.005), floor, identity), -0.005, 1e-12);
  EXPECT_NEAR(planeClearance(sphere, translation(0., 0., -0.005), floor, identity), -0.005, 1e-12);
}

TEST(PlaneClearance, PlaneEquationNormalizationAndTranslationAreRespected)
{
  const shapes::Sphere sphere(0.1);
  const shapes::Plane floor(0., 0., 2., -0.6);
  EXPECT_NEAR(planeClearance(sphere, translation(0., 0., 0.7), floor,
                            translation(0., 0., 0.2)), 0.1, 1e-12);
}

TEST(PlaneClearance, RotatedPlaneUsesItsWorldNormal)
{
  const shapes::Sphere sphere(0.1);
  const shapes::Plane plane(0., 0., 1., 0.);
  auto pose = Eigen::Isometry3d::Identity();
  pose.linear() = Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitY()).toRotationMatrix();
  EXPECT_NEAR(planeClearance(sphere, translation(0.5, 0., 0.), plane, pose), 0.4, 1e-12);
}

TEST(PlaneClearance, RotatedBoxUsesActualExtentsNotWorldAabb)
{
  const shapes::Box box(0.2, 0.4, 0.6);
  const shapes::Plane floor(0., 0., 1., 0.);
  auto pose = translation(0., 0., 0.5);
  pose.linear() = Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitY()).toRotationMatrix();
  EXPECT_NEAR(planeClearance(box, pose, floor, Eigen::Isometry3d::Identity()), 0.4, 1e-12);
}

TEST(PlaneClearance, MeshSeparationAndCrossingUseActualTriangleGeometry)
{
  const shapes::Plane floor(0., 0., 1., 0.);
  const auto identity = Eigen::Isometry3d::Identity();
  auto above = triangle(0.1, 0.2, 0.3);
  auto below = triangle(-0.1, -0.2, -0.3);
  auto crossing = triangle(-0.2, 0.4, 0.3);
  EXPECT_NEAR(planeClearance(*above, identity, floor, identity), 0.1, 1e-12);
  EXPECT_NEAR(planeClearance(*below, identity, floor, identity), 0.1, 1e-12);
  EXPECT_NEAR(planeClearance(*crossing, identity, floor, identity), -0.2, 1e-12);
  EXPECT_NEAR(planeClearance(*above, translation(0., 0., 0.2), floor, identity), 0.3, 1e-12);
}

TEST(PlaneClearance, DisconnectedMeshAcrossPlaneDoesNotInventContact)
{
  shapes::Mesh mesh(6, 2);
  const double vertices[] = {
      0., 0., -0.2, 1., 0., -0.2, 0., 1., -0.2,
      0., 0., 0.3, 1., 0., 0.3, 0., 1., 0.3};
  std::copy(vertices, vertices + 18, mesh.vertices);
  for (unsigned int index = 0; index < 6; ++index) {
    mesh.triangles[index] = index;
  }
  EXPECT_NEAR(planeClearance(mesh, Eigen::Isometry3d::Identity(),
                            shapes::Plane(0., 0., 1., 0.), Eigen::Isometry3d::Identity()), 0.2, 1e-12);
}

TEST(PlaneClearance, MalformedGeometryFailsClosed)
{
  const auto identity = Eigen::Isometry3d::Identity();
  const shapes::Plane floor(0., 0., 1., 0.);
  auto mesh = triangle(0.1, 0.2, 0.3);
  mesh->triangles[0] = 5;
  EXPECT_THROW(planeClearance(*mesh, identity, floor, identity), std::invalid_argument);
  mesh->triangles[0] = 0;
  mesh->vertices[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(planeClearance(*mesh, identity, floor, identity), std::invalid_argument);
  shapes::Box invalid_box(0.1, 1., 1.);
  invalid_box.size[0] = -0.1;
  EXPECT_THROW(planeClearance(invalid_box, identity, floor, identity), std::invalid_argument);
  EXPECT_THROW(planeClearance(shapes::Sphere(0.1), identity,
                             shapes::Plane(0., 0., 0., 0.), identity), std::invalid_argument);
  EXPECT_THROW(planeClearance(shapes::Cylinder(0.1, 0.1), identity, floor, identity), std::invalid_argument);
}
