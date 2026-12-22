// Copyright 2026 Fidel Martinez
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "justina_perception/robot_body.hpp"

#include <memory>
#include <stdexcept>

#include "geometric_shapes/mesh_operations.h"
#include "geometric_shapes/shapes.h"
#include "urdf/model.hpp"

namespace justina_perception
{

namespace
{

[[nodiscard]] Eigen::AlignedBox3d centeredBox(double x, double y, double z)
{
  const Eigen::Vector3d half{x / 2.0, y / 2.0, z / 2.0};
  return {-half, half};
}

[[nodiscard]] Eigen::AlignedBox3d meshBox(const urdf::Mesh & mesh)
{
  const Eigen::Vector3d scale{mesh.scale.x, mesh.scale.y, mesh.scale.z};
  const std::unique_ptr<shapes::Mesh> shape{shapes::createMeshFromResource(mesh.filename, scale)};
  if (!shape) {
    throw std::runtime_error{"cannot read the mesh " + mesh.filename};
  }
  Eigen::AlignedBox3d box;
  for (unsigned int i = 0; i < shape->vertex_count; ++i) {
    box.extend(Eigen::Vector3d::Map(shape->vertices + 3 * i));
  }
  return box;
}

/// Box of a geometry, in the frame of the geometry.
[[nodiscard]] Eigen::AlignedBox3d boundingBox(const urdf::Geometry & geometry)
{
  switch (geometry.type) {
    case urdf::Geometry::BOX: {
        const auto & size = static_cast<const urdf::Box &>(geometry).dim;
        return centeredBox(size.x, size.y, size.z);
      }
    case urdf::Geometry::CYLINDER: {
        const auto & cylinder = static_cast<const urdf::Cylinder &>(geometry);
        return centeredBox(2.0 * cylinder.radius, 2.0 * cylinder.radius, cylinder.length);
      }
    case urdf::Geometry::SPHERE: {
        const double diameter = 2.0 * static_cast<const urdf::Sphere &>(geometry).radius;
        return centeredBox(diameter, diameter, diameter);
      }
    case urdf::Geometry::MESH:
      return meshBox(static_cast<const urdf::Mesh &>(geometry));
    default:
      throw std::runtime_error{"unknown collision geometry"};
  }
}

[[nodiscard]] Eigen::Isometry3d toEigen(const urdf::Pose & pose)
{
  const auto & [x, y, z, w] = pose.rotation;
  return Eigen::Translation3d{pose.position.x, pose.position.y, pose.position.z} *
         Eigen::Quaterniond{w, x, y, z};
}

}  // namespace

std::vector<LinkBox> makeLinkBoxes(const std::string & urdf, double padding)
{
  urdf::Model model;
  if (!model.initString(urdf)) {
    throw std::runtime_error{"cannot parse the URDF"};
  }

  std::vector<LinkBox> boxes;
  for (const auto & [name, link] : model.links_) {
    Eigen::AlignedBox3d box;
    for (const auto & collision : link->collision_array) {
      box.extend(boundingBox(*collision->geometry).transformed(toEigen(collision->origin)));
    }
    if (!box.isEmpty()) {
      const Eigen::Vector3d margin = Eigen::Vector3d::Constant(padding);
      box = {box.min() - margin, box.max() + margin};
      boxes.push_back({name, box.cast<float>()});
    }
  }
  return boxes;
}

}  // namespace justina_perception
