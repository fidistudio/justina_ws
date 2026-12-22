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

#ifndef JUSTINA_PERCEPTION__ROBOT_BODY_HPP_
#define JUSTINA_PERCEPTION__ROBOT_BODY_HPP_

#include <Eigen/Geometry>

#include <string>
#include <vector>

namespace justina_perception
{

/// The space that a link of the robot takes: a box aligned with its frame.
struct LinkBox
{
  std::string link;
  Eigen::AlignedBox3f box;
};

/// One box per link with collision geometry, grown by `padding` metres on
/// every side. Throws std::runtime_error if the URDF or a mesh cannot be read.
[[nodiscard]] std::vector<LinkBox> makeLinkBoxes(const std::string & urdf, double padding);

}  // namespace justina_perception

#endif  // JUSTINA_PERCEPTION__ROBOT_BODY_HPP_
