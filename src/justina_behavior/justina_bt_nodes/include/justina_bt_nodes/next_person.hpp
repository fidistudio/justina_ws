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

#ifndef JUSTINA_BT_NODES__NEXT_PERSON_HPP_
#define JUSTINA_BT_NODES__NEXT_PERSON_HPP_

#include <string>
#include <string_view>

#include "behaviortree_cpp/action_node.h"
#include "justina_interfaces/msg/person.hpp"

namespace justina_bt_nodes
{

/// Whether a person is the one that somebody talks about.
enum class Fit
{
  No,
  Maybe,   ///< It could be: only the person can tell the name.
  Yes,
};

/// Compares a person with one of the descriptions of justina_reasoning/vocabulary.py:
/// waving, raising_the_left_arm, pointing_to_the_right, sitting, wearing_red... Anything
/// else is a name, and nothing is anybody. Colors need want_attributes in PerceivePeople.
[[nodiscard]] Fit fitOf(const justina_interfaces::msg::Person & person, std::string_view wanted);

/// Takes the closest person that fits and that it has not taken before.
///
///   <PerceivePeople people="{people}" want_attributes="true"/>
///   <NextPerson people="{people}" wanted="waving" seen="{seen}" person_id="{person}"/>
///
/// seen has where those people were, and tells them apart: a person that goes out of the
/// image and comes back has another track_id. To count people, repeat it until it fails.
/// posture and gesture say what that person does, with the words of the descriptions.
/// needs_asking is true if only the person can tell whether the name is right.
/// FAILURE if there is nobody new.
class NextPerson : public BT::SyncActionNode
{
public:
  NextPerson(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__NEXT_PERSON_HPP_
