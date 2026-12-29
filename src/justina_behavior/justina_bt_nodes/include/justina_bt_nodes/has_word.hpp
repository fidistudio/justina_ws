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

#ifndef JUSTINA_BT_NODES__HAS_WORD_HPP_
#define JUSTINA_BT_NODES__HAS_WORD_HPP_

#include <string>
#include <string_view>

#include "behaviortree_cpp/condition_node.h"

namespace justina_bt_nodes
{

/// Whether text has one of the words, written "stop;here", as a whole word and in any
/// case: "Stop!" has "stop", but "nonstop" does not.
[[nodiscard]] bool hasAnyWord(std::string_view text, std::string_view words);

/// SUCCESS if what somebody said has one of the words.
///
///   <Listen text="{said}"/>
///   <HasWord text="{said}" words="stop;here"/>
class HasWord : public BT::ConditionNode
{
public:
  HasWord(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

}  // namespace justina_bt_nodes

#endif  // JUSTINA_BT_NODES__HAS_WORD_HPP_
