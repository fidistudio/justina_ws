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

#include "justina_bt_nodes/has_word.hpp"

#include <algorithm>
#include <cctype>
#include <string>
#include <vector>

namespace justina_bt_nodes
{

namespace
{

[[nodiscard]] std::vector<std::string> wordsOf(std::string_view text)
{
  std::vector<std::string> words(1);
  for (const unsigned char letter : text) {
    if (std::isalnum(letter) != 0) {
      words.back() += static_cast<char>(std::tolower(letter));
    } else if (!words.back().empty()) {
      words.emplace_back();
    }
  }
  if (words.back().empty()) {
    words.pop_back();
  }
  return words;
}

}  // namespace

bool hasAnyWord(std::string_view text, std::string_view words)
{
  const auto said = wordsOf(text);
  return std::ranges::find_first_of(said, wordsOf(words)) != said.end();
}

HasWord::HasWord(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode{name, config}
{
}

BT::PortsList HasWord::providedPorts()
{
  return {
    BT::InputPort<std::string>("text", "What somebody said, from Listen"),
    BT::InputPort<std::string>("words", "The words, separated by ;"),
  };
}

BT::NodeStatus HasWord::tick()
{
  const auto words = getInput<std::string>("words");
  if (!words) {
    throw BT::RuntimeError{"HasWord: ", words.error()};
  }
  const auto text = getInput<std::string>("text").value_or("");
  return hasAnyWord(text, *words) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace justina_bt_nodes
