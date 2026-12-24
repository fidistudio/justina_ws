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

#ifndef JUSTINA_KNOWLEDGE__PERSON_REGISTRY_HPP_
#define JUSTINA_KNOWLEDGE__PERSON_REGISTRY_HPP_

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace justina_knowledge
{

/// Somebody the robot met during the test.
struct RegisteredPerson
{
  std::string id;
  std::string role;  // HOST, GUEST or OPERATOR; empty if none
  std::string favoriteDrink;
  std::string description;
  std::vector<float> faceEmbedding;  // of any length above zero
};

/// Who a face belongs to and how much it looks like the registered one, from
/// -1 to 1.
struct PersonMatch
{
  std::string id;
  float score{};
};

/// The people of the scenario layer: they are new in every test, so they live
/// only in memory and never reach the disk.
class PersonRegistry
{
public:
  /// Below minScore, a face belongs to nobody of the registry.
  explicit PersonRegistry(float minScore);

  /// Adds a person, or replaces the one with the same id. False if the id or
  /// the embedding is empty, or the embedding is all zeros.
  [[nodiscard]] bool remember(RegisteredPerson person);

  /// Finds the person whose face is the most similar; std::nullopt if nobody
  /// is similar enough. Skips the embeddings of another model (another size).
  [[nodiscard]] std::optional<PersonMatch> match(const std::vector<float> & faceEmbedding) const;

  /// Forgets everybody and tells how many they were.
  std::size_t clear() noexcept;

private:
  float m_minScore;
  std::vector<RegisteredPerson> m_people;
};

}  // namespace justina_knowledge

#endif  // JUSTINA_KNOWLEDGE__PERSON_REGISTRY_HPP_
