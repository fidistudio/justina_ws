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
enum class RememberResult
{
  Added,
  Updated,  // same name, same face
  Renamed,  // the face was there with another name, which is gone
  NameTaken,  // somebody else has that name; nothing changed
  Invalid,  // it takes a name and a face that is not all zeros
};

/// The people of this test. A name is one person and a face is one name.
class PersonRegistry
{
public:
  /// Below minScore, a face belongs to nobody of the registry. To change the
  /// name of somebody, the face must reach minRenameScore: a mistake there
  /// would take the name from another person.
  PersonRegistry(float minScore, float minRenameScore);

  /// Adds a person, or updates the one with that face. An empty role, drink
  /// or description keeps the one it had.
  [[nodiscard]] RememberResult remember(RegisteredPerson person);

  /// Finds the person whose face is the most similar; std::nullopt if nobody
  /// is similar enough. Skips the embeddings of another model (another size).
  [[nodiscard]] std::optional<PersonMatch> match(const std::vector<float> & faceEmbedding) const;

  /// The person with that name; std::nullopt if there is none.
  [[nodiscard]] std::optional<RegisteredPerson> find(const std::string & id) const;

  /// Forgets everybody and tells how many they were.
  std::size_t clear() noexcept;

private:
  /// Replaces the person with that id, who must be there.
  void update(const std::string & id, RegisteredPerson person);

  float m_minScore;
  float m_minRenameScore;
  std::vector<RegisteredPerson> m_people;
};

}  // namespace justina_knowledge

#endif  // JUSTINA_KNOWLEDGE__PERSON_REGISTRY_HPP_
