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

#include "justina_knowledge/person_registry.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

namespace justina_knowledge
{

namespace
{

float dot(const std::vector<float> & a, const std::vector<float> & b)
{
  return std::inner_product(a.begin(), a.end(), b.begin(), 0.0F);
}

// The cosine of the angle between two embeddings of the same size.
float similarity(const std::vector<float> & a, const std::vector<float> & b)
{
  const float norms = std::sqrt(dot(a, a) * dot(b, b));
  return norms > 0.0F ? dot(a, b) / norms : 0.0F;
}

void keepIfEmpty(std::string & value, std::string & previous)
{
  if (value.empty()) {
    value = std::move(previous);
  }
}

}  // namespace

PersonRegistry::PersonRegistry(float minScore, float minRenameScore)
: m_minScore{minScore}, m_minRenameScore{minRenameScore}
{
}

RememberResult PersonRegistry::remember(RegisteredPerson person)
{
  const bool hasFace = std::ranges::any_of(
    person.faceEmbedding, [](float value) {return value != 0.0F;});
  if (person.id.empty() || !hasFace) {
    return RememberResult::Invalid;
  }
  const auto sameFace = match(person.faceEmbedding);
  if (sameFace && sameFace->id == person.id) {
    update(sameFace->id, std::move(person));
    return RememberResult::Updated;
  }
  if (find(person.id)) {
    return RememberResult::NameTaken;
  }
  if (sameFace && sameFace->score >= m_minRenameScore) {
    update(sameFace->id, std::move(person));
    return RememberResult::Renamed;
  }
  m_people.push_back(std::move(person));
  return RememberResult::Added;
}

std::optional<PersonMatch> PersonRegistry::match(const std::vector<float> & faceEmbedding) const
{
  std::optional<PersonMatch> best;
  for (const auto & person : m_people) {
    if (person.faceEmbedding.size() != faceEmbedding.size()) {
      continue;
    }
    const float score = similarity(person.faceEmbedding, faceEmbedding);
    if (score >= m_minScore && (!best || score > best->score)) {
      best = PersonMatch{person.id, score};
    }
  }
  return best;
}

std::optional<RegisteredPerson> PersonRegistry::find(const std::string & id) const
{
  const auto person = std::ranges::find(m_people, id, &RegisteredPerson::id);
  return person == m_people.end() ? std::nullopt : std::optional{*person};
}

std::size_t PersonRegistry::clear() noexcept
{
  const auto count = m_people.size();
  m_people.clear();
  return count;
}

void PersonRegistry::update(const std::string & id, RegisteredPerson person)
{
  const auto known = std::ranges::find(m_people, id, &RegisteredPerson::id);
  keepIfEmpty(person.role, known->role);
  keepIfEmpty(person.favoriteDrink, known->favoriteDrink);
  keepIfEmpty(person.description, known->description);
  *known = std::move(person);
}

}  // namespace justina_knowledge
