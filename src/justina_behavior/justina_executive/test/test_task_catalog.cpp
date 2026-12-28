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

#include <gtest/gtest.h>

#include <filesystem>
#include <stdexcept>
#include <string>
#include <tuple>

#include "justina_executive/task_catalog.hpp"
#include "nlohmann/json.hpp"

using justina_executive::TaskCatalog;
using justina_executive::TaskSpec;

namespace
{

TaskSpec bring()
{
  return {
    .name = "BringObject",
    .description = "Take an object to another place.",
    .narration = "take the {object}[ from the {source}] to the {destination}",
    .args = {{"object", "object"}, {"source", "location", true}, {"destination", "location"}},
    .examples = {{"take the coke to the desk", {{"object", "coke"}, {"destination", "desk"}}}}};
}

}  // namespace

TEST(TaskCatalog, ReadsTheFileOfTheExecutive)
{
  const auto catalog = TaskCatalog::fromYaml(TASKS_FILE);
  const auto * task = catalog.find("BringObject");
  ASSERT_NE(task, nullptr);
  ASSERT_EQ(task->args.size(), 3U);
  EXPECT_EQ(task->args[1].name, "source");
  EXPECT_TRUE(task->args[1].isOptional);
  EXPECT_FALSE(task->args[2].isOptional);
  EXPECT_FALSE(task->examples.empty());
  EXPECT_EQ(catalog.find("WashDishes"), nullptr);
}

TEST(TaskCatalog, SchemaKeepsTheOrderOfTheArguments)
{
  const auto schema = nlohmann::ordered_json::parse(TaskCatalog{{bring()}}.toJsonSchema());
  ASSERT_EQ(schema.size(), 1U);
  EXPECT_EQ(schema[0]["name"], "BringObject");
  const auto & parameters = schema[0]["parameters"];
  EXPECT_EQ(parameters["properties"].begin().key(), "object");
  EXPECT_EQ(parameters["properties"]["source"]["kind"], "location");
  EXPECT_EQ(parameters["required"], (nlohmann::ordered_json{"object", "destination"}));
  EXPECT_EQ(schema[0]["examples"][0]["args"]["object"], "coke");
}

TEST(TaskCatalog, HidesDisabledTasks)
{
  auto task = bring();
  task.isEnabled = false;
  const TaskCatalog catalog{{task}};
  EXPECT_EQ(catalog.toJsonSchema(), "[]");
  EXPECT_EQ(catalog.find("BringObject"), nullptr);
}

TEST(TaskCatalog, RejectsMistakes)
{
  auto unknownKind = bring();
  unknownKind.args[0].kind = "color";
  EXPECT_THROW(TaskCatalog{{unknownKind}}, std::invalid_argument);

  auto missingArg = bring();
  missingArg.examples[0].args.erase("destination");
  EXPECT_THROW(TaskCatalog{{missingArg}}, std::invalid_argument);

  auto extraArg = bring();
  extraArg.examples[0].args["color"] = "red";
  EXPECT_THROW(TaskCatalog{{extraArg}}, std::invalid_argument);

  TaskSpec surfaceForNothing{
    .name = "GoTo", .narration = "go to the {location}", .args = {{"location", "location"}}};
  surfaceForNothing.args[0].needsSurface = true;
  EXPECT_THROW(TaskCatalog{{surfaceForNothing}}, std::invalid_argument);

  auto unknownInNarration = bring();
  unknownInNarration.narration = "take the {thing}";
  EXPECT_THROW(TaskCatalog{{unknownInNarration}}, std::invalid_argument);

  EXPECT_THROW(std::ignore = TaskCatalog::fromYaml("missing.yaml"), std::invalid_argument);
}
