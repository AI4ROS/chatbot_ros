// Copyright (C) 2026 Miguel Ángel González Santamarta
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

#ifndef CHATBOT_ROS__TEXT__IDENTITY_FILTER_HPP_
#define CHATBOT_ROS__TEXT__IDENTITY_FILTER_HPP_

#include <string>
#include <vector>

namespace chatbot_ros {
namespace text {

/// Detects spoken sentences where the model describes its own identity,
/// model family, provider or technology instead of answering as the robot.
class IdentityFilter {
public:
  explicit IdentityFilter(std::vector<std::string> blocked_phrases = {});

  /// True when the sentence contains any configured blocked phrase,
  /// ignoring case.
  bool is_blocked(const std::string &sentence) const;

  /// Splits text into sentences and returns only the non-blocked ones.
  std::vector<std::string> filter(const std::string &text) const;

private:
  std::vector<std::string> blocked_phrases_;
};

} // namespace text
} // namespace chatbot_ros

#endif // CHATBOT_ROS__TEXT__IDENTITY_FILTER_HPP_
