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

#include "chatbot_ros/text/identity_filter.hpp"

#include <algorithm>
#include <cctype>
#include <utility>

namespace chatbot_ros {
namespace text {

namespace {

std::string lower_ascii(const std::string &text) {
  std::string result = text;
  std::transform(result.begin(), result.end(), result.begin(),
                 [](unsigned char c) {
                   return static_cast<char>(std::tolower(c));
                 });
  return result;
}

std::string trim(const std::string &text) {
  const std::string whitespace = " \t\n\r\f\v";
  const std::size_t begin = text.find_first_not_of(whitespace);
  if (begin == std::string::npos) {
    return "";
  }
  const std::size_t end = text.find_last_not_of(whitespace);
  return text.substr(begin, end - begin + 1);
}

std::vector<std::string> split_sentences(const std::string &text) {
  std::vector<std::string> sentences;
  std::string current;
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    current += c;
    if (c != '.' && c != '!' && c != '?') {
      continue;
    }
    const bool boundary =
        i + 1 == text.size() ||
        std::isspace(static_cast<unsigned char>(text[i + 1]));
    if (!boundary) {
      continue;
    }
    std::string sentence = trim(current);
    if (!sentence.empty()) {
      sentences.push_back(std::move(sentence));
    }
    current.clear();
  }
  std::string sentence = trim(current);
  if (!sentence.empty()) {
    sentences.push_back(std::move(sentence));
  }
  return sentences;
}

} // namespace

IdentityFilter::IdentityFilter(std::vector<std::string> blocked_phrases)
    : blocked_phrases_(std::move(blocked_phrases)) {}

bool IdentityFilter::is_blocked(const std::string &sentence) const {
  const std::string lower_sentence = lower_ascii(sentence);
  for (const std::string &phrase : this->blocked_phrases_) {
    const std::string lower_phrase = lower_ascii(trim(phrase));
    if (!lower_phrase.empty() &&
        lower_sentence.find(lower_phrase) != std::string::npos) {
      return true;
    }
  }
  return false;
}

std::vector<std::string> IdentityFilter::filter(
    const std::string &text) const {
  std::vector<std::string> kept;
  for (std::string &sentence : split_sentences(text)) {
    if (!this->is_blocked(sentence)) {
      kept.push_back(std::move(sentence));
    }
  }
  return kept;
}

} // namespace text
} // namespace chatbot_ros
