// Copyright (C) 2023 Miguel Ángel González Santamarta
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

#ifndef CHATBOT_ROS__CHATBOT_CONFIG_HPP_
#define CHATBOT_ROS__CHATBOT_CONFIG_HPP_

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace chatbot_ros {

/// Runtime configuration of the chatbot, loaded from ROS 2 parameters.
///
/// Every field has a sensible default so the chatbot can also be used
/// programmatically (e.g. from tests) without a parameter server.
struct ChatbotConfig {
  ChatbotConfig();

  /// Message spoken when the chatbot starts.
  std::string greeting{"Hi, how can I help you?"};

  /// System prompt sent with every chat completion request. An empty
  /// string disables the system message.
  std::string system_prompt;

  /// Sentences containing any of these phrases describe the underlying model
  /// (its identity, family or provider) and are dropped before TTS.
  std::vector<std::string> identity_blocklist;

  /// Spoken when every generated sentence was filtered out.
  std::string identity_fallback{
      "I'm this robot's friendly assistant. How can I help you?"};

  /// Messages spoken whenever the recognized speech is empty or noise,
  /// picked in round-robin order.
  std::vector<std::string> retry_messages;

  /// Initial prompt passed to TinyASR with every STT request.
  std::string stt_prompt;

  /// Phrases (lower case) that are discarded when they show up as a
  /// transcription, e.g. common speech-recognition hallucinations.
  std::vector<std::string> stt_ignored_phrases;

  /// Default sampling temperature for the chat completions.
  double temperature{0.4};

  /// Maximum number of user/assistant turn pairs sent back to the LLM.
  int history_max_turns{8};

  /// Enable listening for user speech while the chatbot speaks
  /// (barge-in / interruption).
  bool interrupt_enabled{true};

  /// Similarity above which a transcription is considered an echo of the
  /// robot's own voice instead of a real interruption.
  double interrupt_similarity_threshold{0.8};

  /// Command words that always count as a real interruption when they
  /// appear in a short transcription (e.g. "stop").
  std::vector<std::string> interrupt_always_words;

  /// Topic where Silero VAD publishes a message as soon as speech starts.
  /// Used to cancel the response before the transcription is available.
  std::string interrupt_vad_started_topic{"/tinyasr/vad_started"};

  /// Enable short spoken backchannels while the user's speech is being
  /// transcribed and the first response sentence is being generated.
  bool backchannel_enabled{false};

  /// Short phrases spoken as backchannels, picked in round-robin order.
  std::vector<std::string> backchannel_phrases;

  /// Seconds to wait after a backchannel phrase before speaking the next
  /// one if the response is still not ready.
  double backchannel_interval{2.0};

  /// Topic carrying Silero VAD utterances; a message marks the end of the
  /// user's speech and starts the backchannel.
  std::string backchannel_vad_topic{"/tinyasr/vad"};

  /// Enable the embeddings-based long-term memory.
  bool memory_enabled{false};

  /// Name of the llama_ros `GenerateEmbeddings` service.
  std::string memory_service{"/embedding/generate_embeddings"};

  /// JSON file used to persist the long-term memory. Empty selects
  /// `$HOME/.cache/chatbot_ros/memory.json`.
  std::string memory_storage_file;

  /// Number of memories injected into the system prompt.
  int memory_retrieve_k{3};

  /// Minimum cosine similarity for a memory to be retrieved.
  double memory_min_similarity{0.55};

  /// Maximum number of memories kept on disk.
  int memory_max_entries{512};

  /// Builds the configuration from the parameters of a node. Parameters
  /// that are not declared yet are declared with their default value.
  static ChatbotConfig from_node(const rclcpp::Node::SharedPtr &node);
};

/// Default voice-oriented system prompt. Kept short: it is sent on every
/// request and small models follow short prompts more reliably.
const char *default_system_prompt();

/// Default phrases that identify a sentence as model self-description.
std::vector<std::string> default_identity_blocklist();

/// Default messages for a failed transcription attempt.
std::vector<std::string> default_retry_messages();

/// Default list of speech-recognition hallucination phrases to discard.
std::vector<std::string> default_stt_ignored_phrases();

/// Default short backchannel phrases.
std::vector<std::string> default_backchannel_phrases();

} // namespace chatbot_ros

#endif // CHATBOT_ROS__CHATBOT_CONFIG_HPP_
