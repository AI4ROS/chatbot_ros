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

#ifndef CHATBOT_ROS__BACKCHANNEL_CONTROLLER_HPP_
#define CHATBOT_ROS__BACKCHANNEL_CONTROLLER_HPP_

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "audio_common_msgs/action/tts.hpp"
#include "audio_common_msgs/msg/audio_stamped.hpp"
#include "chatbot_ros/chatbot_config.hpp"
#include "chatbot_ros/echo_guard.hpp"

namespace chatbot_ros {

/// Speaks short backchannel phrases while the user's speech is being
/// transcribed and the first response sentence is being generated.
///
/// The controller subscribes to the Silero VAD topic: a message there marks
/// the end of the user's utterance, which is the moment the backchannel
/// starts. It keeps speaking phrases at `backchannel_interval` until `stop()`
/// is called, which happens as soon as the first response sentence is ready.
/// Stopping lets an in-flight phrase finish so it is not cut mid-word.
/// Phrases are registered with the echo guard so the interrupt listener does
/// not mistake them for the user's own voice.
class BackchannelController {
public:
  using SharedPtr = std::shared_ptr<BackchannelController>;
  using TtsGoalHandle =
      rclcpp_action::ClientGoalHandle<audio_common_msgs::action::TTS>;

  BackchannelController(const ChatbotConfig &config,
                        EchoGuard::SharedPtr echo_guard,
                        rclcpp::Node::SharedPtr node);

  ~BackchannelController();

  /// Enables the backchannel for a new listening turn.
  void arm();

  /// Stops starting new phrases and lets an in-flight phrase finish. Safe to
  /// call multiple times and from any thread.
  void stop();

  /// Like `stop()` but also waits for the worker thread and any in-flight
  /// phrase to finish. Must not be called from an executor callback (the
  /// worker needs the executor to receive the TTS result).
  void stop_and_wait();

private:
  void
  vad_callback(const audio_common_msgs::msg::AudioStamped::SharedPtr message);

  void run();

  bool speak(const std::string &phrase);

  void cancel_current_goal();

  std::string next_phrase();

  ChatbotConfig config_;
  EchoGuard::SharedPtr echo_guard_;
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<audio_common_msgs::action::TTS>::SharedPtr tts_client_;
  rclcpp::Subscription<audio_common_msgs::msg::AudioStamped>::SharedPtr
      vad_subscription_;

  /// Serializes arming/stopping with the worker so no new phrase can be
  /// sent after `stop()` returns.
  std::mutex mutex_;
  std::condition_variable wait_condition_;
  std::thread worker_;
  std::atomic<bool> armed_{false};
  std::atomic<bool> stop_requested_{true};
  std::size_t phrase_index_{0};

  std::mutex goal_mutex_;
  std::shared_ptr<TtsGoalHandle> current_goal_;
};

} // namespace chatbot_ros

#endif // CHATBOT_ROS__BACKCHANNEL_CONTROLLER_HPP_
