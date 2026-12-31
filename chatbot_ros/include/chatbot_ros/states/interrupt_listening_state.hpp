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

#ifndef CHATBOT_ROS__STATES__INTERRUPT_LISTENING_STATE_HPP_
#define CHATBOT_ROS__STATES__INTERRUPT_LISTENING_STATE_HPP_

#include <atomic>
#include <functional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>

#include "chatbot_ros/chatbot_config.hpp"
#include "chatbot_ros/echo_guard.hpp"
#include "chatbot_ros/text/transcript_filter.hpp"
#include "audio_common_msgs/action/stt.hpp"
#include "yasmin/blackboard.hpp"
#include "yasmin_ros/action_state.hpp"

namespace chatbot_ros {

/// Outcome returned when an interruption/listening turn ends without a usable
/// transcription, so the state machine can speak a retry message.
extern const char *const EMPTY_TRANSCRIPT_OUTCOME;

/// Listens for user speech while the chatbot is generating and speaking a
/// response. A VAD speech-start event cancels the ongoing response early,
/// before the transcription is ready. When a real utterance is recognized
/// (not noise and not an echo of the robot's own voice) it is written to the
/// `stt` blackboard key and the state finishes so the new request can be
/// answered.
class InterruptListeningState
    : public yasmin_ros::ActionState<audio_common_msgs::action::STT> {
public:
  using InterruptCallback = std::function<void()>;

  explicit InterruptListeningState(
      const ChatbotConfig &config = ChatbotConfig(),
      EchoGuard::SharedPtr echo_guard = nullptr);

  /// Invoked when the user interrupts the response.
  void set_interrupt_callback(InterruptCallback callback);

  /// Stops listening, e.g. because the robot finished speaking normally.
  void stop();

  /// Prepares the state for a new response cycle.
  void reset_for_new_cycle();

  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  audio_common_msgs::action::STT::Goal
  create_goal_handler(yasmin::Blackboard::SharedPtr blackboard);

  std::string
  result_handler(yasmin::Blackboard::SharedPtr blackboard,
                 audio_common_msgs::action::STT::Result::SharedPtr result);

  /// Handles a VAD speech-start event from the audio front end.
  void speech_started_callback(const std_msgs::msg::Empty::SharedPtr message);

  /// Invokes the interruption callback at most once per response cycle.
  void request_interrupt();

  /// Marks the current attempt as having no usable transcript and returns
  /// the outcome that routes to the retry-message flow.
  std::string
  finish_without_transcript(yasmin::Blackboard::SharedPtr blackboard);

  ChatbotConfig config_;
  EchoGuard::SharedPtr echo_guard_;
  text::TranscriptFilter filter_;
  InterruptCallback interrupt_callback_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr
      speech_started_subscription_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> listening_{false};
  std::atomic<bool> interrupt_callback_invoked_{false};
  std::string last_transcript_;
};

} // namespace chatbot_ros

#endif // CHATBOT_ROS__STATES__INTERRUPT_LISTENING_STATE_HPP_
