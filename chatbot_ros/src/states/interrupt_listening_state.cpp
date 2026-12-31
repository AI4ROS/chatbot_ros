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

#include "chatbot_ros/states/interrupt_listening_state.hpp"

#include <chrono>
#include <functional>
#include <thread>
#include <utility>

#include "yasmin_ros/basic_outcomes.hpp"

using namespace std::chrono_literals;

namespace chatbot_ros {

const char *const EMPTY_TRANSCRIPT_OUTCOME = "empty_transcript";

namespace {
/// Maximum consecutive STT failures before giving up for this cycle.
constexpr int kMaxFailures = 3;
constexpr auto kRetryDelay = 100ms;
/// Small pause before listening again after noise or an echo, so a
/// misbehaving STT stream cannot turn into a busy loop.
constexpr auto kNoiseRetryDelay = 100ms;
} // namespace

InterruptListeningState::InterruptListeningState(
    const ChatbotConfig &config, EchoGuard::SharedPtr echo_guard)
    : yasmin_ros::ActionState<audio_common_msgs::action::STT>(
          "/tinyasr/listen",
          std::bind(&InterruptListeningState::create_goal_handler, this,
                    std::placeholders::_1),
          yasmin::Outcomes{EMPTY_TRANSCRIPT_OUTCOME},
          std::bind(&InterruptListeningState::result_handler, this,
                    std::placeholders::_1, std::placeholders::_2)),
      config_(config), echo_guard_(std::move(echo_guard)),
      filter_(config.stt_ignored_phrases) {
  this->speech_started_subscription_ =
      this->node_->create_subscription<std_msgs::msg::Empty>(
          this->config_.interrupt_vad_started_topic, 10,
          std::bind(&InterruptListeningState::speech_started_callback, this,
                    std::placeholders::_1));
}

void InterruptListeningState::set_interrupt_callback(
    InterruptCallback callback) {
  this->interrupt_callback_ = std::move(callback);
}

void InterruptListeningState::stop() {
  this->stop_requested_.store(true);
  this->cancel_state();
}

void InterruptListeningState::reset_for_new_cycle() {
  this->stop_requested_.store(false);
  this->interrupt_callback_invoked_.store(false);
  this->last_transcript_.clear();
}

std::string InterruptListeningState::finish_without_transcript(
    yasmin::Blackboard::SharedPtr blackboard) {
  // Clear any previous turn's transcript so retry handling does not mistake
  // it for a valid request.
  blackboard->set<std::string>("stt", "");
  return EMPTY_TRANSCRIPT_OUTCOME;
}

void InterruptListeningState::speech_started_callback(
    const std_msgs::msg::Empty::SharedPtr message) {
  (void)message;
  if (!this->listening_.load() || this->stop_requested_.load() ||
      this->is_canceled()) {
    return;
  }
  RCLCPP_INFO(this->node_->get_logger(),
              "User speech started, canceling response early");
  this->request_interrupt();
}

void InterruptListeningState::request_interrupt() {
  if (this->interrupt_callback_invoked_.exchange(true)) {
    return;
  }
  if (this->interrupt_callback_) {
    this->interrupt_callback_();
  }
}

audio_common_msgs::action::STT::Goal
InterruptListeningState::create_goal_handler(
    yasmin::Blackboard::SharedPtr blackboard) {
  (void)blackboard;
  audio_common_msgs::action::STT::Goal goal;
  goal.prompt = this->config_.stt_prompt;
  return goal;
}

std::string InterruptListeningState::result_handler(
    yasmin::Blackboard::SharedPtr blackboard,
    audio_common_msgs::action::STT::Result::SharedPtr result) {
  (void)blackboard;
  this->last_transcript_ = result->transcription.text;
  return yasmin_ros::basic_outcomes::SUCCEED;
}

std::string
InterruptListeningState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  int failures = 0;

  // Speech-start events only apply while this state is listening. The
  // subscription stays alive for the lifetime of the state, so ignore events
  // from other phases of the conversation.
  struct ListeningGuard {
    explicit ListeningGuard(std::atomic<bool> &listening)
        : listening(listening) {
      this->listening.store(true);
    }
    ~ListeningGuard() { this->listening.store(false); }
    std::atomic<bool> &listening;
  } listening_guard(this->listening_);

  while (true) {
    if (this->stop_requested_.load() || this->is_canceled()) {
      return yasmin_ros::basic_outcomes::CANCEL;
    }

    const std::string outcome =
        yasmin_ros::ActionState<audio_common_msgs::action::STT>::execute(
            blackboard);

    if (this->stop_requested_.load() || this->is_canceled()) {
      return yasmin_ros::basic_outcomes::CANCEL;
    }

    if (outcome != yasmin_ros::basic_outcomes::SUCCEED) {
      // Never abort the whole response because the listener failed. If the
      // response was already interrupted, fall back to a retry message
      // instead of silently ending the conversation.
      if (++failures >= kMaxFailures) {
        RCLCPP_WARN(this->node_->get_logger(),
                    "Interrupt listener failed %d times, giving up for this "
                    "response",
                    failures);
        if (this->interrupt_callback_invoked_.load()) {
          return this->finish_without_transcript(blackboard);
        }
        return yasmin_ros::basic_outcomes::CANCEL;
      }
      std::this_thread::sleep_for(kRetryDelay);
      continue;
    }
    failures = 0;

    const std::string transcript =
        this->filter_.clean_or_empty(this->last_transcript_);
    if (transcript.empty()) {
      RCLCPP_DEBUG(this->node_->get_logger(),
                   "Interrupt listener ignored non-speech transcript '%s'",
                   this->last_transcript_.c_str());
      if (this->interrupt_callback_invoked_.load()) {
        RCLCPP_INFO(this->node_->get_logger(),
                    "Interruption produced no usable transcription");
        return this->finish_without_transcript(blackboard);
      }
      std::this_thread::sleep_for(kNoiseRetryDelay);
      continue;
    }

    if (this->echo_guard_ &&
        this->echo_guard_->is_echo(transcript,
                                   this->config_.interrupt_similarity_threshold,
                                   this->config_.interrupt_always_words)) {
      RCLCPP_DEBUG(this->node_->get_logger(),
                   "Ignoring echo of the robot's own voice: '%s'",
                   transcript.c_str());
      if (this->interrupt_callback_invoked_.load()) {
        // Speech-start already canceled the response, so do not leave the
        // conversation waiting for another utterance.
        return this->finish_without_transcript(blackboard);
      }
      std::this_thread::sleep_for(kNoiseRetryDelay);
      continue;
    }

    RCLCPP_INFO(this->node_->get_logger(), "User interrupted with: '%s'",
                transcript.c_str());
    blackboard->set<std::string>("stt", transcript);
    // If no speech-start event arrived (for example when the VAD is from an
    // older version), still cancel here once the transcript is available.
    this->request_interrupt();
    return yasmin_ros::basic_outcomes::SUCCEED;
  }
}

} // namespace chatbot_ros
