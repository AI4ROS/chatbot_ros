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

#include "chatbot_ros/backchannel_controller.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <exception>
#include <utility>

using namespace std::chrono_literals;

namespace chatbot_ros {

namespace {
constexpr auto kPollPeriod = 100ms;
/// Minimum gap between phrases, so a zero interval cannot spin the thread.
constexpr double kMinIntervalSeconds = 0.01;

/// Text handed to the TTS engine for a backchannel phrase. Letter-by-letter
/// phonemizers read "mmm" as the letter M repeated ("em em em"); "hmm" is
/// phonemized as a single nasal interjection.
std::string tts_text_for(const std::string &phrase) {
  std::string lower = phrase;
  std::transform(lower.begin(), lower.end(), lower.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  if (lower == "mmm") {
    return "hmm";
  }
  return phrase;
}
} // namespace

BackchannelController::BackchannelController(const ChatbotConfig &config,
                                             EchoGuard::SharedPtr echo_guard,
                                             rclcpp::Node::SharedPtr node)
    : config_(config), echo_guard_(std::move(echo_guard)),
      node_(std::move(node)) {

  if (!this->config_.backchannel_enabled) {
    return;
  }

  this->tts_client_ =
      rclcpp_action::create_client<audio_common_msgs::action::TTS>(this->node_,
                                                                   "/say");

  this->vad_subscription_ =
      this->node_->create_subscription<audio_common_msgs::msg::AudioStamped>(
          this->config_.backchannel_vad_topic, 10,
          std::bind(&BackchannelController::vad_callback, this,
                    std::placeholders::_1));
}

BackchannelController::~BackchannelController() { this->stop_and_wait(); }

void BackchannelController::arm() {
  if (!this->config_.backchannel_enabled) {
    return;
  }

  // Make sure a previous turn's worker has fully exited before arming.
  this->stop_and_wait();

  std::lock_guard<std::mutex> lock(this->mutex_);
  this->armed_.store(true);
  this->stop_requested_.store(false);
  this->phrase_index_ = 0;
}

void BackchannelController::stop() {
  this->armed_.store(false);
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->stop_requested_.store(true);
  }
  this->wait_condition_.notify_all();
}

void BackchannelController::stop_and_wait() {
  this->stop();
  if (this->worker_.joinable() &&
      std::this_thread::get_id() != this->worker_.get_id()) {
    this->worker_.join();
  }
}

void BackchannelController::vad_callback(
    const audio_common_msgs::msg::AudioStamped::SharedPtr message) {
  (void)message;

  if (!this->armed_.load()) {
    return;
  }

  std::lock_guard<std::mutex> lock(this->mutex_);
  // A worker that is still alive is already speaking for this turn.
  if (this->worker_.joinable()) {
    return;
  }
  this->stop_requested_.store(false);
  this->worker_ = std::thread(&BackchannelController::run, this);
}

void BackchannelController::run() {
  while (!this->stop_requested_.load() && rclcpp::ok()) {
    const std::string phrase = this->next_phrase();
    if (phrase.empty() || !this->speak(phrase)) {
      break;
    }

    std::unique_lock<std::mutex> lock(this->mutex_);
    const double interval =
        std::max(this->config_.backchannel_interval, kMinIntervalSeconds);
    if (this->wait_condition_.wait_for(
            lock, std::chrono::duration<double>(interval),
            [this]() { return this->stop_requested_.load(); })) {
      break;
    }
  }
}

std::string BackchannelController::next_phrase() {
  std::lock_guard<std::mutex> lock(this->mutex_);
  if (this->config_.backchannel_phrases.empty()) {
    return "";
  }
  const std::size_t index =
      this->phrase_index_ % this->config_.backchannel_phrases.size();
  ++this->phrase_index_;
  return this->config_.backchannel_phrases[index];
}

bool BackchannelController::speak(const std::string &phrase) {
  if (phrase.empty()) {
    return true;
  }

  const std::string tts_text = tts_text_for(phrase);

  // Register the phrase before it plays so the interrupt listener can
  // recognize the echo of the backchannel as the robot's own voice. The
  // echo guard must track the text that is actually synthesized.
  if (this->echo_guard_) {
    this->echo_guard_->add_spoken_sentence(tts_text);
    this->echo_guard_->set_speaking(true);
  }

  struct SpeakingGuard {
    explicit SpeakingGuard(const EchoGuard::SharedPtr &guard) : guard(guard) {}
    ~SpeakingGuard() {
      if (this->guard) {
        this->guard->set_speaking(false);
      }
    }
    EchoGuard::SharedPtr guard;
  } speaking_guard(this->echo_guard_);

  while (!this->tts_client_->wait_for_action_server(kPollPeriod)) {
    if (!rclcpp::ok() || this->stop_requested_.load()) {
      return false;
    }
  }

  audio_common_msgs::action::TTS::Goal goal;
  goal.text = tts_text;

  std::shared_future<std::shared_ptr<TtsGoalHandle>> goal_handle_future;
  {
    // The send and the stop flag are checked under the same lock so that,
    // once stop() returns, no new phrase can be sent to the TTS server.
    std::lock_guard<std::mutex> lock(this->mutex_);
    if (this->stop_requested_.load()) {
      return false;
    }
    goal_handle_future = this->tts_client_->async_send_goal(goal);
  }

  while (goal_handle_future.wait_for(kPollPeriod) !=
         std::future_status::ready) {
    if (!rclcpp::ok()) {
      if (goal_handle_future.wait_for(1s) == std::future_status::ready) {
        std::shared_ptr<TtsGoalHandle> handle = goal_handle_future.get();
        if (handle) {
          std::lock_guard<std::mutex> lock(this->goal_mutex_);
          this->current_goal_ = handle;
        }
        this->cancel_current_goal();
      }
      return false;
    }
  }

  std::shared_ptr<TtsGoalHandle> goal_handle = goal_handle_future.get();
  if (!goal_handle) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(this->goal_mutex_);
    this->current_goal_ = goal_handle;
  }

  // Once a phrase has been sent, let it finish even if stop() was called:
  // stopping only prevents new phrases from being started.
  auto result_future = this->tts_client_->async_get_result(goal_handle);
  while (result_future.wait_for(kPollPeriod) != std::future_status::ready) {
    if (!rclcpp::ok()) {
      this->cancel_current_goal();
      return false;
    }
  }

  auto wrapped_result = result_future.get();
  {
    std::lock_guard<std::mutex> lock(this->goal_mutex_);
    this->current_goal_.reset();
  }

  // A canceled goal means the response took over or the turn was stopped.
  return wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED;
}

void BackchannelController::cancel_current_goal() {
  std::shared_ptr<TtsGoalHandle> goal;
  {
    std::lock_guard<std::mutex> lock(this->goal_mutex_);
    goal = this->current_goal_;
    this->current_goal_.reset();
  }
  if (!goal) {
    return;
  }
  try {
    this->tts_client_->async_cancel_goal(goal);
  } catch (const std::exception &e) {
    RCLCPP_DEBUG(this->node_->get_logger(), "Could not cancel TTS goal: %s",
                 e.what());
  }
}

} // namespace chatbot_ros
