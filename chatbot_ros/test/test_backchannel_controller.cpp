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

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "audio_common_msgs/action/tts.hpp"
#include "audio_common_msgs/msg/audio_stamped.hpp"
#include "chatbot_ros/backchannel_controller.hpp"
#include "chatbot_ros/chatbot_config.hpp"
#include "chatbot_ros/echo_guard.hpp"

using namespace std::chrono_literals;
using TTS = audio_common_msgs::action::TTS;

class StubTtsServer {
public:
  StubTtsServer(const rclcpp::Node::SharedPtr &node,
                std::chrono::milliseconds delay = 0ms)
      : delay_(delay) {
    this->group_ =
        node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    this->server_ = rclcpp_action::create_server<TTS>(
        node, "/say",
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const TTS::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<TTS>>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](
            std::shared_ptr<rclcpp_action::ServerGoalHandle<TTS>> goal_handle) {
          {
            std::lock_guard<std::mutex> lock(this->mutex_);
            this->spoken_texts_.push_back(goal_handle->get_goal()->text);
          }
          const auto deadline = std::chrono::steady_clock::now() + this->delay_;
          while (std::chrono::steady_clock::now() < deadline) {
            if (goal_handle->is_canceling()) {
              std::lock_guard<std::mutex> lock(this->mutex_);
              this->canceled_count_++;
              auto result = std::make_shared<TTS::Result>();
              result->text = goal_handle->get_goal()->text;
              goal_handle->canceled(result);
              return;
            }
            std::this_thread::sleep_for(20ms);
          }
          auto result = std::make_shared<TTS::Result>();
          result->text = goal_handle->get_goal()->text;
          {
            std::lock_guard<std::mutex> lock(this->mutex_);
            this->completed_count_++;
          }
          goal_handle->succeed(result);
        },
        rcl_action_server_get_default_options(), this->group_);
  }

  std::vector<std::string> get_spoken_texts() {
    std::lock_guard<std::mutex> lock(this->mutex_);
    return this->spoken_texts_;
  }

  int get_canceled_count() {
    std::lock_guard<std::mutex> lock(this->mutex_);
    return this->canceled_count_;
  }

  int get_completed_count() {
    std::lock_guard<std::mutex> lock(this->mutex_);
    return this->completed_count_;
  }

private:
  rclcpp_action::Server<TTS>::SharedPtr server_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::chrono::milliseconds delay_;
  std::mutex mutex_;
  std::vector<std::string> spoken_texts_;
  int canceled_count_{0};
  int completed_count_{0};
};

class BackchannelControllerTest : public ::testing::Test {
protected:
  void SetUp() override {
    this->server_node_ =
        std::make_shared<rclcpp::Node>("backchannel_test_stub_servers");
    this->client_node_ =
        std::make_shared<rclcpp::Node>("backchannel_test_client");
    this->executor_ =
        std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    this->executor_->add_node(this->server_node_);
    this->executor_->add_node(this->client_node_);
    this->spin_thread_ = std::thread([this]() { this->executor_->spin(); });
  }

  void TearDown() override {
    this->controller_.reset();
    this->executor_->cancel();
    if (this->spin_thread_.joinable()) {
      this->spin_thread_.join();
    }
    this->tts_server_.reset();
    this->executor_.reset();
    this->client_node_.reset();
    this->server_node_.reset();
  }

  void make_tts_server(std::chrono::milliseconds delay = 0ms) {
    this->tts_server_ =
        std::make_shared<StubTtsServer>(this->server_node_, delay);
  }

  void make_controller(const chatbot_ros::ChatbotConfig &config) {
    this->guard_ = std::make_shared<chatbot_ros::EchoGuard>();
    this->controller_ = std::make_shared<chatbot_ros::BackchannelController>(
        config, this->guard_, this->client_node_);
  }

  void publish_vad() {
    if (!this->vad_publisher_) {
      this->vad_publisher_ =
          this->server_node_
              ->create_publisher<audio_common_msgs::msg::AudioStamped>(
                  "/tinyasr/vad", 10);
    }
    audio_common_msgs::msg::AudioStamped message;
    message.audio.audio_data.float32_data = {0.0F, 0.0F};
    this->vad_publisher_->publish(message);
  }

  /// Publishes a VAD message every 50 ms until the predicate is true or the
  /// timeout expires. Returns whether the predicate became true.
  bool publish_vad_until(std::function<bool()> predicate,
                         std::chrono::milliseconds timeout = 3s) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      this->publish_vad();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(50ms);
    }
    return predicate();
  }

  chatbot_ros::ChatbotConfig backchannel_config() {
    chatbot_ros::ChatbotConfig config;
    config.backchannel_enabled = true;
    config.backchannel_phrases = {"hmm", "uh-huh"};
    config.backchannel_interval = 0.05;
    return config;
  }

  rclcpp::Node::SharedPtr server_node_;
  rclcpp::Node::SharedPtr client_node_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::shared_ptr<StubTtsServer> tts_server_;
  chatbot_ros::EchoGuard::SharedPtr guard_;
  chatbot_ros::BackchannelController::SharedPtr controller_;
  rclcpp::Publisher<audio_common_msgs::msg::AudioStamped>::SharedPtr
      vad_publisher_;
};

TEST_F(BackchannelControllerTest, SpeaksAfterUserStopsWhenArmed) {
  this->make_tts_server();
  this->make_controller(this->backchannel_config());

  this->controller_->arm();
  ASSERT_TRUE(this->publish_vad_until(
      [this]() { return !this->tts_server_->get_spoken_texts().empty(); }));

  const auto spoken = this->tts_server_->get_spoken_texts();
  ASSERT_FALSE(spoken.empty());
  EXPECT_EQ(spoken[0], "hmm");
}

TEST_F(BackchannelControllerTest, RepeatsPhrasesWhileResponseIsNotReady) {
  this->make_tts_server();
  this->make_controller(this->backchannel_config());

  this->controller_->arm();
  ASSERT_TRUE(this->publish_vad_until(
      [this]() { return this->tts_server_->get_spoken_texts().size() >= 2; }));

  const auto spoken = this->tts_server_->get_spoken_texts();
  ASSERT_GE(spoken.size(), 2u);
  EXPECT_EQ(spoken[0], "hmm");
  EXPECT_EQ(spoken[1], "uh-huh");
}

TEST_F(BackchannelControllerTest, SilentWhenNotArmed) {
  this->make_tts_server();
  this->make_controller(this->backchannel_config());

  this->publish_vad();
  std::this_thread::sleep_for(300ms);

  EXPECT_TRUE(this->tts_server_->get_spoken_texts().empty());
}

TEST_F(BackchannelControllerTest, SilentWhenDisabled) {
  this->make_tts_server();
  chatbot_ros::ChatbotConfig config = this->backchannel_config();
  config.backchannel_enabled = false;
  this->make_controller(config);

  this->controller_->arm();
  this->publish_vad();
  std::this_thread::sleep_for(300ms);

  EXPECT_TRUE(this->tts_server_->get_spoken_texts().empty());
}

TEST_F(BackchannelControllerTest, StopsSpeakingWhenStopped) {
  this->make_tts_server();
  this->make_controller(this->backchannel_config());

  this->controller_->arm();
  ASSERT_TRUE(this->publish_vad_until(
      [this]() { return !this->tts_server_->get_spoken_texts().empty(); }));

  this->controller_->stop();
  const std::size_t count = this->tts_server_->get_spoken_texts().size();
  std::this_thread::sleep_for(300ms);

  EXPECT_EQ(this->tts_server_->get_spoken_texts().size(), count);
}

TEST_F(BackchannelControllerTest, StopLetsInFlightPhraseFinish) {
  this->make_tts_server(500ms);
  this->make_controller(this->backchannel_config());

  this->controller_->arm();
  ASSERT_TRUE(this->publish_vad_until(
      [this]() { return !this->tts_server_->get_spoken_texts().empty(); }));

  this->controller_->stop();
  this->controller_->stop_and_wait();

  // Stopping must not cut the phrase that is already being spoken.
  EXPECT_EQ(this->tts_server_->get_canceled_count(), 0);
  EXPECT_EQ(this->tts_server_->get_completed_count(), 1);
}

TEST_F(BackchannelControllerTest, SpeaksSpeakableTextForMmm) {
  this->make_tts_server();
  chatbot_ros::ChatbotConfig config = this->backchannel_config();
  config.backchannel_phrases = {"mmm"};
  this->make_controller(config);

  this->controller_->arm();
  ASSERT_TRUE(this->publish_vad_until(
      [this]() { return !this->tts_server_->get_spoken_texts().empty(); }));
  this->controller_->stop_and_wait();

  const auto spoken = this->tts_server_->get_spoken_texts();
  ASSERT_EQ(spoken.size(), 1u);
  EXPECT_EQ(spoken[0], "hmm");
  // The echo guard must match what the TTS actually spoke.
  EXPECT_TRUE(this->guard_->is_echo("hmm", 0.8));
  EXPECT_FALSE(this->guard_->is_echo("mmm", 0.8));
}

TEST_F(BackchannelControllerTest, RegistersPhraseAsEcho) {
  this->make_tts_server();
  this->make_controller(this->backchannel_config());

  this->controller_->arm();
  ASSERT_TRUE(this->publish_vad_until(
      [this]() { return !this->tts_server_->get_spoken_texts().empty(); }));

  EXPECT_TRUE(this->guard_->is_echo("hmm", 0.8));
}

int main(int argc, char **argv) {
  if (getenv("ROS_DOMAIN_ID") == nullptr) {
    const int domain_id = 1 + (static_cast<int>(getpid()) % 229);
    setenv("ROS_DOMAIN_ID", std::to_string(domain_id).c_str(), 1);
  }
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
