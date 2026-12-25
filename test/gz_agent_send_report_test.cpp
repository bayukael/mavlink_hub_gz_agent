#include "GzAgent.h"
#include "GzAgentConfig.h"

#include <gtest/gtest.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/transport/Node.hh>
#include <mavlink/common/mavlink.h>
#include <mavlink_endpoint/MavlinkEndpoint.h>
#include <mavlink_endpoint/MavlinkEndpointState.h>
#include <mavlink_endpoint/MavlinkEndpointToken.h>
#include <mavlink_hub_sdk/manager_resource_requester/IManagerResourceRequester.h>
#include <mavlink_hub_sdk/mavlink_endpoint_user/IMavlinkEndpointUser.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace
{
  using pendarlab::sdk::mavlink_hub::GzAgent;
  using pendarlab::sdk::mavlink_hub::GzAgentConfig;
  using pendarlab::sdk::mavlink_hub::IManagerResourceRequester;
  using pendarlab::sdk::mavlink_hub::IMavlinkEndpointUser;

  /// Counts the MAVLink messages the agent hands to the endpoint, so a test can prove that a
  /// message was sent as well as that the report noticed it. The SDK's type aliases for the
  /// endpoint types are private, so the qualified names are used below.
  class RecordingEndpointUser : public IMavlinkEndpointUser
  {
  public:
    std::unique_ptr<pendarlab::lib::comm::MavlinkEndpointToken> createListener(
        std::function<void(const pendarlab::lib::comm::MavlinkEndpointPacket&)>) override
    {
      // Nothing is delivered in this test; the token only has to outlive the registration
      // the agent expects it to represent. An empty endpoint makes it a no-op handle.
      return pendarlab::lib::comm::MavlinkEndpointToken::create(
          std::weak_ptr<pendarlab::lib::comm::MavlinkEndpoint>());
    }

    std::optional<int> getNumOfListener() override { return 0; }

    std::optional<int> writeMessage(const mavlink_message_t& msg) override
    {
      std::lock_guard<std::mutex> lock(mutex_);
      sent_[msg.msgid]++;
      return 0;
    }

    std::optional<pendarlab::lib::comm::MavlinkEndpointState> getState() override
    {
      return pendarlab::lib::comm::MavlinkEndpointState::CONNECTED;
    }

    /// @param msgid a MAVLink message id. @return how many messages with that id were sent.
    int sent(std::uint32_t msgid) const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = sent_.find(msgid);
      return it == sent_.end() ? 0 : it->second;
    }

  private:
    mutable std::mutex mutex_;
    std::map<std::uint32_t, int> sent_;
  };

  /// Hands the agent a recording endpoint and keeps it reachable for assertions: the agent
  /// takes ownership, the test keeps the raw pointer.
  class RecordingRequester : public IManagerResourceRequester
  {
  public:
    std::unique_ptr<IMavlinkEndpointUser> requestMavlinkEndpoint(const std::string&) override
    {
      auto user = std::make_unique<RecordingEndpointUser>();
      endpoint = user.get();
      return user;
    }
    std::vector<std::string> getMavlinkEndpointList() override { return {"stub"}; }

    RecordingEndpointUser* endpoint = nullptr;
  };

  /// Builds a config whose topics are unique to this test, so a Gazebo session running
  /// beside the suite cannot feed the agent.
  GzAgentConfig makeConfig()
  {
    GzAgentConfig config;
    config.vehicle_name = "report_test_vehicle";
    config.world_name = "report_test_world";
    config.mavlink_endpoint_name = "stub";
    config.send_freq = 100.0;
    config.generateTopics();
    return config;
  }

  /// Splits the report into its groups, or a group into its values. @param text the report
  /// or one of its groups. @param separator '|' between groups, '/' within a group.
  /// @return the parts, in order.
  std::vector<std::string> split(const std::string& text, char separator)
  {
    std::vector<std::string> parts;
    std::string part;
    for (char c : text) {
      if (c == separator) {
        parts.push_back(part);
        part.clear();
      } else {
        part.push_back(c);
      }
    }
    parts.push_back(part);
    return parts;
  }
} // namespace

TEST(GzAgentSendReport, CountsTheHilGpsSendRateInTheTxMavGroup)
{
  auto requester = std::make_unique<RecordingRequester>();
  RecordingRequester* recording_requester = requester.get();
  const GzAgentConfig config = makeConfig();
  GzAgent agent(config, std::move(requester));

  // One publisher per subscribed topic, so publishing a sample drives both send paths:
  // imu/baro/mag produce HIL_SENSOR and navsat produces HIL_GPS.
  gz::transport::Node node;
  auto imu_pub = node.Advertise<gz::msgs::IMU>(config.imu_topic);
  auto baro_pub = node.Advertise<gz::msgs::FluidPressure>(config.baro_topic);
  auto mag_pub = node.Advertise<gz::msgs::Magnetometer>(config.mag_topic);
  auto navsat_pub = node.Advertise<gz::msgs::NavSat>(config.navsat_topic);
  ASSERT_EQ(imu_pub.Valid(), true);
  ASSERT_EQ(baro_pub.Valid(), true);
  ASSERT_EQ(mag_pub.Valid(), true);
  ASSERT_EQ(navsat_pub.Valid(), true);
  ASSERT_EQ(agent.start(), true);

  // Every HIL_SENSOR is stamped from its own sample's header, so each sample must be stamped
  // or the agent would legitimately drop it and this test would count fewer sends.
  gz::msgs::IMU imu;
  imu.mutable_header()->mutable_stamp()->set_sec(1);
  gz::msgs::FluidPressure baro;
  baro.mutable_header()->mutable_stamp()->set_sec(2);
  gz::msgs::Magnetometer mag;
  mag.mutable_header()->mutable_stamp()->set_sec(3);
  gz::msgs::NavSat navsat;
  navsat.mutable_header()->mutable_stamp()->set_sec(4);

  // gz-transport discovery is asynchronous: keep feeding the topics until the agent has sent
  // enough HIL_SENSOR and HIL_GPS messages to fill the report's five-event window.
  constexpr int kSendsNeeded = 5;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    imu_pub.Publish(imu);
    baro_pub.Publish(baro);
    mag_pub.Publish(mag);
    navsat_pub.Publish(navsat);
    if (recording_requester->endpoint->sent(MAVLINK_MSG_ID_HIL_SENSOR) >= kSendsNeeded &&
        recording_requester->endpoint->sent(MAVLINK_MSG_ID_HIL_GPS) >= kSendsNeeded) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  const std::string report = agent.report();
  agent.stop();

  // Guard the premise: the report below only proves something if both messages were actually
  // sent through the endpoint.
  ASSERT_GE(recording_requester->endpoint->sent(MAVLINK_MSG_ID_HIL_SENSOR), kSendsNeeded)
      << "report: " << report;
  ASSERT_GE(recording_requester->endpoint->sent(MAVLINK_MSG_ID_HIL_GPS), kSendsNeeded)
      << "report: " << report;

  const std::vector<std::string> groups = split(report, '|');
  ASSERT_EQ(groups.size(), size_t(4)) << "report: " << report;
  const std::vector<std::string> tx_mav = split(groups[2], '/');
  ASSERT_EQ(tx_mav.size(), size_t(2)) << "report: " << report;

  // HIL_SENSOR first, HIL_GPS second: a GPS send the report ignored would leave the second
  // value at 0 while the endpoint's counter proves the sends happened.
  EXPECT_GT(std::stoi(tx_mav[0]), 0) << "report: " << report;
  EXPECT_GT(std::stoi(tx_mav[1]), 0) << "report: " << report;
}
