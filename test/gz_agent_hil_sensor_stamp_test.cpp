#include "GzAgent.h"
#include "GzAgentConfig.h"

#include <gtest/gtest.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/header.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/transport/Node.hh>
#include <mavlink/common/mavlink.h>
#include <mavlink_endpoint/MavlinkEndpoint.h>
#include <mavlink_endpoint/MavlinkEndpointState.h>
#include <mavlink_endpoint/MavlinkEndpointToken.h>
#include <mavlink_hub_sdk/manager_resource_requester/IManagerResourceRequester.h>
#include <mavlink_hub_sdk/mavlink_endpoint_user/IMavlinkEndpointUser.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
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

  // The first stamp of each stream, in microseconds. The tests advance them by the stream's
  // own period so that every captured HIL_SENSOR can be traced back to a published sample.
  constexpr std::uint64_t kImuBaseUsec = 2'000'000;
  constexpr std::uint64_t kImuStepUsec = 12'000;
  constexpr std::uint64_t kBaroBaseUsec = 3'000'000;
  constexpr std::uint64_t kBaroStepUsec = 20'000;
  constexpr std::uint64_t kMagBaseUsec = 4'000'000;
  constexpr std::uint64_t kMagStepUsec = 40'000;

  constexpr std::uint16_t kAccelGyroBits = 0b111111;
  constexpr std::uint16_t kBaroBits = 0b1101000000000;
  constexpr std::uint16_t kMagBits = 0b111000000;

  /// Sets a message header stamp from microseconds. @param header the header to stamp.
  /// @param usec the stamp as microseconds since the simulation epoch.
  void setStamp(gz::msgs::Header* header, std::uint64_t usec)
  {
    header->mutable_stamp()->set_sec(static_cast<std::int32_t>(usec / 1000000ULL));
    header->mutable_stamp()->set_nsec(static_cast<std::int32_t>((usec % 1000000ULL) * 1000ULL));
  }

  /// Records every HIL_SENSOR the agent writes, decoded, so a test can assert on the
  /// timestamp and the fields of each message instead of only on a send count.
  class RecordingEndpointUser : public IMavlinkEndpointUser
  {
  public:
    std::unique_ptr<pendarlab::lib::comm::MavlinkEndpointToken> createListener(
        std::function<void(const pendarlab::lib::comm::MavlinkEndpointPacket&)>) override
    {
      // Nothing is delivered to the agent in these tests; the token only has to outlive
      // the registration the agent expects it to represent.
      return pendarlab::lib::comm::MavlinkEndpointToken::create(
          std::weak_ptr<pendarlab::lib::comm::MavlinkEndpoint>());
    }

    std::optional<int> getNumOfListener() override { return 0; }

    std::optional<int> writeMessage(const mavlink_message_t& msg) override
    {
      if (msg.msgid != MAVLINK_MSG_ID_HIL_SENSOR) {
        return 0;
      }
      mavlink_hil_sensor_t sensor{};
      mavlink_msg_hil_sensor_decode(&msg, &sensor);
      std::lock_guard<std::mutex> lock(mutex_);
      sensors_.push_back(sensor);
      return 0;
    }

    std::optional<pendarlab::lib::comm::MavlinkEndpointState> getState() override
    {
      return pendarlab::lib::comm::MavlinkEndpointState::CONNECTED;
    }

    /// @return the HIL_SENSOR messages written so far, in send order.
    std::vector<mavlink_hil_sensor_t> hilSensors() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return sensors_;
    }

    /// @return how many HIL_SENSOR messages have been written so far.
    std::size_t hilSensorCount() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return sensors_.size();
    }

  private:
    mutable std::mutex mutex_;
    std::vector<mavlink_hil_sensor_t> sensors_;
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

  /// Builds a config whose topics are unique to one test, so a Gazebo session or another
  /// test running beside it cannot feed this agent.
  GzAgentConfig makeConfig(const std::string& vehicle_name, double send_freq)
  {
    GzAgentConfig config;
    config.vehicle_name = vehicle_name;
    config.world_name = "stamp_test_world";
    config.mavlink_endpoint_name = "stub";
    config.send_freq = send_freq;
    config.generateTopics();
    return config;
  }

  gz::msgs::IMU makeImu(std::uint64_t usec)
  {
    gz::msgs::IMU imu;
    imu.mutable_linear_acceleration()->set_z(9.81);
    setStamp(imu.mutable_header(), usec);
    return imu;
  }

  gz::msgs::FluidPressure makeBaro(std::uint64_t usec)
  {
    gz::msgs::FluidPressure baro;
    baro.set_pressure(101325.0);
    setStamp(baro.mutable_header(), usec);
    return baro;
  }

  gz::msgs::Magnetometer makeMag(std::uint64_t usec)
  {
    gz::msgs::Magnetometer mag;
    mag.mutable_field_tesla()->set_x(0.0003);
    mag.mutable_field_tesla()->set_y(0.0004);
    mag.mutable_field_tesla()->set_z(0.0005);
    setStamp(mag.mutable_header(), usec);
    return mag;
  }

  /// @param text the agent report or one of its groups. @param separator '|' between
  /// groups, '/' within a group. @return the parts, in order.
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

  /// @param report the agent's report. @param index position inside the rx_gz group, in
  /// the README order (imu, baro, mag, pose, navsat). @return that stream's rate in Hz, or
  /// -1 when the report does not have the expected shape.
  int rxGzRate(const std::string& report, std::size_t index)
  {
    const std::vector<std::string> groups = split(report, '|');
    if (groups.size() != 4) {
      return -1;
    }
    const std::vector<std::string> values = split(groups[1], '/');
    if (index >= values.size()) {
      return -1;
    }
    return std::stoi(values[index]);
  }

  /// Feeds one topic until the agent reports the stream as flowing, so that a following
  /// assertion is about the send rule and not about a dead subscription.
  /// @param agent the started agent. @param rate_index rx_gz position of the stream being
  /// fed, e.g. 1 for baro. @param publish publishes one sample. @return true once the report
  /// shows traffic on that stream.
  template<typename Publish>
  bool waitForReceiveRate(GzAgent& agent, std::size_t rate_index, Publish publish)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
      publish();
      if (rxGzRate(agent.report(), rate_index) > 0) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  /// @param sensors decoded HIL_SENSOR messages, in send order. @return their stamps.
  std::vector<std::uint64_t> stampsOf(const std::vector<mavlink_hil_sensor_t>& sensors)
  {
    std::vector<std::uint64_t> stamps;
    stamps.reserve(sensors.size());
    for (const auto& sensor : sensors) {
      stamps.push_back(sensor.time_usec);
    }
    return stamps;
  }

  /// @param published stamps the test published. @param usec a captured stamp. @return true
  /// when the captured stamp belongs to a sample the test actually published.
  bool isPublished(const std::vector<std::uint64_t>& published, std::uint64_t usec)
  {
    return std::find(published.begin(), published.end(), usec) != published.end();
  }
} // namespace

TEST(GzAgentHilSensorStamp, BaroOnlyPeriodsCarryTheBaroStamp)
{
  const GzAgentConfig config = makeConfig("stamp_test_baro_vehicle", 250.0);
  auto requester = std::make_unique<RecordingRequester>();
  RecordingRequester* recording_requester = requester.get();
  GzAgent agent(config, std::move(requester));

  gz::transport::Node node;
  auto baro_pub = node.Advertise<gz::msgs::FluidPressure>(config.baro_topic);
  ASSERT_EQ(baro_pub.Valid(), true);
  ASSERT_EQ(agent.start(), true);

  std::uint64_t next_usec = kBaroBaseUsec;
  std::vector<std::uint64_t> published;
  const auto publish = [&]() {
    baro_pub.Publish(makeBaro(next_usec));
    published.push_back(next_usec);
    next_usec += kBaroStepUsec;
  };

  ASSERT_EQ(waitForReceiveRate(agent, 1, publish), true) << "report: " << agent.report();
  for (int i = 0; i < 30; ++i) {
    publish();
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
  }

  const std::vector<mavlink_hil_sensor_t> sensors = recording_requester->endpoint->hilSensors();
  const std::string report = agent.report();
  agent.stop();

  // A baro sample is a baro message on its own, stamped with its own header.
  ASSERT_GT(sensors.size(), std::size_t(0))
      << "a baro sample must reach the autopilot, not wait for an IMU sample; report: "
      << report;
  for (const auto& sensor : sensors) {
    EXPECT_NE(sensor.time_usec, 0u) << "stamp must be the baro sample's, never 0";
    EXPECT_EQ(isPublished(published, sensor.time_usec), true)
        << "stamp " << sensor.time_usec << " is not a published baro sample";
    EXPECT_NE(sensor.fields_updated & kBaroBits, 0u);
    EXPECT_EQ(sensor.fields_updated & kAccelGyroBits, 0u);
  }
  const std::vector<std::uint64_t> stamps = stampsOf(sensors);
  EXPECT_EQ(std::is_sorted(stamps.begin(), stamps.end()), true)
      << "consecutive stamps must be non-decreasing";
}

TEST(GzAgentHilSensorStamp, MagOnlyPeriodsCarryTheMagStamp)
{
  const GzAgentConfig config = makeConfig("stamp_test_mag_vehicle", 250.0);
  auto requester = std::make_unique<RecordingRequester>();
  RecordingRequester* recording_requester = requester.get();
  GzAgent agent(config, std::move(requester));

  gz::transport::Node node;
  auto mag_pub = node.Advertise<gz::msgs::Magnetometer>(config.mag_topic);
  ASSERT_EQ(mag_pub.Valid(), true);
  ASSERT_EQ(agent.start(), true);

  std::uint64_t next_usec = kMagBaseUsec;
  std::vector<std::uint64_t> published;
  const auto publish = [&]() {
    mag_pub.Publish(makeMag(next_usec));
    published.push_back(next_usec);
    next_usec += kMagStepUsec;
  };

  ASSERT_EQ(waitForReceiveRate(agent, 2, publish), true) << "report: " << agent.report();
  for (int i = 0; i < 30; ++i) {
    publish();
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
  }

  const std::vector<mavlink_hil_sensor_t> sensors = recording_requester->endpoint->hilSensors();
  const std::string report = agent.report();
  agent.stop();

  ASSERT_GT(sensors.size(), std::size_t(0))
      << "a mag sample must reach the autopilot, not wait for an IMU sample; report: "
      << report;
  for (const auto& sensor : sensors) {
    EXPECT_NE(sensor.time_usec, 0u) << "stamp must be the mag sample's, never 0";
    EXPECT_EQ(isPublished(published, sensor.time_usec), true)
        << "stamp " << sensor.time_usec << " is not a published mag sample";
    EXPECT_NE(sensor.fields_updated & kMagBits, 0u);
    EXPECT_EQ(sensor.fields_updated & (kAccelGyroBits | kBaroBits), 0u);
  }
  const std::vector<std::uint64_t> stamps = stampsOf(sensors);
  EXPECT_EQ(std::is_sorted(stamps.begin(), stamps.end()), true)
      << "consecutive stamps must be non-decreasing";
}

TEST(GzAgentHilSensorStamp, EachCallbackCarriesItsOwnStamp)
{
  // A ~160 Hz IMU (slower than the send loop), a 50 Hz baro and a 25 Hz mag on one
  // simulation clock. Every message must be stamped by the sample it carries, and the
  // outgoing stream must stay in time order.
  const GzAgentConfig config = makeConfig("stamp_test_all_vehicle", 250.0);
  auto requester = std::make_unique<RecordingRequester>();
  RecordingRequester* recording_requester = requester.get();
  GzAgent agent(config, std::move(requester));

  gz::transport::Node node;
  auto imu_pub = node.Advertise<gz::msgs::IMU>(config.imu_topic);
  auto baro_pub = node.Advertise<gz::msgs::FluidPressure>(config.baro_topic);
  auto mag_pub = node.Advertise<gz::msgs::Magnetometer>(config.mag_topic);
  ASSERT_EQ(imu_pub.Valid(), true);
  ASSERT_EQ(baro_pub.Valid(), true);
  ASSERT_EQ(mag_pub.Valid(), true);
  ASSERT_EQ(agent.start(), true);

  std::uint64_t imu_usec = kImuBaseUsec;
  std::uint64_t baro_usec = kBaroBaseUsec;
  std::uint64_t mag_usec = kMagBaseUsec;
  std::vector<std::uint64_t> published;
  constexpr std::size_t kSendsNeeded = 30;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  for (int round = 0;
       std::chrono::steady_clock::now() < deadline
       && recording_requester->endpoint->hilSensorCount() < kSendsNeeded;
       ++round) {
    if (round % 3 == 0) {
      imu_pub.Publish(makeImu(imu_usec));
      published.push_back(imu_usec);
      imu_usec += kImuStepUsec;
    }
    if (round % 5 == 0) {
      baro_pub.Publish(makeBaro(baro_usec));
      published.push_back(baro_usec);
      baro_usec += kBaroStepUsec;
    }
    if (round % 10 == 0) {
      mag_pub.Publish(makeMag(mag_usec));
      published.push_back(mag_usec);
      mag_usec += kMagStepUsec;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  const std::vector<mavlink_hil_sensor_t> sensors = recording_requester->endpoint->hilSensors();
  const std::string report = agent.report();
  agent.stop();

  ASSERT_GE(sensors.size(), kSendsNeeded) << "report: " << report;
  for (const auto& sensor : sensors) {
    EXPECT_NE(sensor.time_usec, 0u) << "stamp must be a sample's, never 0";
    EXPECT_EQ(isPublished(published, sensor.time_usec), true)
        << "stamp " << sensor.time_usec << " is not a published sample";
  }
  // The vector is sorted before it is sent, so the stream itself is non-decreasing.
  const std::vector<std::uint64_t> stamps = stampsOf(sensors);
  EXPECT_EQ(std::is_sorted(stamps.begin(), stamps.end()), true)
      << "consecutive stamps must be non-decreasing; report: " << report;

  // All three streams reach the autopilot, each under its own stamp.
  bool saw_imu = false;
  bool saw_baro = false;
  bool saw_mag = false;
  for (const auto& sensor : sensors) {
    saw_imu = saw_imu || (sensor.fields_updated & kAccelGyroBits) != 0u;
    saw_baro = saw_baro || (sensor.fields_updated & kBaroBits) != 0u;
    saw_mag = saw_mag || (sensor.fields_updated & kMagBits) != 0u;
  }
  EXPECT_EQ(saw_imu, true) << "report: " << report;
  EXPECT_EQ(saw_baro, true) << "report: " << report;
  EXPECT_EQ(saw_mag, true) << "report: " << report;
}
