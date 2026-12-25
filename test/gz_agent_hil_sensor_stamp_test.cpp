#include "GzAgent.h"
#include "GzAgentConfig.h"

#include <gtest/gtest.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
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

  // The stamp every IMU sample in this suite carries, in microseconds. PX4 reads
  // HIL_SENSOR.time_usec as its simulation clock, so a test asserts this exact value.
  constexpr std::uint64_t kImuStampUsec = 2'000'000;

  constexpr std::uint16_t kBaroBits = 0b1101000000000;
  constexpr std::uint16_t kMagBits = 0b111000000;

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

  gz::msgs::IMU makeImu()
  {
    gz::msgs::IMU imu;
    imu.mutable_linear_acceleration()->set_z(9.81);
    imu.mutable_header()->mutable_stamp()->set_sec(2);
    imu.mutable_header()->mutable_stamp()->set_nsec(0);
    return imu;
  }

  gz::msgs::FluidPressure makeBaro()
  {
    gz::msgs::FluidPressure baro;
    baro.set_pressure(101325.0);
    baro.mutable_header()->mutable_stamp()->set_sec(3);
    baro.mutable_header()->mutable_stamp()->set_nsec(0);
    return baro;
  }

  gz::msgs::Magnetometer makeMag()
  {
    gz::msgs::Magnetometer mag;
    mag.mutable_field_tesla()->set_x(0.0003);
    mag.mutable_field_tesla()->set_y(0.0004);
    mag.mutable_field_tesla()->set_z(0.0005);
    mag.mutable_header()->mutable_stamp()->set_sec(4);
    mag.mutable_header()->mutable_stamp()->set_nsec(0);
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
  /// "nothing was sent" assertion is about the send rule and not about a dead subscription.
  /// @param agent the started agent. @param rate_index rx_gz position of the stream being
  /// fed, e.g. 1 for baro. @return true once the report shows traffic on that stream.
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
} // namespace

TEST(GzAgentHilSensorStamp, BaroOnlyPeriodsSendNoHilSensor)
{
  const GzAgentConfig config = makeConfig("stamp_test_baro_vehicle", 100.0);
  auto requester = std::make_unique<RecordingRequester>();
  RecordingRequester* recording_requester = requester.get();
  GzAgent agent(config, std::move(requester));

  gz::transport::Node node;
  auto baro_pub = node.Advertise<gz::msgs::FluidPressure>(config.baro_topic);
  ASSERT_EQ(baro_pub.Valid(), true);
  ASSERT_EQ(agent.start(), true);

  const gz::msgs::FluidPressure baro = makeBaro();
  ASSERT_EQ(waitForReceiveRate(agent, 1, [&]() { baro_pub.Publish(baro); }), true)
      << "report: " << agent.report();

  // Twenty send periods, each fed by a fresh baro sample and by no IMU sample.
  for (int i = 0; i < 20; ++i) {
    baro_pub.Publish(baro);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  const std::size_t sent = recording_requester->endpoint->hilSensorCount();
  const std::string report = agent.report();
  agent.stop();

  EXPECT_EQ(sent, std::size_t(0))
      << "a send period without a fresh IMU sample cannot carry a valid stamp; report: "
      << report;
}

TEST(GzAgentHilSensorStamp, MagOnlyPeriodsSendNoHilSensor)
{
  const GzAgentConfig config = makeConfig("stamp_test_mag_vehicle", 100.0);
  auto requester = std::make_unique<RecordingRequester>();
  RecordingRequester* recording_requester = requester.get();
  GzAgent agent(config, std::move(requester));

  gz::transport::Node node;
  auto mag_pub = node.Advertise<gz::msgs::Magnetometer>(config.mag_topic);
  ASSERT_EQ(mag_pub.Valid(), true);
  ASSERT_EQ(agent.start(), true);

  const gz::msgs::Magnetometer mag = makeMag();
  ASSERT_EQ(waitForReceiveRate(agent, 2, [&]() { mag_pub.Publish(mag); }), true)
      << "report: " << agent.report();

  for (int i = 0; i < 20; ++i) {
    mag_pub.Publish(mag);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  const std::size_t sent = recording_requester->endpoint->hilSensorCount();
  const std::string report = agent.report();
  agent.stop();

  EXPECT_EQ(sent, std::size_t(0))
      << "a send period without a fresh IMU sample cannot carry a valid stamp; report: "
      << report;
}

TEST(GzAgentHilSensorStamp, PendingBaroSampleIsCarriedByTheNextImuTick)
{
  const GzAgentConfig config = makeConfig("stamp_test_pending_vehicle", 100.0);
  auto requester = std::make_unique<RecordingRequester>();
  RecordingRequester* recording_requester = requester.get();
  GzAgent agent(config, std::move(requester));

  gz::transport::Node node;
  auto imu_pub = node.Advertise<gz::msgs::IMU>(config.imu_topic);
  auto baro_pub = node.Advertise<gz::msgs::FluidPressure>(config.baro_topic);
  ASSERT_EQ(imu_pub.Valid(), true);
  ASSERT_EQ(baro_pub.Valid(), true);
  ASSERT_EQ(agent.start(), true);

  const gz::msgs::IMU imu = makeImu();
  const gz::msgs::FluidPressure baro = makeBaro();
  // Let a baro sample arrive with no IMU sample in flight, so it has to wait for a stamp.
  ASSERT_EQ(waitForReceiveRate(agent, 1, [&]() { baro_pub.Publish(baro); }), true)
      << "report: " << agent.report();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline
         && recording_requester->endpoint->hilSensorCount() < 3) {
    imu_pub.Publish(imu);
    baro_pub.Publish(baro);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  const std::vector<mavlink_hil_sensor_t> sensors = recording_requester->endpoint->hilSensors();
  const std::string report = agent.report();
  agent.stop();

  ASSERT_GE(sensors.size(), std::size_t(3)) << "report: " << report;
  for (const auto& sensor : sensors) {
    EXPECT_EQ(sensor.time_usec, kImuStampUsec)
        << "every HIL_SENSOR must carry the IMU sample's stamp; report: " << report;
  }
  // The baro sample that was waiting for a stamp is carried, not dropped.
  EXPECT_NE(sensors.front().fields_updated & kBaroBits, 0u);
  EXPECT_FLOAT_EQ(sensors.front().abs_pressure, 1013.25f);
}

TEST(GzAgentHilSensorStamp, PendingMagSampleIsCarriedByTheNextImuTick)
{
  const GzAgentConfig config = makeConfig("stamp_test_pending_mag_vehicle", 100.0);
  auto requester = std::make_unique<RecordingRequester>();
  RecordingRequester* recording_requester = requester.get();
  GzAgent agent(config, std::move(requester));

  gz::transport::Node node;
  auto imu_pub = node.Advertise<gz::msgs::IMU>(config.imu_topic);
  auto mag_pub = node.Advertise<gz::msgs::Magnetometer>(config.mag_topic);
  ASSERT_EQ(imu_pub.Valid(), true);
  ASSERT_EQ(mag_pub.Valid(), true);
  ASSERT_EQ(agent.start(), true);

  const gz::msgs::IMU imu = makeImu();
  const gz::msgs::Magnetometer mag = makeMag();
  ASSERT_EQ(waitForReceiveRate(agent, 2, [&]() { mag_pub.Publish(mag); }), true)
      << "report: " << agent.report();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline
         && recording_requester->endpoint->hilSensorCount() < 3) {
    imu_pub.Publish(imu);
    mag_pub.Publish(mag);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  const std::vector<mavlink_hil_sensor_t> sensors = recording_requester->endpoint->hilSensors();
  const std::string report = agent.report();
  agent.stop();

  ASSERT_GE(sensors.size(), std::size_t(3)) << "report: " << report;
  for (const auto& sensor : sensors) {
    EXPECT_EQ(sensor.time_usec, kImuStampUsec)
        << "every HIL_SENSOR must carry the IMU sample's stamp; report: " << report;
  }
  EXPECT_NE(sensors.front().fields_updated & kMagBits, 0u);
}

TEST(GzAgentHilSensorStamp, EveryHilSensorAtTheFastestSendRateCarriesTheImuStamp)
{
  // 250 Hz is the world's own rate and the default send_freq: the send period is then
  // about one IMU spacing, which is the configuration the zero-stamp window was worst in.
  const GzAgentConfig config = makeConfig("stamp_test_fast_vehicle", 250.0);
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

  const gz::msgs::IMU imu = makeImu();
  const gz::msgs::FluidPressure baro = makeBaro();
  const gz::msgs::Magnetometer mag = makeMag();

  constexpr std::size_t kSendsNeeded = 20;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline
         && recording_requester->endpoint->hilSensorCount() < kSendsNeeded) {
    imu_pub.Publish(imu);
    baro_pub.Publish(baro);
    mag_pub.Publish(mag);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  const std::vector<mavlink_hil_sensor_t> sensors = recording_requester->endpoint->hilSensors();
  const std::string report = agent.report();
  agent.stop();

  ASSERT_GE(sensors.size(), kSendsNeeded) << "report: " << report;
  for (const auto& sensor : sensors) {
    EXPECT_EQ(sensor.time_usec, kImuStampUsec)
        << "every HIL_SENSOR must carry the IMU sample's stamp; report: " << report;
  }
}
