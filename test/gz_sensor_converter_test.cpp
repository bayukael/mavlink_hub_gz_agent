#include "GzSensorConverter.h"

#include <gtest/gtest.h>
#include <gz/math/Matrix3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <mavlink/common/mavlink.h>

#include <cmath>
#include <cstdint>
#include <type_traits>
#include <vector>

namespace pendarlab::sdk::mavlink_hub
{
  // Structural guard for the torn read: the snapshot must own its samples, so that no
  // member can become a pointer into a message a sensor callback rewrites mid-conversion.
  static_assert(!std::is_pointer_v<decltype(SensorSnapshot::imu)>);
  static_assert(!std::is_pointer_v<decltype(SensorSnapshot::baro)>);
  static_assert(!std::is_pointer_v<decltype(SensorSnapshot::mag)>);
  static_assert(!std::is_pointer_v<decltype(SensorSnapshot::pose)>);
  static_assert(!std::is_pointer_v<decltype(SensorSnapshot::navsat)>);

  namespace
  {
    constexpr std::uint16_t kAccel = 0b111;
    constexpr std::uint16_t kGyro = 0b111000;
    constexpr std::uint16_t kMag = 0b111000000;
    constexpr std::uint16_t kBaro = 0b1101000000000;
    constexpr std::uint16_t kDiffPress = 0b1010000000000;

    constexpr std::uint64_t kImuStampUsec = 1500000;
    constexpr std::uint64_t kBaroStampUsec = 2000000;
    constexpr std::uint64_t kMagStampUsec = 3000000;
    constexpr std::uint64_t kNavsatStampUsec = 4000000;
  } // namespace

  class GzSensorConverterTest : public testing::Test
  {
  protected:
    GzAgentConfig makeConfig()
    {
      GzAgentConfig cfg;
      cfg.vehicle_name = "v";
      cfg.world_name = "w";
      return cfg;
    }

    /// Sets a message header stamp from microseconds. @param header the header to stamp.
    /// @param usec the stamp in microseconds.
    void setStamp(gz::msgs::Header* header, std::uint64_t usec)
    {
      header->mutable_stamp()->set_sec(static_cast<std::int32_t>(usec / 1000000ULL));
      header->mutable_stamp()->set_nsec(static_cast<std::int32_t>((usec % 1000000ULL) * 1000ULL));
    }

    gz::msgs::IMU makeImu(double ax, double ay, double az, double gx, double gy, double gz)
    {
      gz::msgs::IMU imu;
      imu.mutable_linear_acceleration()->set_x(ax);
      imu.mutable_linear_acceleration()->set_y(ay);
      imu.mutable_linear_acceleration()->set_z(az);
      imu.mutable_angular_velocity()->set_x(gx);
      imu.mutable_angular_velocity()->set_y(gy);
      imu.mutable_angular_velocity()->set_z(gz);
      setStamp(imu.mutable_header(), kImuStampUsec);
      return imu;
    }

    gz::msgs::FluidPressure makeBaro(double pressure_pa)
    {
      gz::msgs::FluidPressure baro;
      baro.set_pressure(pressure_pa);
      setStamp(baro.mutable_header(), kBaroStampUsec);
      return baro;
    }

    gz::msgs::Magnetometer makeMag(double x, double y, double z)
    {
      gz::msgs::Magnetometer mag;
      mag.mutable_field_tesla()->set_x(x);
      mag.mutable_field_tesla()->set_y(y);
      mag.mutable_field_tesla()->set_z(z);
      setStamp(mag.mutable_header(), kMagStampUsec);
      return mag;
    }

    gz::msgs::Pose makePose(double qw, double qx, double qy, double qz)
    {
      gz::msgs::Pose pose;
      pose.mutable_orientation()->set_w(qw);
      pose.mutable_orientation()->set_x(qx);
      pose.mutable_orientation()->set_y(qy);
      pose.mutable_orientation()->set_z(qz);
      return pose;
    }

    gz::msgs::NavSat makeNavSat(double lat, double lon, double alt,
                                double vn, double ve, double vu)
    {
      gz::msgs::NavSat navsat;
      navsat.set_latitude_deg(lat);
      navsat.set_longitude_deg(lon);
      navsat.set_altitude(alt);
      navsat.set_velocity_north(vn);
      navsat.set_velocity_east(ve);
      navsat.set_velocity_up(vu);
      setStamp(navsat.mutable_header(), kNavsatStampUsec);
      return navsat;
    }

    /// @return every HIL_SENSOR in the vector, decoded, in send order.
    std::vector<mavlink_hil_sensor_t> sensorsOf(const std::vector<mavlink_message_t>& msgs)
    {
      std::vector<mavlink_hil_sensor_t> sensors;
      for (const auto& m : msgs) {
        if (m.msgid == MAVLINK_MSG_ID_HIL_SENSOR) {
          mavlink_hil_sensor_t sensor{};
          mavlink_msg_hil_sensor_decode(&m, &sensor);
          sensors.push_back(sensor);
        }
      }
      return sensors;
    }

    /// @param bits the fields that must be set. @return the first HIL_SENSOR carrying all of
    /// them, or a zeroed struct when there is none.
    mavlink_hil_sensor_t sensorWith(const std::vector<mavlink_message_t>& msgs, std::uint16_t bits)
    {
      for (const auto& sensor : sensorsOf(msgs)) {
        if ((sensor.fields_updated & bits) == bits) {
          return sensor;
        }
      }
      return mavlink_hil_sensor_t{};
    }

    /// @return the time_usec of every HIL_SENSOR, in send order.
    std::vector<std::uint64_t> sensorStamps(const std::vector<mavlink_message_t>& msgs)
    {
      std::vector<std::uint64_t> stamps;
      for (const auto& sensor : sensorsOf(msgs)) {
        stamps.push_back(sensor.time_usec);
      }
      return stamps;
    }

    mavlink_hil_gps_t findGps(const std::vector<mavlink_message_t>& msgs)
    {
      mavlink_hil_gps_t gps{};
      for (const auto& m : msgs) {
        if (m.msgid == MAVLINK_MSG_ID_HIL_GPS) {
          mavlink_msg_hil_gps_decode(&m, &gps);
        }
      }
      return gps;
    }

    bool hasMsgid(const std::vector<mavlink_message_t>& msgs, std::uint32_t id)
    {
      for (const auto& m : msgs) {
        if (m.msgid == id) {
          return true;
        }
      }
      return false;
    }

    GzSensorConverter converter{makeConfig()};
  };

  TEST_F(GzSensorConverterTest, ImuProducesFrdAccelGyroAndBits)
  {
    gz::msgs::IMU imu = makeImu(1.0, 2.0, 3.0, 0.1, 0.2, 0.3);
    SensorSnapshot snap;
    snap.imu = imu;
    snap.imu_updated = true;

    auto msgs = converter.convert(snap);
    ASSERT_EQ(msgs.size(), 1u);
    EXPECT_EQ(msgs[0].sysid, 1);
    EXPECT_EQ(msgs[0].compid, 200);

    auto sensor = sensorsOf(msgs).at(0);
    EXPECT_FLOAT_EQ(sensor.xacc, 1.0f);
    EXPECT_FLOAT_EQ(sensor.yacc, -2.0f);
    EXPECT_FLOAT_EQ(sensor.zacc, -3.0f);
    EXPECT_FLOAT_EQ(sensor.xgyro, 0.1f);
    EXPECT_FLOAT_EQ(sensor.ygyro, -0.2f);
    EXPECT_FLOAT_EQ(sensor.zgyro, -0.3f);
    EXPECT_EQ(sensor.time_usec, kImuStampUsec);
    EXPECT_EQ(sensor.fields_updated & (kAccel | kGyro), kAccel | kGyro);
  }

  TEST_F(GzSensorConverterTest, BaroProducesItsOwnStampedMessage)
  {
    // The baro sample is a message of its own, stamped with the baro's header, so the
    // autopilot receives it at the time it was measured.
    gz::msgs::FluidPressure baro = makeBaro(101325.0);
    SensorSnapshot snap;
    snap.baro = baro;
    snap.baro_updated = true;

    auto msgs = converter.convert(snap);
    ASSERT_EQ(msgs.size(), 1u);
    auto sensor = sensorsOf(msgs).at(0);
    EXPECT_EQ(sensor.time_usec, kBaroStampUsec);
    EXPECT_FLOAT_EQ(sensor.abs_pressure, 1013.25f);
    EXPECT_FLOAT_EQ(sensor.temperature, 288.15f);
    EXPECT_NE(sensor.fields_updated & kBaro, 0u);
    EXPECT_EQ(sensor.fields_updated & (kAccel | kGyro | kMag), 0u);
  }

  TEST_F(GzSensorConverterTest, MagDefaultTeslaToGaussNedFrame)
  {
    gz::msgs::Magnetometer mag = makeMag(0.0003, 0.0004, 0.0005);
    SensorSnapshot snap;
    snap.mag = mag;
    snap.mag_updated = true;

    auto msgs = converter.convert(snap);
    ASSERT_EQ(msgs.size(), 1u);
    auto sensor = sensorsOf(msgs).at(0);
    EXPECT_EQ(sensor.time_usec, kMagStampUsec);
    // tesla -> gauss factor 1e4, frame ned: xmag=-y, ymag=-x, zmag=z.
    EXPECT_FLOAT_EQ(sensor.xmag, -0.0004f * 1e4f);
    EXPECT_FLOAT_EQ(sensor.ymag, -0.0003f * 1e4f);
    EXPECT_FLOAT_EQ(sensor.zmag, 0.0005f * 1e4f);
    EXPECT_NE(sensor.fields_updated & kMag, 0u);
  }

  TEST_F(GzSensorConverterTest, MagGaussUnitSkipsScaling)
  {
    auto cfg = makeConfig();
    cfg.gz_magnetometer_unit = "gauss";
    GzSensorConverter local_converter(cfg);
    gz::msgs::Magnetometer mag = makeMag(0.3, 0.4, 0.5);
    SensorSnapshot snap;
    snap.mag = mag;
    snap.mag_updated = true;

    auto msgs = local_converter.convert(snap);
    auto sensor = sensorsOf(msgs).at(0);
    EXPECT_FLOAT_EQ(sensor.xmag, -0.4f);
    EXPECT_FLOAT_EQ(sensor.ymag, -0.3f);
    EXPECT_FLOAT_EQ(sensor.zmag, 0.5f);
  }

  TEST_F(GzSensorConverterTest, MagEnuFrame)
  {
    auto cfg = makeConfig();
    cfg.gz_magnetometer_frame = "enu";
    cfg.gz_magnetometer_unit = "gauss";
    GzSensorConverter local_converter(cfg);
    gz::msgs::Magnetometer mag = makeMag(0.3, 0.4, 0.5);
    SensorSnapshot snap;
    snap.mag = mag;
    snap.mag_updated = true;

    auto msgs = local_converter.convert(snap);
    auto sensor = sensorsOf(msgs).at(0);
    EXPECT_FLOAT_EQ(sensor.xmag, 0.3f);
    EXPECT_FLOAT_EQ(sensor.ymag, -0.4f);
    EXPECT_FLOAT_EQ(sensor.zmag, -0.5f);
  }

  TEST_F(GzSensorConverterTest, AirspeedAndGpsFromNavsat)
  {
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    gz::msgs::Pose pose = makePose(1.0, 0.0, 0.0, 0.0);
    gz::msgs::NavSat navsat = makeNavSat(-33.5, 151.2, 100.0, 10.0, 5.0, 0.0);
    SensorSnapshot snap;
    snap.imu = imu;
    snap.imu_updated = true;
    snap.pose = pose;
    snap.pose_available = true;
    snap.navsat = navsat;
    snap.navsat_updated = true;

    auto msgs = converter.convert(snap);
    // One message per sample, oldest first: the IMU at 1.5 s, then the NavSat's airspeed
    // HIL_SENSOR and its HIL_GPS, both at 4 s.
    ASSERT_EQ(msgs.size(), 3u);
    EXPECT_EQ(sensorStamps(msgs), (std::vector<std::uint64_t>{kImuStampUsec, kNavsatStampUsec}));
    EXPECT_EQ(msgs.back().msgid, MAVLINK_MSG_ID_HIL_GPS);

    auto gps = findGps(msgs);
    EXPECT_EQ(gps.time_usec, kNavsatStampUsec);
    EXPECT_EQ(gps.lat, static_cast<std::int32_t>(-33.5 * 1e7));
    EXPECT_EQ(gps.lon, static_cast<std::int32_t>(151.2 * 1e7));
    EXPECT_EQ(gps.alt, static_cast<std::int32_t>(100.0 * 1e3));
    EXPECT_EQ(gps.fix_type, 3);
    EXPECT_EQ(gps.satellites_visible, 20);
    EXPECT_EQ(gps.eph, 100);
    EXPECT_EQ(gps.epv, 100);
    EXPECT_EQ(gps.vn, static_cast<std::int16_t>(10.0 * 100.0));
    EXPECT_EQ(gps.ve, static_cast<std::int16_t>(5.0 * 100.0));
    EXPECT_EQ(gps.vd, static_cast<std::int16_t>(0.0));
    EXPECT_EQ(gps.vel, static_cast<std::uint16_t>(std::hypot(5.0, 10.0) * 100.0));
    EXPECT_EQ(gps.cog, static_cast<std::uint16_t>((std::atan2(5.0, 10.0) / M_PI) * 18000.0));

    // The airspeed is the NavSat sample's message, so it carries the NavSat stamp.
    auto airspeed = sensorWith(msgs, kDiffPress);
    EXPECT_EQ(airspeed.time_usec, kNavsatStampUsec);
    // With identity pose the body frame equals NED, so vx = vn = 10.
    EXPECT_GT(airspeed.diff_pressure, 0.0f);
    // The IMU message carries no airspeed bit: one message, one sample.
    auto imu_msg = sensorWith(msgs, kAccel | kGyro);
    EXPECT_EQ(imu_msg.time_usec, kImuStampUsec);
    EXPECT_EQ(imu_msg.fields_updated & kDiffPress, 0u);
  }

  TEST_F(GzSensorConverterTest, AirspeedDiffPressureDeterministicNoNoise)
  {
    gz::msgs::Pose pose = makePose(1.0, 0.0, 0.0, 0.0);
    gz::msgs::NavSat navsat = makeNavSat(0.0, 0.0, 0.0, 20.0, 0.0, 0.0);
    SensorSnapshot snap;
    snap.pose = pose;
    snap.pose_available = true;
    snap.navsat = navsat;
    snap.navsat_updated = true;

    auto msgs1 = converter.convert(snap);
    auto msgs2 = converter.convert(snap);
    EXPECT_EQ(sensorWith(msgs1, kDiffPress).diff_pressure,
              sensorWith(msgs2, kDiffPress).diff_pressure);

    // Reproduce the reference attitude rotation to derive vx (body frame), then the
    // exact no-noise diff_pressure formula.
    const gz::math::Vector3d vel_ned(20.0, 0.0, 0.0);
    const gz::math::Quaterniond q_gr(1.0, 0.0, 0.0, 0.0);
    const gz::math::Quaterniond q_flu_to_frd(0, 1, 0, 0);
    const gz::math::Quaterniond q_enu_to_ned(0, 0.70711, 0.70711, 0);
    const gz::math::Quaterniond q_nb = q_enu_to_ned * q_gr * q_flu_to_frd.Inverse();
    const gz::math::Matrix3d vehicle_attitude(q_nb);
    const double vx = (vehicle_attitude.Transposed() * vel_ned).X();

    const double alt = 0.0;
    const double temperature_local = 288.15 - 0.0065 * alt;
    const double density_ratio = std::pow(288.15 / temperature_local, 4.256);
    const double air_density = 1.225 / density_ratio;
    const double expected = ((vx > 0) - (vx < 0)) * 0.005 * air_density * vx * vx;
    EXPECT_NEAR(static_cast<double>(sensorWith(msgs1, kDiffPress).diff_pressure), expected, 1e-4);
  }

  TEST_F(GzSensorConverterTest, GatingNoFreshDataReturnsEmpty)
  {
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    SensorSnapshot snap;
    snap.imu = imu; // sample present but not updated

    auto msgs = converter.convert(snap);
    EXPECT_EQ(msgs.empty(), true);
  }

  TEST_F(GzSensorConverterTest, ImuOnlyEmitsSensorNotGps)
  {
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    SensorSnapshot snap;
    snap.imu = imu;
    snap.imu_updated = true;

    auto msgs = converter.convert(snap);
    EXPECT_EQ(hasMsgid(msgs, MAVLINK_MSG_ID_HIL_SENSOR), true);
    EXPECT_EQ(hasMsgid(msgs, MAVLINK_MSG_ID_HIL_GPS), false);
  }

  TEST_F(GzSensorConverterTest, NavsatEmitsGpsAndAirspeedSensor)
  {
    // The NavSat callback produces two messages, both stamped with the NavSat header: the
    // airspeed HIL_SENSOR (diff pressure and its temperature) and the HIL_GPS.
    gz::msgs::Pose pose = makePose(1.0, 0.0, 0.0, 0.0);
    gz::msgs::NavSat navsat = makeNavSat(0.0, 0.0, 50.0, 5.0, 0.0, 0.0);
    SensorSnapshot snap;
    snap.pose = pose;
    snap.pose_available = true;
    snap.navsat = navsat;
    snap.navsat_updated = true;

    auto msgs = converter.convert(snap);
    ASSERT_EQ(msgs.size(), 2u);
    // Equal stamps keep the HIL_SENSOR ahead of the HIL_GPS it belongs with.
    EXPECT_EQ(msgs[0].msgid, MAVLINK_MSG_ID_HIL_SENSOR);
    EXPECT_EQ(msgs[1].msgid, MAVLINK_MSG_ID_HIL_GPS);
    EXPECT_EQ(sensorStamps(msgs), (std::vector<std::uint64_t>{kNavsatStampUsec}));
    EXPECT_EQ(sensorsOf(msgs).at(0).fields_updated, kDiffPress);
  }

  TEST_F(GzSensorConverterTest, CombinedSnapshotProducesOneMessagePerCallback)
  {
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    gz::msgs::FluidPressure baro = makeBaro(101325.0);
    gz::msgs::Magnetometer mag = makeMag(0.0003, 0.0004, 0.0005);
    gz::msgs::Pose pose = makePose(1.0, 0.0, 0.0, 0.0);
    gz::msgs::NavSat navsat = makeNavSat(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    SensorSnapshot snap;
    snap.imu = imu;
    snap.imu_updated = true;
    snap.baro = baro;
    snap.baro_updated = true;
    snap.mag = mag;
    snap.mag_updated = true;
    snap.pose = pose;
    snap.pose_available = true;
    snap.navsat = navsat;
    snap.navsat_updated = true;

    auto msgs = converter.convert(snap);
    // imu, baro, mag, then the NavSat's airspeed message and its GPS: five messages, ordered
    // by ascending stamp.
    ASSERT_EQ(msgs.size(), 5u);
    EXPECT_EQ(sensorStamps(msgs), (std::vector<std::uint64_t>{kImuStampUsec, kBaroStampUsec,
                                                              kMagStampUsec, kNavsatStampUsec}));
    EXPECT_EQ(msgs.back().msgid, MAVLINK_MSG_ID_HIL_GPS);

    // Each message carries exactly one sample's fields.
    EXPECT_EQ(sensorWith(msgs, kAccel | kGyro).fields_updated, kAccel | kGyro);
    EXPECT_EQ(sensorWith(msgs, kAccel | kGyro).time_usec, kImuStampUsec);
    EXPECT_EQ(sensorWith(msgs, kBaro).fields_updated, kBaro);
    EXPECT_EQ(sensorWith(msgs, kBaro).time_usec, kBaroStampUsec);
    EXPECT_EQ(sensorWith(msgs, kMag).fields_updated, kMag);
    EXPECT_EQ(sensorWith(msgs, kMag).time_usec, kMagStampUsec);
    EXPECT_EQ(sensorWith(msgs, kDiffPress).fields_updated, kDiffPress);
    EXPECT_EQ(sensorWith(msgs, kDiffPress).time_usec, kNavsatStampUsec);
  }

  TEST_F(GzSensorConverterTest, EveryUpdateFlagCombinationStampsWithItsOwnSample)
  {
    // The complete update-flag matrix. Every message carries exactly the stamps of the
    // samples that updated, in ascending order, and no message is ever stamped 0.
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    gz::msgs::FluidPressure baro = makeBaro(101325.0);
    gz::msgs::Magnetometer mag = makeMag(0.0003, 0.0004, 0.0005);

    for (unsigned flags = 0; flags < 8u; ++flags) {
      SensorSnapshot snap;
      snap.imu = imu;
      snap.baro = baro;
      snap.mag = mag;
      snap.imu_updated = (flags & 0b001u) != 0u;
      snap.baro_updated = (flags & 0b010u) != 0u;
      snap.mag_updated = (flags & 0b100u) != 0u;

      std::vector<std::uint64_t> expected;
      if (snap.imu_updated) {
        expected.push_back(kImuStampUsec);
      }
      if (snap.baro_updated) {
        expected.push_back(kBaroStampUsec);
      }
      if (snap.mag_updated) {
        expected.push_back(kMagStampUsec);
      }

      auto msgs = converter.convert(snap);
      EXPECT_EQ(sensorStamps(msgs), expected) << "update flags " << flags;
      for (std::uint64_t stamp : sensorStamps(msgs)) {
        EXPECT_NE(stamp, 0u) << "update flags " << flags;
      }
    }
  }

  TEST_F(GzSensorConverterTest, EqualStampsMergeIntoOneHilSensor)
  {
    // Two samples from the same simulation step share a stamp, so they are one message: no
    // two messages can ever carry the same time.
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    gz::msgs::FluidPressure baro = makeBaro(101325.0);
    setStamp(baro.mutable_header(), kImuStampUsec);
    SensorSnapshot snap;
    snap.imu = imu;
    snap.imu_updated = true;
    snap.baro = baro;
    snap.baro_updated = true;

    auto msgs = converter.convert(snap);
    ASSERT_EQ(msgs.size(), 1u);
    auto sensor = sensorsOf(msgs).at(0);
    EXPECT_EQ(sensor.time_usec, kImuStampUsec);
    EXPECT_NE(sensor.fields_updated & (kAccel | kGyro), 0u);
    EXPECT_NE(sensor.fields_updated & kBaro, 0u);
  }

  TEST_F(GzSensorConverterTest, SamplesOlderThanTheLastSentStampAreDropped)
  {
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    gz::msgs::FluidPressure baro = makeBaro(101325.0);
    SensorSnapshot snap;
    snap.imu = imu;
    snap.imu_updated = true;
    snap.baro = baro;
    snap.baro_updated = true;
    snap.last_hil_sensor_time_usec = kBaroStampUsec + 1;

    auto msgs = converter.convert(snap);
    EXPECT_EQ(msgs.empty(), true);
  }

  TEST_F(GzSensorConverterTest, OnlySamplesAtOrAfterTheLastSentStampAreConverted)
  {
    // Equal is carried - the sample belongs to the same simulation step as the last message -
    // while the older IMU sample is dropped rather than relabelled with a newer time.
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    gz::msgs::FluidPressure baro = makeBaro(101325.0);
    gz::msgs::Magnetometer mag = makeMag(0.0003, 0.0004, 0.0005);
    SensorSnapshot snap;
    snap.imu = imu;
    snap.imu_updated = true;
    snap.baro = baro;
    snap.baro_updated = true;
    snap.mag = mag;
    snap.mag_updated = true;
    snap.last_hil_sensor_time_usec = kBaroStampUsec;

    auto msgs = converter.convert(snap);
    EXPECT_EQ(sensorStamps(msgs),
              (std::vector<std::uint64_t>{kBaroStampUsec, kMagStampUsec}));
  }

  TEST_F(GzSensorConverterTest, UnsetHeaderStampProducesNoMessage)
  {
    // An unset header is not a sample: copying it would put time_usec = 0 on the wire.
    gz::msgs::IMU imu = makeImu(1, 2, 3, 0.1, 0.2, 0.3);
    setStamp(imu.mutable_header(), 0);
    gz::msgs::NavSat navsat = makeNavSat(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    setStamp(navsat.mutable_header(), 0);
    SensorSnapshot snap;
    snap.imu = imu;
    snap.imu_updated = true;
    snap.navsat = navsat;
    snap.navsat_updated = true;

    auto msgs = converter.convert(snap);
    EXPECT_EQ(msgs.empty(), true);
  }

  TEST_F(GzSensorConverterTest, HilGpsIsNotFilteredByTheLastSensorStamp)
  {
    // HIL_GPS is not the autopilot's clock, so a GPS sample that lost the race to a newer
    // sensor message is still sent, with its own stamp.
    gz::msgs::Pose pose = makePose(1.0, 0.0, 0.0, 0.0);
    gz::msgs::NavSat navsat = makeNavSat(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    SensorSnapshot snap;
    snap.pose = pose;
    snap.pose_available = true;
    snap.navsat = navsat;
    snap.navsat_updated = true;
    snap.last_hil_sensor_time_usec = kNavsatStampUsec + 1;

    auto msgs = converter.convert(snap);
    ASSERT_EQ(msgs.size(), 1u);
    EXPECT_EQ(msgs[0].msgid, MAVLINK_MSG_ID_HIL_GPS);
    EXPECT_EQ(findGps(msgs).time_usec, kNavsatStampUsec);
  }

  TEST_F(GzSensorConverterTest, AirspeedWithoutPoseUsesZeroBodyVelocity)
  {
    gz::msgs::NavSat navsat = makeNavSat(0.0, 0.0, 0.0, 10.0, 0.0, 0.0);
    SensorSnapshot snap;
    snap.navsat = navsat;
    snap.navsat_updated = true;

    auto msgs = converter.convert(snap);
    auto sensor = sensorWith(msgs, kDiffPress);
    // No pose -> body velocity stays zero -> diff_pressure == 0.
    EXPECT_FLOAT_EQ(sensor.diff_pressure, 0.0f);
    EXPECT_NE(sensor.fields_updated & kDiffPress, 0u);
  }
} // namespace pendarlab::sdk::mavlink_hub
