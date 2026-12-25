#pragma once

#include "GzAgentConfig.h"

#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/msgs/pose.pb.h>
#include <mavlink/common/mavlink.h>

#include <memory>
#include <vector>

namespace pendarlab::sdk::mavlink_hub
{
  /** A snapshot of the latest sensor data plus a flag per sensor indicating whether that
      sample still has to be carried in the next message. The snapshot owns copies of the
      samples: no member points into a message that a Gazebo callback may rewrite, so
      convert() reads one stable set of values even while the agent keeps receiving. */
  struct SensorSnapshot
  {
    /// Latest IMU sample, converted only when imu_updated is set.
    gz::msgs::IMU imu;
    /// Latest barometric pressure sample, converted only when baro_updated is set.
    gz::msgs::FluidPressure baro;
    /// Latest magnetometer sample, converted only when mag_updated is set.
    gz::msgs::Magnetometer mag;
    /// Latest pose sample; the attitude the airspeed derivation rotates the GPS velocity with.
    gz::msgs::Pose pose;
    /// Latest NavSat/GPS sample, converted only when navsat_updated is set.
    gz::msgs::NavSat navsat;

    /// Whether these samples have not been carried by a sent message yet.
    bool imu_updated = false;
    /// Whether these samples have not been carried by a sent message yet.
    bool baro_updated = false;
    /// Whether these samples have not been carried by a sent message yet.
    bool mag_updated = false;
    /// Whether this sample has not been carried by a sent message yet.
    bool navsat_updated = false;

    /// Whether a pose sample has been received at all. Unlike the flags above this is not
    /// per-tick state: attitude is an input to the airspeed derivation, not a measurement
    /// the message carries, so the latest pose is used whenever a NavSat sample is converted.
    bool pose_available = false;
  };

  /** Whether the snapshot carries the fresh IMU sample a HIL_SENSOR may be stamped with:
      the IMU must have been updated since the last conversion and its header must carry a
      set Gazebo stamp. A tick that fails this check sends no HIL_SENSOR at all, because
      HIL_SENSOR.time_usec is the autopilot's simulation clock and its only valid source is
      a Gazebo header. @param snap the latest sensor data and update flags. */
  bool carriesHilSensorStamp(const SensorSnapshot& snap);

  /** Converts a SensorSnapshot into HIL_SENSOR / HIL_GPS mavlink messages. The conversion
      is deterministic: outputs are pure functions of the input snapshot + config (no RNG,
      no sensor noise). The class holds no mutexes and no transport; it is unit-testable
      directly from fixed inputs. */
  class GzSensorConverter
  {
  public:
    /** Constructs the converter, capturing the magnetometer unit/frame from the config.
        @param cfg the agent config (used for gz_magnetometer_unit / gz_magnetometer_frame). */
    explicit GzSensorConverter(const GzAgentConfig& cfg);
    /// Destroys the converter.
    ~GzSensorConverter();

    /** Converts a snapshot into sendable mavlink messages. @param snap the latest sensor
        data and update flags. @return the messages to send for this snapshot (empty vector
        if nothing new). */
    std::vector<mavlink_message_t> convert(const SensorSnapshot& snap);

  private:
    struct Impl;
    std::unique_ptr<Impl> d;
  };
} // namespace pendarlab::sdk::mavlink_hub
