#pragma once

#include "GzAgentConfig.h"

#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/msgs/pose.pb.h>
#include <mavlink/common/mavlink.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace pendarlab::sdk::mavlink_hub
{
  /** A snapshot of the latest sensor data plus a flag per sensor indicating whether that
      sample still has to be sent. The snapshot owns copies of the samples: no member points
      into a message that a Gazebo callback may rewrite, so convert() reads one stable set of
      values even while the agent keeps receiving. */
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

    /// Whether these samples have not been sent yet.
    bool imu_updated = false;
    /// Whether these samples have not been sent yet.
    bool baro_updated = false;
    /// Whether these samples have not been sent yet.
    bool mag_updated = false;
    /// Whether this sample has not been sent yet.
    bool navsat_updated = false;

    /// Whether a pose sample has been received at all. Unlike the flags above this is not
    /// per-tick state: attitude is an input to the airspeed derivation, not a measurement
    /// the message carries, so the latest pose is used whenever a NavSat sample is converted.
    bool pose_available = false;

    /// Stamp of the last HIL_SENSOR that was actually written to the endpoint, in
    /// microseconds, or 0 when none has been sent yet. A sample whose header stamp is older
    /// than this one has already been overtaken, so it is dropped rather than relabelled
    /// with a time it was not measured at.
    std::uint64_t last_hil_sensor_time_usec = 0;
  };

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

    /** Converts a snapshot into sendable mavlink messages. One HIL_SENSOR is produced per
        Gazebo stamp: every fresh sample becomes a message stamped with its own header, and
        samples that share a stamp (one simulation step produced them) share a message.
        Samples older than snap.last_hil_sensor_time_usec and samples with an unset header
        are dropped. The returned vector is ordered by ascending stamp.
        @param snap the latest sensor data, update flags and last sent stamp.
        @return the messages to send for this snapshot, oldest first (empty if nothing new). */
    std::vector<mavlink_message_t> convert(const SensorSnapshot& snap);

  private:
    struct Impl;
    std::unique_ptr<Impl> d;
  };
} // namespace pendarlab::sdk::mavlink_hub
