#include "AgentReport.h"

#include <gtest/gtest.h>

#include <chrono>
#include <string>

using pendarlab::sdk::mavlink_hub::AgentReport;

namespace
{
  /// A controllable clock: tests advance() time manually instead of sleeping, so the
  /// reported rates are exact.
  class FakeClock
  {
  public:
    std::chrono::steady_clock::time_point now() const { return now_; }
    void advance(std::chrono::steady_clock::duration duration) { now_ += duration; }

  private:
    std::chrono::steady_clock::time_point now_ = std::chrono::steady_clock::now();
  };

  /// Records one event on the given report stream, then advances the clock. Used to build
  /// a deterministic set of rates whose values are easy to predict.
  void noteAndAdvance(std::function<void()> note, FakeClock& clock,
                      std::chrono::steady_clock::duration step)
  {
    note();
    clock.advance(step);
  }
} // namespace

TEST(AgentReport, EmptyReportRendersAZeroPerGroup)
{
  AgentReport report;
  EXPECT_EQ(report.build(), "0|0/0/0/0/0|0/0|0");
}

TEST(AgentReport, ReportIsASingleLineWithoutLabels)
{
  AgentReport report;
  const std::string text = report.build();
  EXPECT_EQ(text.find('\n'), std::string::npos);
  EXPECT_EQ(text.find('\r'), std::string::npos);
  // The report carries only digits and separators — no letters (no inline labels).
  for (char c : text) {
    EXPECT_EQ((c == '0' || c == '/' || c == '|'), true);
  }
}

TEST(AgentReport, RendersInTheTxGzRxGzTxMavRxMavGroupOrder)
{
  AgentReport report;
  const std::string text = report.build();
  // Groups are separated by '|' in the order tx_gz | rx_gz | tx_mav | rx_mav; the rx_gz
  // group bundles five values and the tx_mav group two, separated by '/'.
  ASSERT_EQ(text.size(), size_t(17));
  EXPECT_EQ(text, "0"          // tx_gz (actuator)
                  "|"          // group separator
                  "0/0/0/0/0"  // rx_gz (imu, baro, mag, pose, navsat)
                  "|"          // group separator
                  "0/0"        // tx_mav (HIL_SENSOR, HIL_GPS)
                  "|"          // group separator
                  "0");        // rx_mav (HIL_ACTUATOR_CONTROLS)
}

TEST(AgentReport, ReportsRoundedIntegerRatesPerStream)
{
  FakeClock clock;
  AgentReport report([&clock]() { return clock.now(); });

  // Actuator (tx_gz): 5 events 0.125 s apart -> the 5-ts window spans 0.5 s -> 8 Hz.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteActuatorPublish(); }, clock, std::chrono::milliseconds(125));
  }
  // IMU (rx_gz 1): 5 events 0.25 s apart -> the window spans 1 s -> 4 Hz.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteImu(); }, clock, std::chrono::milliseconds(250));
  }
  // Baro (rx_gz 2): 5 events 0.25 s apart -> 4 Hz.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteBaro(); }, clock, std::chrono::milliseconds(250));
  }
  // Mag, pose, navsat (rx_gz 3-5): no events -> 0 Hz.
  // HIL_SENSOR (tx_mav 1): 5 events 0.125 s apart -> 8 Hz.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteHilSensorSend(); }, clock, std::chrono::milliseconds(125));
  }
  // HIL_GPS (tx_mav 2): 5 events 0.5 s apart -> the window spans 2 s -> 4/2 = 2 Hz.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteHilGpsSend(); }, clock, std::chrono::milliseconds(500));
  }
  // HIL_ACTUATOR_CONTROLS (rx_mav): 5 events 1 s apart -> the window spans 4 s ->
  // 4/4 = 1 Hz, rounded to 1.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteHilActuatorControlsReceive(); }, clock, std::chrono::seconds(1));
  }

  EXPECT_EQ(report.build(), "8|4/4/0/0/0|8/2|1");
}

TEST(AgentReport, TellsTheSensorAndGpsSendRatesApart)
{
  FakeClock clock;
  AgentReport report([&clock]() { return clock.now(); });
  // Only HIL_SENSOR traffic: the sensor rate is non-zero and the GPS rate stays zero.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteHilSensorSend(); }, clock, std::chrono::milliseconds(125));
  }
  EXPECT_EQ(report.build(), "0|0/0/0/0/0|8/0|0");
}

TEST(AgentReport, ReportsAGpsRateFromGpsSendsAlone)
{
  FakeClock clock;
  AgentReport report([&clock]() { return clock.now(); });
  // Only HIL_GPS traffic: the GPS rate is non-zero and the sensor rate stays zero, so a
  // sent HIL_GPS that the report ignored would leave the tx_mav group at 0/0.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteHilGpsSend(); }, clock, std::chrono::milliseconds(125));
  }
  EXPECT_EQ(report.build(), "0|0/0/0/0/0|0/8|0");
}

TEST(AgentReport, RoundsFractionsToTheNearestHz)
{
  FakeClock clock;
  AgentReport report([&clock]() { return clock.now(); });
  // NavSat (rx_gz 5): 5 events 0.3 s apart -> the 5-ts window spans 1.2 s -> 4/1.2 ≈ 3.33
  // Hz, rounded to 3.
  for (int i = 0; i < 5; i++) {
    noteAndAdvance([&]() { report.noteNavsat(); }, clock, std::chrono::milliseconds(300));
  }
  EXPECT_EQ(report.build(), "0|0/0/0/0/3|0/0|0");
}
