/**
 * @file sensor_test.cpp
 * @brief Tests the calculations of one sensor: units, lost data, calibration and orientation.
 */

#include "sensors/sensor.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace delsys_trignosdk_client::test
{
namespace
{

constexpr double kRate = 100.0;        /**< moments per second in these tests [Hz] */
constexpr double kGravity = 9.80665;   /**< one g [m/s^2] */
constexpr std::size_t kEmgColumn = 3;  /**< of the sensor */
constexpr std::size_t kAuxColumn = 27; /**< the same */

/** @brief Settings with one filter. */
Settings with(Filter filter)
{
  Settings settings;
  settings.sensors.resize(4);
  settings.sensors[3].name = "right_foot";
  settings.filter = filter;
  return settings;
}

/** @brief A sensor with one electrode, ACC in g and GYRO and MAG in SI units. */
SensorLayout layoutOf()
{
  SensorLayout layout;
  layout.is_on = true;
  layout.ports = {Columns{kEmgColumn, 1, true}, Columns{kAuxColumn, 9, true}};
  layout.emg_scales = {1e-3};
  layout.acceleration = Axes{kAuxColumn, kGravity};
  layout.angular_velocity = Axes{kAuxColumn + 3, 1.0};
  layout.magnetic_field = Axes{kAuxColumn + 6, 1e-6};
  return layout;
}

/** @brief A table of zeros. */
Table empty(Port port, std::size_t rows)
{
  Table table;
  table.columns = kColumns[static_cast<std::size_t>(port)];
  table.rows = rows;
  table.arrival = Clock::now();
  table.numbers.assign(table.columns * rows, 0.0F);
  return table;
}

/** @brief Finds the heading of a sensor that lies flat [rad]. */
double headingOf(const Quaternion & q)
{
  return 2.0 * std::atan2(q[3], q[0]);
}

/** @brief Finds how far the vertical of a sensor is from up [rad]. */
double tiltOf(const Quaternion & q)
{
  return 2.0 * std::atan2(std::hypot(q[1], q[2]), std::hypot(q[0], q[3]));
}

/** @brief Checks that two vectors are the same; the numbers of the base have 4 bytes only. */
void expectSame(const Vector3 & a, const Vector3 & b)
{
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_NEAR(a[i], b[i], 1e-5) << "axis " << i;
  }
}

/** @brief One sensor. */
class SensorTest : public testing::Test
{
protected:
  /** @brief Makes the sensor. */
  void make(const Settings & settings, const SensorLayout & layout = layoutOf())
  {
    sensor_ = std::make_unique<Sensor>(settings, 3, layout, kRate);
  }

  /** @brief Sends moments with the same values, and gives what comes of the last. */
  InertialSample send(
    int count, const Vector3 & angular_velocity, const Vector3 & up = {0.0, 0.0, 1.0})
  {
    Table table = empty(Port::AUX, 1);
    for (std::size_t i = 0; i < 3; ++i) {
      table.numbers[kAuxColumn + i] = static_cast<float>(up[i]);
      table.numbers[kAuxColumn + 3 + i] = static_cast<float>(angular_velocity[i]);
    }
    table.numbers[kAuxColumn + 6] = 20.0F; /* north is along x, and down */
    table.numbers[kAuxColumn + 8] = -40.0F;
    return give(count, table);
  }

  /** @brief Sends moments that the radio has lost. */
  InertialSample lose(int count) { return give(count, empty(Port::AUX, 1)); }

  /** @brief Gives a table some times, and returns what comes of the last. */
  InertialSample give(int count, Table table)
  {
    InertialFrame inertial;
    for (int i = 0; i < count; ++i) {
      inertial.sensors.clear();
      table.counter = counter_++;
      sensor_->take(Port::AUX, table);
      sensor_->addInertial(table, 0, inertial);
    }
    return inertial.sensors.at(0);
  }

  /** @brief Calibrates, with the sensor still for 3 s. */
  void calibrate(const Vector3 & offset)
  {
    sensor_->chips().beginCalibration();
    send(300, offset);
    const Error error = sensor_->chips().finishCalibration(150);
    ASSERT_FALSE(error) << error.message;
  }

  std::unique_ptr<Sensor> sensor_;
  std::uint64_t counter_{0}; /**< of the next radio frame */
};

/* -- The values -------------------------------------------------------------------------------- */

TEST_F(SensorTest, TheEmgGetsItsUnit)
{
  make(with(Filter::VQF));
  Table table = empty(Port::EMG, 2);
  table.numbers[kEmgColumn] = 0.25F;
  table.numbers[16 + kEmgColumn] = -0.5F;
  Emg emg;
  sensor_->take(Port::EMG, table);
  sensor_->addEmg(table, emg);
  ASSERT_EQ(emg.channels.size(), 1U);
  EXPECT_EQ(emg.channels[0].sensor, 3U);
  EXPECT_EQ(emg.channels[0].voltage, (std::vector<double>{0.25e-3, -0.5e-3}));
  EXPECT_EQ(sensor_->received(), 1U);
  EXPECT_EQ(sensor_->lastSeen(), table.arrival);
}

TEST_F(SensorTest, OnlyZerosAreLostData)
{
  make(with(Filter::VQF));
  Table table = empty(Port::EMG, 2);
  table.numbers[kEmgColumn + 1] = 1.0F; /* another sensor */
  Emg emg;
  sensor_->take(Port::EMG, table);
  sensor_->addEmg(table, emg);
  EXPECT_TRUE(std::isnan(emg.channels.at(0).voltage.at(1)));
  EXPECT_EQ(sensor_->received(), 0U);
  EXPECT_TRUE(std::isnan(lose(1).acceleration[2]));
}

TEST_F(SensorTest, AFootSwitchThatShows0IsNotLost)
{
  SensorLayout layout;
  layout.is_on = true;
  layout.ports = {Columns{kEmgColumn, 1, false}, Columns{kAuxColumn, 1, false}};
  layout.others[0].push_back({0, ChannelKind::FOOT_SWITCH, kEmgColumn, 1.0});
  layout.others[1].push_back({1, ChannelKind::FOOT_SWITCH, kAuxColumn, 1.0});
  make(with(Filter::VQF), layout);
  for (const Port port : {Port::EMG, Port::AUX}) {
    const Table table = empty(port, 2);
    Others others;
    sensor_->take(port, table);
    sensor_->addOthers(port, table, others);
    ASSERT_EQ(others.channels.size(), 1U);
    EXPECT_EQ(others.channels[0].kind, ChannelKind::FOOT_SWITCH);
    EXPECT_EQ(others.channels[0].values, (std::vector<double>{0.0, 0.0}));
  }
  EXPECT_EQ(sensor_->received(), 1U) << "both ports have the same radio frame";
}

TEST_F(SensorTest, AMissingPartOfTheInertialSensorIsNaN)
{
  SensorLayout layout = layoutOf();
  layout.angular_velocity.reset();
  layout.magnetic_field.reset();
  make(with(Filter::VQF), layout);
  const InertialSample values = send(1, {});
  expectSame(values.acceleration, {0.0, 0.0, kGravity});
  EXPECT_TRUE(std::isnan(values.angular_velocity[0]));
  EXPECT_TRUE(std::isnan(values.magnetic_field[0]));
  EXPECT_TRUE(std::isnan(values.orientation[0]));
  EXPECT_FALSE(sensor_->hasGyroscope());
  EXPECT_FALSE(sensor_->chips().problem()) << "there is nothing to calibrate";
}

TEST_F(SensorTest, WithoutAnAccelerometerOnlyTheGyroscopeIsCalibrated)
{
  SensorLayout layout = layoutOf();
  layout.acceleration.reset();
  layout.magnetic_field.reset();
  make(with(Filter::VQF), layout);
  calibrate({0.0, 0.0, 0.03});
  const InertialSample values = send(1, {0.0, 0.0, 1.03});
  expectSame(values.angular_velocity, {0.0, 0.0, 1.0});
  EXPECT_TRUE(std::isnan(values.acceleration[0]));
  EXPECT_TRUE(std::isnan(values.orientation[0]));
}

TEST_F(SensorTest, TheInertialSensorCanBeOff)
{
  Settings settings = with(Filter::VQF);
  settings.inertial = false;
  make(settings);
  InertialFrame inertial;
  sensor_->addInertial(empty(Port::AUX, 1), 0, inertial);
  EXPECT_TRUE(inertial.sensors.empty());
  EXPECT_FALSE(sensor_->hasGyroscope());
  EXPECT_FALSE(sensor_->chips().problem());
}

/* -- The filter -------------------------------------------------------------------------------- */

TEST_F(SensorTest, TheOrientationCanComeFromTheSensorItself)
{
  SensorLayout layout = layoutOf();
  layout.ports[1].count = 4;
  layout.acceleration.reset();
  layout.angular_velocity.reset();
  layout.magnetic_field.reset();
  layout.orientation = kAuxColumn;
  make(with(Filter::DEVICE), layout);
  EXPECT_FALSE(sensor_->hasGyroscope());
  Table table = empty(Port::AUX, 1);
  for (std::size_t i = 0; i < 4; ++i) {
    table.numbers[kAuxColumn + i] = i == 0 ? 0.8F : (i == 3 ? 0.6F : 0.0F);
  }
  const InertialSample sample = give(1, table);
  EXPECT_NEAR(sample.orientation[0], 0.8, 1e-6);
  EXPECT_NEAR(sample.orientation[3], 0.6, 1e-6);
  EXPECT_TRUE(std::isnan(sample.acceleration[0]));
  EXPECT_TRUE(std::isnan(lose(1).orientation[0]));
}

TEST_F(SensorTest, TheOrientationComesFromTheFilter)
{
  make(with(Filter::VQF));
  EXPECT_NEAR(send(1, {}).orientation[0], 1.0, 1e-6);
  make(with(Filter::NONE));
  EXPECT_TRUE(std::isnan(send(1, {}).orientation[0]));
}

TEST_F(SensorTest, LostDataIsFilledIn)
{
  for (const Filter filter : {Filter::VQF, Filter::COMPLEMENTARY}) {
    make(with(filter));
    send(21, {0.0, 0.0, 1.0});
    lose(9);
    /* Each of the 101 moments turned it, also those that were lost. */
    EXPECT_NEAR(headingOf(send(71, {0.0, 0.0, 1.0}).orientation), 1.01, 0.02);
  }
}

TEST_F(SensorTest, AfterALongerGapItIsNotCalibratedAndBeginsAgain)
{
  make(with(Filter::VQF));
  lose(50); /* before the first moment it is no gap */
  calibrate({0.0, 0.0, 0.03});
  const Clock::time_point start = send(100, {0.0, 0.0, 1.03}).start;
  lose(29); /* 0.29 s: not too long */
  InertialSample sample = send(1, {0.0, 0.0, 0.03});
  EXPECT_TRUE(sensor_->chips().calibration().is_done);
  EXPECT_EQ(sample.start, start);
  EXPECT_GT(headingOf(sample.orientation), 0.9);

  lose(40);
  sample = send(1, {0.0, 0.0, 0.03}, {0.0, 1.0, 0.0}); /* its y axis points up now */
  const Quaternion & q = sample.orientation;
  EXPECT_NEAR(2.0 * (q[2] * q[3] + q[0] * q[1]), 1.0, 1e-6) << "the tilt is right";
  EXPECT_NE(sample.start, start);
  EXPECT_FALSE(sensor_->chips().calibration().is_done);
  EXPECT_NEAR(sample.angular_velocity[2], 0.03, 1e-6) << "the old offset is gone too";
  EXPECT_EQ(
    sensor_->chips().problem().message,
    "The sensor right_foot is not calibrated any more: its data stopped.");
}

TEST_F(SensorTest, OneMissingValueDoesNotStayInTheFilter)
{
  make(with(Filter::VQF));
  send(1, {});
  EXPECT_TRUE(std::isnan(send(1, {kNaN, 0.0, 0.0}).orientation[0]));
  EXPECT_NEAR(send(1, {}).orientation[0], 1.0, 1e-6);
}

TEST_F(SensorTest, TheMagnetometerGivesTheHeading)
{
  Settings settings = with(Filter::VQF);
  settings.magnetometer = true;
  make(settings);
  /* x of the sensor points north: in the frame of VQF north is y. */
  const InertialSample values = send(2000, {});
  EXPECT_NEAR(headingOf(values.orientation), M_PI / 2.0, 0.02);
  EXPECT_NEAR(values.magnetic_field[0], 20e-6, 1e-9);
}

TEST_F(SensorTest, TheComplementaryFilterPullsTheTiltToTheAccelerometer)
{
  make(with(Filter::COMPLEMENTARY));
  EXPECT_NEAR(tiltOf(send(1, {}).orientation), 0.0, 1e-6);
  const Vector3 tilted{0.0, std::sin(0.2), std::cos(0.2)};
  EXPECT_NEAR(tiltOf(send(1, {}, tilted).orientation), 0.02 * 0.2, 1e-4) << "0.01 s of 0.5 s";
  EXPECT_NEAR(tiltOf(send(300, {}, tilted).orientation), 0.2, 1e-3);
  EXPECT_NEAR(headingOf(send(100, {0.0, 0.0, 1.0}).orientation), 1.0, 0.02)
    << "the gyroscope alone";
}

TEST_F(SensorTest, TheComplementaryFilterIsAsFastAtEachRate)
{
  const Vector3 flat{0.0, 0.0, 9.81};
  const Vector3 tilted{0.0, 9.81 * std::sin(0.2), 9.81 * std::cos(0.2)};
  for (const double rate : {50.0, 148.0, 963.0}) {
    const auto filter = makeOrientationFilter(Filter::COMPLEMENTARY, false, rate);
    filter->update({{}, flat, {}});
    for (int i = 0; i < std::lround(0.5 * rate); ++i) {
      filter->update({{}, tilted, {}});
    }
    EXPECT_NEAR(tiltOf(filter->orientation()), 0.2 * (1.0 - std::exp(-1.0)), 1e-3) << rate << " Hz";
  }
}

TEST_F(SensorTest, TheComplementaryFilterIgnoresAStrongShake)
{
  make(with(Filter::COMPLEMENTARY));
  send(1, {});
  EXPECT_NEAR(tiltOf(send(50, {}, {1.0, 0.0, 1.0}).orientation), 0.0, 1e-6);
  EXPECT_NEAR(tiltOf(send(1, {}, {0.0, 0.0, 0.0}).orientation), 0.0, 1e-6) << "it falls";
}

TEST_F(SensorTest, TheComplementaryFilterNeedsTheCalibration)
{
  make(with(Filter::COMPLEMENTARY));
  const Vector3 offset{0.0, 0.0, 0.0175}; /* one degree per second about the vertical */
  EXPECT_NEAR(headingOf(send(3000, offset).orientation), 0.525, 0.01) << "it does not learn it";
  calibrate(offset);
  EXPECT_NEAR(headingOf(send(3000, offset).orientation), 0.0, 1e-3) << "it does not drift";
}

TEST_F(SensorTest, TheFilterKnowsWhenItIsStill)
{
  make(with(Filter::VQF));
  EXPECT_FALSE(send(10, {}).is_at_rest);
  EXPECT_TRUE(send(300, {}).is_at_rest);
  EXPECT_FALSE(send(1, {}).is_disturbed) << "nobody uses the magnetometer";
}

/* -- The calibration --------------------------------------------------------------------------- */

TEST_F(SensorTest, ACalibrationTakesTheOffsetOffAndBeginsTheHeadingAgain)
{
  make(with(Filter::VQF));
  EXPECT_EQ(sensor_->chips().problem().code, ErrorCode::NOT_CALIBRATED);
  EXPECT_GT(headingOf(send(100, {0.0, 0.0, 1.0}).orientation), 0.9);
  calibrate({0.01, 0.0, 0.03});
  expectSame(sensor_->chips().calibration().offset, {0.01, 0.0, 0.03});
  const InertialSample sample = send(1, {0.01, 0.0, 0.03});
  expectSame(sample.angular_velocity, {0.0, 0.0, 0.0});
  EXPECT_NEAR(headingOf(sample.orientation), 0.0, 1e-6);

  /* A second time it measures the whole offset, not what is left of it. */
  calibrate({0.02, 0.0, 0.03});
  expectSame(sensor_->chips().calibration().offset, {0.02, 0.0, 0.03});
}

TEST_F(SensorTest, AfterAFaultTheOldCalibrationStays)
{
  make(with(Filter::NONE));
  calibrate({0.02, 0.0, 0.0});

  sensor_->chips().beginCalibration();
  for (int i = 0; i < 200; ++i) {
    send(1, {std::sin(0.1 * i), 0.0, 0.0});
  }
  EXPECT_EQ(sensor_->chips().finishCalibration(150).code, ErrorCode::MOVED);

  sensor_->chips().beginCalibration();
  send(100, {0.1, 0.0, 0.0});
  EXPECT_EQ(sensor_->chips().finishCalibration(150).code, ErrorCode::TOO_FEW_SAMPLES);
  expectSame(sensor_->chips().calibration().offset, {0.02, 0.0, 0.0});
}

}  // namespace
}  // namespace delsys_trignosdk_client::test
