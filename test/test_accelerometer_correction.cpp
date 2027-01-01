/*******************************************************************************
*   Copyright (C) 2024-2026 Cardinal Space Mining Club                         *
*                                                                              *
*                                 ;xxxxxxx:                                    *
*                                ;$$$$$$$$$       ...::..                      *
*                                $$$$$$$$$$x   .:::::::::::..                  *
*                             x$$$$$$$$$$$$$$::::::::::::::::.                 *
*                         :$$$$$&X;      .xX:::::::::::::.::...                *
*                 .$$Xx++$$$$+  :::.     :;:   .::::::.  ....  :               *
*                :$$$$$$$$$  ;:      ;xXXXXXXXx  .::.  .::::. .:.              *
*               :$$$$$$$$: ;      ;xXXXXXXXXXXXXx: ..::::::  .::.              *
*              ;$$$$$$$$ ::   :;XXXXXXXXXXXXXXXXXX+ .::::.  .:::               *
*               X$$$$$X : +XXXXXXXXXXXXXXXXXXXXXXXX; .::  .::::.               *
*                .$$$$ :xXXXXXXXXXXXXXXXXXXXXXXXXXXX.   .:::::.                *
*                 X$$X XXXXXXXXXXXXXXXXXXXXXXXXXXXXx:  .::::.                  *
*                 $$$:.XXXXXXXXXXXXXXXXXXXXXXXXXXX  ;; ..:.                    *
*                 $$& :XXXXXXXXXXXXXXXXXXXXXXXX;  +XX; X$$;                    *
*                 $$$: XXXXXXXXXXXXXXXXXXXXXX; :XXXXX; X$$;                    *
*                 X$$X XXXXXXXXXXXXXXXXXXX; .+XXXXXXX; $$$                     *
*                 $$$$ ;XXXXXXXXXXXXXXX+  +XXXXXXXXx+ X$$$+                    *
*               x$$$$$X ;XXXXXXXXXXX+ :xXXXXXXXX+   .;$$$$$$                   *
*              +$$$$$$$$ ;XXXXXXx;;+XXXXXXXXX+    : +$$$$$$$$                  *
*               +$$$$$$$$: xXXXXXXXXXXXXXX+      ; X$$$$$$$$                   *
*                :$$$$$$$$$. +XXXXXXXXX;      ;: x$$$$$$$$$                    *
*                ;x$$$$XX$$$$+ .;+X+      :;: :$$$$$xX$$$X                     *
*               ;;;;;;;;;;X$$$$$$$+      :X$$$$$$&.                            *
*               ;;;;;;;:;;;;;x$$$$$$$$$$$$$$$$x.                               *
*               :;;;;;;;;;;;;.  :$$$$$$$$$$X                                   *
*                .;;;;;;;;:;;    +$$$$$$$$$                                    *
*                  .;;;;;;.       X$$$$$$$:                                    *
*                                                                              *
*   Unless required by applicable law or agreed to in writing, software        *
*   distributed under the License is distributed on an "AS IS" BASIS,          *
*   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.   *
*   See the License for the specific language governing permissions and        *
*   limitations under the License.                                             *
*                                                                              *
*******************************************************************************/
/*  AccelerometerCorrection on recordings of the real IMU (test/data/imu_*)
 *  and on a made-up one, whose true acceleration is known.
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>

#include <Eigen/Geometry>

#include "imu/accelerometer_correction.hpp"
#include "support/imu_recording.hpp"
#include "support/mscap.hpp"

using multiscan::AccelerometerCorrection;
using multiscan::DEFAULT_CALIBRATION;
using ms_test::RecordedImuSample;
using ImuState = AccelerometerCorrection::ImuState;
using Basis = AccelerometerCorrection::Basis;
using Vector = Eigen::Vector3d;

namespace
{

constexpr double GRAVITY = 9.8;
constexpr uint64_t SAMPLE_PERIOD_US = 10'000;
constexpr uint64_t LONG_AFTER_START_US = 600'000'000;
/* Up on LANCE-2 standing level: upside down and pitched by 20 deg. */
const Vector UP_ON_ROBOT{-0.34202, 0., -0.93969};

double angleDeg(const Vector& a, const Vector& b)
{
    return std::atan2(a.cross(b).norm(), a.dot(b)) * 180. / M_PI;
}

Vector accelerationOf(const multiscan::compact::ImuSample& sample)
{
    return {
        sample.acceleration[0],
        sample.acceleration[1],
        sample.acceleration[2]};
}

/* The times (s, from the first sample) at which the state changed. */
std::vector<double> run(
    AccelerometerCorrection& correction,
    const std::vector<RecordedImuSample>& recording)
{
    std::vector<double> changes;
    for (const RecordedImuSample& recorded : recording)
    {
        auto sample = recorded.sample;
        correction.setTemperature(recorded.temperature_c);
        if (correction.correct(sample))
        {
            changes.push_back(
                (sample.time_us - recording.front().sample.time_us) * 1e-6);
        }
    }
    return changes;
}

/* A sensor with exactly the calibrated error, and noise like the real one. */
class MadeUpSensor
{
public:
    /* Lies still with that side up, at a temperature that may change. */
    RecordedImuSample next(const Vector& up, double temperature_c)
    {
        RecordedImuSample recorded;
        recorded.temperature_c = temperature_c;
        recorded.sample.time_us = this->time_us;
        this->time_us += SAMPLE_PERIOD_US;
        const Vector offset = DEFAULT_CALIBRATION.offsetAt(temperature_c);
        for (size_t axis = 0; axis < 3; axis++)
        {
            recorded.sample.acceleration[axis] = static_cast<float>(
                DEFAULT_CALIBRATION.scale[axis] * GRAVITY * up[axis] +
                offset[axis] - this->taken_out[axis] + this->noise(this->rng));
        }
        return recorded;
    }

    void correctItself(double temperature_c)
    {
        this->taken_out = DEFAULT_CALIBRATION.offsetAt(temperature_c);
    }

    void restart(uint64_t time_us)
    {
        this->taken_out.setZero();
        this->time_us = time_us;
    }

public:
    uint64_t time_us{LONG_AFTER_START_US};

protected:
    Vector taken_out{0., 0., 0.};
    std::mt19937 rng{7};
    std::normal_distribution<double> noise{0., 0.015};
};

/* Runs the made-up sensor for a while. Returns the largest error of up, from
 * means over 1 s, leaving out the first settle_s seconds. */
double worstTiltDeg(
    MadeUpSensor& sensor,
    AccelerometerCorrection& correction,
    double seconds,
    double settle_s,
    const std::function<double(double)>& temperatureAt)
{
    double worst = 0.;
    for (int second = 0; second < static_cast<int>(seconds); second++)
    {
        Vector sum = Vector::Zero();
        for (int i = 0; i < 100; i++)
        {
            const double temperature_c = temperatureAt(second + i * 0.01);
            RecordedImuSample recorded =
                sensor.next(UP_ON_ROBOT, temperature_c);
            correction.setTemperature(temperature_c);
            correction.correct(recorded.sample);
            for (size_t axis = 0; axis < 3; axis++)
            {
                sum[axis] += recorded.sample.acceleration[axis];
            }
        }
        if (second >= settle_s)
        {
            worst = std::max(worst, angleDeg(sum, UP_ON_ROBOT));
        }
    }
    return worst;
}

}  // namespace



// --- Recordings --------------------------------------------------------------

TEST(AccelerometerCorrection, NoticesTheRealSelfCorrection)
{
    const auto recording =
        ms_test::readImuRecording(ms_test::fixture("imu_tilts.csv.gz"));
    ASSERT_GT(recording.size(), 15000u);
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    const std::vector<double> changes = run(correction, recording);
    ASSERT_EQ(changes.size(), 1u);
    EXPECT_GT(changes[0], 75.8);  // it happened at 76 s
    EXPECT_LT(changes[0], 80.5);
    EXPECT_EQ(correction.state(), ImuState::SelfCorrected);
    EXPECT_EQ(correction.basis(), Basis::Measured);
}

TEST(AccelerometerCorrection, NoFalseAlarmOnTheRobot)
{
    const auto recording =
        ms_test::readImuRecording(ms_test::fixture("imu_robot.csv.gz"));
    ASSERT_GT(recording.size(), 11000u);
    for (const double warmer : {-8., 0., 8.})
    {
        auto shifted = recording;
        for (RecordedImuSample& recorded : shifted)
        {
            recorded.temperature_c += warmer;
        }
        AccelerometerCorrection correction{DEFAULT_CALIBRATION};
        EXPECT_TRUE(run(correction, shifted).empty()) << warmer;
        EXPECT_EQ(correction.basis(), Basis::Measured) << warmer;
    }
}

/* The robot never saw a self-correction, so it is made up in its recording. */
TEST(AccelerometerCorrection, NoticesASelfCorrectionOnTheRobot)
{
    auto recording =
        ms_test::readImuRecording(ms_test::fixture("imu_robot.csv.gz"));
    constexpr double HAPPENS_AT_S = 32.5;  // standing
    for (RecordedImuSample& recorded : recording)
    {
        const double time_s =
            (recorded.sample.time_us - recording.front().sample.time_us) * 1e-6;
        if (time_s < HAPPENS_AT_S)
        {
            continue;
        }
        const Vector offset =
            DEFAULT_CALIBRATION.offsetAt(recorded.temperature_c);
        for (size_t axis = 0; axis < 3; axis++)
        {
            recorded.sample.acceleration[axis] -=
                static_cast<float>(offset[axis]);
        }
    }
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    const std::vector<double> changes = run(correction, recording);
    ASSERT_EQ(changes.size(), 1u);
    EXPECT_GT(changes[0], HAPPENS_AT_S);
    EXPECT_LT(changes[0], HAPPENS_AT_S + 2.);
}

TEST(AccelerometerCorrection, TellsTheStateWhenStartedLate)
{
    const auto recording = ms_test::readImuRecording(
        ms_test::fixture("imu_self_corrected.csv.gz"));
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    const std::vector<double> changes = run(correction, recording);
    ASSERT_EQ(changes.size(), 1u);
    EXPECT_LT(changes[0], 3.);
    EXPECT_EQ(correction.state(), ImuState::SelfCorrected);
    // Not seen happening, so nothing is known to take out
    EXPECT_EQ(correction.offset(), Vector::Zero());
}



// --- Made-up sensor ----------------------------------------------------------

TEST(AccelerometerCorrection, FollowsTheTemperature)
{
    const auto warmUp = [](double time_s) { return 20. + time_s * 0.05; };
    MadeUpSensor sensor;
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    EXPECT_LT(worstTiltDeg(sensor, correction, 600., 0., warmUp), 0.05);
    EXPECT_EQ(correction.state(), ImuState::Raw);
}

/* What is left after a self-correction changes with the temperature too. */
TEST(AccelerometerCorrection, FollowsTheTemperatureAfterASelfCorrection)
{
    MadeUpSensor sensor;
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    worstTiltDeg(sensor, correction, 5., 0., [](double) { return 25.; });
    sensor.correctItself(25.);
    const auto warmUp = [](double time_s) { return 25. + time_s * 0.05; };
    EXPECT_LT(worstTiltDeg(sensor, correction, 500., 3., warmUp), 0.05);
    EXPECT_EQ(correction.state(), ImuState::SelfCorrected);
}

/* Noticed by the length only, because samples were missing when it happened. It
 * was raw before, so it happened at about the temperature of now. */
TEST(AccelerometerCorrection, RemembersTheTemperatureWithoutAJump)
{
    const auto constant = [](double) { return 25.; };
    MadeUpSensor sensor;
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    worstTiltDeg(sensor, correction, 20., 0., constant);
    ASSERT_EQ(correction.basis(), Basis::Measured);
    sensor.time_us += 5'000'000;
    sensor.correctItself(25.);
    worstTiltDeg(sensor, correction, 20., 0., constant);
    ASSERT_EQ(correction.state(), ImuState::SelfCorrected);
    const auto warmUp = [](double time_s) { return 25. + time_s * 0.05; };
    EXPECT_LT(worstTiltDeg(sensor, correction, 500., 0., warmUp), 0.05);
}

TEST(AccelerometerCorrection, SensorRestartMeansRaw)
{
    const auto constant = [](double) { return 40.; };
    MadeUpSensor sensor;
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    sensor.correctItself(40.);
    worstTiltDeg(sensor, correction, 5., 0., constant);
    ASSERT_EQ(correction.state(), ImuState::SelfCorrected);
    sensor.restart(30'000'000);
    EXPECT_LT(worstTiltDeg(sensor, correction, 20., 0., constant), 0.05);
    EXPECT_EQ(correction.state(), ImuState::Raw);
}

TEST(AccelerometerCorrection, KnowsTheStateRightAfterSwitchingOn)
{
    MadeUpSensor sensor;
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    correction.setTemperature(25.);
    EXPECT_EQ(correction.basis(), Basis::Assumed);
    sensor.restart(30'000'000);
    auto sample = sensor.next(UP_ON_ROBOT, 25.).sample;
    correction.correct(sample);
    EXPECT_EQ(correction.basis(), Basis::SwitchedOn);
}

TEST(AccelerometerCorrection, LeavesSamplesAloneWithoutATemperature)
{
    MadeUpSensor sensor;
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    correction.setTemperature(std::nan(""));
    for (int i = 0; i < 500; i++)
    {
        const auto before = sensor.next(UP_ON_ROBOT, 25.).sample;
        auto after = before;
        EXPECT_FALSE(correction.correct(after));
        EXPECT_EQ(before.acceleration, after.acceleration);
    }
    EXPECT_FALSE(correction.hasTemperature());
}

/* Only the acceleration changes, by the calibration. */
TEST(AccelerometerCorrection, TouchesOnlyTheAcceleration)
{
    MadeUpSensor sensor;
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    correction.setTemperature(46.7);
    auto sample = sensor.next(UP_ON_ROBOT, 46.7).sample;
    sample.orientation = {0.5f, 0.5f, 0.5f, 0.5f};
    sample.angular_velocity = {0.1f, 0.2f, 0.3f};
    const auto before = sample;
    correction.correct(sample);
    EXPECT_EQ(sample.orientation, before.orientation);
    EXPECT_EQ(sample.angular_velocity, before.angular_velocity);
    EXPECT_EQ(sample.time_us, before.time_us);
    EXPECT_NEAR(
        accelerationOf(sample)[0],
        (before.acceleration[0] - 0.449) / 0.998,
        1e-5);
}

/* A gap in the data must not make up a jump: up may have changed in it. */
TEST(AccelerometerCorrection, SurvivesAGapInTheData)
{
    MadeUpSensor sensor;
    AccelerometerCorrection correction{DEFAULT_CALIBRATION};
    correction.setTemperature(40.);
    const double lean = 4. * M_PI / 180.;
    const Vector leaning{
        UP_ON_ROBOT[0] * std::cos(lean) + UP_ON_ROBOT[2] * std::sin(lean),
        0.,
        UP_ON_ROBOT[2] * std::cos(lean) - UP_ON_ROBOT[0] * std::sin(lean)};
    for (const Vector& up : {UP_ON_ROBOT, leaning, UP_ON_ROBOT})
    {
        for (int i = 0; i < 1000; i++)
        {
            auto sample = sensor.next(up, 40.).sample;
            EXPECT_FALSE(correction.correct(sample));
        }
        sensor.time_us += 5'000'000;
    }
    EXPECT_EQ(correction.state(), ImuState::Raw);
}
