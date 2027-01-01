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

/*  The levelled orientation (src/imu/orientation_correction.hpp), on recordings
 *  of the real sensor and on made-up samples whose true orientation is known.
 */
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include <Eigen/Geometry>

#include "imu/accelerometer_correction.hpp"
#include "imu/orientation_correction.hpp"
#include "support/imu_recording.hpp"
#include "support/mscap.hpp"

using Eigen::Quaterniond;
using Eigen::Vector3d;
using multiscan::AccelerometerCorrection;
using multiscan::OrientationCorrection;
using multiscan::compact::ImuSample;
using ms_test::RecordedImuSample;

namespace
{

constexpr double GRAVITY = 9.8;
constexpr double DEG_TO_RAD = M_PI / 180.;
constexpr double SAMPLE_PERIOD_S = 0.0099;
constexpr size_t SAMPLES_PER_SECOND = 101;

double angleDeg(const Vector3d& a, const Vector3d& b)
{
    return std::atan2(a.cross(b).norm(), a.dot(b)) / DEG_TO_RAD;
}

Quaterniond orientationOf(const ImuSample& sample)
{
    return Quaterniond{
        sample.orientation[0],
        sample.orientation[1],
        sample.orientation[2],
        sample.orientation[3]}
        .normalized();
}

template<typename Values>
Vector3d vectorOf(const Values& values)
{
    return {values[0], values[1], values[2]};
}

Vector3d upOf(const Quaterniond& orientation)
{
    return orientation.conjugate() * Vector3d::UnitZ();
}

/* The recording as the driver would publish it. */
std::vector<ImuSample> corrected(
    const std::vector<RecordedImuSample>& recording)
{
    AccelerometerCorrection accelerometer{multiscan::DEFAULT_CALIBRATION};
    OrientationCorrection orientation;
    std::vector<ImuSample> samples;
    for (const RecordedImuSample& recorded : recording)
    {
        ImuSample& sample = samples.emplace_back(recorded.sample);
        accelerometer.setTemperature(recorded.temperature_c);
        accelerometer.correct(sample);
        orientation.correct(sample, accelerometer.gyroOffset());
    }
    return samples;
}

std::vector<ImuSample> uncorrected(
    const std::vector<RecordedImuSample>& recording)
{
    std::vector<ImuSample> samples;
    for (const RecordedImuSample& recorded : recording)
    {
        samples.push_back(recorded.sample);
    }
    return samples;
}

/* Between up by the orientation and by the acceleration that counts as true,
 * over the second before index `end`. */
double leanDeg(
    const std::vector<ImuSample>& samples,
    const std::vector<ImuSample>& truth,
    size_t end)
{
    Vector3d up = Vector3d::Zero();
    Vector3d acceleration = Vector3d::Zero();
    for (size_t i = end - SAMPLES_PER_SECOND; i < end; i++)
    {
        up += upOf(orientationOf(samples[i]));
        acceleration += vectorOf(truth[i].acceleration);
    }
    return angleDeg(up, acceleration);
}

/* How much the orientation tilts more than the gyro says (deg/s), as the root
 * mean square over steps of 0.2 s. */
double falseTiltingDegPerSecond(const std::vector<ImuSample>& samples)
{
    constexpr size_t STEP = 20;
    double sum = 0.;
    size_t num_steps = 0;
    for (size_t begin = 0; begin + STEP < samples.size(); begin += STEP)
    {
        Quaterniond turned = Quaterniond::Identity();
        bool is_complete = true;
        for (size_t i = begin + 1; i <= begin + STEP; i++)
        {
            const double seconds =
                (samples[i].time_us - samples[i - 1].time_us) * 1e-6;
            is_complete &= seconds < 1.5 * SAMPLE_PERIOD_S;
            const Vector3d turn =
                vectorOf(samples[i].angular_velocity) * seconds;
            turned = turned * Eigen::AngleAxisd{turn.norm(), turn.normalized()};
        }
        if (!is_complete)
        {
            continue;
        }
        const Quaterniond after = orientationOf(samples[begin + STEP]);
        const Quaterniond expected = orientationOf(samples[begin]) * turned;
        // Across up: the tilting
        const Eigen::AngleAxisd extra{after * expected.conjugate()};
        const double tilting_deg = extra.angle() *
                                   extra.axis().head<2>().norm() / DEG_TO_RAD /
                                   (STEP * SAMPLE_PERIOD_S);
        sum += tilting_deg * tilting_deg;
        num_steps++;
    }
    return std::sqrt(sum / num_steps);
}

/* Turns as it is told. Its own orientation leans, always the same way as seen
 * from the sensor, like the real one's by the accelerometer's offset. */
class MadeUpSensor
{
public:
    /* angular_velocity: rad/s, sensor axes. */
    ImuSample next(const Vector3d& angular_velocity, double shaking = 0.)
    {
        this->advance(angular_velocity);
        ImuSample sample;
        sample.time_us = static_cast<uint64_t>(this->time_s * 1e6);
        const Vector3d acceleration = GRAVITY * upOf(this->truth);
        const Quaterniond leaning = this->truth * this->lean;
        for (size_t axis = 0; axis < 3; axis++)
        {
            sample.acceleration[axis] = static_cast<float>(
                acceleration[axis] + shaking * this->noise(this->rng));
            sample.angular_velocity[axis] =
                static_cast<float>(angular_velocity[axis]);
        }
        sample.orientation = {
            static_cast<float>(leaning.w()),
            static_cast<float>(leaning.x()),
            static_cast<float>(leaning.y()),
            static_cast<float>(leaning.z())};
        return sample;
    }

    /* Goes on without sending anything. */
    void advance(const Vector3d& angular_velocity)
    {
        const Vector3d turn = angular_velocity * SAMPLE_PERIOD_S;
        this->time_s += SAMPLE_PERIOD_S;
        this->truth =
            (this->truth * Eigen::AngleAxisd{turn.norm(), turn.normalized()})
                .normalized();
    }

public:
    double time_s{600.};
    /* As on LANCE-2: upside down and pitched. */
    Quaterniond truth{
        Eigen::AngleAxisd{160. * DEG_TO_RAD, Vector3d::UnitY()}
    };
    Quaterniond lean{
        Eigen::AngleAxisd{4. * DEG_TO_RAD, Vector3d::UnitX()}
    };

protected:
    std::mt19937 rng{7};
    std::normal_distribution<double> noise{0., 1.};
};

double errorDeg(const ImuSample& sample, const Quaterniond& truth)
{
    return orientationOf(sample).angularDistance(truth) / DEG_TO_RAD;
}

}  // namespace



// --- Recordings --------------------------------------------------------------

/* Tilted four ways, until the IMU corrected itself. */
TEST(OrientationCorrection, LevelAfterTheRealTilts)
{
    const auto recording =
        ms_test::readImuRecording(ms_test::fixture("imu_tilts.csv.gz"));
    const std::vector<ImuSample> before = uncorrected(recording);
    const std::vector<ImuSample> after = corrected(recording);
    const size_t first_rest = 5 * SAMPLES_PER_SECOND;
    EXPECT_GT(leanDeg(before, after, first_rest), 2.);
    EXPECT_LT(leanDeg(after, after, first_rest), 0.1);
    // The sensor stops where it is, short of its own accelerometer
    EXPECT_GT(leanDeg(before, after, after.size()), 0.7);
    EXPECT_LT(leanDeg(after, after, after.size()), 0.15);
    EXPECT_LT(
        falseTiltingDegPerSecond(after),
        0.5 * falseTiltingDegPerSecond(before));
}

/* 34 s of driving at KSC, then it stands. */
TEST(OrientationCorrection, LevelOnTheRobot)
{
    const auto recording =
        ms_test::readImuRecording(ms_test::fixture("imu_drive.csv.gz"));
    ASSERT_GT(recording.size(), 4000u);
    const std::vector<ImuSample> before = uncorrected(recording);
    const std::vector<ImuSample> after = corrected(recording);
    EXPECT_GT(leanDeg(before, after, after.size()), 2.5);
    EXPECT_LT(leanDeg(after, after, after.size()), 0.2);
    // The shaking must not look like turning
    EXPECT_LT(
        falseTiltingDegPerSecond(after),
        1.1 * falseTiltingDegPerSecond(before));
}



// --- Made-up sensor ----------------------------------------------------------

/* The heading as well: it has to come out as the sensor would have it without
 * the lean. */
TEST(OrientationCorrection, FindsTheTrueOrientationWhileTurning)
{
    MadeUpSensor sensor;
    // Leaning about a level axis, which leaves the heading alone
    OrientationCorrection correction;
    const Quaterniond start = sensor.truth;
    const double lean_rad = 4. * DEG_TO_RAD;
    double worst_deg = 0.;
    for (int i = 0; i < 3000; i++)
    {
        const double time_s = i * SAMPLE_PERIOD_S;
        const Vector3d turning{
            0.5 * std::sin(time_s),
            0.3 * std::cos(1.7 * time_s),
            0.8 * std::sin(0.4 * time_s)};
        // The world axis it leans about goes round slowly
        const Vector3d axis{std::cos(0.2 * time_s), std::sin(0.2 * time_s), 0.};
        ImuSample sample = sensor.next(turning);
        const Quaterniond leaning =
            Eigen::AngleAxisd{lean_rad, axis} * sensor.truth;
        sample.orientation = {
            static_cast<float>(leaning.w()),
            static_cast<float>(leaning.x()),
            static_cast<float>(leaning.y()),
            static_cast<float>(leaning.z())};
        EXPECT_NEAR(errorDeg(sample, sensor.truth), 4., 0.01);
        correction.correct(sample, Vector3d::Zero());
        worst_deg = std::max(worst_deg, errorDeg(sample, sensor.truth));
    }
    EXPECT_LT(worst_deg, 0.05);
    EXPECT_GT(start.angularDistance(sensor.truth), 0.1);
}

TEST(OrientationCorrection, TakesTheGyrosOffsetOut)
{
    const Vector3d gyro_offset =
        Vector3d{-0.5, -0.56, 0.16} * DEG_TO_RAD;  // the first minutes
    for (const bool is_known : {true, false})
    {
        MadeUpSensor sensor;
        OrientationCorrection correction;
        ImuSample sample;
        for (int i = 0; i < 6000; i++)
        {
            sample = sensor.next(Vector3d::Zero());
            for (size_t axis = 0; axis < 3; axis++)
            {
                sample.angular_velocity[axis] =
                    static_cast<float>(gyro_offset[axis]);
            }
            correction.correct(
                sample,
                is_known ? gyro_offset : Vector3d::Zero());
        }
        const double lean_deg =
            angleDeg(upOf(orientationOf(sample)), upOf(sensor.truth));
        if (is_known)
        {
            EXPECT_LT(lean_deg, 0.01);
        }
        else
        {
            EXPECT_GT(lean_deg, 1.);
        }
    }
}

/* As much as on the robot. Pulling as hard as at rest would tilt it by over
 * 1 deg/s. */
TEST(OrientationCorrection, ShakingIsNoTilting)
{
    MadeUpSensor sensor;
    OrientationCorrection correction;
    std::vector<ImuSample> samples;
    for (int i = 0; i < 6000; i++)
    {
        ImuSample& sample =
            samples.emplace_back(sensor.next(Vector3d::Zero(), 2.));
        correction.correct(sample, Vector3d::Zero());
    }
    samples.erase(samples.begin(), samples.begin() + 3000);
    EXPECT_LT(falseTiltingDegPerSecond(samples), 0.3);
    EXPECT_LT(
        angleDeg(upOf(orientationOf(samples.back())), upOf(sensor.truth)),
        0.5);
}

/* What it turned while samples were lost is in the sensor's orientation. */
TEST(OrientationCorrection, BridgesLostSamples)
{
    MadeUpSensor sensor;
    sensor.lean.setIdentity();
    OrientationCorrection correction;
    const Vector3d turning{0., 1., 0.};
    for (int i = 0; i < 500; i++)
    {
        ImuSample sample = sensor.next(Vector3d::Zero());
        correction.correct(sample, Vector3d::Zero());
    }
    for (int i = 0; i < 100; i++)
    {
        sensor.advance(turning);
    }
    ImuSample sample = sensor.next(Vector3d::Zero());
    correction.correct(sample, Vector3d::Zero());
    EXPECT_LT(errorDeg(sample, sensor.truth), 0.05);
}

/* Another place after a restart: nothing of before counts. */
TEST(OrientationCorrection, StartsOverWithTheSensor)
{
    for (const double restarts_at_s : {5., 700.})
    {
        MadeUpSensor sensor;
        OrientationCorrection correction;
        for (int i = 0; i < 500; i++)
        {
            ImuSample sample = sensor.next(Vector3d::Zero());
            correction.correct(sample, Vector3d::Zero());
        }
        sensor.time_s = restarts_at_s;
        sensor.truth = Quaterniond::Identity();
        ImuSample sample = sensor.next(Vector3d::Zero());
        correction.correct(sample, Vector3d::Zero());
        EXPECT_LT(
            angleDeg(upOf(orientationOf(sample)), Vector3d::UnitZ()),
            0.01);
    }
}

TEST(OrientationCorrection, LeavesTheRestOfTheSampleAlone)
{
    MadeUpSensor sensor;
    OrientationCorrection correction;
    const ImuSample before = sensor.next({0.1, 0.2, 0.3});
    ImuSample after = before;
    correction.correct(after, Vector3d::Zero());
    EXPECT_NE(after.orientation, before.orientation);
    EXPECT_EQ(after.acceleration, before.acceleration);
    EXPECT_EQ(after.angular_velocity, before.angular_velocity);
    EXPECT_EQ(after.time_us, before.time_us);
    // No orientation to level
    ImuSample empty = before;
    empty.orientation = {};
    correction.correct(empty, Vector3d::Zero());
    EXPECT_EQ(empty.orientation, (std::array<float, 4>{}));
}
