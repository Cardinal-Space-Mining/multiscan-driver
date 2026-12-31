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

#include "imu/orientation_correction.hpp"

#include <algorithm>
#include <cmath>


namespace multiscan
{

namespace
{

constexpr double GRAVITY = 9.8;
/* How long the acceleration takes to pull up to itself, lying still, and at
 * most. The more it shakes the longer, or the shaking would look like tilting:
 * on LANCE-2 it is 2 to 3 m/s^2 while driving. */
constexpr double SETTLING_S = 5.;
constexpr double MAX_SETTLING_S = 30.;
constexpr double SHAKING_THAT_DOUBLES_IT = 1.0;  // m/s^2
constexpr double SHAKING_WINDOW_S = 1.;
/* Samples come 9.9 ms apart. If some are missing, the gyro has nothing on the
 * time between, but the sensor's own orientation has. */
constexpr double MAX_SAMPLE_GAP_S = 0.015;
/* After a longer gap, or if its clock went back, the sensor may have been
 * switched off in between. */
constexpr double MAX_BRIDGED_GAP_S = 2.;

}  // namespace



void OrientationCorrection::correct(
    compact::ImuSample& sample,
    const Eigen::Vector3d& gyro_offset)
{
    const Eigen::Vector3d acceleration =
        Eigen::Map<const Eigen::Vector3f>{sample.acceleration.data()}
            .cast<double>();
    const Eigen::Vector3d angular_velocity =
        Eigen::Map<const Eigen::Vector3f>{sample.angular_velocity.data()}
            .cast<double>();
    Eigen::Quaterniond orientation{
        sample.orientation[0],
        sample.orientation[1],
        sample.orientation[2],
        sample.orientation[3]};
    if (!(orientation.squaredNorm() > 0.5) || !(acceleration.norm() > 0.))
    {
        return;
    }
    orientation.normalize();

    // --- Up ---
    const double seconds = (static_cast<double>(sample.time_us) -
                            static_cast<double>(this->last_time_us)) *
                           1e-6;
    if (std::abs(seconds) > MAX_BRIDGED_GAP_S)
    {
        this->up.reset();
    }
    if (!this->up)
    {
        this->up = acceleration.normalized();
        this->age_s = 0.;
        this->mean_acceleration = acceleration;
        this->shaking_squared = 0.;
    }
    else if (seconds > 0.)
    {
        this->followUp(orientation, angular_velocity - gyro_offset, seconds);
        this->pullTowards(acceleration, seconds);
    }
    this->last_time_us = sample.time_us;
    this->last_sensor_orientation = orientation;

    // --- Level ---
    const Eigen::Vector3d sensor_up =
        orientation.conjugate() * Eigen::Vector3d::UnitZ();
    // The shortest turn from up to there, by its half angle
    Eigen::Quaterniond tilt;
    tilt.w() = 1. + this->up->dot(sensor_up);
    tilt.vec() = this->up->cross(sensor_up);
    const Eigen::Quaterniond level = orientation * tilt.normalized();
    sample.orientation = {
        static_cast<float>(level.w()),
        static_cast<float>(level.x()),
        static_cast<float>(level.y()),
        static_cast<float>(level.z())};
}

/* Turns up as a direction fixed in the world turns in the sensor's axes. */
void OrientationCorrection::followUp(
    const Eigen::Quaterniond& sensor_orientation,
    const Eigen::Vector3d& angular_velocity,
    double seconds)
{
    if (seconds > MAX_SAMPLE_GAP_S)
    {
        this->up = sensor_orientation.conjugate() *
                   (this->last_sensor_orientation * *this->up);
        return;
    }
    // The turn rate is the mean since the sample before
    const Eigen::Vector3d turn = angular_velocity * seconds;
    this->up = Eigen::AngleAxisd{-turn.norm(), turn.normalized()} * *this->up;
}

void OrientationCorrection::pullTowards(
    const Eigen::Vector3d& acceleration,
    double seconds)
{
    this->age_s += seconds;

    // --- How much does it shake? ---
    const double window_weight =
        std::min(1., seconds / std::min(this->age_s, SHAKING_WINDOW_S));
    const Eigen::Vector3d difference = acceleration - this->mean_acceleration;
    this->mean_acceleration += window_weight * difference;
    this->shaking_squared +=
        window_weight * (difference.squaredNorm() - this->shaking_squared);

    // --- Pull ---
    const double settling_s = std::min(
        MAX_SETTLING_S,
        SETTLING_S * (1. + this->shaking_squared / (SHAKING_THAT_DOUBLES_IT *
                                                    SHAKING_THAT_DOUBLES_IT)));
    // At first the mean of all so far, so that up doesn't hang on the first one
    const double weight =
        std::min(1., seconds / std::min(this->age_s, settling_s));
    *this->up += weight * (acceleration / GRAVITY - *this->up);
    this->up->normalize();
}

}  // namespace multiscan
