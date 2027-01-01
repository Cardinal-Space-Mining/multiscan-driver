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

/*  Levels the IMU's orientation.
 *
 *  The sensor works its orientation out from the gyro and the uncorrected
 *  accelerometer, so it leans by the offset, 3 to 5 deg. That lean is not
 *  constant (measured on one sensor, csm-dev, notebook/2026-12-lidar-imu):
 *  while the sensor turns slowly it is pulled towards the accelerometer by
 *  about its whole error per second, in fast turns hardly, and at rest it stays
 *  where it is, up to 1 deg from the sensor's own accelerometer. The pulling
 *  also looks like turning, by some deg/s.
 *
 *  So up is followed here, by the gyro and the corrected acceleration, and the
 *  orientation is tilted until its up is that one. The tilt is about a level
 *  axis: the heading stays the sensor's, which nothing pulls.
 */
#pragma once

#include <cstdint>
#include <optional>

#include <Eigen/Geometry>

#include "compact/decoder.hpp"


namespace multiscan
{

/* Feed it every IMU sample in order. Not thread-safe: the receive thread
 * owns it. */
class OrientationCorrection
{
public:
    /* Replaces the sample's orientation. Its acceleration has to be corrected
     * already. gyro_offset: what the gyro reads at rest (rad/s). */
    void correct(
        compact::ImuSample& sample,
        const Eigen::Vector3d& gyro_offset);

protected:
    void followUp(
        const Eigen::Quaterniond& sensor_orientation,
        const Eigen::Vector3d& angular_velocity,
        double seconds);
    void pullTowards(const Eigen::Vector3d& acceleration, double seconds);

protected:
    std::optional<Eigen::Vector3d> up;              // unit length, sensor axes
    double age_s{0.};                               // since the first sample
    Eigen::Vector3d mean_acceleration{0., 0., 0.};  // over the last second
    double shaking_squared{0.};                     // (m/s^2)^2, around it
    // --- The sample before ---
    uint64_t last_time_us{0};  // sensor clock
    Eigen::Quaterniond last_sensor_orientation{1., 0., 0., 0.};
};

}  // namespace multiscan
