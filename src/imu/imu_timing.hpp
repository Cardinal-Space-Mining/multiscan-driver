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

/*  When the parts of an IMU sample happened.
 *
 *  The multiScan136 (firmware 2.3) stamps a sample late. Measured against the
 *  times of the laser's points, on one sensor and four power-ups (csm-dev,
 *  notebook/2026-12-lidar-imu), the time in the telegram is
 *  - 5.4 ms after the moment the orientation belongs to;
 *  - 10.3 ms after the middle of the turn rate, which is the mean over the
 *    9.9 ms since the sample before and so ends at the orientation's moment;
 *  - about 7 ms, give or take 4, after the moment of the acceleration.
 *
 *  All of them wander together by 1.7 ms (one standard deviation) over some
 *  ten seconds, because the sensor's stamps stray from its even sampling.
 *
 *  A message has only one stamp. It goes to the orientation, which is what the
 *  perception takes the robot's turning from.
 */
#pragma once

#include <cstdint>

#include "compact/decoder.hpp"


namespace multiscan
{

/* From the time in the telegram to the moment of the orientation. */
constexpr double IMU_TIME_OFFSET_MS = -5.4;

/* Moves a sample's time (sensor clock) by offset_us. The clock starts at 0
 * when the sensor is switched on, so the time never goes below that. */
inline void shiftTime(compact::ImuSample& sample, int64_t offset_us)
{
    const int64_t shifted_us = static_cast<int64_t>(sample.time_us) + offset_us;
    sample.time_us = shifted_us > 0 ? static_cast<uint64_t>(shifted_us) : 0;
}

}  // namespace multiscan
