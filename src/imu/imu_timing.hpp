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

/*  When an IMU sample was measured.
 *
 *  A telegram carries the sample's time, but the multiScan136 (firmware 2.3)
 *  stamps badly: it samples on an even beat, and the times it writes down
 *  stray from that beat by 1 to 3 ms over tens of seconds. The telegrams
 *  themselves arrive evenly, to about 0.1 ms, and always equally long after
 *  the movement. So a sample is timed by its arrival.
 *
 *  Measured against the times of the laser's points, on one sensor and three
 *  power-ups (csm-dev, notebook/2026-12-lidar-imu), a telegram arrives
 *  - 10.5 ms after the moment the orientation belongs to;
 *  - 15.7 ms after the middle of the turn rate, which is the mean over the
 *    9.9 ms since the sample before and so ends at the orientation's moment;
 *  - about 12 ms, give or take 4, after the moment of the acceleration.
 *
 *  A message has only one stamp. It goes to the orientation, which is what the
 *  perception takes the robot's turning from.
 *
 *  Scans are timed by the arrival of their telegrams too (time_sync.hpp).
 *  What the network and the host add to both cancels out.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>


namespace multiscan
{

/* From the moment of the orientation to the arrival of its telegram. */
constexpr double IMU_ARRIVAL_DELAY_MS = 10.5;
/* From the time in the telegram to that moment, on average: it is 3.7 to 6.4 ms
 * late in the seven runs. */
constexpr double IMU_SENSOR_STAMP_OFFSET_MS = -5.3;

class ImuTiming
{
public:
    explicit ImuTiming(double arrival_delay_ms = IMU_ARRIVAL_DELAY_MS);

public:
    /* Host time (ns) of the moment a sample's orientation belongs to. To be
     * called for every sample, in the order they arrive.
     *
     * Single telegrams come up to 8 ms late, never early. So the arrival is
     * smoothed: the time in the telegram plus how much later the last ones
     * came, of which the lower quartile counts. Even with two thirds of them
     * late it holds. A step of either clock is followed within 0.2 s. */
    uint64_t momentNs(uint64_t telegram_time_us, uint64_t receive_time_ns);

    /* Forgets the last telegrams, for when the stream starts again. */
    void reset() { this->differences_ns.clear(); }

protected:
    /* A quarter of a second. Longer lags behind the straying stamps, shorter
     * lets late telegrams through. */
    static constexpr size_t WINDOW_SAMPLES = 25;

protected:
    int64_t usualDifferenceNs() const;

protected:
    int64_t arrival_delay_ns;
    std::deque<int64_t> differences_ns;  // arrival - time in the telegram
};

}  // namespace multiscan
