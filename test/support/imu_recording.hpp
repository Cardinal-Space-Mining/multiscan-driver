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
/*  Reader for IMU recordings (test/data/imu_*.csv.gz): one sample per line,
 *  "time_us ax ay az wx wy wz temperature", with the acceleration in mm/s^2,
 *  the angular velocity in 1e-5 rad/s and the temperature in 0.01 C. Lines
 *  with # are comments.
 */
#pragma once

#include <zlib.h>

#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "compact/decoder.hpp"


namespace ms_test
{

struct RecordedImuSample
{
    multiscan::compact::ImuSample sample;
    double temperature_c{0.};
};

inline std::vector<RecordedImuSample> readImuRecording(const std::string& path)
{
    gzFile file = gzopen(path.c_str(), "rb");
    if (!file)
    {
        throw std::runtime_error("cannot open " + path);
    }
    std::vector<RecordedImuSample> samples;
    char line[256];
    while (gzgets(file, line, sizeof(line)))
    {
        unsigned long long time_us;
        int acceleration[3], angular_velocity[3], temperature;
        int orientation[4]{};  // not in every recording
        if (std::sscanf(
                line,
                "%llu %d %d %d %d %d %d %d %d %d %d %d",
                &time_us,
                &acceleration[0],
                &acceleration[1],
                &acceleration[2],
                &angular_velocity[0],
                &angular_velocity[1],
                &angular_velocity[2],
                &temperature,
                &orientation[0],
                &orientation[1],
                &orientation[2],
                &orientation[3]) < 8)
        {
            continue;  // comment
        }
        RecordedImuSample& recorded = samples.emplace_back();
        recorded.sample.time_us = time_us;
        for (size_t axis = 0; axis < 3; axis++)
        {
            recorded.sample.acceleration[axis] = acceleration[axis] * 1e-3f;
            recorded.sample.angular_velocity[axis] =
                angular_velocity[axis] * 1e-5f;
        }
        for (size_t i = 0; i < 4; i++)
        {
            recorded.sample.orientation[i] = orientation[i] * 1e-4f;
        }
        recorded.temperature_c = temperature * 0.01;
    }
    gzclose(file);
    return samples;
}

}  // namespace ms_test
