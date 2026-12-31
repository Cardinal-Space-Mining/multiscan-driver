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

/*  The driver's ROS parameters (see config/params.yaml for what each one
 *  does), read once at startup.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <rclcpp/rclcpp.hpp>

#include "ghost/ghost_filter.hpp"
#include "imu/accelerometer_correction.hpp"
#include "imu/imu_timing.hpp"
#include "sopas/sensor_settings.hpp"


namespace multiscan
{

enum class TimeSource
{
    Estimated,  // sensor clock mapped to the host clock (ClockEstimator)
    Sensor,     // sensor clock as is (synchronised via NTP/PTP)
    Receive,    // host receive time of each telegram
};

const char* timeSourceName(TimeSource source);
/* As in the parameter ghost_filter.mode. */
const char* ghostFilterModeName(GhostFilter::Mode mode);

/* What the stamps of the IMU samples go by, unless TimeSource is Receive. */
enum class ImuStampSource
{
    Arrival,  // when their telegrams arrive (ImuTiming)
    Sensor,   // the time in the telegram, which strays by some ms
};

const char* imuStampSourceName(ImuStampSource source);


struct DriverConfig
{
public:
    struct Connection
    {
        std::string lidar_hostname;
        std::string driver_hostname;  // "": the interface that reaches it
        int lidar_udp_port{2115};
        int imu_udp_port{2116};
        int udp_receive_buffer_bytes{4 << 20};
        int sopas_tcp_port{2111};  // CoLa A (firmware 2.3: 2111 = CoLa A only)
        std::string sopas_password{"F4724744"};  // Authorized Client hash
        /* Restart the connection after this long without valid lidar
         * data. */
        double udp_reset_timeout_s{2.};
        double sopas_read_timeout_s{3.};
        double error_restart_timeout_s{3.};
    };

    struct Output
    {
        std::string lidar_frame_id;
        /* 1-based echo to publish. Falls back to the first echo the sensor
         * sends (with its echo filter on first or last it sends only one). */
        int echo_selection{1};
        std::vector<std::string> point_fields;
        bool publish_partial_frames{true};
    };

    struct Imu
    {
        std::string frame_id;  // "": the lidar frame
        bool publish_tf{true};
        ImuStampSource stamp_source{ImuStampSource::Arrival};
        /* How long after the moment of its orientation a sample arrives, for
         * ImuStampSource::Arrival (imu_timing.hpp). */
        double arrival_delay_ms{IMU_ARRIVAL_DELAY_MS};
        /* Added to the time in the telegram, for ImuStampSource::Sensor. */
        double sensor_stamp_offset_ms{IMU_SENSOR_STAMP_OFFSET_MS};
        Eigen::Vector3d orientation_covariance{0., 0., 0.};
        Eigen::Vector3d angular_velocity_covariance{0., 0., 0.};
        Eigen::Vector3d linear_acceleration_covariance{0., 0., 0.};
        /* Take the accelerometer's offset out, of the orientation too
         * (AccelerometerCorrection, OrientationCorrection). */
        bool correct_accelerometer{false};
        /* The sensor the calibration belongs to; "": any. */
        std::string calibrated_serial;
        AccelerometerCalibration calibration;
    };

    struct GhostFilterSettings
    {
        bool enabled{false};
        /* A path, or the name of a model the driver installs (models/). */
        std::string model_file;
        std::string fallback_model_file;  // used if model_file fails
        GhostFilter::Mode mode{GhostFilter::Mode::Mark};
        double threshold{-1.};  // < 0: the model's
        bool early_exit{true};
    };

public:
    Connection connection;
    Output output;
    Imu imu;
    GhostFilterSettings ghost_filter;
    TimeSource time_source{TimeSource::Estimated};
    double status_period_s{2.};

    /* Applied on every connect (never persisted) unless apply is false. */
    bool apply_sensor_settings{true};
    sopas::SensorSettings sensor;
};


/* Declares every parameter and reads it. Invalid values are logged and
 * replaced by their defaults; invalid sensor settings switch
 * apply_sensor_settings off. */
DriverConfig loadDriverConfig(rclcpp::Node& node);

}  // namespace multiscan
