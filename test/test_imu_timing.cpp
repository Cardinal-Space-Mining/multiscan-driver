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

/*  The time of IMU samples (src/imu/imu_timing.hpp), on made-up telegrams whose
 *  stamps stray like the sensor's, and on captures of the sensor.
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <vector>

#include "compact/decoder.hpp"
#include "imu/imu_timing.hpp"
#include "support/compact_packet.hpp"
#include "support/mscap.hpp"

using namespace ms_test;
using multiscan::ImuTiming;
namespace compact = multiscan::compact;

namespace
{

constexpr double PERIOD_MS = 9.9;
constexpr uint64_t HOST_START_NS = 1'798'000'000'000'000'000;
constexpr uint64_t SENSOR_START_US = 5'000'000;

/* A sample of a made-up IMU that measures on an even beat. */
struct Telegram
{
    uint64_t moment_ns{0};  // host clock
    uint64_t receive_time_ns{0};
    uint64_t time_us{0};  // sensor clock, straying
};

/* The stamp strays by 3 ms within 20 s, twice as fast as mostly seen. */
Telegram makeTelegram(int number, double late_ms = 0.)
{
    const double moment_ms = number * PERIOD_MS;
    const double strays_ms = 3. * std::sin(2. * M_PI * moment_ms / 20'000.);
    const double arrival_ms =
        moment_ms + multiscan::IMU_ARRIVAL_DELAY_MS + late_ms;
    return {
        .moment_ns = HOST_START_NS +
                     static_cast<uint64_t>(std::llround(moment_ms * 1e6)),
        .receive_time_ns = HOST_START_NS + static_cast<uint64_t>(
                                               std::llround(arrival_ms * 1e6)),
        .time_us = SENSOR_START_US + static_cast<uint64_t>(std::llround(
                                         (moment_ms + strays_ms) * 1e3))};
}

double differenceMs(uint64_t time_ns, uint64_t other_ns)
{
    return static_cast<double>(
               static_cast<int64_t>(time_ns) - static_cast<int64_t>(other_ns)) *
           1e-6;
}

}  // namespace


TEST(ImuTiming, FollowsTheBeatNotTheStamps)
{
    ImuTiming timing;
    double worst_ms = 0.;
    for (int number = 0; number < 6000; number++)
    {
        const Telegram telegram = makeTelegram(number);
        const uint64_t moment_ns =
            timing.momentNs(telegram.time_us, telegram.receive_time_ns);
        worst_ms = std::max(
            worst_ms,
            std::abs(differenceMs(moment_ns, telegram.moment_ns)));
    }
    // it lags by up to 18 telegrams, in which the stamps stray by 0.17 ms
    EXPECT_LT(worst_ms, 0.2);
}

TEST(ImuTiming, LateTelegramsHardlyMatter)
{
    ImuTiming timing;
    uint64_t last_ns = 0;
    for (int number = 0; number < 6000; number++)
    {
        // every 7th is 8 ms late, and now and then 14 in a row are
        const bool is_late = number % 7 == 3 || number % 500 >= 486;
        const Telegram telegram = makeTelegram(number, is_late ? 8. : 0.);
        const uint64_t moment_ns =
            timing.momentNs(telegram.time_us, telegram.receive_time_ns);
        EXPECT_LT(std::abs(differenceMs(moment_ns, telegram.moment_ns)), 0.3)
            << number;
        EXPECT_GT(moment_ns, last_ns) << number;
        last_ns = moment_ns;
    }
}

TEST(ImuTiming, FollowsAStepOfTheClock)
{
    for (const int64_t step_ns : {2'000'000'000LL, -2'000'000'000LL})
    {
        ImuTiming timing;
        for (int number = 0; number < 200; number++)
        {
            Telegram telegram = makeTelegram(number);
            if (number >= 100)
            {
                telegram.receive_time_ns += step_ns;
                telegram.moment_ns += step_ns;
            }
            const double error_ms = differenceMs(
                timing.momentNs(telegram.time_us, telegram.receive_time_ns),
                telegram.moment_ns);
            if (number < 100 || number >= 100 + 19)
            {
                EXPECT_LT(std::abs(error_ms), 0.2) << number;
            }
        }
    }
}

TEST(ImuTiming, ResetForgetsTheOldClock)
{
    ImuTiming timing;
    for (int number = 0; number < 100; number++)
    {
        const Telegram telegram = makeTelegram(number);
        timing.momentNs(telegram.time_us, telegram.receive_time_ns);
    }
    timing.reset();
    // the sensor was switched off and on: its clock starts at 0 again
    const Telegram telegram = makeTelegram(5000);
    EXPECT_NEAR(
        differenceMs(
            timing.momentNs(40'000, telegram.receive_time_ns),
            telegram.moment_ns),
        0.,
        1e-3);
}

/* The real sensor's telegrams, with the kernel's receive times. */
TEST(ImuTiming, CapturedSamplesComeAtAnEvenPace)
{
    for (const char* capture :
         {"live_1echo.mscap.gz",
          "all_layers_3echo.mscap.gz",
          "interlaced.mscap.gz"})
    {
        ImuTiming timing;
        std::vector<uint64_t> moments_ns;
        std::vector<double> delays_ms;
        for (const CapturedDatagram& datagram : readCapture(fixture(capture)))
        {
            compact::ImuSample sample;
            if (compact::decodeImu(datagram.data, sample) !=
                compact::Error::None)
            {
                continue;
            }
            moments_ns.push_back(
                timing.momentNs(sample.time_us, datagram.receive_time_ns));
            delays_ms.push_back(
                differenceMs(datagram.receive_time_ns, moments_ns.back()));
        }
        ASSERT_GT(moments_ns.size(), 15u) << capture;
        // the first ones are less even, while few are known
        for (size_t i = 1; i < moments_ns.size(); i++)
        {
            EXPECT_NEAR(
                differenceMs(moments_ns[i], moments_ns[i - 1]),
                PERIOD_MS,
                0.5)
                << capture << " " << i;
        }
        std::sort(delays_ms.begin(), delays_ms.end());
        // the usual telegram comes a little after the lower quartile
        const double usual_delay_ms = delays_ms[delays_ms.size() / 2];
        EXPECT_GE(usual_delay_ms, multiscan::IMU_ARRIVAL_DELAY_MS) << capture;
        EXPECT_LT(usual_delay_ms, multiscan::IMU_ARRIVAL_DELAY_MS + 0.5)
            << capture;
    }
}
