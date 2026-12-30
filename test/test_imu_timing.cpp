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

/*  The IMU's time offset (src/imu/imu_timing.hpp) on a capture of the sensor,
 *  mapped to the host clock the way the node does it.
 */
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "compact/decoder.hpp"
#include "imu/imu_timing.hpp"
#include "support/compact_packet.hpp"
#include "support/mscap.hpp"
#include "time_sync.hpp"

using namespace ms_test;
namespace compact = multiscan::compact;

namespace
{

struct StampedSample
{
    uint64_t receive_time_ns{0};
    uint64_t stamp_ns{0};
};

/* The host time stamps of a capture's IMU samples. */
std::vector<StampedSample> stampSamples(
    const std::string& capture,
    int64_t offset_us)
{
    multiscan::ClockEstimator clock;
    std::vector<StampedSample> stamped;
    for (const CapturedDatagram& datagram : readCapture(fixture(capture)))
    {
        if (const auto scan = parseScan(datagram.data))
        {
            clock.add(scan->transmit_time_us, datagram.receive_time_ns);
            continue;
        }
        compact::ImuSample sample;
        if (!clock.valid() ||
            compact::decodeImu(datagram.data, sample) != compact::Error::None)
        {
            continue;
        }
        multiscan::shiftTime(sample, offset_us);
        stamped.push_back(
            {datagram.receive_time_ns,
             clock.toHostNs(sample.time_us, datagram.receive_time_ns)});
    }
    return stamped;
}

}  // namespace


TEST(ImuTiming, StampsAreEarlierByTheOffset)
{
    const auto as_sent = stampSamples("live_1echo.mscap.gz", 0);
    const auto shifted = stampSamples("live_1echo.mscap.gz", -5400);
    ASSERT_GT(as_sent.size(), 15u);
    ASSERT_EQ(as_sent.size(), shifted.size());
    for (size_t i = 0; i < as_sent.size(); i++)
    {
        EXPECT_EQ(as_sent[i].stamp_ns - shifted[i].stamp_ns, 5'400'000u);
    }
}

/* As the README says: 7.7 to 14.2 ms, with 5.4 of it the offset. */
TEST(ImuTiming, SamplesArriveAfterTheirStamp)
{
    for (const char* capture :
         {"live_1echo.mscap.gz",
          "all_layers_3echo.mscap.gz",
          "interlaced.mscap.gz"})
    {
        const auto samples = stampSamples(capture, -5400);
        ASSERT_FALSE(samples.empty()) << capture;
        for (const StampedSample& sample : samples)
        {
            ASSERT_GT(sample.receive_time_ns, sample.stamp_ns) << capture;
            const double delay_ms =
                (sample.receive_time_ns - sample.stamp_ns) * 1e-6;
            EXPECT_GT(delay_ms, 7.) << capture;
            EXPECT_LT(delay_ms, 15.) << capture;
        }
    }
}

TEST(ImuTiming, TimeStaysAboveZero)
{
    compact::ImuSample sample;
    sample.time_us = 3000;  // the sensor was just switched on
    multiscan::shiftTime(sample, -5400);
    EXPECT_EQ(sample.time_us, 0u);
    multiscan::shiftTime(sample, 2500);
    EXPECT_EQ(sample.time_us, 2500u);
}
