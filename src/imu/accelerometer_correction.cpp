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
#include "imu/accelerometer_correction.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>


namespace multiscan
{

namespace
{

using Eigen::Vector3d;
using ImuState = AccelerometerCorrection::ImuState;

/* Between 9.780 (equator) and 9.832 (poles); 9.79 to 9.80 in Florida and
 * Utah, and what the self-corrected IMU reads at rest. */
constexpr double GRAVITY = 9.8;
constexpr double DEG_TO_RAD = 0.017453292519943295;

// --- Time ---
/* The sensor's clock counts from its start. It has never corrected itself
 * within a minute: that took at least four tilts with rests in between. */
constexpr uint64_t SWITCHED_ON_LIMIT_US = 60'000'000;
constexpr uint64_t CLOCK_RESTART_US = 1'000'000;
constexpr double MAX_SAMPLE_GAP_S = 0.1;

// --- Rest ---
constexpr uint32_t BLOCK_SAMPLES = 50;  // 0.5 s
/* m/s^2. Noise alone is 0.026; motors that run while the robot stands give
 * up to about 1. */
constexpr double REST_MAX_DEVIATION = 1.;
/* What of that deviation is left in the mean of a block. */
constexpr double MEAN_SIGMA_PER_DEVIATION = 0.1;
/* Over the gyro's own offset, up to 0.75 deg/s in the first minutes. */
constexpr double REST_MAX_TURN_RATE = 1.5 * DEG_TO_RAD;  // rad/s
/* Two blocks in a row have to agree this well, in sigma. */
constexpr double REST_MAX_CHANGE = 4.;
constexpr double GYRO_OFFSET_WEIGHT = 0.2;  // of the newest block

// --- Evidence ---
constexpr double LENGTH_SIGMA = 0.025;  // m/s^2: scale errors and scatter
constexpr double JUMP_SIGMA = 0.04;     // m/s^2, lying still
/* Of the up carried by the gyro. */
constexpr double CARRY_SIGMA = 0.2 * DEG_TO_RAD;
constexpr double CARRY_SIGMA_PER_RAD = 0.015;
constexpr double CARRY_SIGMA_PER_S = 0.02 * DEG_TO_RAD;
/* If neither explains the reading within this many sigma, something else
 * happened (a push, a slow turn), and it says nothing. */
constexpr double MAX_MISFIT = 4.;
/* To believe a jump. The length has to agree: on the robot, up also seems to
 * jump when its weight shifts faster than the gyro shows. */
constexpr double JUMP_EVIDENCE = 4.;
constexpr double JUMP_LENGTH_EVIDENCE = 2.;
/* m/s^2. The length says nothing where the states differ by less, which
 * depends on how the sensor lies: it errs by up to 0.04 itself. */
constexpr double MIN_LENGTH_DIFFERENCE = 0.06;
/* The length errs the same way as long as the sensor lies the same way, so
 * each block counts for a part only. */
constexpr double LENGTH_WEIGHT = 0.25;
constexpr double MAX_LENGTH_EVIDENCE = 8.;     // of one block
constexpr double MAX_COLLECTED_EVIDENCE = 6.;  // of all
constexpr double SWITCH_EVIDENCE = 4.;         // against the state, to leave it
constexpr double CONFIRM_EVIDENCE = 2.;        // for an assumed state

/* The log-likelihood ratio of the first against the second, from their
 * misfits (in sigma). None if both are too large to say anything. */
double compareMisfits(double first, double second)
{
    if (std::min(first, second) > MAX_MISFIT)
    {
        return 0.;
    }
    return 0.5 * (second * second - first * first);
}

}  // namespace



Vector3d AccelerometerCalibration::offsetAt(double temperature_c) const
{
    const double warmer = temperature_c - this->temperature_c;
    return this->offset + warmer * this->per_degree +
           warmer * warmer * this->per_degree_squared;
}

const char* imuStateName(ImuState state)
{
    return state == ImuState::Raw ? "raw" : "self-corrected";
}

const char* basisName(AccelerometerCorrection::Basis basis)
{
    switch (basis)
    {
        case AccelerometerCorrection::Basis::Assumed:
            return "assumed";
        case AccelerometerCorrection::Basis::SwitchedOn:
            return "just switched on";
        case AccelerometerCorrection::Basis::Measured:
            return "measured";
    }
    return "?";
}

AccelerometerCorrection::AccelerometerCorrection(
    const AccelerometerCalibration& calibration) :
    calibration{calibration}
{
}

void AccelerometerCorrection::setTemperature(double temperature_c)
{
    if (std::isfinite(temperature_c))
    {
        this->temperature_c = temperature_c;
    }
}

bool AccelerometerCorrection::correct(compact::ImuSample& sample)
{
    Eigen::Map<Eigen::Vector3f> sample_acceleration{sample.acceleration.data()};
    const Vector3d acceleration = sample_acceleration.cast<double>();
    const Vector3d angular_velocity =
        Eigen::Map<const Eigen::Vector3f>{sample.angular_velocity.data()}
            .cast<double>();

    // --- Time ---
    if (!this->has_sample ||
        sample.time_us + CLOCK_RESTART_US < this->last_time_us)
    {
        this->startOver(sample.time_us);
    }
    const double seconds =
        sample.time_us > this->last_time_us
            ? static_cast<double>(sample.time_us - this->last_time_us) * 1e-6
            : 0.;
    this->last_time_us = std::max(this->last_time_us, sample.time_us);
    if (seconds > MAX_SAMPLE_GAP_S)
    {
        this->forgetReference();
    }

    // --- Watch ---
    if (!this->temperature_c)
    {
        return false;
    }
    this->carryReference(angular_velocity, seconds);
    this->addToBlock(acceleration, angular_velocity);
    const bool changed =
        this->block.num_samples == BLOCK_SAMPLES && this->finishBlock();

    // --- Correct ---
    sample_acceleration =
        this->trueAcceleration(acceleration, this->imu_state).cast<float>();
    return changed;
}

Vector3d AccelerometerCorrection::offset() const
{
    if (!this->temperature_c)
    {
        return Vector3d::Zero();
    }
    return this->offsetIn(this->imu_state);
}

Vector3d AccelerometerCorrection::offsetIn(ImuState state) const
{
    const Vector3d raw_offset =
        this->calibration.offsetAt(*this->temperature_c);
    if (state == ImuState::Raw)
    {
        return raw_offset;
    }
    // In the raw state, or if it wasn't seen: as if it had just happened
    return raw_offset - this->calibration.offsetAt(
                            this->self_correction_temperature_c.value_or(
                                *this->temperature_c));
}

Vector3d AccelerometerCorrection::trueAcceleration(
    const Vector3d& reading,
    ImuState state) const
{
    return (reading - this->offsetIn(state))
        .cwiseQuotient(this->calibration.scale);
}



// --- Reference ---------------------------------------------------------------

/* The first sample, or the first after the sensor restarted. */
void AccelerometerCorrection::startOver(uint64_t time_us)
{
    this->has_sample = true;
    this->last_time_us = time_us;
    this->imu_state = ImuState::Raw;
    this->state_basis =
        time_us < SWITCHED_ON_LIMIT_US ? Basis::SwitchedOn : Basis::Assumed;
    this->self_correction_temperature_c.reset();
    this->collected_evidence =
        this->state_basis == Basis::SwitchedOn ? MAX_COLLECTED_EVIDENCE : 0.;
    this->gyro_offset.setZero();
    this->forgetReference();
}

void AccelerometerCorrection::forgetReference()
{
    this->has_reference = false;
    this->block = {};
    this->previous_rest.reset();
}

/* Turns the reference as a direction fixed in the world turns in the
 * sensor's axes. */
void AccelerometerCorrection::carryReference(
    const Vector3d& angular_velocity,
    double seconds)
{
    if (!this->has_reference)
    {
        return;
    }
    const Vector3d turn = (angular_velocity - this->gyro_offset) * seconds;
    const double angle = turn.norm();
    this->reference_age_s += seconds;
    this->reference_turned_rad += angle;
    this->reference_up =
        Eigen::AngleAxisd{-angle, turn.normalized()} * this->reference_up;
    this->reference_up.normalize();
}

void AccelerometerCorrection::updateReference(const Vector3d& acceleration)
{
    this->reference_up =
        this->trueAcceleration(acceleration, this->imu_state).normalized();
    this->reference_age_s = 0.;
    this->reference_turned_rad = 0.;
    this->has_reference = true;
}



// --- State -------------------------------------------------------------------

void AccelerometerCorrection::addToBlock(
    const Vector3d& acceleration,
    const Vector3d& angular_velocity)
{
    this->block.num_samples++;
    this->block.acceleration += acceleration;
    this->block.acceleration_squared += acceleration.cwiseAbs2();
    this->block.angular_velocity += angular_velocity;
}

std::optional<AccelerometerCorrection::Rest> AccelerometerCorrection::restIn(
    const Block& block)
{
    const double share = 1. / block.num_samples;
    Rest rest{
        .acceleration = block.acceleration * share,
        .angular_velocity = block.angular_velocity * share};
    const double variance =
        (block.acceleration_squared * share - rest.acceleration.cwiseAbs2())
            .sum();
    const double deviation = std::sqrt(std::max(0., variance));
    if (deviation > REST_MAX_DEVIATION ||
        rest.angular_velocity.norm() > REST_MAX_TURN_RATE)
    {
        return std::nullopt;
    }
    rest.sigma = MEAN_SIGMA_PER_DEVIATION * deviation;
    return rest;
}

bool AccelerometerCorrection::finishBlock()
{
    const std::optional<Rest> rest = restIn(this->block);
    const std::optional<Rest> previous = this->previous_rest;
    this->block = {};
    this->previous_rest = rest;
    if (!rest || !previous)
    {
        return false;
    }
    // A single block can look like a rest in the middle of a movement
    const double change = (rest->acceleration - previous->acceleration).norm();
    const double sigma =
        std::hypot(JUMP_SIGMA, std::hypot(rest->sigma, previous->sigma));
    if (change > REST_MAX_CHANGE * sigma)
    {
        return false;
    }

    const bool changed = this->watchState(*rest);
    this->gyro_offset +=
        GYRO_OFFSET_WEIGHT * (rest->angular_velocity - this->gyro_offset);
    this->updateReference(rest->acceleration);
    return changed;
}

bool AccelerometerCorrection::watchState(const Rest& rest)
{
    // --- Did it correct itself just now? ---
    const double evidence_of_raw = std::clamp(
        this->evidenceOfRaw(rest),
        -MAX_LENGTH_EVIDENCE,
        MAX_LENGTH_EVIDENCE);
    const bool length_agrees = evidence_of_raw < -JUMP_LENGTH_EVIDENCE;
    // It never goes back to Raw without a restart
    if (this->imu_state == ImuState::Raw && length_agrees &&
        this->evidenceOfJump(rest) > JUMP_EVIDENCE)
    {
        this->enterState(ImuState::SelfCorrected);
        return true;
    }

    // --- Which state does the length show? ---
    this->collected_evidence = std::clamp(
        this->collected_evidence + LENGTH_WEIGHT * evidence_of_raw,
        -MAX_COLLECTED_EVIDENCE,
        MAX_COLLECTED_EVIDENCE);
    const double support = this->imu_state == ImuState::Raw
                               ? this->collected_evidence
                               : -this->collected_evidence;
    if (support < -SWITCH_EVIDENCE)
    {
        this->enterState(
            this->imu_state == ImuState::Raw ? ImuState::SelfCorrected
                                             : ImuState::Raw);
        return true;
    }
    if (support > CONFIRM_EVIDENCE && this->state_basis == Basis::Assumed)
    {
        this->state_basis = Basis::Measured;
    }
    return false;
}

void AccelerometerCorrection::enterState(ImuState state)
{
    // If it was only assumed to be raw, it may have happened long ago
    const bool was_known = this->state_basis != Basis::Assumed;
    this->imu_state = state;
    this->state_basis = Basis::Measured;
    this->collected_evidence =
        state == ImuState::Raw ? SWITCH_EVIDENCE : -SWITCH_EVIDENCE;
    this->self_correction_temperature_c.reset();
    if (state == ImuState::SelfCorrected && was_known)
    {
        this->self_correction_temperature_c = this->temperature_c;
    }
}

double AccelerometerCorrection::evidenceOfRaw(const Rest& rest) const
{
    const double sigma = std::hypot(LENGTH_SIGMA, rest.sigma);
    const double length_raw =
        this->trueAcceleration(rest.acceleration, ImuState::Raw).norm();
    const double length_self_corrected =
        this->trueAcceleration(rest.acceleration, ImuState::SelfCorrected)
            .norm();
    if (std::abs(length_raw - length_self_corrected) < MIN_LENGTH_DIFFERENCE)
    {
        return 0.;
    }
    return compareMisfits(
        std::abs(length_raw - GRAVITY) / sigma,
        std::abs(length_self_corrected - GRAVITY) / sigma);
}

/* Only what lies across up: the rest is the length. */
double AccelerometerCorrection::evidenceOfJump(const Rest& rest) const
{
    if (!this->has_reference)
    {
        return 0.;
    }
    const double carry_sigma =
        CARRY_SIGMA + CARRY_SIGMA_PER_RAD * this->reference_turned_rad +
        CARRY_SIGMA_PER_S * this->reference_age_s;
    const double sigma =
        std::hypot(JUMP_SIGMA, rest.sigma, GRAVITY * carry_sigma);
    const auto misfit = [&](ImuState state)
    {
        const Vector3d up = this->trueAcceleration(rest.acceleration, state);
        return up.cross(this->reference_up).norm() / sigma;
    };
    return compareMisfits(
        misfit(ImuState::SelfCorrected),
        misfit(ImuState::Raw));
}

}  // namespace multiscan
