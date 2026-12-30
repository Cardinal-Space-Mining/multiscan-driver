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


namespace multiscan
{

namespace
{

using Vector = std::array<double, 3>;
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

double dot(const Vector& a, const Vector& b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

double length(const Vector& vector) { return std::sqrt(dot(vector, vector)); }

Vector cross(const Vector& a, const Vector& b)
{
    return {
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]};
}

/* a + scale * b */
Vector addScaled(const Vector& a, double scale, const Vector& b)
{
    return {a[0] + scale * b[0], a[1] + scale * b[1], a[2] + scale * b[2]};
}

Vector scaled(const Vector& vector, double scale)
{
    return {vector[0] * scale, vector[1] * scale, vector[2] * scale};
}

Vector subtract(const Vector& a, const Vector& b)
{
    return addScaled(a, -1., b);
}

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



Vector AccelerometerCalibration::offsetAt(double temperature_c) const
{
    const double warmer = temperature_c - this->temperature_c;
    return addScaled(
        addScaled(this->offset, warmer, this->per_degree),
        warmer * warmer,
        this->per_degree_squared);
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
    const Vector acceleration{
        sample.acceleration[0],
        sample.acceleration[1],
        sample.acceleration[2]};
    const Vector angular_velocity{
        sample.angular_velocity[0],
        sample.angular_velocity[1],
        sample.angular_velocity[2]};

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
    const Vector corrected =
        this->trueAcceleration(acceleration, this->imu_state);
    for (size_t axis = 0; axis < 3; axis++)
    {
        sample.acceleration[axis] = static_cast<float>(corrected[axis]);
    }
    return changed;
}

Vector AccelerometerCorrection::offset() const
{
    return this->temperature_c ? this->offsetIn(this->imu_state) : Vector{};
}

Vector AccelerometerCorrection::offsetIn(ImuState state) const
{
    const Vector raw_offset = this->calibration.offsetAt(*this->temperature_c);
    if (state == ImuState::Raw)
    {
        return raw_offset;
    }
    // In the raw state, or if it wasn't seen: as if it had just happened
    return subtract(
        raw_offset,
        this->calibration.offsetAt(this->self_correction_temperature_c.value_or(
            *this->temperature_c)));
}

Vector AccelerometerCorrection::trueAcceleration(
    const Vector& reading,
    ImuState state) const
{
    Vector acceleration = subtract(reading, this->offsetIn(state));
    for (size_t axis = 0; axis < 3; axis++)
    {
        acceleration[axis] /= this->calibration.scale[axis];
    }
    return acceleration;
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
    this->gyro_offset = {};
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
    const Vector& angular_velocity,
    double seconds)
{
    if (!this->has_reference)
    {
        return;
    }
    const Vector turn =
        scaled(subtract(angular_velocity, this->gyro_offset), -seconds);
    const double angle = length(turn);
    this->reference_age_s += seconds;
    this->reference_turned_rad += angle;
    if (angle < 1e-9)
    {
        return;
    }
    // Rodrigues' formula
    const Vector axis = scaled(turn, 1. / angle);
    const Vector& up = this->reference_up;
    const Vector turned = addScaled(
        addScaled(
            scaled(up, std::cos(angle)),
            std::sin(angle),
            cross(axis, up)),
        dot(axis, up) * (1. - std::cos(angle)),
        axis);
    this->reference_up = scaled(turned, 1. / length(turned));
}

void AccelerometerCorrection::updateReference(const Vector& acceleration)
{
    const Vector up = this->trueAcceleration(acceleration, this->imu_state);
    this->reference_up = scaled(up, 1. / length(up));
    this->reference_age_s = 0.;
    this->reference_turned_rad = 0.;
    this->has_reference = true;
}



// --- State -------------------------------------------------------------------

void AccelerometerCorrection::addToBlock(
    const Vector& acceleration,
    const Vector& angular_velocity)
{
    this->block.num_samples++;
    for (size_t axis = 0; axis < 3; axis++)
    {
        this->block.acceleration[axis] += acceleration[axis];
        this->block.acceleration_squared[axis] +=
            acceleration[axis] * acceleration[axis];
        this->block.angular_velocity[axis] += angular_velocity[axis];
    }
}

std::optional<AccelerometerCorrection::Rest> AccelerometerCorrection::restIn(
    const Block& block)
{
    const double share = 1. / block.num_samples;
    Rest rest{
        .acceleration = scaled(block.acceleration, share),
        .angular_velocity = scaled(block.angular_velocity, share)};
    double variance = 0.;
    for (size_t axis = 0; axis < 3; axis++)
    {
        variance += block.acceleration_squared[axis] * share -
                    rest.acceleration[axis] * rest.acceleration[axis];
    }
    const double deviation = std::sqrt(std::max(0., variance));
    if (deviation > REST_MAX_DEVIATION ||
        length(rest.angular_velocity) > REST_MAX_TURN_RATE)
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
    const double change =
        length(subtract(rest->acceleration, previous->acceleration));
    const double sigma =
        std::hypot(JUMP_SIGMA, std::hypot(rest->sigma, previous->sigma));
    if (change > REST_MAX_CHANGE * sigma)
    {
        return false;
    }

    const bool changed = this->watchState(*rest);
    this->gyro_offset = addScaled(
        scaled(this->gyro_offset, 1. - GYRO_OFFSET_WEIGHT),
        GYRO_OFFSET_WEIGHT,
        rest->angular_velocity);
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
    // It never goes back to Raw without a restart
    if (this->imu_state == ImuState::Raw &&
        evidence_of_raw<-JUMP_LENGTH_EVIDENCE&& this->evidenceOfJump(rest)>
            JUMP_EVIDENCE)
    {
        this->enterState(
            ImuState::SelfCorrected,
            this->state_basis != Basis::Assumed);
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
                                             : ImuState::Raw,
            false);
        return true;
    }
    if (support > CONFIRM_EVIDENCE && this->state_basis == Basis::Assumed)
    {
        this->state_basis = Basis::Measured;
    }
    return false;
}

void AccelerometerCorrection::enterState(ImuState state, bool seen_happening)
{
    this->imu_state = state;
    this->state_basis = Basis::Measured;
    this->collected_evidence =
        state == ImuState::Raw ? SWITCH_EVIDENCE : -SWITCH_EVIDENCE;
    this->self_correction_temperature_c.reset();
    if (state == ImuState::SelfCorrected && seen_happening)
    {
        this->self_correction_temperature_c = this->temperature_c;
    }
}

double AccelerometerCorrection::evidenceOfRaw(const Rest& rest) const
{
    const double sigma = std::hypot(LENGTH_SIGMA, rest.sigma);
    const double length_raw =
        length(this->trueAcceleration(rest.acceleration, ImuState::Raw));
    const double length_self_corrected = length(
        this->trueAcceleration(rest.acceleration, ImuState::SelfCorrected));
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
        const Vector up = this->trueAcceleration(rest.acceleration, state);
        const Vector across =
            addScaled(up, -dot(up, this->reference_up), this->reference_up);
        return length(across) / sigma;
    };
    return compareMisfits(
        misfit(ImuState::SelfCorrected),
        misfit(ImuState::Raw));
}

}  // namespace multiscan
