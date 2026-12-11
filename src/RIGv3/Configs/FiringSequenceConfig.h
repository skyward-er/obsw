/* Copyright (c) 2025 Skyward Experimental Rocketry
 * Author: Pietro Bortolus
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */
#pragma once

#include <units/Frequency.h>

#include <chrono>
namespace RIGv3
{
namespace Config
{
namespace FiringSequence
{

/* linter off */ using namespace std::chrono;
/* linter off */ using namespace Boardcore::Units::Frequency;

constexpr auto UPDATE_RATE = 50_hz;

constexpr auto IGN_OX_OPENING_TIME   = 1700ms;
constexpr auto IGN_FUEL_DELAY        = 100ms;
constexpr auto IGN_FUEL_OPENING_TIME = 1500ms;
constexpr auto SPARK_TIME            = 500ms;

constexpr auto PILOT_FLAME_MAX_TIME           = 1200ms;
constexpr auto PILOT_FUEL_LEAD_TIME           = 300ms;
constexpr float MAIN_CHAMBER_SAFETY_THRESHOLD = 35.0f * 1.5f;  // bar
constexpr float MAIN_CHAMBER_SAFETY_SAMPLES   = 3;

constexpr auto RAMP_UP_OPENING_TIME = 500ms;
constexpr auto FULL_THROTTLE_TIME   = 1200ms;
constexpr auto LOW_THROTTLE_TIME    = 10ms;

// placeholder values
constexpr float PILOT_OX_POSITION          = 0.266f;
constexpr float PILOT_FUEL_POSITION        = 0.281f;
constexpr float LOW_THROTTLE_OX_POSITION   = 0.0f;
constexpr float LOW_THROTTLE_FUEL_POSITION = 0.0f;

static constexpr milliseconds PURGE_OX_TIME{300};

constexpr float IGNITER_PRESSURE_THRESHOLD         = 15.0f;  // bar
constexpr uint8_t IGNITER_CONFIRMATION_SAMPLES     = 5;
constexpr float PILOT_FLAME_PRESSURE_THRESHOLD     = 6.0f;  // bar
constexpr uint8_t PILOT_FLAME_CONFIRMATION_SAMPLES = 15;

#ifdef SFT_FIRING_SEQUENCES

struct SftSequence
{
    milliseconds oxTime;         ///< IGN OX opening time
    milliseconds fuelDelay;      ///< Delay between IGN OX and IGN FUEL
    milliseconds fuelTime;       ///< IGN FUEL opening time
    milliseconds sparkTime;      ///< Spark plug activation time
    bool purge;                  ///< Run the IGN OX purge after each ignition
    milliseconds purgeDelay;     ///< Delay before the IGN OX purge
    milliseconds purgeOxTime;    ///< IGN OX purge opening time
    milliseconds purgeCooldown;  ///< Wait after the IGN OX purge
    uint8_t cycles;              ///< Number of ignition (and purge) cycles
};

constexpr SftSequence SFT_SEQUENCE_1{2000ms, 100ms, 1900ms, 500ms, false,
                                     0ms,    0ms,   0ms,    1};
constexpr SftSequence SFT_SEQUENCE_2{1500ms, 100ms,  1400ms, 500ms, true,
                                     3000ms, 1500ms, 3000ms, 10};

#endif

}  // namespace FiringSequence
}  // namespace Config
}  // namespace RIGv3

