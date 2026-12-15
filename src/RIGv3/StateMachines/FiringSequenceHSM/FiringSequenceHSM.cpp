/* Copyright (c) 2025 Skyward Experimental Rocketry
 * Authors: Pietro Bortolus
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

#include "FiringSequenceHSM.h"

#include <RIGv3/BoardScheduler.h>
#include <RIGv3/Configs/FiringSequenceConfig.h>
#include <common/Events.h>
#include <drivers/timer/TimestampTimer.h>
#include <events/EventBroker.h>

using namespace Boardcore;
using namespace Common;
using namespace miosix;
using namespace std::chrono;

namespace RIGv3
{

FiringSequenceHSM::FiringSequenceHSM()
    : HSM(&FiringSequenceHSM::state_ready, STACK_DEFAULT_FOR_PTHREAD,
          BoardScheduler::firingSequenceHSMPriority())
{
    EventBroker::getInstance().subscribe(this, TOPIC_FIRING_SEQUENCE);
}

bool FiringSequenceHSM::setFiringParams(uint32_t pilotFuelLeadTime,
                                        uint32_t fullThrottleTime,
                                        uint32_t lowThrottleTime,
                                        float oxPilotFlamePosition,
                                        float fuelPilotFlamePosition,
                                        float oxLowThrottlePosition,
                                        float fuelLowThrottlePosition)
{
    bool ok = getModule<Registry>()->setUnsafe(CONFIG_ID_PILOT_FUEL_LEAD_TIME,
                                               pilotFuelLeadTime) ==
              RegistryError::OK;
    ok &=
        getModule<Registry>()->setUnsafe(CONFIG_ID_FULL_THROTTLE_TIME,
                                         fullThrottleTime) == RegistryError::OK;
    ok &=
        getModule<Registry>()->setUnsafe(CONFIG_ID_LOW_THROTTLE_TIME,
                                         lowThrottleTime) == RegistryError::OK;
    ok &= getModule<Registry>()->setUnsafe(CONFIG_ID_PILOT_FLAME_OX_POSITION,
                                           oxPilotFlamePosition) ==
          RegistryError::OK;
    ok &= getModule<Registry>()->setUnsafe(CONFIG_ID_PILOT_FLAME_FUEL_POSITION,
                                           fuelPilotFlamePosition) ==
          RegistryError::OK;
    ok &= getModule<Registry>()->setUnsafe(CONFIG_ID_LOW_THROTTLE_OX_POSITION,
                                           oxLowThrottlePosition) ==
          RegistryError::OK;
    ok &= getModule<Registry>()->setUnsafe(CONFIG_ID_LOW_THROTTLE_FUEL_POSITION,
                                           fuelLowThrottlePosition) ==
          RegistryError::OK;

    // Might need to change it later - For now, even if the registry fails to
    // set the parameters, we still consider them set, as they are still stored
    // in the RAM
    paramsSet = true;
    return ok;
}

bool FiringSequenceHSM::setPressureThresholds(float igniterThreshold,
                                              float pilotFlameThreshold)
{
    bool ok =
        getModule<Registry>()->setUnsafe(CONFIG_ID_IGNITER_PRESSURE_THRESHOLD,
                                         igniterThreshold) == RegistryError::OK;
    ok &= getModule<Registry>()->setUnsafe(
              CONFIG_ID_PILOT_FLAME_PRESSURE_THRESHOLD, pilotFlameThreshold) ==
          RegistryError::OK;

    igniterPressureThreshold = getModule<Registry>()->getOrSetDefaultUnsafe(
        CONFIG_ID_IGNITER_PRESSURE_THRESHOLD,
        Config::FiringSequence::IGNITER_PRESSURE_THRESHOLD);

    pilotFlamePressureThreshold = getModule<Registry>()->getOrSetDefaultUnsafe(
        CONFIG_ID_PILOT_FLAME_PRESSURE_THRESHOLD,
        Config::FiringSequence::PILOT_FLAME_PRESSURE_THRESHOLD);

    return ok;
}

bool FiringSequenceHSM::start()
{
    TaskScheduler& scheduler = getModule<BoardScheduler>()->firingSequenceHSM();

    igniterPressureThreshold = getModule<Registry>()->getOrSetDefaultUnsafe(
        CONFIG_ID_IGNITER_PRESSURE_THRESHOLD,
        Config::FiringSequence::IGNITER_PRESSURE_THRESHOLD);

    pilotFlamePressureThreshold = getModule<Registry>()->getOrSetDefaultUnsafe(
        CONFIG_ID_PILOT_FLAME_PRESSURE_THRESHOLD,
        Config::FiringSequence::PILOT_FLAME_PRESSURE_THRESHOLD);

    uint8_t igniterResult =
        scheduler.addTask([this]() { checkIgniterPressure(); },
                          Config::FiringSequence::UPDATE_RATE);

    uint8_t pilotFlameResult =
        scheduler.addTask([this]() { checkPilotFlamePressure(); },
                          Config::FiringSequence::UPDATE_RATE);

    if (igniterResult == 0 || pilotFlameResult == 0)
    {
        LOG_ERR(logger, "Failed to add firing sequence tasks");
        return false;
    }

    if (!HSM::start())
    {
        LOG_ERR(logger, "Failed to activate FiringSequence HSM thread");
        return false;
    }

    return true;
}

FiringSequenceState FiringSequenceHSM::getState() { return state; }

#ifdef SFT_FIRING_SEQUENCES
bool FiringSequenceHSM::setSftSequence(uint8_t sequence)
{
    if (state != FiringSequenceState::READY)
    {
        LOG_ERR(logger, "SFT sequence can be changed only in READY");
        return false;
    }

    if (sequence != 1 && sequence != 2)
    {
        LOG_ERR(logger, "Invalid SFT sequence requested");
        return false;
    }

    sftSequence = sequence;
    LOG_INFO(logger, "SFT sequence {} selected", sequence);
    return true;
}

uint8_t FiringSequenceHSM::getSftSequence() { return sftSequence; }

bool FiringSequenceHSM::setSftParameters(
    uint8_t sequence, const Config::FiringSequence::SftSequence& params)
{
    if (state != FiringSequenceState::READY)
    {
        LOG_ERR(logger, "SFT parameters can be changed only in READY");
        return false;
    }

    if (sequence != 1 && sequence != 2)
    {
        LOG_ERR(logger, "Invalid SFT sequence requested");
        return false;
    }

    Lock<FastMutex> lock(sftMutex);
    sftSequences[sequence - 1] = params;
    LOG_INFO(logger, "SFT sequence {} parameters updated", sequence);
    return true;
}

Config::FiringSequence::SftSequence FiringSequenceHSM::getSftParameters(
    uint8_t sequence)
{
    Lock<FastMutex> lock(sftMutex);
    return sftSequences[sequence == 2 ? 1 : 0];
}

#endif

void FiringSequenceHSM::checkIgniterPressure()
{
    if (state == FiringSequenceState::IGNITER_WAIT)
    {
        PressureData igniterChamberPressure =
            getModule<Sensors>()->getIgniterChamberPressure();

        if (igniterChamberPressure.pressure > igniterPressureThreshold)
        {
            igniterFlameSamples++;

            if (igniterFlameSamples >=
                Config::FiringSequence::IGNITER_CONFIRMATION_SAMPLES)
            {
                EventBroker::getInstance().post(FIRING_SEQUENCE_IGNITER_OK,
                                                TOPIC_FIRING_SEQUENCE);
            }
        }
        else
        {
            // Reset samples if pressure is not above threshold
            igniterFlameSamples = 0;
        }
    }
}

void FiringSequenceHSM::checkPilotFlamePressure()
{
    PressureData chamberPressure =
        getModule<Sensors>()->getMainChamberPressure();

    if (state != FiringSequenceState::READY)
    {
        if (chamberPressure.pressure >=
            Config::FiringSequence::MAIN_CHAMBER_SAFETY_THRESHOLD)
        {
            ccSafetySamples++;
            if (ccSafetySamples >=
                Config::FiringSequence::MAIN_CHAMBER_SAFETY_SAMPLES)
            {
                // If the pressure exceeds the safety threshold, abort
                EventBroker::getInstance().post(FIRING_SEQUENCE_ABORT,
                                                TOPIC_FIRING_SEQUENCE);
                return;
            }
        }
        else
        {
            ccSafetySamples = 0;
        }
    }

    if (state == FiringSequenceState::PILOT_FLAME_WAIT)
    {
        if (chamberPressure.pressure > pilotFlamePressureThreshold)
        {
            pilotFlameSamples++;

            if (pilotFlameSamples >=
                Config::FiringSequence::PILOT_FLAME_CONFIRMATION_SAMPLES)
            {
                EventBroker::getInstance().post(FIRING_SEQUENCE_PILOT_FLAME_OK,
                                                TOPIC_FIRING_SEQUENCE);
            }
        }
        else
        {
            // Reset samples if pressure is not above threshold
            pilotFlameSamples = 0;
        }
    }
}

State FiringSequenceHSM::state_ready(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::READY);
            return HANDLED;
        }

        case EV_INIT:
        {
            getModule<Actuators>()->closeAllValves();
            return HANDLED;
        }

        case FIRING_SEQUENCE_START:
        {
            /* if (!paramsSet)
            {
                LOG_ERR(
                    logger,
                    "Firing parameters not set, cannot start firing sequence");
                return HANDLED;
            } */

#ifdef SFT_FIRING_SEQUENCES
            activeSftSequence = getSftParameters(sftSequence);

            sftCycle = 0;
            return transition(&FiringSequenceHSM::state_sft_ignition);
#else
            return transition(&FiringSequenceHSM::state_igniter);
#endif
        }

        case CAN_PURGE_OX:
        {
            float pilotOxPosition =
                getModule<Registry>()->getOrSetDefaultUnsafe(
                    CONFIG_ID_PILOT_FLAME_OX_POSITION,
                    Config::FiringSequence::PILOT_OX_POSITION);

            getModule<Actuators>()->moveValve(ServosList::MAIN_OX_VALVE,
                                              pilotOxPosition);

            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_PURGE_OX_STOP, TOPIC_FIRING_SEQUENCE,
                Config::FiringSequence::PURGE_OX_TIME.count());
            return HANDLED;
        }

        case FIRING_SEQUENCE_PURGE_OX_STOP:
        {
            getModule<Actuators>()->closeValve(ServosList::MAIN_OX_VALVE);
            return HANDLED;
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_top);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_igniter(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::IGNITER);
            return HANDLED;
        }

        case EV_INIT:
        {
            // Open oxidizer solenoid
            getModule<Actuators>()->openValveWithTime(
                ServosList::IGNITION_OX_VALVE,
                Config::FiringSequence::IGN_OX_OPENING_TIME.count());

            // wait before opening fuel solenoid and starting spark plug
            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_IGN_FUEL, TOPIC_FIRING_SEQUENCE,
                Config::FiringSequence::IGN_FUEL_DELAY.count());
            return HANDLED;
        }

        case FIRING_SEQUENCE_IGN_FUEL:
        {
            // Open fuel solenoid
            getModule<Actuators>()->openValveWithTime(
                ServosList::IGNITION_FUEL_VALVE,
                Config::FiringSequence::IGN_FUEL_OPENING_TIME.count());

            // Start spark plug
            getModule<Actuators>()->startSparkPlugWithTime(
                Config::FiringSequence::SPARK_TIME.count());

            return transition(&FiringSequenceHSM::state_igniter_wait);
        }

        case FIRING_SEQUENCE_ABORT:
        {
            EventBroker::getInstance().removeDelayed(nextEventId);
            return transition(&FiringSequenceHSM::state_ready);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_ready);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_igniter_wait(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::IGNITER_WAIT);
            return HANDLED;
        }

        case EV_INIT:
        {
            // Reset igniter confirmation samples
            igniterFlameSamples = 0;
            return HANDLED;
        }

        case FIRING_SEQUENCE_IGNITER_OK:
        {
            return transition(&FiringSequenceHSM::state_pilot_flame);
        }

        case FIRING_SEQUENCE_ABORT:
        {
            return transition(&FiringSequenceHSM::state_ready);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_igniter);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_pilot_flame(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::PILOT_FLAME);
            return HANDLED;
        }

        case EV_INIT:
        {
            // Get params from teh registry
            uint32_t pilotFuelLeadTime =
                getModule<Registry>()->getOrSetDefaultUnsafe(
                    CONFIG_ID_PILOT_FUEL_LEAD_TIME,
                    static_cast<uint32_t>(
                        Config::FiringSequence::PILOT_FUEL_LEAD_TIME.count()));

            float fuelPilotPosition =
                getModule<Registry>()->getOrSetDefaultUnsafe(
                    CONFIG_ID_PILOT_FLAME_FUEL_POSITION,
                    Config::FiringSequence::PILOT_FUEL_POSITION);

            // open main fuel to pilot flame position
            getModule<Actuators>()->moveValve(ServosList::MAIN_FUEL_VALVE,
                                              fuelPilotPosition);

            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_PILOT_OX, TOPIC_FIRING_SEQUENCE,
                pilotFuelLeadTime);
            return HANDLED;
        }

        case FIRING_SEQUENCE_PILOT_OX:
        {
            float oxPilotPosition =
                getModule<Registry>()->getOrSetDefaultUnsafe(
                    CONFIG_ID_PILOT_FLAME_OX_POSITION,
                    Config::FiringSequence::PILOT_OX_POSITION);

            // open main oxidizer to pilot flame position
            getModule<Actuators>()->moveValve(ServosList::MAIN_OX_VALVE,
                                              oxPilotPosition);

            return transition(&FiringSequenceHSM::state_pilot_flame_wait);
        }

        case FIRING_SEQUENCE_ABORT:
        {
            EventBroker::getInstance().removeDelayed(nextEventId);
            return transition(&FiringSequenceHSM::state_ready);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_igniter_wait);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_pilot_flame_wait(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::PILOT_FLAME_WAIT);
            return HANDLED;
        }

        case EV_INIT:
        {
            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_PILOT_FLAME_TIMEOUT, TOPIC_FIRING_SEQUENCE,
                Config::FiringSequence::PILOT_FLAME_MAX_TIME.count());

            // Reset pilot flame confirmation samples
            pilotFlameSamples = 0;
            return HANDLED;
        }

        case FIRING_SEQUENCE_PILOT_FLAME_OK:
        {
            EventBroker::getInstance().removeDelayed(nextEventId);
            return transition(&FiringSequenceHSM::state_ramp_up);
        }

        case FIRING_SEQUENCE_PILOT_FLAME_TIMEOUT:
        {
            // Pilot flame has not been detected, close valves
            getModule<Actuators>()->closeValve(ServosList::MAIN_OX_VALVE);
            getModule<Actuators>()->closeValve(ServosList::MAIN_FUEL_VALVE);
            return HANDLED;
        }

        case FIRING_SEQUENCE_ABORT:
        {
            EventBroker::getInstance().removeDelayed(nextEventId);
            return transition(&FiringSequenceHSM::state_ready);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_pilot_flame);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_ramp_up(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::RAMP_UP);
            return HANDLED;
        }

        case EV_INIT:
        {
            // Animate both main valves to fully open over the ramp up time
            getModule<Actuators>()->animateValve(
                ServosList::MAIN_OX_VALVE, 1.0f,
                Config::FiringSequence::RAMP_UP_OPENING_TIME.count());
            getModule<Actuators>()->animateValve(
                ServosList::MAIN_FUEL_VALVE, 1.0f,
                Config::FiringSequence::RAMP_UP_OPENING_TIME.count());

            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_FULL_THROTTLE, TOPIC_FIRING_SEQUENCE,
                Config::FiringSequence::RAMP_UP_OPENING_TIME.count());

            return HANDLED;
        }

        case FIRING_SEQUENCE_ABORT:
        {
            EventBroker::getInstance().removeDelayed(nextEventId);
            return transition(&FiringSequenceHSM::state_ready);
        }

        case FIRING_SEQUENCE_FULL_THROTTLE:
        {
            return transition(&FiringSequenceHSM::state_full_throttle);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_pilot_flame_wait);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_full_throttle(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::FULL_THROTTLE);
            return HANDLED;
        }

        case EV_INIT:
        {
            // Both valves are fully open, wait to transition to low throttle
            uint32_t fullThrottleTime =
                getModule<Registry>()->getOrSetDefaultUnsafe(
                    CONFIG_ID_FULL_THROTTLE_TIME,
                    static_cast<uint32_t>(
                        Config::FiringSequence::FULL_THROTTLE_TIME.count()));

            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_LOW_THROTTLE, TOPIC_FIRING_SEQUENCE,
                fullThrottleTime);

            return HANDLED;
        }

        case FIRING_SEQUENCE_ABORT:
        {
            EventBroker::getInstance().removeDelayed(nextEventId);
            return transition(&FiringSequenceHSM::state_ready);
        }

        case FIRING_SEQUENCE_LOW_THROTTLE:
        {
            return transition(&FiringSequenceHSM::state_low_throttle);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_ramp_up);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_low_throttle(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::LOW_THROTTLE);
            return HANDLED;
        }

        case EV_INIT:
        {
            // retreive params from registry
            uint32_t lowThrottleTime =
                getModule<Registry>()->getOrSetDefaultUnsafe(
                    CONFIG_ID_LOW_THROTTLE_TIME,
                    static_cast<uint32_t>(
                        Config::FiringSequence::LOW_THROTTLE_TIME.count()));

            float lowThrottleOxPosition =
                getModule<Registry>()->getOrSetDefaultUnsafe(
                    CONFIG_ID_LOW_THROTTLE_OX_POSITION,
                    Config::FiringSequence::LOW_THROTTLE_OX_POSITION);

            float lowThrottleFuelPosition =
                getModule<Registry>()->getOrSetDefaultUnsafe(
                    CONFIG_ID_LOW_THROTTLE_FUEL_POSITION,
                    Config::FiringSequence::LOW_THROTTLE_FUEL_POSITION);

            // move valves to low throttle position
            getModule<Actuators>()->moveValve(ServosList::MAIN_OX_VALVE,
                                              lowThrottleOxPosition);

            getModule<Actuators>()->moveValve(ServosList::MAIN_FUEL_VALVE,
                                              lowThrottleFuelPosition);

            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_END, TOPIC_FIRING_SEQUENCE, lowThrottleTime);

            return HANDLED;
        }

        case FIRING_SEQUENCE_ABORT:
        {
            EventBroker::getInstance().removeDelayed(nextEventId);
            return transition(&FiringSequenceHSM::state_ready);
        }

        case FIRING_SEQUENCE_END:
        {
            return transition(&FiringSequenceHSM::state_ended);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_full_throttle);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_ended(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::ENDED);
            return HANDLED;
        }

        case EV_INIT:
        {
            EventBroker::getInstance().post(EREG_CLOSE, TOPIC_EREG_OX);
            EventBroker::getInstance().post(EREG_CLOSE, TOPIC_EREG_FUEL);
            getModule<Actuators>()->closeValve(ServosList::MAIN_OX_VALVE);
            getModule<Actuators>()->closeValve(ServosList::MAIN_FUEL_VALVE);
            getModule<Actuators>()->closeAllValves();
            return HANDLED;
        }

        case FIRING_SEQUENCE_ABORT:
        {
            return transition(&FiringSequenceHSM::state_ready);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_low_throttle);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

#ifdef SFT_FIRING_SEQUENCES
State FiringSequenceHSM::state_sft(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            return HANDLED;
        }

        case EV_INIT:
        {
            return HANDLED;
        }

        case FIRING_SEQUENCE_ABORT:
        {
            EventBroker::getInstance().removeDelayed(nextEventId);

            // Close the igniter immediately
            getModule<Actuators>()->stopSparkPlug();
            getModule<Actuators>()->closeValve(ServosList::IGNITION_FUEL_VALVE);
            getModule<Actuators>()->closeValve(ServosList::IGNITION_OX_VALVE);

            return transition(&FiringSequenceHSM::state_ready);
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_top);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_sft_ignition(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::SFT_IGNITION);
            return HANDLED;
        }

        case EV_INIT:
        {
            if (activeSftSequence.fuelDelay == milliseconds{0})
            {
                getModule<Actuators>()->openValveWithTime(
                    ServosList::IGNITION_OX_VALVE,
                    activeSftSequence.oxTime.count());

                getModule<Actuators>()->openValveWithTime(
                    ServosList::IGNITION_FUEL_VALVE,
                    activeSftSequence.fuelTime.count());

                getModule<Actuators>()->startSparkPlugWithTime(
                    activeSftSequence.sparkTime.count());

                nextEventId = EventBroker::getInstance().postDelayed(
                    FIRING_SEQUENCE_SFT_IGNITION_DONE, TOPIC_FIRING_SEQUENCE,
                    activeSftSequence.oxTime.count());
                return HANDLED;
            }
            else
            {
                getModule<Actuators>()->openValveWithTime(
                    ServosList::IGNITION_OX_VALVE,
                    activeSftSequence.oxTime.count());

                nextEventId = EventBroker::getInstance().postDelayed(
                    FIRING_SEQUENCE_IGN_FUEL, TOPIC_FIRING_SEQUENCE,
                    activeSftSequence.fuelDelay.count());
                return HANDLED;
            }
        }

        case FIRING_SEQUENCE_IGN_FUEL:
        {
            getModule<Actuators>()->openValveWithTime(
                ServosList::IGNITION_FUEL_VALVE,
                activeSftSequence.fuelTime.count());

            getModule<Actuators>()->startSparkPlugWithTime(
                activeSftSequence.sparkTime.count());

            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_SFT_IGNITION_DONE, TOPIC_FIRING_SEQUENCE,
                (activeSftSequence.oxTime - activeSftSequence.fuelDelay)
                    .count());
            return HANDLED;
        }

        case FIRING_SEQUENCE_SFT_IGNITION_DONE:
        {
            getModule<Actuators>()->closeValve(ServosList::IGNITION_FUEL_VALVE);
            getModule<Actuators>()->closeValve(ServosList::IGNITION_OX_VALVE);

            if (activeSftSequence.purge)
                return transition(&FiringSequenceHSM::state_sft_purge);

            return nextSftCycle();
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_sft);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_sft_purge(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::SFT_PURGE);
            return HANDLED;
        }

        case EV_INIT:
        {
            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_SFT_PURGE_OX, TOPIC_FIRING_SEQUENCE,
                activeSftSequence.purgeDelay.count());
            return HANDLED;
        }

        case FIRING_SEQUENCE_SFT_PURGE_OX:
        {
            getModule<Actuators>()->openValveWithTime(
                ServosList::IGNITION_OX_VALVE,
                activeSftSequence.purgeOxTime.count());

            nextEventId = EventBroker::getInstance().postDelayed(
                FIRING_SEQUENCE_SFT_PURGE_DONE, TOPIC_FIRING_SEQUENCE,
                (activeSftSequence.purgeOxTime +
                 activeSftSequence.purgeCooldown)
                    .count());
            return HANDLED;
        }

        case FIRING_SEQUENCE_SFT_PURGE_DONE:
        {
            return nextSftCycle();
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_sft);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::state_sft_ended(const Event& event)
{
    switch (event)
    {
        case EV_ENTRY:
        {
            updateAndLogStatus(FiringSequenceState::ENDED);
            return HANDLED;
        }

        case EV_INIT:
        {
            getModule<Actuators>()->stopSparkPlug();
            getModule<Actuators>()->closeValve(ServosList::IGNITION_FUEL_VALVE);
            getModule<Actuators>()->closeValve(ServosList::IGNITION_OX_VALVE);

            EventBroker::getInstance().post(EREG_CLOSE, TOPIC_EREG_OX);
            EventBroker::getInstance().post(EREG_CLOSE, TOPIC_EREG_FUEL);
            getModule<Actuators>()->closeAllValves();
            return HANDLED;
        }

        case EV_EMPTY:
        {
            return tranSuper(&FiringSequenceHSM::state_sft);
        }

        case EV_EXIT:
        {
            return HANDLED;
        }

        default:
        {
            return UNHANDLED;
        }
    }
}

State FiringSequenceHSM::nextSftCycle()
{
    sftCycle++;

    if (sftCycle < activeSftSequence.cycles)
        return transition(&FiringSequenceHSM::state_sft_ignition);

    return transition(&FiringSequenceHSM::state_sft_ended);
}

#endif

void FiringSequenceHSM::updateAndLogStatus(FiringSequenceState state)
{
    this->state = state;

    // printf("FiringSequence state updated to %s\n", to_string(state).c_str());
    FiringSequenceData data = {TimestampTimer::getTimestamp(), state};
#ifdef SFT_FIRING_SEQUENCES
    data.sftCycle = sftCycle;
#endif

    sdLogger.log(data);
}

}  // namespace RIGv3
