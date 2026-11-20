/* Copyright (c) 2024 Skyward Experimental Rocketry
 * Author: Davide Mor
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

#include "CanHandler.h"

#include <Main/AlgoReference/AlgoReference.h>
#include <Main/Configs/FMMConfig.h>
#include <Main/Configs/SchedulerConfig.h>
#include <Main/StateMachines/FlightModeManager/FlightModeManager.h>
#include <Main/StateMachines/NASController/NASController.h>
#include <common/CanConfig.h>
#include <drivers/timer/TimestampTimer.h>

using namespace miosix;
using namespace Main;
using namespace Boardcore;
using namespace Canbus;
using namespace Common;

CanHandler::CanHandler()
    : driver{CAN1, CanConfig::CONFIG, CanConfig::BIT_TIMING},
      protocol{&driver, [this](const CanMessage& msg) { handleMessage(msg); },
               Config::Scheduler::OTHERS_PRIORITY}
{
    protocol.addFilter(static_cast<uint8_t>(CanConfig::Board::PITOT),
                       static_cast<uint8_t>(CanConfig::Board::BROADCAST));
    protocol.addFilter(static_cast<uint8_t>(CanConfig::Board::RIG),
                       static_cast<uint8_t>(CanConfig::Board::BROADCAST));
    protocol.addFilter(static_cast<uint8_t>(CanConfig::Board::MOTOR),
                       static_cast<uint8_t>(CanConfig::Board::BROADCAST));
}

bool CanHandler::isStarted() { return started; }

bool CanHandler::start()
{
    if (!driver.init(Common::CanConfig::CAN_SYNC_TIMEOUT))
    {
        LOG_ERR(logger, "Failed to initialize CanbusDriver");
        return false;
    }

    TaskScheduler& scheduler =
        getModule<BoardScheduler>()->getCanBusScheduler();

    uint8_t result = scheduler.addTask(
        [this]()
        {
            LoggerStats stats = sdLogger.getStats();

            FlightModeManagerState state =
                getModule<FlightModeManager>()->getState();

            protocol.enqueueData(
                static_cast<uint8_t>(CanConfig::Priority::MEDIUM),
                static_cast<uint8_t>(CanConfig::PrimaryType::STATUS),
                static_cast<uint8_t>(CanConfig::Board::MAIN),
                static_cast<uint8_t>(CanConfig::Board::BROADCAST), 0x00,
                DeviceStatus{
                    TimestampTimer::getTimestamp(),
                    static_cast<int16_t>(stats.logNumber),
                    static_cast<uint8_t>(state),
                    state == FlightModeManagerState::ARMED,
                    PersistentVars::getHilMode(),
                    stats.lastWriteError == 0,
                });
        },
        CanConfig::STATUS_SEND_PERIOD);

    if (result == 0)
    {
        LOG_ERR(logger, "Failed to add periodicMessageTask");
        return false;
    }

    result = scheduler.addTask(
        [this]()
        {
            auto driverStats      = driver.getStats();
            driverStats.timestamp = TimestampTimer::getTimestamp();
            sdLogger.log(driverStats);

            auto protocolStats      = protocol.getStats();
            protocolStats.timestamp = TimestampTimer::getTimestamp();
            sdLogger.log(protocolStats);
        },
        CanConfig::STATUS_SEND_PERIOD);

    if (result == 0)
    {
        LOG_ERR(logger, "Failed to add CAN stats task");
        return false;
    }

    if (!protocol.start())
    {
        LOG_ERR(logger, "Failed to start CanProtocol");
        return false;
    }

    started = true;
    return true;
}

void CanHandler::sendEvent(Common::CanConfig::EventId event)
{
    sdLogger.log(CanEvent{TimestampTimer::getTimestamp(),
                          static_cast<uint8_t>(CanConfig::Board::MAIN),
                          static_cast<uint8_t>(CanConfig::Board::BROADCAST),
                          static_cast<uint8_t>(event)});

    protocol.enqueueEvent(static_cast<uint8_t>(CanConfig::Priority::CRITICAL),
                          static_cast<uint8_t>(CanConfig::PrimaryType::EVENTS),
                          static_cast<uint8_t>(CanConfig::Board::MAIN),
                          static_cast<uint8_t>(CanConfig::Board::BROADCAST),
                          static_cast<uint8_t>(0x0),
                          static_cast<uint8_t>(event));
}

void CanHandler::sendServoOpenCommand(ServosList servo, uint32_t openingTime)
{
    protocol.enqueueData(
        static_cast<uint8_t>(CanConfig::Priority::CRITICAL),
        static_cast<uint8_t>(CanConfig::PrimaryType::COMMAND),
        static_cast<uint8_t>(CanConfig::Board::MAIN),
        static_cast<uint8_t>(CanConfig::Board::BROADCAST),
        static_cast<uint8_t>(CanConfig::CommandId::SERVO_COMMAND),
        ServoCommand{TimestampTimer::getTimestamp(), openingTime,
                     static_cast<uint8_t>(servo)});
}

void CanHandler::sendServoCloseCommand(ServosList servo)
{
    // Closing a servo means opening it for 0s
    sendServoOpenCommand(servo, 0);
}

void CanHandler::sendMEAInitialMass(float mass)
{
    protocol.enqueueData(
        static_cast<uint8_t>(CanConfig::Priority::HIGH),
        static_cast<uint8_t>(CanConfig::PrimaryType::COMMAND),
        static_cast<uint8_t>(CanConfig::Board::MAIN),
        static_cast<uint8_t>(CanConfig::Board::BROADCAST),
        static_cast<uint8_t>(CanConfig::CommandId::MEA_INITIAL_MASS),
        MEAInitialMass{mass});
}

CanHandler::CanStatus CanHandler::getCanStatus()
{
    Lock<FastMutex> lock{statusMutex};
    return status;
}

void CanHandler::handleMessage(const Canbus::CanMessage& msg)
{
    // Handle motor messages
    auto source = static_cast<CanConfig::Board>(msg.getSource());

    CanConfig::PrimaryType type =
        static_cast<CanConfig::PrimaryType>(msg.getPrimaryType());

    if (source == CanConfig::Board::MOTOR &&
        type != CanConfig::PrimaryType::EVENTS)
        return getModule<MotorStatus>()->handleCanMessage(msg);

    switch (type)
    {
        case CanConfig::PrimaryType::EVENTS:
        {
            handleEvent(msg);
            break;
        }

        case CanConfig::PrimaryType::SENSORS:
        {
            handleSensor(msg);
            break;
        }

        case CanConfig::PrimaryType::STATUS:
        {
            handleStatus(msg);
            break;
        }

        case CanConfig::PrimaryType::ACTUATORS:
        {
            handleActuator(msg);
            break;
        }
        case CanConfig::PrimaryType::COMMAND:
        {
            handleCommand(msg);
            break;
        }

        default:
        {
            LOG_WARN(logger, "Received unsupported message type: {}", type);
            break;
        }
    }
}

void CanHandler::handleEvent(const Canbus::CanMessage& msg)
{
    sdLogger.log(CanEvent{TimestampTimer::getTimestamp(), msg.getSource(),
                          msg.getDestination(),
                          static_cast<uint8_t>(msg.payload[0] & 0xFF)});

    Events event = canEventToEvent(static_cast<uint8_t>(msg.payload[0] & 0xFF));

    if (event != LAST_EVENT)
    {
        EventBroker::getInstance().post(event, TOPIC_CAN);
    }
    else
    {
        LOG_WARN(logger, "Received unsupported event: {}",
                 msg.getSecondaryType());
    }
}

void CanHandler::handleSensor(const Canbus::CanMessage& msg)
{
    CanConfig::SensorId sensor =
        static_cast<CanConfig::SensorId>(msg.getSecondaryType());

    Sensors* sensors = getModule<Sensors>();
    switch (sensor)
    {
        case CanConfig::SensorId::PITOT_TOTAL_PRESSURE:
        {
            CanPressureData data = pressureDataFromCanMessage(msg);
            sdLogger.log(PitotTotalPressureData(data));
            sensors->setCanPitotTotalPressure(data);
            break;
        }

        case CanConfig::SensorId::PITOT_STATIC_PRESSURE:
        {
            CanPressureData data = pressureDataFromCanMessage(msg);
            sdLogger.log(PitotStaticPressureData(data));
            sensors->setCanPitotStaticPressure(data);
            break;
        }

        case CanConfig::SensorId::PITOT_NTC_TEMPERATURE:
        {
            CanTemperatureData data = temperatureDataFromCanMessage(msg);
            sdLogger.log(CanTemperatureData(data));
            sensors->setCanHeatingPadTemperature(data);
            break;
        }

        default:
        {
            LOG_WARN(logger, "Received unsupported sensor data: {}", sensor);
        }
    }
}

void CanHandler::handleActuator(const Canbus::CanMessage& msg)
{
    CanValveData data = valveDataFromCanMessage(msg);
    sdLogger.log(data);
}

void CanHandler::handleStatus(const Canbus::CanMessage& msg)
{
    CanConfig::Board source = static_cast<CanConfig::Board>(msg.getSource());
    CanDeviceStatus deviceStatus = deviceStatusFromCanMessage(msg);

    Lock<FastMutex> lock{statusMutex};

    switch (source)
    {
        case CanConfig::Board::RIG:
        {
            status.rigLastStatus = Clock::now();
            status.rigArmed      = deviceStatus.armed;
            status.rigState      = deviceStatus.state;
            break;
        }

        case CanConfig::Board::PITOT:
        {
            status.pitotLastStatus = Clock::now();
            status.pitotArmed      = deviceStatus.armed;
            status.pitotState      = deviceStatus.state;
            break;
        }

        case CanConfig::Board::MOTOR:
        {
            status.motorLastStatus = Clock::now();
            status.motorArmed      = deviceStatus.armed;
            status.motorState      = deviceStatus.state;
            break;
        }

        default:
        {
            LOG_WARN(logger, "Received unsupported status: {}", source);
        }
    }
}

void CanHandler::handleCommand(const Canbus::CanMessage& msg)
{
    CanConfig::CommandId commandId =
        static_cast<CanConfig::CommandId>(msg.getSecondaryType());

    if (commandId == CanConfig::CommandId::SERVO_COMMAND)
    {
        // Do not forward servo commands to avoid actuating two times
        CanServoCommand data = servoCommandFromCanMessage(msg);
        sdLogger.log(data);
    }
    else if (commandId == CanConfig::CommandId::FIRING_SEQUENCE_CONFIG)
    {
        CanSequenceConfig config = sequenceConfigFromCanMessage(msg);
        sdLogger.log(config);

        getModule<FlightModeManager>()->setEngineShutdownTimeout(
            std::chrono::milliseconds(config.fullThrottleTime +
                                      config.lowThrottleTime +
                                      config.pilotLeadTime) +
            Main::Config::FlightModeManager::ENGINE_SHUTDOWN_CONFIDENCE);
    }
    else
    {
        LOG_WARN(logger, "Received unsupported command: {}", commandId);
    }

    // Implementation for handling command messages
}
