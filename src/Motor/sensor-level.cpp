/* Copyright (c) 2024 Skyward Experimental Rocketry
 * Authors: Riccardo Sironi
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

#include <Motor/Actuators/Actuators.h>
#include <Motor/Actuators/ValveSequenceController.h>
#include <Motor/BoardScheduler.h>
#include <Motor/Buses.h>
#include <Motor/CanHandler/CanHandler.h>
#include <Motor/Sensors/Sensors.h>
#include <Motor/StateMachines/EregController/EregControllerFuel.h>
#include <Motor/StateMachines/EregController/EregControllerOx.h>
#include <Motor/StateMachines/FiringSequenceHSM/FiringSequenceHSM.h>
#include <Motor/StateMachines/MEAController/MEAController.h>
#include <diagnostic/CpuMeter/CpuMeter.h>
#include <interfaces-impl/bsp_impl.h>
#include <interfaces-impl/hwmapping.h>
#include <miosix.h>
#include <utils/DependencyManager/DependencyManager.h>

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>

#include "drivers/i2c/I2CDriver.h"
#include "sensors/FDC2214RGHR/FDC2214RGHR.h"
#include "sensors/FDC2214RGHR/FDC2214RGHRData.h"

using namespace std::chrono;
using namespace Boardcore;
using namespace Motor;
using namespace Common;
using namespace miosix;

namespace Motor
{
enum class StatusBit
{
    MODULES,
    SD_LOGGER,
    SCHEDULER,
    ACTUATORS,
    CAN_HANDLER,
    SENSORS,
    LAST = 7,  // Last status bit since flag is 8 bits
};

static uint8_t statusFlags = 0;

void setStatus(StatusBit bit)
{
    statusFlags |= (1 << static_cast<uint8_t>(bit));
}
}  // namespace Motor
typedef miosix::Gpio<GPIOB_BASE, 8> sck;
typedef miosix::Gpio<GPIOB_BASE, 7> sda;

int main()
{
    sck::mode(miosix::Mode::ALTERNATE_OD_PULL_UP);
    sck::alternateFunction(4);  // I2C1_SCL
    sda::mode(miosix::Mode::ALTERNATE_OD_PULL_UP);
    sda::alternateFunction(4);  // I2C1_SDA

    ledOff();

    bool initResult = true;

    DependencyManager manager;

    Buses* buses              = new Buses();
    BoardScheduler* scheduler = new BoardScheduler();

    Sensors* sensors             = nullptr;
    auto actuators               = new Actuators();
    auto eregOx                  = new EregControllerOx();
    auto eregFuel                = new EregControllerFuel();
    auto registry                = new Registry();
    auto firingSequenceHSM       = new FiringSequenceHSM();
    auto meaController           = new MEAController();
    auto canHandler              = new CanHandler();
    auto valveSequenceController = new ValveSequenceController();
    auto& sdLogger               = Logger::getInstance();

    sensors = new Sensors();

    initResult &=
        manager.insert<Buses>(buses) &&
        manager.insert<BoardScheduler>(scheduler) &&
        manager.insert<Registry>(registry) &&
        manager.insert<Sensors>(sensors) &&
        manager.insert<Actuators>(actuators) &&
        manager.insert<EregControllerOx>(eregOx) &&
        manager.insert<EregControllerFuel>(eregFuel) &&
        manager.insert<FiringSequenceHSM>(firingSequenceHSM) &&
        manager.insert<MEAController>(meaController) &&
        manager.insert<ValveSequenceController>(valveSequenceController) &&
        manager.insert<CanHandler>(canHandler) && manager.inject();

    if (!initResult)
    {
        std::cerr << "*** Failed to inject dependencies ***" << std::endl;
        return -1;
    }
    else
    {
        setStatus(StatusBit::MODULES);
    }

    // Status led indicators
    // led1: Sensors init/error
    // led2: Actuators init/error
    // led3: CanBus init/error
    // led4: Everything ok

    // Start logging when system boots
    std::cout << "Starting Logger" << std::endl;
    if (!sdLogger.start())
    {
        initResult = false;
        std::cerr << "*** Failed to start Logger ***" << std::endl;

        if (!sdLogger.testSDCard())
            std::cerr << "\tReason: SD card not present or not writable"
                      << std::endl;
        else
            std::cerr << "\tReason: Logger initialization error" << std::endl;
    }
    else
    {
        sdLogger.resetStats();
        std::cout << "Logger Ok!\n"
                  << "\tLog number: " << sdLogger.getStats().logNumber
                  << std::endl;
        setStatus(StatusBit::SD_LOGGER);
    }

    std::cout << "Starting BoardScheduler" << std::endl;
    if (!scheduler->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start BoardScheduler ***" << std::endl;
    }
    else
    {
        setStatus(StatusBit::SCHEDULER);
    }

    std::cout << "Starting Actuators" << std::endl;
    led2On();
    if (!actuators->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start Actuators ***" << std::endl;
    }
    else
    {
        led2Off();
        setStatus(StatusBit::ACTUATORS);
    }

    std::cout << "Starting CanHandler" << std::endl;
    led3On();
    if (!canHandler->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start CanHandler ***" << std::endl;
    }
    else
    {
        led3Off();
        setStatus(StatusBit::CAN_HANDLER);
    }

    std::cout << "Starting Registry" << std::endl;
    if (!registry->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start Registry ***" << std::endl;
    }

    // Perform an initial registry load
    std::cout << "Loading backed registry" << std::endl;
    if (registry->load() != RegistryError::OK)
        std::cout << "* Warning: could not load a saved registry *"
                  << std::endl;

    std::cout << "Starting FiringSequenceHSM" << std::endl;
    if (!firingSequenceHSM->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start FiringSequenceHSM ***" << std::endl;
    }

    std::cout << "Starting eregControllerOX" << std::endl;
    if (!eregOx->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start eregControllerOx ***" << std::endl;
    }

    std::cout << "Starting eregControllerFuel" << std::endl;
    if (!eregFuel->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start eregControllerFuel ***" << std::endl;
    }

    std::cout << "Starting MEAController" << std::endl;
    if (!meaController->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start MEAController ***" << std::endl;
    }

    std::cout << "Starting ValveSequenceController" << std::endl;
    if (!valveSequenceController->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start ValveSequenceController ***"
                  << std::endl;
    }

    std::cout << "Starting Sensors" << std::endl;
    led1On();
    if (!sensors->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start Sensors ***" << std::endl;
    }
    else
    {
        std::cout << "\tCalibrating sensors" << std::endl;
        sensors->calibrate();
        led1Off();
        setStatus(StatusBit::SENSORS);
    }
    if (initResult)
    {
        // canHandler->setInitStatus(statusFlags);
        std::cout << "All good!" << std::endl;
        led4On();
    }
    else
    {
        // canHandler->setInitStatus(statusFlags);
        std::cerr << "*** Init failure ***" << std::endl;
    }

    std::cout << "Sensor status:" << std::endl;
    for (auto info : sensors->getSensorInfos())
    {
        // The period being 0 means the sensor is disabled
        auto statusStr = info.period == 0ns   ? "Disabled"
                         : info.isInitialized ? "Ok"
                                              : "Error";

        std::cout << "\t" << std::setw(24) << std::left << info.id << " "
                  << statusStr << std::endl;
    }

    std::cout << "Battery voltage: " << std::fixed << std::setprecision(2)
              << sensors->getBatteryVoltage().voltage << " V" << std::endl;

    std::cout << "Servo Current Consumption : " << std::fixed
              << std::setprecision(2)
              << sensors->getServoCurrentConsumption().current << " A"
              << std::endl;
    std::cout << "Igniter Current Consumption : " << std::fixed
              << std::setprecision(2)
              << sensors->getIgniterCurrentConsumption().current << " A"
              << std::endl;

    std::cout << "Solenoid Current Consumption : " << std::fixed
              << std::setprecision(2)
              << sensors->getSolenoidCurrentConsumption().current << " A"
              << std::endl;

    // From here on main thread will do non-critical stuff, set lowest priority
    Thread::setPriority(BoardScheduler::Priority::LOW);

    // Create an instance of I2C Bus Interface
    Boardcore::I2C bus(I2C1, sck::getPin(), sda::getPin());
    Boardcore::I2CDriver::I2CSlaveConfig FDC2214RGHRConfig{
        0b0010'1010, Boardcore::I2CDriver::Addressing::BIT7,
        Boardcore::I2CDriver::Speed::MAX_SPEED};

    Boardcore::FDC2214RGHR capacitySensor(bus, FDC2214RGHRConfig, {});

    Boardcore::CapacityData data;

    if (!capacitySensor.init())
    {
        std::cout << "Init failed: "
                  << static_cast<int>(capacitySensor.getLastError())
                  << std::endl;

        return -10;
    }

    while (true)
    {
        // Log logger and CPU stats
        sdLogger.log(sdLogger.getStats());
        sdLogger.log(CpuMeter::getCpuStats());
        CpuMeter::resetCpuStats();

        // Toggle LED
        gpios::debugLedGreen::value() ? gpios::debugLedGreen::low()
                                      : gpios::debugLedGreen::high();
        // gpios::debugLedOrange::value() ? gpios::debugLedOrange::low()
        //                                : gpios::debugLedOrange::high();
        // gpios::debugLedYellow::value() ? gpios::debugLedYellow::low()
        //                                : gpios::debugLedYellow::high();
        // gpios::debugLedRed::value() ? gpios::debugLedRed::low()
        //                             : gpios::debugLedRed::high();
        data = capacitySensor.getLastSample();
        std::cout << data.capacityChannel[0];

        Thread::sleep(500);
    }

    return 0;
}

