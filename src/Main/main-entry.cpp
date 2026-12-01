/* Copyright (c) 2024 Skyward Experimental Rocketry
 * Authors: Davide Mor, Niccolò Betto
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

#include <Main/Actuators/Actuators.h>
#include <Main/AlgoReference/AlgoReference.h>
#include <Main/BoardScheduler.h>
#include <Main/Buses.h>
#include <Main/CanHandler/CanHandler.h>
#include <Main/Configs/FMMConfig.h>
#include <Main/GpioExpander.h>
#include <Main/HIL/HIL.h>
#include <Main/PersistentVars/PersistentVars.h>
#include <Main/PinHandler/PinHandler.h>
#include <Main/Radio/Radio.h>
#include <Main/Sensors/HILSensors.h>
#include <Main/Sensors/Sensors.h>
#include <Main/StateMachines/ABKController/ABKController.h>
#include <Main/StateMachines/ADAController/ADAController.h>
#include <Main/StateMachines/CATSEController/CATSEController.h>
#include <Main/StateMachines/FlightModeManager/FlightModeManager.h>
#include <Main/StateMachines/NASController/NASController.h>
#include <Main/StateMachines/SDAController/SDAController.h>
#include <Main/StateMachines/WingController/WingController.h>
#include <Main/StateMachines/ZVKController/ZVKController.h>
#include <Main/StatsRecorder/StatsRecorder.h>
#include <common/canbus/MotorStatus.h>
#include <diagnostic/CpuMeter/CpuMeter.h>
#include <events/EventBroker.h>
#include <events/EventData.h>
#include <events/utils/EventSniffer.h>
#include <interfaces-impl/bsp_impl.h>
#include <interfaces-impl/hwmapping.h>
#include <miosix.h>

#include <chrono>
#include <iomanip>
#include <iostream>

using namespace std::chrono;
using namespace miosix;
using namespace Boardcore;
using namespace Main;
using namespace Common;

int main()
{
    ledOff();

    bool initResult = true;

    DependencyManager manager;

    auto buses     = new Buses();
    auto scheduler = new BoardScheduler();
    auto expander  = new GpioExpander();

    Sensors* sensors = nullptr;
    auto actuators   = new Actuators();
    auto radio       = new Radio();
    auto canHandler  = new CanHandler();
    auto pinHandler  = new PinHandler();
    auto fmm         = new FlightModeManager();
    auto ref         = new AlgoReference();
    auto ada         = new ADAController();
    auto nas         = new NASController();
    auto abk         = new ABKController();
    auto sda         = new SDAController();
    auto zvk         = new ZVKController();
    auto wing        = new WingController();
    auto catse       = new CATSEController();
    auto recorder    = new StatsRecorder();
    auto motorStatus = new MotorStatus();
    MainHIL* hil     = nullptr;

    // HIL
    if (PersistentVars::getHilMode())
    {
        std::cout << "MAIN SimulatorData: " << sizeof(SimulatorData)
                  << ", ActuatorData: " << sizeof(ActuatorData) << std::endl;

        hil = new MainHIL();
        initResult &= manager.insert<MainHIL>(hil);
        sensors = new HILSensors(Main::Config::HIL::ENABLE_HW);
    }
    else
    {
        sensors = new Sensors();
    }

    auto& sdLogger = Logger::getInstance();
    auto& broker   = EventBroker::getInstance();

    // Setup event sniffer
    EventSniffer sniffer(broker,
                         [&](uint8_t event, uint8_t topic)
                         {
                             EventData data{TimestampTimer::getTimestamp(),
                                            event, topic};
                             sdLogger.log(data);
                         });

    // Insert modules
    initResult &= manager.insert<Buses>(buses) &&
                  manager.insert<BoardScheduler>(scheduler) &&
                  manager.insert<GpioExpander>(expander) &&
                  manager.insert<Sensors>(sensors) &&
                  manager.insert<Radio>(radio) &&
                  manager.insert<Actuators>(actuators) &&
                  manager.insert<CanHandler>(canHandler) &&
                  manager.insert<PinHandler>(pinHandler) &&
                  manager.insert<FlightModeManager>(fmm) &&
                  manager.insert<AlgoReference>(ref) &&
                  manager.insert<ADAController>(ada) &&
                  manager.insert<NASController>(nas) &&
                  manager.insert<ABKController>(abk) &&
                  manager.insert<SDAController>(sda) &&
                  manager.insert<WingController>(wing) &&
                  manager.insert<CATSEController>(catse) &&
                  manager.insert<ZVKController>(zvk) &&
                  manager.insert<StatsRecorder>(recorder) &&
                  manager.insert<MotorStatus>(motorStatus) && manager.inject();

    if (!initResult)
    {
        std::cerr << "*** Failed to inject dependencies ***" << std::endl;
        return -1;
    }

    // Status led indicators
    // led1: Sensors error
    // led2: Radio error
    // led3: CanBus error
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
    }

    // Start modules
    std::cout << "Starting EventBroker" << std::endl;
    if (!broker.start())
    {
        initResult = false;
        std::cerr << "*** Failed to start EventBroker ***" << std::endl;
    }

    std::cout << "Starting GpioExpander" << std::endl;
    if (!expander->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start GpioExpander ***" << std::endl;
    }

    std::cout << "Starting Actuators" << std::endl;
    if (!actuators->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start Actuators ***" << std::endl;
    }

    std::cout << "Starting Radio" << std::endl;
    led2On();
    if (!radio->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start Radio ***" << std::endl;
    }
    else
    {
        led2Off();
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
    }

    std::cout << "Starting PinHandler" << std::endl;
    if (!pinHandler->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start PinHandler ***" << std::endl;
    }

    std::cout << "Starting BoardScheduler" << std::endl;
    if (!scheduler->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start BoardScheduler ***" << std::endl;
    }

    std::cout << "Starting ADAController" << std::endl;
    if (!ada->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start ADAController ***" << std::endl;
    }

    std::cout << "Starting NASController" << std::endl;
    if (!nas->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start NASController ***" << std::endl;
    }

    std::cout << "Starting ABKController" << std::endl;
    if (!abk->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start ABKController ***" << std::endl;
    }

    std::cout << "Starting SDAController" << std::endl;
    if (!sda->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start SDAController ***" << std::endl;
    }

    std::cout << "Starting WingController" << std::endl;
    if (!wing->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start WingController ***" << std::endl;
    }

    std::cout << "Starting CATSEController" << std::endl;
    if (!catse->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start CATSEController ***" << std::endl;
    }

    std::cout << "Starting ZVKController" << std::endl;
    if (!zvk->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start ZVKController ***" << std::endl;
    }

    std::cout << "Starting FlightModeManager" << std::endl;
    if (!fmm->start())
    {
        initResult = false;
        std::cerr << "*** Failed to start FlightModeManager ***" << std::endl;
    }

    if (hil)
    {
        std::cout << "Starting HIL" << std::endl;
        hil->start();

        std::cout << "Waiting simulation start..." << std::endl;
        hil->waitStartSimulation();

        std::cout << "Waiting for the running signal..." << std::endl;
        hil->waitRunningSignal();

        // In HIL mode the RIG is not present and won't send the ignition
        // command, we need to emulate it when entering the LIFTOFF phase
        if (hil->isFullHIL())
        {
            std::cout << "Registering FULL HIL flight phases" << std::endl;

            // Simulate the RIG sending the main valve open command to the
            // motor
            // through CAN bus
        }
        else
        {
            std::cout << "Registering HIL flight phases" << std::endl;

            // Simulate motor valve state changes
            hil->registerToFlightPhase(MainFlightPhases::LIFTOFF,
                                       [&]
                                       {
                                           auto motor = motorStatus->lockData();
                                           motor->mainOxValveState   = true;
                                           motor->mainFuelValveState = true;
                                       });

            hil->registerToFlightPhase(MainFlightPhases::SHUTDOWN,
                                       [&]
                                       {
                                           auto motor = motorStatus->lockData();
                                           motor->mainOxValveState   = false;
                                           motor->mainFuelValveState = false;
                                       });

            hil->registerToFlightPhase(MainFlightPhases::PARA1,
                                       [&]
                                       {
                                           auto motor = motorStatus->lockData();
                                           motor->oxVentingValveState   = true;
                                           motor->fuelVentingValveState = true;
                                       });
        }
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
        led1Off();
    }

    if (initResult)
    {
        broker.post(FMM_INIT_OK, TOPIC_FMM);
        std::cout << "All good!" << std::endl;
        led4On();
    }
    else
    {
        broker.post(FMM_INIT_ERROR, TOPIC_FMM);
        std::cerr << "*** Init failure ***" << std::endl;
    }

#if defined(DUAL_LSM6)
    auto sensorConfig = "USING DUAL LSM6";
#else
    auto sensorConfig = "USING VN100";
#endif

    std::cout << "Sensor status (config: " << sensorConfig << "):" << std::endl;
    for (auto info : sensors->getSensorInfos())
    {
        // The period being 0 means the sensor is disabled
        auto statusStr = info.period == 0ns   ? "Disabled"
                         : info.isInitialized ? "Ok"
                                              : "Error";

        std::cout << "\t" << std::setw(20) << std::left << info.id << " "
                  << statusStr << std::endl;
    }

    std::cout << "Battery voltage: " << std::fixed << std::setprecision(2)
              << sensors->getBatteryVoltageLastSample().voltage << " V"
              << std::endl;

    bool ledValue      = false;
    auto& gpioExpander = expander->getExpander();

    int count = 0;

    while (true)
    {
        sdLogger.log(sdLogger.getStats());

        if (count % 4 == 0)
        {
            CpuMeterData cpuStats = CpuMeter::getCpuStats();

            printf(
                "CPU Load: %.2f%% (min: %.2f%%, max: %.2f%%, stdDev: %.2f%%, "
                "samples: %ld)\n",
                cpuStats.mean, cpuStats.minValue, cpuStats.maxValue,
                cpuStats.stdDev, cpuStats.nSamples);

            CpuMeter::resetCpuStats();
        }
        count++;

        // Toggle LED
        gpioExpander.setPinValue(Main::Config::ExternalPin::LED_0.getPort(),
                                 Main::Config::ExternalPin::LED_0.getPin(),
                                 ledValue);
        gpioExpander.setPinValue(Main::Config::ExternalPin::LED_1.getPort(),
                                 Main::Config::ExternalPin::LED_1.getPin(),
                                 ledValue);
        gpioExpander.setPinValue(Main::Config::ExternalPin::LED_2.getPort(),
                                 Main::Config::ExternalPin::LED_2.getPin(),
                                 ledValue);

        ledValue = !ledValue;

        Thread::sleep(5000);
    }

    return 0;
}
