/* Copyright (c) 2026 Skyward Experimental Rocketry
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

#pragma once

#include <ActiveObject.h>
#include <RIGv3/BoardScheduler.h>
#include <RIGv3/Configs/RadioConfig.h>
#include <common/Events.h>
#include <common/canbus/MotorStatus.h>
#include <events/EventBroker.h>
#include <events/EventHandler.h>
#include <utils/DependencyManager/DependencyManager.h>

#include <atomic>
#include <functional>

namespace RIGv3
{
class Actuators;
class CanHandler;
class Radio;
class Sensors;

class ValveSequenceController
    : public Boardcore::EventHandler,
      public Boardcore::InjectableWithDeps<Actuators, Sensors, Radio,
                                           CanHandler, Common::MotorStatus>
{
public:
    ValveSequenceController(
        unsigned int stacksize = miosix::STACK_DEFAULT_FOR_PTHREAD,
        miosix::Priority priority =
            BoardScheduler::valveSequenceControllerPriority());

    void requestAsyncAutomaticWiggle(uint8_t requestId);
    bool requestAsyncWiggleCheck(ServosList servo, uint8_t requestId);
    void fullStepValve(ServosList valve);
    bool isClosingAll() const;

private:
    void handleEvent(const Boardcore::Event& ev) override;
    void postEvent(const Boardcore::Event& ev) override;

    /**
     * @brief Performs a wiggle on all valves.
     *
     * Opens all valves, checks if their positions exceed the open thresholds,
     * closes them, and verifies they fall below the closed thresholds.
     *
     *
     */
    void wiggleValves();

    /**
     * @brief Closes all RIGv3 and Motor valves in a safe, timed sequence.
     *
     * Sequentially closes valves with safety delays, in order to avoid power
     * surges.
     */
    void closeValves();

    void tankTestSequence();

    struct ValveWiggleResult
    {
        bool mainOxSuccess : 1;
        bool mainFuelSuccess : 1;
        bool przOxSuccess : 1;
        bool przFuelSuccess : 1;
        bool oxVentingSuccess : 1;
        bool fuelVentingSuccess : 1;
        bool prz3WaySuccess : 1;
        bool przFillingSuccess : 1;
        bool przReleaseSuccess : 1;
        bool oxFillingSuccess : 1;
        bool oxReleaseSuccess : 1;
        bool fuelDumpingSuccess : 1;
    } wiggleResult{};

    void wiggleCheck();

    bool waitOrAbort(unsigned int ms);

    std::function<float()> wiggleCheckEncoder = nullptr;

    ServosList wiggleCheckServo  = MAIN_OX_VALVE;
    uint8_t wiggleCheckRequestId = Config::Radio::MAV_DEFAULT_REQUEST_ID;
    uint8_t lastRequestId        = Config::Radio::MAV_DEFAULT_REQUEST_ID;

    std::atomic<bool> wiggleCheckRunning{false};

    std::atomic<uint8_t> pendingCloseAll{0};

    miosix::FastMutex abortMutex;
    miosix::ConditionVariable abortCv;
    bool abortFlag = false;
};
}  // namespace RIGv3
