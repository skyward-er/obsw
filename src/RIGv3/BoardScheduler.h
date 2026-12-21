/* Copyright (c) 2025 Skyward Experimental Rocketry
 * Author: Niccolò Betto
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

#include <diagnostic/PrintLogger.h>
#include <scheduler/TaskScheduler.h>
#include <utils/DependencyManager/DependencyManager.h>
#include <logger/Logger.h>

namespace RIGv3
{

/**
 * @brief The class that manages the task schedulers of the board.
 * It takes care of handing out task schedulers to modules.
 */
class BoardScheduler : public Boardcore::Injectable
{
public:
    /**
     * @brief Enclosing struct to avoid polluting the BoardScheduler namespace.
     */
    struct Priority
    {
        /**
         * @brief Priority levels for the board schedulers.
         */
        enum PriorityLevel
        {
            LOW      = miosix::PRIORITY_MAX - 4,
            MEDIUM   = miosix::PRIORITY_MAX - 3,
            HIGH     = miosix::PRIORITY_MAX - 2,
            CRITICAL = miosix::PRIORITY_MAX - 1,
        };
    };

    Boardcore::TaskScheduler& actuators() { return critical; }
    Boardcore::TaskScheduler& lowPriorityActuators() { return low; }
    Boardcore::TaskScheduler& firingSequenceHSM() { return high; }
    Boardcore::TaskScheduler& eregOx() { return high; }
    Boardcore::TaskScheduler& eregFuel() { return high; }
    Boardcore::TaskScheduler& sensors() { return high; }
    Boardcore::TaskScheduler& tars1() { return high; }
    Boardcore::TaskScheduler& tars3() { return high; }
    Boardcore::TaskScheduler& canHandler() { return medium; }

    static Priority::PriorityLevel actuatorsPriority()
    {
        return Priority::CRITICAL;  // Max priority for valve control
    }

    static Priority::PriorityLevel firingSequenceHSMPriority()
    {
        return Priority::HIGH;
    }

    static Priority::PriorityLevel groundModeManagerPriority()
    {
        return Priority::HIGH;
    }

    static Priority::PriorityLevel eregControllerPriority()
    {
        return Priority::HIGH;
    }

    static Priority::PriorityLevel valveSequenceControllerPriority()
    {
        return Priority::MEDIUM;  // Sensors FSM priority
    }

    static Priority::PriorityLevel tars1Priority()
    {
        return Priority::HIGH;  // TARS1 FSM priority
    }

    static Priority::PriorityLevel tars3Priority()
    {
        return Priority::HIGH;  // TARS3 FSM priority
    }

    static Priority::PriorityLevel canHandlerPriority()
    {
        return Priority::MEDIUM;
    }

    /**
     * @brief Starts all the schedulers
     */
    [[nodiscard]] bool start()
    {
        if (!critical.start())
        {
            LOG_ERR(logger, "Critical priority scheduler failed to start");
            return false;
        }

        if (!high.start())
        {
            LOG_ERR(logger, "High priority scheduler failed to start");
            return false;
        }

        auto statsTask = medium.addTask( // add a task
        [this]()
        {
            for(const Boardcore::TaskStatsResult& stats : medium.getTaskStats()) //passes the reference to stats
            {
                Boardcore::Logger::getInstance().log(stats);  // gives the stat to the logger
            }
            for(const Boardcore::TaskStatsResult& stats : high.getTaskStats()) 
            {
                Boardcore::Logger::getInstance().log(stats);  
            }
            for(const Boardcore::TaskStatsResult& stats : low.getTaskStats())
            {
                Boardcore::Logger::getInstance().log(stats);
            }
        },
        5000);

        if (statsTask==0) // if it fails i return a message error
        {
            LOG_ERR(logger, "Failed to add statistics task");
            return false;
        }
        if (!medium.start())
        {
            LOG_ERR(logger, "Medium priority scheduler failed to start");
            return false;
        }

        if (!low.start())
        {
            LOG_ERR(logger, "Low priority scheduler failed to start");
            return false;
        }

        started = true;
        return true;
    }

    /**
     * @brief Returns if all the schedulers are up and running
     */
    bool isStarted() { return started; }

private:
    Boardcore::TaskScheduler critical{Priority::CRITICAL};
    Boardcore::TaskScheduler high{Priority::HIGH};
    Boardcore::TaskScheduler medium{Priority::MEDIUM};
    Boardcore::TaskScheduler low{Priority::LOW};

    std::atomic<bool> started{false};

    Boardcore::PrintLogger logger =
        Boardcore::Logging::getLogger("BoardScheduler");
};

}  // namespace RIGv3
