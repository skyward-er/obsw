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

#pragma once

#include <Main/Configs/SchedulerConfig.h>
#include <scheduler/TaskScheduler.h>
#include <utils/DependencyManager/DependencyManager.h>
#include <logger/Logger.h>

namespace Main
{

class BoardScheduler : public Boardcore::Injectable
{
public:
    BoardScheduler()
        : nas{Main::Config::Scheduler::NAS_PRIORITY},
          ada{Main::Config::Scheduler::ADA_PRIORITY},
          sda{Main::Config::Scheduler::SDA_PRIORITY},
          abk{Main::Config::Scheduler::ABK_PRIORITY},
          wing{Main::Config::Scheduler::WING_PRIORITY},
          zvk{Main::Config::Scheduler::ZVK_PRIORITY},
          catse{Main::Config::Scheduler::CATSE_PRIORITY},
          sensors{Main::Config::Scheduler::SENSORS_PRIORITY},
          others{Main::Config::Scheduler::OTHERS_PRIORITY}
    {
    }

    [[nodiscard]] bool start()
    {
        if (!nas.start())
        {
            LOG_ERR(logger, "Failed to start NAS scheduler");
            return false;
        }

        if (!ada.start())
        {
            LOG_ERR(logger, "Failed to start ADA scheduler");
            return false;
        }

        if (!zvk.start())
        {
            LOG_ERR(logger, "Failed to start ZVK scheduler");
            return false;
        }

        if (!sda.start())
        {
            LOG_ERR(logger, "Failed to start SDA scheduler");
            return false;
        }

        if (!abk.start())
        {
            LOG_ERR(logger, "Failed to start ABK scheduler");
            return false;
        }

        if (!wing.start())
        {
            LOG_ERR(logger, "Failed to start WING scheduler");
            return false;
        }

        if (!catse.start())
        {
            LOG_ERR(logger, "Failed to start CATSE scheduler");
            return false;
        }

        if (!sensors.start())
        {
            LOG_ERR(logger, "Failed to start Sensors scheduler");
            return false;
        }

        /* Use others scheduler because it has MEDIUM priority, like on other boards.
        Log statistics for MEDIUM and HIGH priority schedulers,
        like on the other boards.*/
        auto statsTask = others.addTask( 
        [this]()
        {
            for(const Boardcore::TaskStatsResult& stats : others.getTaskStats()) //passes the reference to stats
            {
                Boardcore::Logger::getInstance().log(stats);  // gives the stat to the logger
            }
            for(const Boardcore::TaskStatsResult& stats : nas.getTaskStats()) 
            {
                Boardcore::Logger::getInstance().log(stats);  
            }
            for(const Boardcore::TaskStatsResult& stats : sda.getTaskStats())
            {
                Boardcore::Logger::getInstance().log(stats);
            }
            for(const Boardcore::TaskStatsResult& stats : abk.getTaskStats())
            {
                Boardcore::Logger::getInstance().log(stats);
            }
            for(const Boardcore::TaskStatsResult& stats : wing.getTaskStats())
            {
                Boardcore::Logger::getInstance().log(stats);
            }
            for(const Boardcore::TaskStatsResult& stats : zvk.getTaskStats())
            {
                Boardcore::Logger::getInstance().log(stats);
            }
            for(const Boardcore::TaskStatsResult& stats : catse.getTaskStats())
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
        
        if (!others.start())
        {
            LOG_ERR(logger, "Failed to start others scheduler");
            return false;
        }

        started = true;
        return true;
    }

    bool isStarted() { return started; }

    Boardcore::TaskScheduler& getNasScheduler() { return nas; }

    Boardcore::TaskScheduler& getSdaScheduler() { return sda; }

    Boardcore::TaskScheduler& getAbkScheduler() { return abk; }

    Boardcore::TaskScheduler& getWingScheduler() { return wing; }

    Boardcore::TaskScheduler& getAdaScheduler() { return ada; }

    Boardcore::TaskScheduler& getZvkScheduler() { return zvk; }

    Boardcore::TaskScheduler& getCatseScheduler() { return catse; }

    Boardcore::TaskScheduler& getSensorsScheduler() { return sensors; }

    Boardcore::TaskScheduler& getPinObserverScheduler() { return sensors; }

    Boardcore::TaskScheduler& getRadioScheduler() { return others; }

    Boardcore::TaskScheduler& getCanBusScheduler() { return others; }

    Boardcore::TaskScheduler& getLowPriorityActuatorsScheduler()
    {
        return others;
    }

private:
    Boardcore::PrintLogger logger =
        Boardcore::Logging::getLogger("boardscheduler");

    std::atomic<bool> started{false};

    Boardcore::TaskScheduler nas;
    Boardcore::TaskScheduler ada;
    Boardcore::TaskScheduler sda;
    Boardcore::TaskScheduler abk;
    Boardcore::TaskScheduler wing;
    Boardcore::TaskScheduler zvk;
    Boardcore::TaskScheduler catse;
    Boardcore::TaskScheduler sensors;
    Boardcore::TaskScheduler others;
};

}  // namespace Main
