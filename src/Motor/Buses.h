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

#include <drivers/i2c/I2C.h>
#include <drivers/spi/SPIBus.h>
#include <drivers/usart/USART.h>
#include <interfaces-impl/hwmapping.h>
#include <utils/DependencyManager/DependencyManager.h>

namespace Motor
{

class Buses : public Boardcore::Injectable
{
public:
    Buses() {}

    Boardcore::SPIBus& getADC1() { return spi3; }
    Boardcore::SPIBus& getADC2() { return spi4; }
    Boardcore::I2C& getLevelSensor() { return i2c1; }

    Boardcore::USART& getHILUart() { return usart4; }

private:
    Boardcore::SPIBus spi3{SPI3};
    Boardcore::SPIBus spi4{SPI4};
    Boardcore::I2C i2c1{I2C1, miosix::interfaces::i2c1::scl::getPin(),
                        miosix::interfaces::i2c1::sda::getPin()};

    Boardcore::USART usart4{UART4, 230400, 1024};
};
}  // namespace Motor
