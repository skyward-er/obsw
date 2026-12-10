# Copyright (c) 2021 Skyward Experimental Rocketry
# Author: Damiano Amatruda
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

cmake_minimum_required(VERSION 3.16)
enable_testing()

# -----------------------------------------------------------------------------#
#                                    Project                                   #
# -----------------------------------------------------------------------------#

project(OnBoardSoftware)

include(skyward-boardcore/cmake/sbs.cmake)
include(cmake/dependencies.cmake)

#-----------------------------------------------------------------------------#
#                              Flight entrypoints                             #
#-----------------------------------------------------------------------------#

add_executable(main-entry src/Main/main-entry.cpp ${MAIN_COMPUTER})
target_include_directories(main-entry PRIVATE ${OBSW_INCLUDE_DIRS})
target_compile_definitions(main-entry PRIVATE DEFAULT_STDOUT_LOG_LEVEL=20)
sbs_target(main-entry stm32f767zi_hydra_biscotto)

add_executable(main-entry-roccaraso src/Main/main-entry.cpp ${MAIN_COMPUTER})
target_include_directories(main-entry-roccaraso PRIVATE ${OBSW_INCLUDE_DIRS})
target_compile_definitions(main-entry-roccaraso PRIVATE DEFAULT_STDOUT_LOG_LEVEL=20 ROCCARASO)
sbs_target(main-entry-roccaraso stm32f767zi_hydra_biscotto)

add_executable(main-entry-euroc src/Main/main-entry.cpp ${MAIN_COMPUTER})
target_include_directories(main-entry-euroc PRIVATE ${OBSW_INCLUDE_DIRS})
target_compile_definitions(main-entry-euroc PRIVATE DEFAULT_STDOUT_LOG_LEVEL=20 EUROC)
sbs_target(main-entry-euroc stm32f767zi_hydra_biscotto)

add_executable(main-airbrakes-demo src/Main/main-airbrakes-demo.cpp)
target_include_directories(main-airbrakes-demo PRIVATE ${OBSW_INCLUDE_DIRS})
target_compile_definitions(main-airbrakes-demo PRIVATE DEFAULT_STDOUT_LOG_LEVEL=20)
sbs_target(main-airbrakes-demo stm32f767zi_orion_biscotto)

add_executable(motor-entry src/Motor/motor-entry.cpp ${MOTOR_SOURCES})
target_include_directories(motor-entry PRIVATE ${OBSW_INCLUDE_DIRS})
sbs_target(motor-entry stm32f767zi_hydra_engine)

add_executable(motor-valve-check-entry src/Motor/motor-valve-check-entry.cpp ${MOTOR_SOURCES})
target_include_directories(motor-valve-check-entry PRIVATE ${OBSW_INCLUDE_DIRS})
sbs_target(motor-valve-check-entry stm32f767zi_hydra_engine)

add_executable(pitot-entry src/Pitot/pitot-entry.cpp ${PITOT_COMPUTER})
target_include_directories(pitot-entry PRIVATE ${OBSW_INCLUDE_DIRS})
sbs_target(pitot-entry stm32f767zi_pitot)

#add_executable(rig-v2-entry src/RIGv2/rig-v2-entry.cpp ${RIG_V2_COMPUTER})
#target_include_directories(rig-v2-entry PRIVATE ${OBSW_INCLUDE_DIRS})
#sbs_target(rig-v2-entry stm32f767zi_rig_v2)

#add_executable(rig-v2-adc-test src/RIGv2/rig-v2-adc-test.cpp ${RIG_V2_COMPUTER})
#target_include_directories(rig-v2-adc-test PRIVATE ${OBSW_INCLUDE_DIRS})
#sbs_target(rig-v2-adc-test stm32f767zi_rig_v2)

    ### for commmit hash:  ###
set(BOARDCORE_DIR ${CMAKE_SOURCE_DIR}/skyward-boardcore)
set(MAVLINK_DIR   ${BOARDCORE_DIR}/libs/mavlink-skyward-lib)

set(RIG_V3_VERSION_DIR    ${CMAKE_BINARY_DIR}/generated/rig-v3)
set(RIG_V3_VERSION_HEADER ${RIG_V3_VERSION_DIR}/RIGv3/Configs/versionConfig.h)

add_custom_target(rig-v3-version
    COMMAND ${CMAKE_COMMAND}
        -DOBSW_DIR=${CMAKE_SOURCE_DIR}
        -DBOARDCORE_DIR=${BOARDCORE_DIR}
        -DMAVLINK_DIR=${MAVLINK_DIR}
        -DVERSION_NAMESPACE=RIGv3
        -DTEMPLATE=${CMAKE_SOURCE_DIR}/cmake/versionConfig.h.in
        -DOUT_FILE=${RIG_V3_VERSION_HEADER}
        -P ${CMAKE_SOURCE_DIR}/cmake/gen_version.cmake
    BYPRODUCTS ${RIG_V3_VERSION_HEADER}
    VERBATIM)

set(CONRIG_V2_VERSION_DIR    ${CMAKE_BINARY_DIR}/generated/conrig-v2)
set(CONRIG_V2_VERSION_HEADER ${CONRIG_V2_VERSION_DIR}/ConRIGv2/Configs/versionConfig.h)

add_custom_target(conrig-v2-version
    COMMAND ${CMAKE_COMMAND}
        -DOBSW_DIR=${CMAKE_SOURCE_DIR}
        -DBOARDCORE_DIR=${BOARDCORE_DIR}
        -DMAVLINK_DIR=${MAVLINK_DIR}
        -DVERSION_NAMESPACE=ConRIGv2
        -DTEMPLATE=${CMAKE_SOURCE_DIR}/cmake/versionConfig.h.in
        -DOUT_FILE=${CONRIG_V2_VERSION_HEADER}
        -P ${CMAKE_SOURCE_DIR}/cmake/gen_version.cmake
    BYPRODUCTS ${CONRIG_V2_VERSION_HEADER}
    VERBATIM)

add_executable(rig-v3-entry src/RIGv3/rig-v3-entry.cpp ${RIG_V3_COMPUTER})
target_include_directories(rig-v3-entry PRIVATE ${OBSW_INCLUDE_DIRS} ${RIG_V3_VERSION_DIR})
add_dependencies(rig-v3-entry rig-v3-version)
sbs_target(rig-v3-entry stm32f767zi_rig_v3)

# SFT igniter test sequences
add_executable(rig-v3-sft-entry src/RIGv3/rig-v3-entry.cpp ${RIG_V3_COMPUTER})
target_include_directories(rig-v3-sft-entry PRIVATE ${OBSW_INCLUDE_DIRS} ${RIG_V3_VERSION_DIR})
target_compile_definitions(rig-v3-sft-entry PRIVATE SFT_FIRING_SEQUENCES)
add_dependencies(rig-v3-sft-entry rig-v3-version)
sbs_target(rig-v3-sft-entry stm32f767zi_rig_v3)


add_executable(rig-v3-adc-test src/RIGv3/rig-v3-adc-test.cpp ${RIG_V3_COMPUTER})    #TODO: add version control?
target_include_directories(rig-v3-adc-test PRIVATE ${OBSW_INCLUDE_DIRS})
sbs_target(rig-v3-adc-test stm32f767zi_rig_v3) 

add_executable(con_rig-entry src/ConRIG/con_rig-entry.cpp ${CON_RIG_COMPUTER})
target_include_directories(con_rig-entry PRIVATE ${OBSW_INCLUDE_DIRS})
sbs_target(con_rig-entry stm32f429zi_con_rig)


add_executable(conrig-v2-entry src/ConRIGv2/conrig-v2-entry.cpp ${CONRIG_V2_COMPUTER})
target_include_directories(conrig-v2-entry PRIVATE ${OBSW_INCLUDE_DIRS} ${CONRIG_V2_VERSION_DIR})
add_dependencies(conrig-v2-entry conrig-v2-version)
sbs_target(conrig-v2-entry stm32f767zi_conrig_v2)

add_executable(rovie-groundstation-entry 
    src/Groundstation/Rovie/rovie-groundstation-entry.cpp 
    ${GROUNDSTATION_COMMON} ${GROUNDSTATION_ROVIE}
)
target_include_directories(rovie-groundstation-entry PRIVATE ${OBSW_INCLUDE_DIRS})
sbs_target(rovie-groundstation-entry stm32f767zi_gemini_gs)

add_executable(nokia-groundstation-entry 
    src/Groundstation/Nokia/nokia-groundstation-entry.cpp 
    ${GROUNDSTATION_COMMON} ${GROUNDSTATION_NOKIA}
)
target_include_directories(nokia-groundstation-entry PRIVATE ${OBSW_INCLUDE_DIRS})
sbs_target(nokia-groundstation-entry stm32f429zi_nokia)

add_executable(lyra-gs-entry
    src/Groundstation/LyraGS/lyra-gs-entry.cpp
    ${LYRA_GS} ${GROUNDSTATION_COMMON}
)
target_include_directories(lyra-gs-entry PRIVATE ${OBSW_INCLUDE_DIRS})
sbs_target(lyra-gs-entry stm32f767zi_lyra_gs)