# Copyright 2026 Khalil Estell and the libhal contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 4.5)

project(demos LANGUAGES CXX)

find_package(LibhalCMakeUtil REQUIRED)
find_package(libhal REQUIRED)
find_package(libhal-util REQUIRED)
find_package(libhal-arm-mcu REQUIRED)
find_package(libexcept REQUIRED)
find_package(libhal-actuator REQUIRED)

libhal_project_init()

if(NOT LIBHAL_PLATFORM)
    message(FATAL_ERROR
        "LIBHAL_PLATFORM must be set (see conanfile.py's `platform` option)")
endif()

add_library(startup_code STATIC)
target_sources(startup_code PUBLIC
    FILE_SET CXX_MODULES
    TYPE CXX_MODULES
    FILES resource_list.cppm
)
target_sources(startup_code PRIVATE
    main.cpp
    platforms/${LIBHAL_PLATFORM}.cpp
)
target_link_libraries(startup_code PUBLIC
    libhal::libhal
    libhal::util
    libhal::arm-mcu
    libexcept::libexcept
)
target_compile_features(startup_code PUBLIC cxx_std_23)
libhal_apply_compile_options(startup_code)

set(DEMOS
    dynamixel
    rc_servo
    rmd_drc
    rmd_mc_x
)

foreach(demo IN LISTS DEMOS)
    libhal_add_executable(${demo}
        SOURCES applications/${demo}.cpp
        LINK_LIBRARIES startup_code
    )

    # The demos don't print floats, so link picolibc's printf() without them,
    # which saves about 5 KB. It still prints 64-bit integers, and prints
    # "*float*" for a float. To print floats, remove this option.
    target_link_options(${demo} PRIVATE
        LINKER:--defsym=vfprintf=__l_vfprintf
    )

    target_link_libraries(${demo} PUBLIC
        libhal::libhal
        libhal::util
        libhal::actuator
    )

    if(CMAKE_CROSSCOMPILING)
        libhal_create_hex_file_from(${demo})
        libhal_create_binary_file_from(${demo})
        libhal_print_size_of(${demo})
        libhal_create_disassembly_from(${demo})
    endif()
endforeach()
