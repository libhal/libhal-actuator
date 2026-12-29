// Copyright 2024 - 2025 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>

#include <libhal-actuator/smart_servo/rmd/mc_x_v2.hpp>

#include <boost/ut.hpp>

namespace hal::actuator {
boost::ut::suite<"test_rmd_mc_x"> test_rmd_mc_x_v2 = [] {
  using namespace boost::ut;
  using namespace std::literals;
  using namespace hal::literals;

  "hal::actuator::rmd_mc_x::rmd_mc_x()"_test = []() {};

  "hal::actuator::rmd_mc_x_v2::feedback_t::current()"_test = []() {
    // Setup
    // 100 is 1 A in the examples of the RMD-X protocol V3.6
    rmd_mc_x_v2::feedback_t positive{};
    positive.raw_current = 100;
    rmd_mc_x_v2::feedback_t negative{};
    negative.raw_current = -100;

    // Exercise
    auto const positive_current = positive.current();
    auto const negative_current = negative.current();

    // Verify
    expect(that % std::abs(positive_current - 1.0_A) < 0.0001f);
    expect(that % std::abs(negative_current + 1.0_A) < 0.0001f);
  };
};
}  // namespace hal::actuator
