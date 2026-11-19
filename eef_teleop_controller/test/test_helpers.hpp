#pragma once

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <rtest/publisher_mock.hpp>
#include <rtest/service_mock.hpp>
#include <rtest/subscription_mock.hpp>

// Access private/protected members for testing
#define private public
#define protected public
#include <eef_teleop_controller/eef_teleop_controller.hpp>
#undef protected
#undef private

#include <controller_interface/controller_interface_params.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <rtest/static_registry.hpp>

#include "package_file.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
