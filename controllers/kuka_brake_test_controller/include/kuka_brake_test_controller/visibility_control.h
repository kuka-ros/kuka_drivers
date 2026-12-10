// Copyright 2026 KUKA Hungaria Kft.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef KUKA_BRAKE_TEST_CONTROLLER__VISIBILITY_CONTROL_H_
#define KUKA_BRAKE_TEST_CONTROLLER__VISIBILITY_CONTROL_H_

#if defined _WIN32 || defined __CYGWIN__
#ifdef KUKA_BRAKE_TEST_CONTROLLER_BUILDING_LIBRARY
#define KUKA_BRAKE_TEST_CONTROLLER_PUBLIC __declspec(dllexport)
#else
#define KUKA_BRAKE_TEST_CONTROLLER_PUBLIC __declspec(dllimport)
#endif
#define KUKA_BRAKE_TEST_CONTROLLER_LOCAL
#else
#if __GNUC__ >= 4
#define KUKA_BRAKE_TEST_CONTROLLER_PUBLIC __attribute__((visibility("default")))
#define KUKA_BRAKE_TEST_CONTROLLER_LOCAL __attribute__((visibility("hidden")))
#else
#define KUKA_BRAKE_TEST_CONTROLLER_PUBLIC
#define KUKA_BRAKE_TEST_CONTROLLER_LOCAL
#endif
#endif

#endif  // KUKA_BRAKE_TEST_CONTROLLER__VISIBILITY_CONTROL_H_
