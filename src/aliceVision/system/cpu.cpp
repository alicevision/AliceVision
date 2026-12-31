// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "cpu.hpp"
#include "system.hpp"

/* get_total_cpus() system specific code: uses OS routines to determine total number of CPUs */
#ifdef __APPLE__
    #include <unistd.h>
    #include <mach/clock_types.h>
    #include <mach/clock.h>
    #include <mach/mach.h>
namespace aliceVision {
namespace system {

int get_total_cpus(void)
{
    kern_return_t kr;
    host_basic_info_data_t basic_info;
    host_info_t info = (host_info_t)&basic_info;
    host_flavor_t flavor = HOST_BASIC_INFO;
    mach_msg_type_number_t count = HOST_BASIC_INFO_COUNT;
    kr = host_info(mach_host_self(), flavor, info, &count);
    if (kr != KERN_SUCCESS)
        return 1;
    return basic_info.avail_cpus;
}
}  // namespace system
}  // namespace aliceVision
    #define GET_TOTAL_CPUS_DEFINED
#endif

#ifdef __WINDOWS__
    #include <windows.h>
namespace aliceVision {
namespace system {

int get_total_cpus(void)
{
    SYSTEM_INFO system_info;
    GetSystemInfo(&system_info);
    return system_info.dwNumberOfProcessors;
}
}  // namespace system
}  // namespace aliceVision
    #define GET_TOTAL_CPUS_DEFINED
#endif

#if defined linux || defined __linux__ || defined __sun
    #include <unistd.h>
namespace aliceVision {
namespace system {

int get_total_cpus(void) { return sysconf(_SC_NPROCESSORS_ONLN); }
}  // namespace system
}  // namespace aliceVision
    #define GET_TOTAL_CPUS_DEFINED
#endif

#if defined __FreeBSD__ || defined __OpenBSD__ || defined __NetBSD__ || defined __bsdi__ || defined __QNX__
    #include <sys/types.h>
    #include <sys/sysctl.h>
namespace aliceVision {
namespace system {

int get_total_cpus(void)
{
    int mib[2] = {CTL_HW, HW_NCPU};
    int ncpus;
    size_t len = sizeof(ncpus);
    if (sysctl(mib, 2, &ncpus, &len, (void*)0, 0) != 0)
        return 1;
    return ncpus;
}
}  // namespace system
}  // namespace aliceVision
    #define GET_TOTAL_CPUS_DEFINED
#endif

#ifndef GET_TOTAL_CPUS_DEFINED
namespace aliceVision {
namespace system {

int get_total_cpus(void) { return 1; }
}  // namespace system
}  // namespace aliceVision

#endif /* GET_TOTAL_CPUS_DEFINED */
