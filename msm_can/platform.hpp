//the smallest possible generic concurrency api
//pls keep this small as every function needs to be defined 3x over

#pragma once

#include <cstdint>

namespace msm_can::platform {

    bool start_can_thread(void (*entry)());
    void end_can_thread();
    
    bool wait_for_work();
    void notify();

    std::uint64_t now_ms();

    void lock_receive();
    void unlock_receive();

} // namespace msm_can::platform
