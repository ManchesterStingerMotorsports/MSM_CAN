#include "msm_can/platform.hpp"

#include <atomic>
#include <mutex>

#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace msm_can::platform {
namespace {
    StaticSemaphore_t wake_storage, stopped_storage;
    const auto wake = xSemaphoreCreateBinaryStatic(&wake_storage);
    const auto stopped = xSemaphoreCreateBinaryStatic(&stopped_storage);
    std::mutex receive_mutex;
    std::mutex lifecycle_mutex;

    void (*worker_entry)() = nullptr;
    std::atomic<bool> stopping{false};

    void run_worker(void*) {
        worker_entry();
        xSemaphoreGive(stopped);
        vTaskDelete(nullptr);
    }
}

//safe wrapper to call xTaskCreate
bool start_can_thread(void (*entry)()) { 
    std::unique_lock lock(lifecycle_mutex, std::try_to_lock);
    if (!lock || !entry || worker_entry) return false;

    stopping = false;
    worker_entry = entry;
    if (xTaskCreate(run_worker, "msm_can", 4096, nullptr,
                    tskIDLE_PRIORITY + 1, nullptr) == pdPASS) return true;
    worker_entry = nullptr;
    return false;
}

void end_can_thread() {
    std::lock_guard lock(lifecycle_mutex);
    if (!worker_entry) return;

    stopping = true;
    xSemaphoreGive(wake);
    xSemaphoreTake(stopped, portMAX_DELAY);
    worker_entry = nullptr;
}

bool wait_for_work() {
    // Shutdown takes priority even if a notification was already pending.
    if (stopping) return false;
    xSemaphoreTake(wake, portMAX_DELAY);
    return !stopping;
}

void IRAM_ATTR notify() {
    if (xPortInIsrContext()) {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(wake, &woken);
        if (woken) portYIELD_FROM_ISR();
    } else {
        xSemaphoreGive(wake);
    }
}

std::uint64_t now_ms() {
    return static_cast<std::uint64_t>(esp_timer_get_time()) / 1000;
}

void lock_receive() {
    receive_mutex.lock();
}

void unlock_receive() {
    receive_mutex.unlock();
}

} // namespace msm_can::platform
