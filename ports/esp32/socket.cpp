// Only accepts S3 and P4 but almost definitely works for other models

#include "msm_can/can/socket.hpp"
#include "msm_can/platform.hpp"

#include <atomic>
#include <cstring>
#include <mutex>
#include <type_traits>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_clk_tree.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sdkconfig.h"

namespace msm_can {
namespace {
    constexpr unsigned rx_depth = 32;
    constexpr unsigned tx_depth = 8;

    constexpr int rx_gpio = CONFIG_MSM_CAN0_RX_GPIO;
    constexpr int tx_gpio = CONFIG_MSM_CAN0_TX_GPIO;

    // TWAI queues pointers. Keep one slot per queued frame plus the active frame.
    struct TxSlot {
        twai_frame_t frame{};
        std::uint8_t data[TWAI_FRAME_MAX_LEN]{};
        mutable std::atomic<bool> busy{false};

        TxSlot() {
            frame.buffer = data;
        }
    };
    static_assert(std::is_standard_layout_v<TxSlot>);
    static_assert(std::is_trivially_copyable_v<RxPacket>);

    twai_node_handle_t controller = nullptr;
    QueueHandle_t rx_queue = nullptr;
    TxSlot tx_slots[tx_depth + 1];
    std::mutex lifecycle;

    bool valid_config(const BusConfig& bus) {
        if (bus.format != FrameFormat::Classic || bus.data_bitrate != 0 || !bus.nominal_bitrate)
            return false;

        // The driver can round a requested rate. Reject fractional clock divisors.
        std::uint32_t clock = 0;
        if (esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(TWAI_CLK_SRC_DEFAULT),
                ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX, &clock) != ESP_OK) return false;
        return clock && clock % bus.nominal_bitrate == 0;
    }

    bool valid_packet(const TxPacket& packet) {
        return packet.format == FrameFormat::Classic && packet.length <= TWAI_FRAME_MAX_LEN &&
               packet.id <= (packet.extended ? TWAI_EXT_ID_MASK : TWAI_STD_ID_MASK);
    }

    bool IRAM_ATTR on_tx_done(twai_node_handle_t, const twai_tx_done_event_data_t* event, void*) {
        // frame is the first member of TxSlot.
        auto* slot = reinterpret_cast<const TxSlot*>(event->done_tx_frame);
        if (slot) slot->busy.store(false);
        return false;
    }

    bool IRAM_ATTR on_rx_done(twai_node_handle_t node, const twai_rx_done_event_data_t*, void*) {
        RxPacket packet;
        twai_frame_t frame{};
        frame.buffer = packet.data.data();
        frame.buffer_len = TWAI_FRAME_MAX_LEN;
        if (twai_node_receive_from_isr(node, &frame) != ESP_OK) return false;

        const auto& header = frame.header;
        if (header.rtr || header.fdf || header.dlc > TWAI_FRAME_MAX_DLC) return false;
        packet.length = header.dlc;
        packet.id = header.id;
        packet.extended = header.ide;
        if (xQueueSendFromISR(rx_queue, &packet, nullptr) == pdTRUE) platform::notify();
        return false;
    }

    void release() {
        if (controller) {
            if (twai_node_delete(controller) != ESP_OK) return;
            controller = nullptr;
        }
        vQueueDelete(rx_queue);
        rx_queue = nullptr;
        for (auto& slot : tx_slots) slot.busy = false;
    }
}

bool Socket::open(const BusConfig& bus, std::uint8_t interface_id) {
    std::lock_guard guard(lifecycle);
    if (interface_id != 0 || controller || !valid_config(bus)) return false;
    if (!GPIO_IS_VALID_GPIO(rx_gpio) || !GPIO_IS_VALID_OUTPUT_GPIO(tx_gpio) ||
        rx_gpio == tx_gpio) return false;

    twai_onchip_node_config_t config{};
    config.io_cfg.rx = static_cast<gpio_num_t>(rx_gpio);
    config.io_cfg.tx = static_cast<gpio_num_t>(tx_gpio);
    config.io_cfg.quanta_clk_out = GPIO_NUM_NC;
    config.io_cfg.bus_off_indicator = GPIO_NUM_NC;
    config.bit_timing.bitrate = bus.nominal_bitrate;
    config.fail_retry_cnt = 3;
    config.tx_queue_depth = tx_depth;
    config.flags.no_receive_rtr = true;

    rx_queue = xQueueCreate(rx_depth, sizeof(RxPacket));
    if (!rx_queue) return false;
    twai_event_callbacks_t callbacks{};
    callbacks.on_rx_done = on_rx_done;
    callbacks.on_tx_done = on_tx_done;
    if (twai_new_node_onchip(&config, &controller) != ESP_OK ||
        twai_node_register_event_callbacks(controller, &callbacks, nullptr) != ESP_OK ||
        twai_node_enable(controller) != ESP_OK) {
        release();
        return false;
    }
    interface_id_ = interface_id;
    return true;
}

void Socket::close() {
    std::lock_guard guard(lifecycle);
    if (!interface_id_) return;
    const auto result = twai_node_disable(controller);
    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) return;
    release();
    if (!controller) interface_id_.reset();
}

SendResult Socket::send(const TxPacket& packet) {
    if (!interface_id_) return SendResult::Unavailable;
    if (!valid_packet(packet)) return SendResult::InvalidPacket;

    for (auto& slot : tx_slots) {
        if (slot.busy.exchange(true)) continue;
        auto& frame = slot.frame;
        frame.header.id = packet.id;
        frame.header.ide = packet.extended;
        frame.header.dlc = packet.length;
        frame.buffer_len = packet.length;
        std::memcpy(slot.data, packet.data.data(), packet.length);

        const auto result = twai_node_transmit(controller, &frame, 0);
        if (result == ESP_OK) return SendResult::Queued;
        slot.busy = false;
        if (result == ESP_ERR_TIMEOUT) return SendResult::QueueFull;
        if (result == ESP_ERR_INVALID_ARG) return SendResult::InvalidPacket;
        return SendResult::Unavailable;
    }
    return SendResult::QueueFull;
}

bool Socket::receive(RxPacket& packet) {
    return interface_id_ && xQueueReceive(rx_queue, &packet, 0) == pdTRUE;
}

} // namespace msm_can
