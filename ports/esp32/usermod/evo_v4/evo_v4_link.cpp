#include "py/mpconfig.h"
#if MICROPY_HW_EVO_RP2354

#include <string.h>

#include "driver/gpio.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "hal/gpio_ll.h"
#include "hal/spi_ll.h"

#include "evo_v4_link.h"

// machine.SPI(2) uses the same peripheral and is not available while motors are used.
#define EVO_SPI_HOST SPI3_HOST
// The RP2354B reads requests wrongly, a bit off, at 26.7 MHz: it then answers
// "bad frame" to everything. 10 MHz was tried on a board.
#define EVO_SPI_HZ 10000000

static uint32_t evo_us()
{
    return (uint32_t)esp_timer_get_time();
}

bool EvoX1EV2::waitReady(bool state, uint32_t timeout)
{
    const uint32_t start = evo_us();
    while (bool(gpio_get_level((gpio_num_t)Ready)) != state)
    {
        const uint32_t waited = evo_us() - start;
        if (waited >= timeout * 1000)
            return false;
        // Replies normally take well under 2 ms. Sleep only for slow commands.
        if (waited < 2000)
            esp_rom_delay_us(2);
        else
            vTaskDelay(1);
    }
    return true;
}

bool EvoX1EV2::begin()
{
    if (_begun)
        return connected();
    if (!_mutex)
        _mutex = xSemaphoreCreateMutex();
    if (!_mutex)
        return false;

    gpio_reset_pin((gpio_num_t)Cs);
    gpio_set_level((gpio_num_t)Cs, 1);
    gpio_set_direction((gpio_num_t)Cs, GPIO_MODE_OUTPUT);
    gpio_reset_pin((gpio_num_t)Ready);
    gpio_set_direction((gpio_num_t)Ready, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)Ready, GPIO_PULLDOWN_ONLY);

    if (!_device)
    {
        spi_bus_config_t bus = {};
        bus.mosi_io_num = Mosi;
        bus.miso_io_num = Miso;
        bus.sclk_io_num = Sck;
        bus.quadwp_io_num = -1;
        bus.quadhd_io_num = -1;
        if (spi_bus_initialize(EVO_SPI_HOST, &bus, SPI_DMA_DISABLED) != ESP_OK)
            return false;
        spi_device_interface_config_t device = {};
        device.clock_speed_hz = EVO_SPI_HZ;
        device.mode = 0;
        device.spics_io_num = -1; // chip select is pulsed for every byte below
        device.queue_size = 1;
        if (spi_bus_add_device(EVO_SPI_HOST, &device, &_device) != ESP_OK)
        {
            spi_bus_free(EVO_SPI_HOST);
            _device = nullptr;
            return false;
        }
        // Keep the bus, and let the driver set up clock and mode once. CS is
        // high, so the motor controller ignores this byte.
        spi_device_acquire_bus(_device, portMAX_DELAY);
        spi_transaction_t first = {};
        first.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
        first.length = 8;
        if (spi_device_polling_transmit(_device, &first) != ESP_OK)
            return false;
    }

    gpio_reset_pin((gpio_num_t)Reset);
    gpio_set_level((gpio_num_t)Reset, 0);
    gpio_set_direction((gpio_num_t)Reset, GPIO_MODE_OUTPUT_OD);
    vTaskDelay(pdMS_TO_TICKS(10) + 1);
    gpio_set_level((gpio_num_t)Reset, 1);
    vTaskDelay(pdMS_TO_TICKS(100) + 1);

    _begun = true;
    if (!connected() || !stopAll())
    {
        _begun = false;
        return false;
    }
    return true;
}

// The RP SPI slave needs chip select high between bytes. Direct registers keep
// that gap near 0.1 us; a frame then takes under 1 ms.
void EvoX1EV2::transferFrame(const uint8_t *tx, uint8_t *rx)
{
    spi_dev_t *hw = SPI_LL_GET_HW(EVO_SPI_HOST);
    for (size_t i = 0; i < EVO_FRAME_SIZE; ++i)
    {
        gpio_ll_set_level(&GPIO, (gpio_num_t)Cs, 0);
        spi_ll_set_mosi_bitlen(hw, 8);
        spi_ll_set_miso_bitlen(hw, 8);
        spi_ll_write_buffer(hw, &tx[i], 8);
        spi_ll_clear_int_stat(hw);
        spi_ll_apply_config(hw);
        spi_ll_user_start(hw);
        while (!spi_ll_usr_is_done(hw))
        {
        }
        spi_ll_read_buffer(hw, &rx[i], 8);
        gpio_ll_set_level(&GPIO, (gpio_num_t)Cs, 1);
        const uint32_t start = esp_cpu_get_cycle_count();
        while (esp_cpu_get_cycle_count() - start < 24)
        {
        }
    }
}

bool EvoX1EV2::exchange(uint8_t command, uint32_t arg, const uint8_t *data, uint16_t size, uint8_t *reply)
{
    if (!_begun || size > EVO_PAYLOAD_SIZE || (size && !data))
        return false;
    if (xSemaphoreTake(_mutex, pdMS_TO_TICKS(2000)) != pdTRUE)
        return false;
    uint8_t tx[EVO_FRAME_SIZE] = {0}, rx[EVO_FRAME_SIZE] = {0};
    evo_put32(tx, EVO_FRAME_MAGIC);
    tx[4] = EVO_PROTOCOL_VERSION;
    tx[5] = command;
    const uint16_t sequence = ++_sequence;
    evo_put16(tx + 6, sequence);
    evo_put32(tx + 8, arg);
    evo_put16(tx + 12, size);
    if (size)
        memcpy(tx + 16, data, size);
    evo_put32(tx + 284, evo_crc(tx, 284));
    bool ok = waitReady(false, 1000);
    if (ok)
    {
        transferFrame(tx, rx);
        ok = waitReady(true, 1500);
    }
    if (ok)
    {
        memset(tx, 0, sizeof(tx));
        transferFrame(tx, rx);
        ok = waitReady(false, 1000) && evo_frame_valid(rx) && rx[5] == command && evo_get16(rx + 6) == sequence &&
             evo_get16(rx + 14) == EVO_OK;
        if (ok && reply)
            memcpy(reply, rx + 16, EVO_PAYLOAD_SIZE);
    }
    xSemaphoreGive(_mutex);
    return ok;
}

bool EvoX1EV2::connected()
{
    uint8_t reply[EVO_PAYLOAD_SIZE];
    if (!exchange(EVO_INFO, 0, nullptr, 0, reply))
        return false;
    _batchSupported = (reply[8] & EVO_CAP_MOTOR_BATCH) != 0;
    _slowDecaySupported = (reply[8] & EVO_CAP_SLOW_DECAY) != 0;
    _version = evo_get32(reply);
    _slot = reply[6];
    _confirmed = reply[7] != 0;
    return reply[4] == 6 && reply[5] == 4;
}

bool EvoX1EV2::motorPower(uint8_t port, int duty)
{
    if (port < 1 || port > 6 || duty < -4095 || duty > 4095)
        return false;
    uint8_t payload[4];
    evo_put32(payload, (uint32_t)(int32_t)duty);
    return exchange(EVO_MOTOR, port, payload, 4);
}

bool EvoX1EV2::motorBatch(uint8_t mask, const int32_t (&duties)[6], int32_t (&counts)[6])
{
    if (!_batchSupported || !mask || (mask & ~EVO_MOTOR_MASK))
        return false;
    uint8_t payload[4 * EVO_MOTOR_PORTS], reply[EVO_PAYLOAD_SIZE];
    unsigned size = 0;
    for (unsigned i = 0; i < EVO_MOTOR_PORTS; ++i)
    {
        if (!(mask & (1u << i)))
            continue;
        const int32_t duty = duties[i];
        if (duty != EVO_DUTY_BRAKE && (duty < -4095 || duty > 4095))
            return false;
        evo_put32(payload + size, (uint32_t)duty);
        size += 4;
    }
    if (!exchange(EVO_MOTOR_BATCH, mask, payload, size, reply))
        return false;
    for (unsigned i = 0; i < EVO_MOTOR_PORTS; ++i)
        counts[i] = (int32_t)evo_get32(reply + 4 * i);
    return true;
}

bool EvoX1EV2::motorSlowDecay(bool on)
{
    return _slowDecaySupported && exchange(EVO_SLOW_DECAY, on, nullptr, 0);
}

bool EvoX1EV2::motorCounts(int32_t (&counts)[6])
{
    uint8_t reply[EVO_PAYLOAD_SIZE];
    if (!exchange(EVO_COUNTS, 0, nullptr, 0, reply))
        return false;
    for (unsigned i = 0; i < 6; i++)
        counts[i] = (int32_t)evo_get32(reply + 4 * i);
    return true;
}

bool EvoX1EV2::stopAll()
{
    _stops = _stops + 1;
    return exchange(EVO_STOP, 0, nullptr, 0);
}

bool EvoX1EV2::confirmFirmware()
{
    return exchange(EVO_CONFIRM, 0, nullptr, 0);
}

bool EvoX1EV2::updateBegin(uint32_t size, uint32_t crc)
{
    uint8_t payload[8];
    evo_put32(payload, size);
    evo_put32(payload + 4, crc);
    return exchange(EVO_UPDATE_BEGIN, 0, payload, 8);
}

bool EvoX1EV2::updatePage(uint32_t offset, const uint8_t *data)
{
    return exchange(EVO_UPDATE_DATA, offset, data, EVO_PAYLOAD_SIZE);
}

bool EvoX1EV2::updateCommit()
{
    return exchange(EVO_UPDATE_COMMIT, 0, nullptr, 0);
}

bool EvoX1EV2::updateAbort()
{
    return exchange(EVO_UPDATE_ABORT, 0, nullptr, 0);
}

#endif // MICROPY_HW_EVO_RP2354
