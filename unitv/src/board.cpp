#include "board.hpp"

#include <cstdlib>

extern "C" {
#include <dmac.h>
#include <sleep.h>
#include <sysctl.h>
#include <uart.h>
}

namespace board
{

void init()
{
    // CPU 400MHz (PLL0/2), KPU 400MHz (PLL1)
    sysctl_pll_set_freq(SYSCTL_PLL0, 800000000UL);
    sysctl_pll_set_freq(SYSCTL_PLL1, 400000000UL);
    sysctl_clock_enable(SYSCTL_CLOCK_AI);

    // PLLを変えると UART のボーレートがずれるので、printf 用 (pin4/5 = USB) を設定し直す
    uart_debug_init(UART_DEVICE_3);

    // カメラ(DVP)のピンがある IO バンク 6, 7 は 1.8V（MaixPy と同じ設定）
    sysctl_set_power_mode(SYSCTL_POWER_BANK6, SYSCTL_POWER_V18);
    sysctl_set_power_mode(SYSCTL_POWER_BANK7, SYSCTL_POWER_V18);

    dmac_init();
}

uint64_t micros()
{
    return sysctl_get_time_us();
}

uint32_t millis()
{
    return static_cast<uint32_t>(sysctl_get_time_us() / 1000ULL);
}

void delayMs(uint32_t ms)
{
    msleep(ms);
}

void *allocAligned(size_t size, size_t alignment)
{
    uint8_t *raw = static_cast<uint8_t *>(std::malloc(size + alignment));
    if (raw == nullptr)
    {
        return nullptr;
    }
    const uintptr_t aligned = (reinterpret_cast<uintptr_t>(raw) + alignment - 1) & ~(uintptr_t)(alignment - 1);
    return reinterpret_cast<void *>(aligned);
}

} // namespace board
