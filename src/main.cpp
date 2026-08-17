#include "MC_PULL_calibration.h"
#include "ws2812.h"
#include "Flash_saves.h"
#include "Motion_control.h"
#include "ADC_DMA.h"
#include "Debug_log.h"
#include "infinity_feeder.h"

// System status LED (PD1) and four per-channel LEDs
WS2812_class SYS_RGB;
WS2812_class RGBOUT[4];

static void RGB_init()
{
    SYS_RGB.init(1, GPIOD, GPIO_Pin_1);
    RGBOUT[0].init(2, GPIOA, GPIO_Pin_11);
    RGBOUT[1].init(2, GPIOA, GPIO_Pin_8);
    RGBOUT[2].init(2, GPIOB, GPIO_Pin_1);
    RGBOUT[3].init(2, GPIOB, GPIO_Pin_0);
}

void RGB_update()
{
    if (!(SYS_RGB.is_dirty() ||
          RGBOUT[0].is_dirty() || RGBOUT[1].is_dirty() ||
          RGBOUT[2].is_dirty() || RGBOUT[3].is_dirty()))
        return;

    static uint32_t last = 0u;

    uint32_t min_gap = time_hw_tpms;
    if (!min_gap) min_gap = 1u;

    const uint32_t now = time_ticks32();
    if (last != 0u && (uint32_t)(now - last) < min_gap)
        return;

    last = now;

    SYS_RGB.updata();
    RGBOUT[0].updata();
    RGBOUT[1].updata();
    RGBOUT[2].updata();
    RGBOUT[3].updata();
}

int main(void)
{
    SystemInit();
    SystemCoreClockUpdate();
    time_hw_init();

    __enable_irq();

    WWDG_DeInit();
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_WWDG, DISABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    GPIO_PinRemapConfig(GPIO_Remap_PD01, ENABLE);

    RGB_init();
    delay(10);

    // Brief red flash on boot
    SYS_RGB.set_RGB(0x10, 0x00, 0x00, 0);
    for (int i = 0; i < 4; i++) RGBOUT[i].set_RGB(0, 0, 0, 0);
    RGB_update();
    delay(50);

    DEBUG_init();
    Flash_saves_init();

    ADC_DMA_init();
    ADC_DMA_wait_full();

    // Run the per-channel pull-force calibration (interactive LED feedback)
    MC_PULL_calibration_boot();

    // Initialise motor hardware, AS5600 sensors, and direction calibration
    Motion_control_init();

    // Boot system LED to dim white = ready
    SYS_RGB.set_RGB(0x10, 0x10, 0x10, 0);
    RGB_update();

    infinity_feeder_init();

    DEBUG("INFINITY FEEDER START\n");

    while (1)
    {
        // Read sensors (ADC microswitch + AS5600 Hall velocity)
        MC_HW_tick();

        // Run the 4-spool state machine + PID
        infinity_feeder_run();

        // Push any pending LED updates to the WS2812 chain
        RGB_update();
    }
}
