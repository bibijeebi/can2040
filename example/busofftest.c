// Bench test for can2040 bus-off handling (prints over USB serial).
//
// Node alone on the bus (nothing acks):  tec climbs to 128 and parks there.
// Short CANH to CANL (or pull the rx wire): tec hits 256, BUS OFF is reported,
//   the tx pin goes quiet, and the node restarts itself 100ms later.
// Second node present and acking: tec counts back down to 0.

#include <pico/stdlib.h>
#include <hardware/irq.h>
#include <stdio.h>

#include "../src/can2040.h"

#define GPIO_RX 4
#define GPIO_TX 5
#define BITRATE 500000

static struct can2040 cbus;
static volatile uint32_t bus_off_seen;

static void
can2040_cb(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg)
{
    if (notify == CAN2040_NOTIFY_BUS_OFF)
        bus_off_seen = 1;
}

static void
PIOx_IRQHandler(void)
{
    can2040_pio_irq_handler(&cbus);
}

int
main(void)
{
    stdio_init_all();
    can2040_setup(&cbus, 0);
    can2040_callback_config(&cbus, can2040_cb);
    irq_set_exclusive_handler(PIO0_IRQ_0, PIOx_IRQHandler);
    irq_set_priority(PIO0_IRQ_0, 1);
    irq_set_enabled(PIO0_IRQ_0, 1);
    can2040_start(&cbus, SYS_CLK_HZ, BITRATE, GPIO_RX, GPIO_TX);

    uint32_t count = 0;
    absolute_time_t next_print = make_timeout_time_ms(500);
    for (;;) {
        if (bus_off_seen) {
            printf("BUS OFF - restarting in 100ms\n");
            sleep_ms(100);
            bus_off_seen = 0;
            can2040_stop(&cbus);
            can2040_start(&cbus, SYS_CLK_HZ, BITRATE, GPIO_RX, GPIO_TX);
        }
        if (can2040_check_transmit(&cbus)) {
            struct can2040_msg msg = { .id = 0x123, .dlc = 4 };
            msg.data32[0] = count++;
            can2040_transmit(&cbus, &msg);
        }
        if (time_reached(next_print)) {
            next_print = make_timeout_time_ms(500);
            struct can2040_stats st;
            can2040_get_statistics(&cbus, &st);
            printf("rx=%lu tx=%lu attempts=%lu parse_err=%lu tec=%lu bus_off=%lu\n"
                   , st.rx_total, st.tx_total, st.tx_attempt, st.parse_error
                   , st.tx_error_count, st.bus_off);
        }
        sleep_ms(2);
    }
}
