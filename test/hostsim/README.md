Host-side test for the can2040 bus-off change.

Runs the real src/can2040.c against a cycle-level model of the PIO block (pio_model.hpp),
with two or three nodes on a wired-AND bus and fault injection (sim.cpp).

Build and run from this directory (needs g++ and a pico-sdk checkout for the register headers):

    SDK=/path/to/pico-sdk
    g++ -O2 -std=gnu++17 -fpermissive -w -I hdr -I $SDK/src/rp2350/hardware_regs/include -I ../../src \
        -DCAN2040_C='"../../src/can2040.c"' -DPATCHED -DPICO_RP2350 sim.cpp -o sim && ./sim

To compare against unmodified can2040, point -I and CAN2040_C at a checkout of upstream master and drop -DPATCHED.
Drop -DPICO_RP2350 and use src/rp2040 for the rp2040 code path (two nodes only).
Optional args: irq latency and handler busy time, in 1/32 bit ticks (default 8 24).

The PIO model was written for this test. It is not Raspberry Pi's and has not been compared
against hardware. A pass here means the logic holds. Run example/busofftest.c on a bench for the rest.
