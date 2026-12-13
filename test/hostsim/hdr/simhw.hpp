// Host-side model of the rp2040/rp2350 PIO block, enough to run can2040.c unmodified.
#ifndef SIMHW_HPP
#define SIMHW_HPP
#include <stdint.h>
#include <string.h>
#define _u(x) x ## u
#include "hardware/regs/pio.h"
#include "hardware/regs/resets.h"
#include "hardware/regs/pads_bank0.h"
#include "hardware/regs/io_bank0.h"

struct Pio;
enum RegId { R_CTRL, R_FSTAT, R_FDEBUG, R_FLEVEL, R_TXF, R_RXF, R_IRQ, R_IRQ_FORCE, R_INSTR_MEM,
             R_SM_CLKDIV, R_SM_EXECCTRL, R_SM_SHIFTCTRL, R_SM_ADDR, R_SM_INSTR, R_SM_PINCTRL,
             R_INTR, R_INTE0, R_INTF0, R_INTS0, R_GPIOBASE };
struct Reg {
    Pio *p; int id, idx;
    operator uint32_t() const;
    Reg &operator=(uint32_t v);
    Reg &operator=(const Reg &o) { return *this = (uint32_t)o; }
};
struct pio_sm_hw_t { Reg clkdiv, execctrl, shiftctrl, addr, instr, pinctrl; };
struct pio_hw_t {
    Reg ctrl, fstat, fdebug, flevel, txf[4], rxf[4], irq, irq_force, instr_mem[32];
    pio_sm_hw_t sm[4];
    Reg intr, inte0, intf0, ints0, gpiobase;
};
extern pio_hw_t sim_pio_hw[3];
#define pio0_hw (&sim_pio_hw[0])
#define pio1_hw (&sim_pio_hw[1])
#define pio2_hw (&sim_pio_hw[2])

struct sim_resets { uint32_t reset, wdsel, reset_done; };
struct sim_pads { uint32_t voltage_select, io[48]; };
struct sim_ioctl { uint32_t status, ctrl; };
struct sim_iobank { sim_ioctl io[48]; };
extern sim_resets sim_resets_hw; extern sim_pads sim_pads_hw; extern sim_iobank sim_iobank_hw;
#define resets_hw (&sim_resets_hw)
#define padsbank0_hw (&sim_pads_hw)
#define iobank0_hw (&sim_iobank_hw)
static inline void hw_clear_bits(uint32_t *a, uint32_t m) { *a &= ~m; }
#endif
