// Cycle-level PIO model (one step() == one PIO clock; can2040 runs all four SMs on the same divider)
#include "simhw.hpp"
#include <deque>
#include <stdio.h>
#include <stdlib.h>

struct SM {
    uint32_t pc=0, x=0, y=0, isr=0, osr=0, isr_count=0, osr_count=32;
    uint32_t execctrl=0x1f<<12, shiftctrl=0, pinctrl=0, delay=0;
    bool enabled=false, exec_pending=false, push_pending=false;
    uint32_t exec_insn=0;
    std::deque<uint32_t> txf, rxf;
    uint32_t wrap_top() const { return (execctrl>>12)&0x1f; }
    uint32_t wrap_bottom() const { return (execctrl>>7)&0x1f; }
    uint32_t jmp_pin() const { return (execctrl>>24)&0x1f; }
    bool autopull() const { return shiftctrl & (1<<17); }
    bool autopush() const { return shiftctrl & (1<<16); }
    uint32_t pull_thresh() const { uint32_t t=(shiftctrl>>25)&0x1f; return t?t:32; }
    uint32_t push_thresh() const { uint32_t t=(shiftctrl>>20)&0x1f; return t?t:32; }
    bool fjoin_tx() const { return shiftctrl & (1u<<30); }
    bool fjoin_rx() const { return shiftctrl & (1u<<31); }
    size_t tx_depth() const { return fjoin_tx()?8:fjoin_rx()?0:4; }
    size_t rx_depth() const { return fjoin_rx()?8:fjoin_tx()?0:4; }
};

struct Pio {
    SM sm[4];
    uint32_t instr[32]={}, irq=0, irq_set=0, irq_clr=0, fdebug=0, inte0=0, intf0=0, gpiobase=0;
    uint32_t pin_out=0, pin_dir=0;   // driven by this PIO
    uint32_t pin_in=~0u;             // sampled input levels (set by the bus model each tick)
    uint32_t irq_view=0;             // irq flags as seen by SMs during the current tick

    uint32_t intr() const {
        uint32_t v = (irq&0xf)<<8;
        for (int i=0;i<4;i++) {
            if (!sm[i].rxf.empty()) v |= 1<<i;
            if (sm[i].txf.size() < sm[i].tx_depth()) v |= 1<<(4+i);
        }
        return v;
    }
    uint32_t ints0() const { return (intr() & inte0) | intf0; }

    void refill(SM &s) {
        if (s.autopull() && s.osr_count >= s.pull_thresh() && !s.txf.empty()) {
            s.osr = s.txf.front(); s.txf.pop_front(); s.osr_count = 0;
        }
    }
    void write_pins(uint32_t base, uint32_t count, uint32_t v, uint32_t &target) {
        for (uint32_t i=0;i<count;i++) {
            uint32_t pin=(base+i)&31;
            target = (target & ~(1u<<pin)) | (((v>>i)&1)<<pin);
        }
    }
    // Execute one instruction. Returns true if it stalled. 'jumped' set when pc was written.
    bool exec(SM &s, int idx, uint32_t insn, bool &jumped) {
        uint32_t op=insn>>13, arg=insn&0xff, a5=arg&0x1f, hi=(arg>>5)&7;
        switch (op) {
        case 0: { // JMP
            bool c=false;
            switch (hi) {
            case 0: c=true; break;
            case 1: c=!s.x; break;
            case 2: c=s.x!=0; s.x--; break;
            case 3: c=!s.y; break;
            case 4: c=s.y!=0; s.y--; break;
            case 5: c=s.x!=s.y; break;
            case 6: c=(pin_in>>s.jmp_pin())&1; break;
            case 7: c=s.osr_count < s.pull_thresh(); break;
            }
            if (c) { s.pc=a5; jumped=true; }
            return false; }
        case 1: { // WAIT
            bool pol=arg>>7; uint32_t src=(arg>>5)&3;
            if (src==2) {
                uint32_t bit=1u<<(a5&7);
                bool v=irq_view&bit;
                if (v!=pol) return true;
                if (pol) irq_clr|=bit;
                return false;
            }
            uint32_t pin = src==0 ? a5 : ((s.pinctrl>>15)&0x1f)+a5;
            return (((pin_in>>(pin&31))&1)!=0) != pol; }
        case 2: { // IN
            if (s.push_pending) {
                if (s.rxf.size() >= s.rx_depth()) { fdebug |= 1<<idx; return true; }
                s.rxf.push_back(s.isr); s.isr=0; s.isr_count=0; s.push_pending=false;
                return false;
            }
            uint32_t n=a5?a5:32, v=0, inbase=(s.pinctrl>>15)&0x1f;
            switch (hi) {
            case 0: v=(pin_in>>inbase)|(inbase?pin_in<<(32-inbase):0); break;
            case 1: v=s.x; break; case 2: v=s.y; break; case 3: v=0; break;
            case 6: v=s.isr; break; case 7: v=s.osr; break;
            default: fprintf(stderr,"bad IN src\n"); abort();
            }
            uint32_t mask = n==32?~0u:((1u<<n)-1);
            if (s.shiftctrl & (1<<18)) s.isr = n==32 ? v : (s.isr>>n)|((v&mask)<<(32-n));
            else s.isr = n==32 ? v : (s.isr<<n)|(v&mask);
            s.isr_count += n; if (s.isr_count>32) s.isr_count=32;
            if (s.autopush() && s.isr_count >= s.push_thresh()) {
                if (s.rxf.size() >= s.rx_depth()) { fdebug |= 1<<idx; s.push_pending=true; return true; }
                s.rxf.push_back(s.isr); s.isr=0; s.isr_count=0;
            }
            return false; }
        case 3: { // OUT
            refill(s);
            if (s.autopull() && s.osr_count >= s.pull_thresh()) return true;
            uint32_t n=a5?a5:32, v;
            if (s.shiftctrl & (1<<19)) { v = n==32?s.osr:s.osr&((1u<<n)-1); s.osr = n==32?0:s.osr>>n; }
            else { v = n==32?s.osr:s.osr>>(32-n); s.osr = n==32?0:s.osr<<n; }
            s.osr_count += n; if (s.osr_count>32) s.osr_count=32;
            switch (hi) {
            case 0: write_pins((s.pinctrl)&0x1f,(s.pinctrl>>20)&0x3f,v,pin_out); break;
            case 1: s.x=v; break; case 2: s.y=v; break; case 3: break;
            case 4: write_pins((s.pinctrl)&0x1f,(s.pinctrl>>20)&0x3f,v,pin_dir); break;
            case 5: s.pc=v&0x1f; jumped=true; break;
            case 6: s.isr=v; s.isr_count=n; break;
            default: fprintf(stderr,"OUT exec unsupported\n"); abort();
            }
            refill(s);
            return false; }
        case 4: { // PUSH / PULL
            bool pull=arg>>7, cond=(arg>>6)&1, block=(arg>>5)&1;
            if (pull) {
                if (cond && s.osr_count < s.pull_thresh()) return false;
                if (s.txf.empty()) { if (block) return true; s.osr=s.x; s.osr_count=0; return false; }
                s.osr=s.txf.front(); s.txf.pop_front(); s.osr_count=0; return false;
            }
            if (cond && s.isr_count < s.push_thresh()) return false;
            if (s.rxf.size() >= s.rx_depth()) { fdebug |= 1<<idx; if (block) return true; }
            else s.rxf.push_back(s.isr);
            s.isr=0; s.isr_count=0; return false; }
        case 5: { // MOV
            uint32_t dst=hi, mop=(arg>>3)&3, src=arg&7, v=0, inbase=(s.pinctrl>>15)&0x1f;
            switch (src) {
            case 0: v=(pin_in>>inbase)|(inbase?pin_in<<(32-inbase):0); break;
            case 1: v=s.x; break; case 2: v=s.y; break; case 3: v=0; break;
            case 6: v=s.isr; break; case 7: v=s.osr; break;
            default: fprintf(stderr,"bad MOV src\n"); abort();
            }
            if (mop==1) v=~v;
            else if (mop==2) { uint32_t r=0; for (int i=0;i<32;i++) if (v&(1u<<i)) r|=1u<<(31-i); v=r; }
            switch (dst) {
            case 0: write_pins((s.pinctrl)&0x1f,(s.pinctrl>>20)&0x3f,v,pin_out); break;
            case 1: s.x=v; break; case 2: s.y=v; break;
            case 5: s.pc=v&0x1f; jumped=true; break;
            case 6: s.isr=v; s.isr_count=0; break;
            case 7: s.osr=v; s.osr_count=0; break;
            default: fprintf(stderr,"bad MOV dst\n"); abort();
            }
            return false; }
        case 6: { // IRQ
            bool clr=(arg>>6)&1; uint32_t bit=1u<<(a5&7);
            if (clr) { irq_clr|=bit; return false; }
            irq_set|=bit;
            return false; }
        default: { // SET
            switch (hi) {
            case 0: write_pins((s.pinctrl>>5)&0x1f,(s.pinctrl>>26)&7,a5,pin_out); break;
            case 1: s.x=a5; break; case 2: s.y=a5; break;
            case 4: write_pins((s.pinctrl>>5)&0x1f,(s.pinctrl>>26)&7,a5,pin_dir); break;
            default: fprintf(stderr,"bad SET dst\n"); abort();
            }
            return false; }
        }
    }
    // "irq wait" needs two phases: raise the flag, then stall until it is cleared.
    bool irq_wait_phase[4]={};
    bool run_insn(SM &s, int idx, uint32_t insn, bool &jumped) {
        bool is_irq_wait = (insn>>13)==6 && !((insn>>6)&1) && ((insn>>5)&1);
        if (is_irq_wait) {
            uint32_t bit=1u<<(insn&7);
            if (!irq_wait_phase[idx]) { irq_set|=bit; irq_wait_phase[idx]=true; return true; }
            if (irq_view&bit) return true;
            irq_wait_phase[idx]=false; return false;
        }
        return exec(s, idx, insn, jumped);
    }
    void advance(SM &s, uint32_t insn, bool jumped) {
        if (!jumped) s.pc = s.pc==s.wrap_top() ? s.wrap_bottom() : (s.pc+1)&31;
        s.delay = (insn>>8)&0x1f;
    }
    void step() {
        irq_view = irq; irq_set = irq_clr = 0;
        for (int i=0;i<4;i++) {
            SM &s=sm[i];
            if (!s.enabled) continue;
            refill(s);
            if (s.delay) { s.delay--; continue; }
            bool jumped=false;
            if (s.exec_pending) {
                if (!run_insn(s,i,s.exec_insn,jumped)) { s.exec_pending=false; s.delay=(s.exec_insn>>8)&0x1f; }
                continue;
            }
            uint32_t insn=instr[s.pc];
            if (!run_insn(s,i,insn,jumped)) advance(s,insn,jumped);
        }
        irq = (irq | irq_set) & ~irq_clr;
        irq_set = irq_clr = 0;
    }
    // host writes an instruction to SMx_INSTR: runs now, latched if it stalls
    void host_exec(int i, uint32_t insn) {
        SM &s=sm[i];
        irq_view = irq; irq_set = irq_clr = 0;
        irq_wait_phase[i]=false; s.exec_pending=false;
        refill(s);
        bool jumped=false;
        if (run_insn(s,i,insn,jumped)) { s.exec_pending=true; s.exec_insn=insn; }
        irq = (irq | irq_set) & ~irq_clr; irq_set = irq_clr = 0;
    }
    void restart(int i) {
        SM &s=sm[i];
        s.isr_count=0; s.osr_count=32; s.delay=0; s.exec_pending=false; s.push_pending=false;
        irq_wait_phase[i]=false;
    }
};
