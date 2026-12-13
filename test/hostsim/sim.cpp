// Multi-node CAN bus simulation: real can2040.c on a modelled PIO, wired-AND bus, fault injection.
#include "pio_model.hpp"
#include <vector>
#include <string>
#include <random>
extern long now; extern int dbgn;

Pio sim_pio[3];
pio_hw_t sim_pio_hw[3];
sim_resets sim_resets_hw = {0, 0, ~0u}; sim_pads sim_pads_hw; sim_iobank sim_iobank_hw;

Reg::operator uint32_t() const {
    Pio &P=*p;
    switch (id) {
    case R_CTRL: { uint32_t v=0; for (int i=0;i<4;i++) v|=P.sm[i].enabled<<i; return v; }
    case R_FDEBUG: return P.fdebug;
    case R_FLEVEL: { uint32_t v=0; for (int i=0;i<4;i++) {
        uint32_t t=P.sm[i].txf.size(), r=P.sm[i].rxf.size();
        v |= (t>15?15:t)<<(i*8) | (r>15?15:r)<<(i*8+4); } return v; }
    case R_RXF: { SM &s=P.sm[idx]; if (s.rxf.empty()) return 0; uint32_t v=s.rxf.front(); s.rxf.pop_front(); return v; }
    case R_IRQ: return P.irq;
    case R_INSTR_MEM: return P.instr[idx];
    case R_SM_EXECCTRL: return P.sm[idx].execctrl | (P.sm[idx].exec_pending?1u<<31:0);
    case R_SM_SHIFTCTRL: return P.sm[idx].shiftctrl;
    case R_SM_ADDR: return P.sm[idx].pc;
    case R_SM_PINCTRL: return P.sm[idx].pinctrl;
    case R_INTR: return P.intr();
    case R_INTE0: return P.inte0;
    case R_INTF0: return P.intf0;
    case R_INTS0: return P.ints0();
    case R_GPIOBASE: return P.gpiobase;
    default: fprintf(stderr,"read of unmodelled reg %d\n",id); abort();
    }
}
Reg &Reg::operator=(uint32_t v) {
    Pio &P=*p;
    switch (id) {
    case R_CTRL: for (int i=0;i<4;i++) { P.sm[i].enabled=(v>>i)&1; if ((v>>(4+i))&1) P.restart(i); } break;
    case R_FDEBUG: P.fdebug &= ~v; break;
    case R_TXF: { SM &s=P.sm[idx]; if (s.txf.size()<s.tx_depth()) s.txf.push_back(v); } break;
    case R_IRQ: P.irq &= ~v; break;
    case R_IRQ_FORCE: P.irq |= v&0xff; break;
    case R_INSTR_MEM: P.instr[idx]=v&0xffff; break;
    case R_SM_CLKDIV: break;
    case R_SM_EXECCTRL: P.sm[idx].execctrl=v; break;
    case R_SM_SHIFTCTRL: { SM &s=P.sm[idx]; if ((s.shiftctrl^v)>>30) { s.txf.clear(); s.rxf.clear(); } s.shiftctrl=v; } break;
    case R_SM_INSTR: P.host_exec(idx, v&0xffff); break;
    case R_SM_PINCTRL: P.sm[idx].pinctrl=v; break;
    case R_INTE0: P.inte0=v&0xfff; break;
    case R_INTF0: P.intf0=v&0xfff; break;
    case R_GPIOBASE: P.gpiobase=v; break;
    default: fprintf(stderr,"write of unmodelled reg %d\n",id); abort();
    }
    return *this;
}
static void B(Reg &r, Pio *p, int id, int idx) { r.p=p; r.id=id; r.idx=idx; }
static void hw_init() {
    for (int n=0;n<3;n++) {
        sim_pio[n]=Pio();
        pio_hw_t &h=sim_pio_hw[n]; Pio *p=&sim_pio[n];
        B(h.ctrl,p,R_CTRL,0); B(h.fstat,p,R_FSTAT,0); B(h.fdebug,p,R_FDEBUG,0); B(h.flevel,p,R_FLEVEL,0);
        B(h.irq,p,R_IRQ,0); B(h.irq_force,p,R_IRQ_FORCE,0);
        B(h.intr,p,R_INTR,0); B(h.inte0,p,R_INTE0,0); B(h.intf0,p,R_INTF0,0); B(h.ints0,p,R_INTS0,0); B(h.gpiobase,p,R_GPIOBASE,0);
        for (int i=0;i<4;i++) {
            B(h.txf[i],p,R_TXF,i); B(h.rxf[i],p,R_RXF,i);
            B(h.sm[i].clkdiv,p,R_SM_CLKDIV,i); B(h.sm[i].execctrl,p,R_SM_EXECCTRL,i); B(h.sm[i].shiftctrl,p,R_SM_SHIFTCTRL,i);
            B(h.sm[i].addr,p,R_SM_ADDR,i); B(h.sm[i].instr,p,R_SM_INSTR,i); B(h.sm[i].pinctrl,p,R_SM_PINCTRL,i);
        }
        for (int i=0;i<32;i++) B(h.instr_mem[i],p,R_INSTR_MEM,i);
    }
}

// neutralise the ARM inline asm in can2040.c (barrier / dmb)
#define __asm__
#define __volatile__(...)
#include CAN2040_C
#undef __asm__
#undef __volatile__

enum { GPIO_RX=4, GPIO_TX=5, TPB=32 };  // ticks per bit

struct Node {
    struct can2040 cd; int pio; bool started=false;
    long irq_due=-1, busy_until=0;
    bool tx_cut=false, rx_cut=false;     // wiring faults
    bool want_tx=false; uint32_t id=0, seq=0; long app_period=TPB*200, app_next=0;
    std::vector<struct can2040_msg> rx; uint32_t tx_done=0, err_cb=0, busoff_cb=0;
    long busoff_at=-1;
};
static Node nodes[3]; static int nnodes; long now; int dbgn; static int IRQ_LAT=8, IRQ_BUSY=24;
static long jam_until=0; static std::mt19937 rng(1);

static Node *node_of(struct can2040 *cd) { for (auto &n:nodes) if (&n.cd==cd) return &n; abort(); }
static void cb(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg) {
    Node *n=node_of(cd);
    if (notify==CAN2040_NOTIFY_RX) n->rx.push_back(*msg);
    else if (notify==CAN2040_NOTIFY_TX) n->tx_done++;
#ifdef PATCHED
    else if (notify==CAN2040_NOTIFY_BUS_OFF) { n->busoff_cb++; n->busoff_at=now; }
#endif
    else n->err_cb++;
}
static void node_start(int i) {
    Node &n=nodes[i];
    if (!n.started) { can2040_setup(&n.cd, i); can2040_callback_config(&n.cd, cb); }
    can2040_start(&n.cd, 125000000, 500000, GPIO_RX, GPIO_TX);
    n.started=true; n.pio=i;
}
static int tx_level(int i) { Pio &P=sim_pio[i]; return ((P.pin_dir>>GPIO_TX)&1) ? (P.pin_out>>GPIO_TX)&1 : 1; }
// node i is clocking out a frame of its own (not an ack, not waiting for the bus)
static bool tx_active(int i) { SM &s=sim_pio[i].sm[3]; return nodes[i].cd.tx_state==TS_QUEUED && s.enabled && !s.exec_pending && s.pc>=25; }
static int bus_level;
static void tick() {
    int bus=1;
    for (int i=0;i<nnodes;i++) if (nodes[i].started && !nodes[i].tx_cut) bus &= tx_level(i);
    if (now<jam_until) bus=0;
    bus_level=bus;
    for (int i=0;i<nnodes;i++) {
        int lvl = nodes[i].rx_cut ? 1 : bus;
        Pio &P=sim_pio[i];
        P.pin_in = (P.pin_in & ~((1u<<GPIO_RX)|(1u<<GPIO_TX))) | (lvl<<GPIO_RX) | (tx_level(i)<<GPIO_TX);
    }
    for (int i=0;i<nnodes;i++) if (nodes[i].started) sim_pio[i].step();
    for (int i=0;i<nnodes;i++) {
        Node &n=nodes[i]; if (!n.started) continue;
        if (now>=n.busy_until && sim_pio[i].ints0()) {
            if (n.irq_due<0) n.irq_due=now+IRQ_LAT;
            if (now>=n.irq_due) { can2040_pio_irq_handler(&n.cd); n.irq_due=-1; n.busy_until=now+IRQ_BUSY; }
        }
        if (n.want_tx && now>=n.app_next) {
            n.app_next=now+n.app_period;
            if (can2040_check_transmit(&n.cd)) {
                struct can2040_msg m={}; m.id=n.id; m.dlc=8; m.data32[0]=n.seq; m.data32[1]=~n.seq*2654435761u;
                if (can2040_transmit(&n.cd,&m)==0) n.seq++;
            }
        }
    }
    now++;
}
static void run_bits(long bits) { for (long t=0;t<bits*TPB;t++) tick(); }
static struct can2040_stats st(int i) { struct can2040_stats s; can2040_get_statistics(&nodes[i].cd,&s); return s; }
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)
#ifdef PATCHED
#define TEC(i) st(i).tx_error_count
#define BOFF(i) st(i).bus_off
#else
#define TEC(i) 0u
#define BOFF(i) 0u
#endif
static void show(const char *tag) {
    for (int i=0;i<nnodes;i++) { auto s=st(i);
        printf("  %-10s node%d rx=%u tx=%u attempts=%u parse_err=%u tec=%u bus_off=%u cb(err=%u busoff=%u)\n", tag, i,
               s.rx_total, s.tx_total, s.tx_attempt, s.parse_error, TEC(i), BOFF(i), nodes[i].err_cb, nodes[i].busoff_cb); }
}
static void reset(int n) {
    hw_init(); now=0; jam_until=0; nnodes=n; rng.seed(1);
    for (auto &x:nodes) x=Node();
}
// every frame from 'from' seen by 'to' exactly once and in order
static void check_stream(int to, uint32_t id, uint32_t expect_count) {
    uint32_t next=0, bad=0;
    for (auto &m:nodes[to].rx) if (m.id==id) { if (m.data32[0]!=next || m.data32[1]!=~next*2654435761u) bad++; next=m.data32[0]+1; }
    CHECK(!bad, "node%d saw %u out-of-order/corrupt frames with id %x", to, bad, id);
    CHECK(next==expect_count, "node%d saw %u frames with id %x, expected %u", to, next, id, expect_count);
}

static void t_two_node_traffic() {
    printf("T1 two nodes, saturated bus with arbitration\n");
    reset(2); node_start(0); node_start(1);
    nodes[0].want_tx=nodes[1].want_tx=true; nodes[0].id=0x100; nodes[1].id=0x101;
    nodes[0].app_period=TPB*300; nodes[1].app_period=TPB*20;   // node1 saturates, node0 (higher priority) cuts in
    run_bits(200000);
    nodes[0].want_tx=nodes[1].want_tx=false; run_bits(2000);
    show("end");
    CHECK(st(0).tx_total>500 && st(1).tx_total>500, "too little traffic");
    CHECK(st(1).tx_attempt>st(1).tx_total+100, "no arbitration losses happened");
    check_stream(1,0x100,st(0).tx_total); check_stream(0,0x101,st(1).tx_total);
    CHECK(TEC(0)==0 && TEC(1)==0 && !BOFF(0) && !BOFF(1), "error counter moved on a healthy bus");
}
static void t_three_node_traffic() {
    printf("T2 three nodes (rp2350 PIO2), saturated bus\n");
    reset(3); for (int i=0;i<3;i++) { node_start(i); nodes[i].want_tx=true; nodes[i].id=0x200+i; nodes[i].app_period=TPB*(i==2?20:450); }
    run_bits(200000);
    for (int i=0;i<3;i++) nodes[i].want_tx=false;
    run_bits(2000); show("end");
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) if (i!=j) check_stream(j,0x200+i,st(i).tx_total);
    for (int i=0;i<3;i++) CHECK(TEC(i)==0 && !BOFF(i) && st(i).tx_total>300, "node%d unhealthy", i);
}
static void t_lone_node() {
    printf("T3 node alone on the bus (no ack), then a second node joins\n");
    reset(2); node_start(0); nodes[0].want_tx=true; nodes[0].id=0x123; nodes[0].app_period=TPB*300;
    run_bits(20000); show("alone");
    CHECK(st(0).tx_total==0 && st(0).tx_attempt>100, "expected endless retries");
#ifdef PATCHED
    CHECK(TEC(0)==128, "tec should park at 128 on missing acks, got %u", TEC(0));
    CHECK(!BOFF(0), "lone node must not go bus off");
#endif
    uint32_t att=st(0).tx_attempt; run_bits(5000);
    CHECK(st(0).tx_attempt>att, "node stopped retrying while alone");
    node_start(1); run_bits(60000); show("joined");
    CHECK(st(0).tx_total>100, "transmits did not resume once acked");
    check_stream(1,0x123,st(0).tx_total+ (st(0).tx_total<nodes[0].seq && nodes[1].rx.size()>st(0).tx_total ? 1:0));
#ifdef PATCHED
    CHECK(TEC(0)==(st(0).tx_total>=128?0:128-st(0).tx_total), "tec did not count down: %u after %u good frames", TEC(0), st(0).tx_total);
#endif
}
// destroy every frame 'target' transmits (error flag 45 bits in, i.e. in its data field)
static uint32_t jam_frames_of(int target, long bits) {
    long active=0; uint32_t jams=0;
    for (long t=0;t<bits*TPB;t++) {
        tick();
        active = tx_active(target) && !BOFF(target) ? active+1 : 0;
        if (active==45*TPB) { jam_until=now+7*TPB; jams++; }
    }
    return jams;
}
static void t_busoff_lifecycle() {
    printf("T4 bus off, fault removed, node must stay silent, then application restart\n");
    reset(2); node_start(0); node_start(1);
    nodes[0].want_tx=true; nodes[0].id=0x300; nodes[0].app_period=TPB*300;
    nodes[1].id=0x301; nodes[1].app_period=TPB*500;
    run_bits(20000); show("healthy");
    uint32_t rx1=st(1).rx_total, att=st(0).tx_attempt;
    uint32_t jams=jam_frames_of(0, 60000); show("jammed");
    CHECK(st(1).rx_total==rx1, "node1 received a destroyed frame");
#ifdef PATCHED
    CHECK(BOFF(0) && nodes[0].busoff_cb==1, "node0 should be bus off (callback once)");
    CHECK(jams==32 && st(0).tx_attempt-att==32, "bus off expected after 32 failed attempts, took %u (%u jams)", st(0).tx_attempt-att, jams);
    CHECK(!can2040_check_transmit(&nodes[0].cd), "check_transmit must refuse while bus off");
    struct can2040_msg m={}; m.id=1; CHECK(can2040_transmit(&nodes[0].cd,&m)<0, "transmit must refuse while bus off");
    CHECK(nodes[0].cd.tx_pull_pos==nodes[0].cd.tx_push_pos, "queue not flushed");
    // fault gone, node1 starts talking: a bus-off node must stay silent (no frames, no acks) but keep listening
    nodes[1].want_tx=true; long dom=0; uint32_t pe0=st(0).parse_error;
    for (long t=0;t<40000L*TPB;t++) { tick(); if (!tx_level(0)) dom++; }
    show("silent");
    CHECK(dom==0, "bus-off node drove the bus dominant for %ld ticks", dom);
    CHECK(st(0).parse_error>pe0+50, "node0 should be watching node1's frames go unacked");
    CHECK(st(1).tx_total==0 && TEC(1)==128 && !BOFF(1), "node1 has no acker: expected tec parked at 128, got %u", TEC(1));
    // application recovery
    can2040_stop(&nodes[0].cd); node_start(0);
    CHECK(TEC(0)==0 && !BOFF(0), "restart did not clear bus off");
    uint32_t t0=st(0).tx_total; run_bits(80000); show("restarted");
    CHECK(st(0).tx_total>t0+50 && st(1).tx_total>50, "traffic did not resume after restart");
    CHECK(!BOFF(0) && !BOFF(1) && TEC(0)==0, "not healthy after recovery");
    check_stream(0,0x301,st(1).tx_total);
#endif
}
static void t_busoff_bystanders() {
    printf("T4b one of three nodes has every frame destroyed while the other two keep talking\n");
    reset(3); for (int i=0;i<3;i++) { node_start(i); nodes[i].want_tx=true; nodes[i].id=0x310+i; nodes[i].app_period=TPB*(600+50*i); }
    run_bits(20000);
    uint32_t jams=jam_frames_of(1, 120000); show("end"); printf("  frames jammed: %u\n", jams);
#ifdef PATCHED
    CHECK(BOFF(1) && jams==32, "node1 should be bus off after 32 destroyed frames (%u)", jams);
    CHECK(TEC(0)==0 && TEC(2)==0, "bystander error counters should be back at 0, got %u/%u", TEC(0), TEC(2));
#endif
    CHECK(!BOFF(0) && !BOFF(2), "bystander went bus off");
    check_stream(2,0x310,st(0).tx_total); check_stream(0,0x312,st(2).tx_total);
    CHECK(st(0).tx_total>200 && st(2).tx_total>170, "bystander traffic stalled");
}
static void t_stuck_dominant() {
    printf("T9 bus shorted dominant for 20000 bit times, then released\n");
    reset(2); node_start(0); node_start(1);
    nodes[0].want_tx=nodes[1].want_tx=true; nodes[0].id=0x700; nodes[1].id=0x701; nodes[0].app_period=nodes[1].app_period=TPB*400;
    run_bits(10000); jam_until=now+20000L*TPB; run_bits(21000); show("shorted");
    CHECK(!BOFF(0) && !BOFF(1), "a shorted bus is not this node's fault: no bus off expected");
    uint32_t t0=st(0).tx_total, t1=st(1).tx_total; run_bits(40000); show("released");
    CHECK(st(0).tx_total>t0+50 && st(1).tx_total>t1+50, "traffic did not resume");
    CHECK(TEC(0)<=16 && TEC(1)<=16, "tec should be near zero, got %u/%u", TEC(0), TEC(1));
}
static void t_rx_wire_cut() {
    printf("T5 rx wire cut (node is deaf, transmits on top of traffic)\n");
    reset(2); node_start(0); node_start(1);
    nodes[0].want_tx=true; nodes[0].id=0x400; nodes[0].app_period=TPB*300;
    nodes[1].want_tx=true; nodes[1].id=0x401; nodes[1].app_period=TPB*300;
    run_bits(10000); nodes[0].rx_cut=true; run_bits(40000); show("cut");
    // a deaf can2040 node never sees the bus go idle again, so it falls silent by itself
    uint32_t att=st(0).tx_attempt; run_bits(40000); show("later");
    CHECK(st(0).tx_attempt==att, "deaf node kept transmitting");
#ifdef PATCHED
    CHECK(!BOFF(1) && TEC(1)==128, "healthy node should park at 128 (nobody acks), got tec=%u bus_off=%u", TEC(1), BOFF(1));
#endif
}
static void t_jammed_frames(int target, double p, const char *name) {
    printf("%s\n", name);
    reset(2); node_start(0); node_start(1);
    nodes[0].want_tx=true; nodes[0].id=0x500; nodes[0].app_period=TPB*400;
    nodes[1].want_tx=true; nodes[1].id=0x501; nodes[1].app_period=TPB*400;
    long active=0; std::uniform_real_distribution<double> U(0,1); uint32_t jams=0;
    for (long t=0;t<300000L*TPB;t++) {
        tick();
        active = tx_active(target) && !BOFF(target) ? active+1 : 0;
        // 45 bits in: past arbitration, in the data field of the target's own frame
        if (active==45*TPB && U(rng)<p) { jam_until=now+7*TPB; jams++; }
    }
    show("end"); printf("  frames jammed: %u\n", jams);
#ifdef PATCHED
    int other=1-target;
    if (p>=0.5) {
        CHECK(BOFF(target), "persistently corrupted transmitter should be bus off");
        CHECK(jams>=32 && jams<=40, "bus off expected after ~32 bad frames, took %u", jams);
        CHECK(!BOFF(other), "bystander went bus off");
    } else {
        CHECK(!BOFF(target) && !BOFF(other), "occasional errors must not cause bus off");
        CHECK(TEC(target)<96, "tec should stay low with rare errors, got %u", TEC(target));
    }
    check_stream(target, 0x500+other, st(other).tx_total);
#endif
}
static void t_noise() {
    printf("T8 random noise bursts anywhere on the bus\n");
    reset(2); node_start(0); node_start(1);
    nodes[0].want_tx=true; nodes[0].id=0x600; nodes[0].app_period=TPB*400;
    nodes[1].want_tx=true; nodes[1].id=0x601; nodes[1].app_period=TPB*400;
    std::uniform_real_distribution<double> U(0,1);
    for (long t=0;t<400000L*TPB;t++) { tick(); if (U(rng)<1.0/(3000.0*TPB)) jam_until=now+(1+rng()%3)*TPB; }
    nodes[0].want_tx=nodes[1].want_tx=false; run_bits(3000);
    show("end");
    CHECK(st(0).parse_error>50, "noise did not corrupt anything");
    CHECK(!BOFF(0) && !BOFF(1), "1 corrupted frame in ~25 should not cause bus off");
    check_stream(1,0x600,st(0).tx_total); check_stream(0,0x601,st(1).tx_total);
}

int main(int argc, char **argv) {
    if (argc>2) { IRQ_LAT=atoi(argv[1]); IRQ_BUSY=atoi(argv[2]); }
    printf("irq latency %d ticks (%.2f bit), handler busy %d ticks\n", IRQ_LAT, IRQ_LAT/32.0, IRQ_BUSY);
    t_two_node_traffic();
#ifdef PICO_RP2350
    t_three_node_traffic();
    t_busoff_bystanders();
#endif
    t_lone_node();
    t_busoff_lifecycle();
    t_rx_wire_cut();
    t_jammed_frames(0, 1.0, "T6 every frame from node0 destroyed mid-frame (error flag from another node)");
    t_jammed_frames(0, 0.05, "T7 1 in 20 frames from node0 destroyed");
    t_noise();
    t_stuck_dominant();
    printf(fails ? "\n%d CHECKS FAILED\n" : "\nall checks passed\n", fails);
    return fails!=0;
}
