#include "vm.h"
#include "pvg_lite.h"

#include <TargetConditionals.h>
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <os/lock.h>
#include <stdatomic.h>
#include <pthread.h>
#include <pthread/qos.h>
#include <signal.h>
#include <sys/ucontext.h>
#include <stdio.h>
#include <sys/stat.h>
#include <time.h>

#include "usb_host.h"
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "audio_mac.h"
#include "dispatch.h"
#include "dt_fixup.h"
#include "legacy_vmm.h"
#include "net_slirp.h"
#include "platform.h"
#include "sysreg.h"

static HvMachine m;
static HvCpu cpus[HV_MAX_CPUS]; /* the board takes them as an array */
static int ncpus = 1;
static HvVmapple board = {.ram_fd = -1};
static _Atomic int input_stopping = 1;
static void stop_pointer(void);
/* UI display changes may arrive before or during the background machine creation. */
static os_unfair_lock display_lock = OS_UNFAIR_LOCK_INIT;
static CFTypeRef display_layer;
static int display_layer_set;
static _Atomic(HvPvgLite *) display_pvg; /* published only when the board is ready */
static HvDisk disk = {.fd = -1, .wfd = -1}, aux = {.fd = -1, .wfd = -1};
static int machine_created, signals_installed;
static uint64_t boot_args_offset;
static double boot_last_scan;
static int net_on;
static int dt_fixup_on;
static void (*extra_poll)(void);
static void (*exit_cb)(int);
static pthread_t secondary_threads[HV_MAX_CPUS], kicker;
static int secondary_started[HV_MAX_CPUS], kicker_started;
static _Atomic int kicker_stopped;
static pthread_t primary_thread;
static int primary_started, cpu0_ours, sound_on;
/* Instant resume: a pause stops the CPUs and quiets the devices without taking the machine apart. */
static pthread_mutex_t pause_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t pause_cv = PTHREAD_COND_INITIALIZER;
static int pause_state; /* 0 running, 1 pausing, 2 paused, 3 it stopped instead */
static int pause_clean; /* paused with nothing in flight: it can be saved */
static int run_ended;   /* CPU 0's thread is on its way out for good: nothing will finish a pause */
static uint64_t paused_counter; /* the guest's virtual counter when its CPUs stopped */
static int64_t paused_wall_ns;  /* and the wall clock then */
static _Atomic int nudge_after_start; /* resumed: tell the guest someone is here as soon as it runs */

HvMachine *hv_vm_machine(void) { return &m; }
HvVmapple *hv_vm_board(void) { return &board; }
HvCpu *hv_vm_cpu(int index) { return index >= 0 && index < ncpus ? &cpus[index] : NULL; }
int hv_vm_ncpus(void) { return ncpus; }

/* arm64 boot_args: {u16 Revision, u16 Version, u64 virtBase, physBase, memSize,
   topOfKernelData, Video {baseAddr, display, rowBytes, width, height, depth}, ...}.
   Found by scanning page starts for one whose physBase is the RAM base. */
int hv_vm_boot_display(HvBootDisplay *d) {
    /* What the guest's GPU has drawn, once it has drawn anything. */
    HvPvgLite *pvg = atomic_load_explicit(&display_pvg, memory_order_acquire);
    if (!pvg) return -1;
    const uint8_t *frame;
    uint32_t fw, fh;
    if (hv_pvg_lite_frame(pvg, &frame, &fw, &fh) == 0) {
        d->pixels = (uint8_t *)frame;
        d->width = fw, d->height = fh, d->stride = fw * 4;
        return 0;
    }
    uint8_t *ram = board.ram;
    uint64_t size = board.ram_size;
    if (!ram) return -1;
    for (int pass = 0; pass < 2; pass++) {
        if (!boot_args_offset || pass) {
            /* A full scan at most every 2 s; boot_args sits low in RAM
               (iBoot puts it near 0x78ed0000), so the first GB is enough. */
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            double now = ts.tv_sec + ts.tv_nsec * 1e-9;
            if (now - boot_last_scan < 2) return -1;
            boot_last_scan = now;
            if (pass && boot_args_offset) boot_args_offset = 0;
            uint64_t limit = size < (1ull << 30) ? size : 1ull << 30;
            for (uint64_t off = 0; off + 0x1000 <= limit && !boot_args_offset; off += 0x4000) {
                const uint64_t *q = (const uint64_t *)(ram + off);
                const uint16_t *h = (const uint16_t *)(ram + off);
                if (h[0] < 2 || h[0] > 3 || h[1] < 1 || h[1] > 3) continue; /* boot_args: revision, version */
                if (q[1] >> 40 != 0xfffffe || q[2] < VMAPPLE_MEM || q[2] >= VMAPPLE_MEM + size || q[3] == 0 || q[3] > size) continue;
                uint64_t base = q[5], row = q[7], w = q[8], hh = q[9], depth = q[10];
                if (w < 320 || w > 8192 || hh < 200 || hh > 8192 || row < w * 4 || (depth & 0xff) != 32) continue;
                if (base < VMAPPLE_MEM || base - VMAPPLE_MEM + row * hh > size) continue;
                boot_args_offset = off;
            }
        }
        if (!boot_args_offset) return -1;
        const uint64_t *q = (const uint64_t *)(ram + boot_args_offset);
        uint64_t base = q[5], row = q[7], w = q[8], hh = q[9];
        if (q[1] >> 40 == 0xfffffe && w >= 320 && w <= 8192 && hh >= 200 && hh <= 8192 && base >= VMAPPLE_MEM &&
            base - VMAPPLE_MEM + row * hh <= size) {
            d->pixels = ram + (base - VMAPPLE_MEM);
            d->width = (uint32_t)w, d->height = (uint32_t)hh, d->stride = (uint32_t)row;
            return 0;
        }
    }
    return -1;
}
void hv_vm_set_poll(void (*poll)(void)) { extra_poll = poll; }

const char *hv_vm_reason_name(int r) {
    switch (r) {
    case HV_EXIT_HALT: return "halt";
    case HV_EXIT_WFI: return "wfi with nothing to wake it";
    case HV_EXIT_UNSUPPORTED: return "unsupported";
    case HV_EXIT_FAULT_LOOP: return "fault on the exception vector";
    default: return "other";
    }
}

/* Host-side device work on CPU 0's thread each tick. */
static void board_poll(void) {
    if (extra_poll) extra_poll();
    if (dt_fixup_on) {
        /* The identity scan runs on its own thread (dt_fixup.c). Once the guest's
           GPU has drawn, the kernel has the tree in its registry: stop. */
        if (hv_vm_gpu_frames() > 0) {
            hv_dt_fixup_stop();
            dt_fixup_on = 0;
        }
    }
    if (net_on) hv_net_poll();
}

static int fail(char *err, size_t n, const char *msg) {
    if (err && n) snprintf(err, n, "%s", msg);
    return -1;
}

/* A branch landing where no translation is (an illegal instruction, or a fault
   fetching one): say where, and which direct branches in translated code lead
   there, for a crash report cannot. */
/* A12Z fork: emulate Armv8.4/8.5 instructions the A12Z host lacks, in the
   SIGILL handler, using the interrupted thread's NEON state. Guest V
   registers are host V registers (copied instructions run as they are), so
   __ns.__v is the guest state. Returns 1 when emulated (PC advanced).
   Covered: SDOT/UDOT (vector), FMLAL/FMLSL/FMLAL2/FMLSL2 (vector),
   EOR3/BCAX/RAX1/XAR (SHA3), CFINV/RMIF/SETF8/SETF16 (FlagM).
   SHA512 H/H2/SU0/SU1 also emulated (pure integer). */
static _Atomic unsigned long emu_counts[8];
static int emu_log_once(int slot, const char *name, uint32_t insn) {
    unsigned long n = atomic_fetch_add(&emu_counts[slot], 1);
    if (n == 0 || (n & 0xfffff) == 0)
        fprintf(stderr, "hengevm: A12Z emu %s insn %08x (count %lu)\n", name, insn, n + 1);
    return 1;
}
static float f16_to_f32(uint16_t h) {
    uint32_t sign = (uint32_t)(h >> 15) << 31, exp = (h >> 10) & 0x1f, frac = h & 0x3ff, bits;
    if (exp == 0) {
        if (!frac) bits = sign;
        else { int e = -1; while (!(frac & 0x400)) { frac <<= 1; e--; } frac &= 0x3ff;
               bits = sign | (uint32_t)(127 - 15 + e) << 23 | frac << 13; }
    } else if (exp == 31) bits = sign | 0x7f800000u | frac << 13;
    else bits = sign | (exp + 127 - 15) << 23 | frac << 13;
    float f; memcpy(&f, &bits, 4); return f;
}
static int a12z_emulate(ucontext_t *uc, uint32_t insn) {
    unsigned __int128 *v = uc->uc_mcontext->__ns.__v;
    int rd = insn & 31, rn = (insn >> 5) & 31, rm = (insn >> 16) & 31;
    uint64_t lo[32], hi[32];
    for (int i = 0; i < 32; i++) { lo[i] = (uint64_t)v[i]; hi[i] = (uint64_t)(v[i] >> 64); }
    /* SDOT/UDOT vector: 0x4E829400 / 0x6E829400 mask 0xBFE0FC00, Q=bit30 */
    if ((insn & 0x9fe0fc00u) == 0x0e809400u) {
        int q = (insn >> 30) & 1, uns = (insn >> 29) & 1, lanes = q ? 4 : 2;
        uint8_t a[16], b[16]; memcpy(a, &lo[rn], 8); memcpy(a + 8, &hi[rn], 8);
        memcpy(b, &lo[rm], 8); memcpy(b + 8, &hi[rm], 8);
        uint32_t out[4]; memcpy(out, &lo[rd], 8); memcpy(out + 2, &hi[rd], 8);
        for (int l = 0; l < lanes; l++) {
            int64_t sum = out[l];
            for (int k = 0; k < 4; k++)
                sum += uns ? (int64_t)a[l * 4 + k] * b[l * 4 + k]
                           : (int64_t)(int8_t)a[l * 4 + k] * (int8_t)b[l * 4 + k];
            out[l] = (uint32_t)sum;
        }
        if (!q) out[2] = out[3] = 0;
        memcpy(&lo[rd], out, 8); memcpy(&hi[rd], out + 2, 8);
        v[rd] = (unsigned __int128)hi[rd] << 64 | lo[rd];
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(0, uns ? "UDOT" : "SDOT", insn);
    }
    /* FMLAL/FMLSL (2S) 0x0E22EC00, FMLAL2/FMLSL2 (4S) 0x4E22EC00, mask 0xBFE0FC00; bit29 = subtract */
    if ((insn & 0x9f60dc00u) == 0x0e20cc00u && (((insn >> 29) ^ (insn >> 13)) & 1)) {
        int upper = (insn >> 30) & 1, sub = (insn >> 23) & 1;
        uint16_t a[8], b[8]; memcpy(a, &lo[rn], 8); memcpy(a + 4, &hi[rn], 8);
        memcpy(b, &lo[rm], 8); memcpy(b + 4, &hi[rm], 8);
        float out[4]; memcpy(out, &lo[rd], 8); memcpy(out + 2, &hi[rd], 8);
        for (int l = 0; l < 2; l++) {
            int src = upper ? l + 2 : l;
            float prod = f16_to_f32(a[src]) * f16_to_f32(b[src]);
            out[upper ? l + 2 : l] += sub ? -prod : prod;
        }
        memcpy(&lo[rd], out, 8); memcpy(&hi[rd], out + 2, 8);
        v[rd] = (unsigned __int128)hi[rd] << 64 | lo[rd];
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(1, sub ? "FMLSL" : "FMLAL", insn);
    }
    /* SHA512: SU0 (insn & 0xFFFFFC00)==0xCEC08000; H/H2/SU1 share
       (insn & 0xFFE0F000)==0xCE608000, op=bits11:10 (0=H,1=H2,2=SU1,3=RAX1).
       Pure-integer emulation; BoringSSL emits these unconditionally. */
    if ((insn & 0xfffffc00u) == 0xcec08000u) { /* SHA512SU0 Vd.2D, Vn.2D */
        uint64_t in0 = lo[rn], in1 = hi[rn];
        #define ROR64(x, n) (((x) >> (n)) | ((x) << (64 - (n))))
        lo[rd] = lo[rd] + (ROR64(in0, 1) ^ ROR64(in0, 8) ^ (in0 >> 7));
        hi[rd] = hi[rd] + (ROR64(in1, 1) ^ ROR64(in1, 8) ^ (in1 >> 7));
        v[rd] = (unsigned __int128)hi[rd] << 64 | lo[rd];
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(7, "SHA512SU0", insn);
    }
    if ((insn & 0xffe0f000u) == 0xce608000u && ((insn >> 10) & 3) != 3) {
        int op = (insn >> 10) & 3;
        uint64_t d0 = lo[rd], d1 = hi[rd], n0 = lo[rn], n1 = hi[rn], m0 = lo[rm], m1 = hi[rm];
        if (op == 2) { /* SHA512SU1 Vd.2D, Vn.2D, Vm.2D */
            uint64_t s1_0 = ROR64(m0, 19) ^ ROR64(m0, 61) ^ (m0 >> 6);
            uint64_t s1_1 = ROR64(m1, 19) ^ ROR64(m1, 61) ^ (m1 >> 6);
            lo[rd] = d0 + s1_0 + n0;
            hi[rd] = d1 + s1_1 + n1;
        } else if (op == 0) { /* SHA512H: out1 first, feeds out0 */
            uint64_t big_s1 = ROR64(d1, 14) ^ ROR64(d1, 18) ^ ROR64(d1, 41);
            uint64_t ch = (d1 & n1) ^ (~d1 & m1);
            uint64_t out1 = d0 + big_s1 + ch;
            uint64_t big_s1b = ROR64(out1, 14) ^ ROR64(out1, 18) ^ ROR64(out1, 41);
            uint64_t chb = (out1 & d1) ^ (~out1 & n1);
            lo[rd] = m0 + big_s1b + chb;
            hi[rd] = out1;
        } else { /* SHA512H2 */
            uint64_t big_s0 = ROR64(d1, 28) ^ ROR64(d1, 34) ^ ROR64(d1, 39);
            uint64_t maj = (d1 & n1) ^ (d1 & m1) ^ (n1 & m1);
            uint64_t out1 = big_s0 + maj;
            uint64_t big_s0b = ROR64(out1, 28) ^ ROR64(out1, 34) ^ ROR64(out1, 39);
            uint64_t majb = (out1 & d1) ^ (out1 & n1) ^ (d1 & n1);
            lo[rd] = big_s0b + majb;
            hi[rd] = out1;
        }
        v[rd] = (unsigned __int128)hi[rd] << 64 | lo[rd];
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(7, op == 2 ? "SHA512SU1" : op == 0 ? "SHA512H" : "SHA512H2", insn);
    }
    /* SHA3: EOR3 0xCE000000, BCAX 0xCE200000, RAX1 0xCE800000, XAR 0xCEA00000 (mask 0xFFE08000-ish) */
    if ((insn & 0xff000000u) == 0xce000000u) {
        int ra = (insn >> 10) & 31;
        if ((insn & 0xffe08000u) == 0xce000000u) { /* EOR3 */
            v[rd] = v[rn] ^ v[rm] ^ v[ra];
        } else if ((insn & 0xffe08000u) == 0xce200000u) { /* BCAX */
            v[rd] = v[rn] ^ (v[rm] & ~v[ra]);
        } else if ((insn & 0xffe0fc00u) == 0xce608c00u) { /* RAX1 */
            uint64_t x = lo[rn] ^ lo[rm], y = hi[rn] ^ hi[rm];
            lo[rd] = (x << 1) | (y >> 63); hi[rd] = (y << 1) | (x >> 63);
            v[rd] = (unsigned __int128)hi[rd] << 64 | lo[rd];
        } else if ((insn & 0xffc00000u) == 0xce800000u) { /* XAR, imm6 at bits 15:10 */
            int imm = (insn >> 10) & 63;
            uint64_t x = lo[rn] ^ lo[rm], y = hi[rn] ^ hi[rm];
            if (imm == 0) { lo[rd] = x; hi[rd] = y; }
            else if (imm < 64) {
                lo[rd] = (x >> imm) | (y << (64 - imm));
                hi[rd] = (y >> imm) | (x << (64 - imm));
            }
            v[rd] = (unsigned __int128)hi[rd] << 64 | lo[rd];
        } else return 0;
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(2, "SHA3", insn);
    }
    /* FlagM: CFINV 0xD500401F; RMIF 0xBA000400 mask 0xFFC00C00; SETF8 0x3A000800, SETF16 0x3A000C00 mask 0xFFFFFC00 */
    if (insn == 0xd500401fu) {
        uc->uc_mcontext->__ss.__cpsr ^= (1u << 29); /* invert C */
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(3, "CFINV", insn);
    }
    if (insn == 0xd500405fu || insn == 0xd500403fu) { /* AXFLAG / XAFLAG */
        uint32_t nzcv = (uint32_t)uc->uc_mcontext->__ss.__cpsr;
        int n = (nzcv >> 31) & 1, z = (nzcv >> 30) & 1, c = (nzcv >> 29) & 1, vflag = (nzcv >> 28) & 1;
        if (insn == 0xd500405fu) { /* AXFLAG: N=0,Z=0,C=~C,V=~V (x86 LAHF form) */
            nzcv = (nzcv & ~(0xfu << 28)) | (uint32_t)(!c) << 29 | (uint32_t)(!vflag) << 28;
        } else { /* XAFLAG: invert N/Z/C/V pairs back */
            nzcv = (nzcv & ~(0xfu << 28)) | (uint32_t)(!n) << 31 | (uint32_t)(!z) << 30
                 | (uint32_t)(!c) << 29 | (uint32_t)(!vflag) << 28;
        }
        uc->uc_mcontext->__ss.__cpsr = nzcv;
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(6, insn == 0xd500405fu ? "AXFLAG" : "XAFLAG", insn);
    }
    if ((insn & 0xffe07c10u) == 0xba000400u) { /* RMIF Xn, #shift, #mask */
        int shift = (insn >> 15) & 63; unsigned mask = insn & 15;
        uint64_t val = uc->uc_mcontext->__ss.__x[rn];
        uint32_t rotated = shift ? (uint32_t)((val >> shift) | (val << (64 - shift))) : (uint32_t)val;
        uint32_t nzcv = (uint32_t)uc->uc_mcontext->__ss.__cpsr;
        for (int i = 0; i < 4; i++)
            if (mask & (1u << i)) {
                nzcv &= ~(1u << (28 + i));
                if (rotated & (1u << i)) nzcv |= 1u << (28 + i);
            }
        uc->uc_mcontext->__ss.__cpsr = nzcv;
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(4, "RMIF", insn);
    }
    if ((insn & 0xffffbc1fu) == 0x3a00080du) {
        int wide = (insn >> 14) & 1; rn = (insn >> 5) & 31;
        uint32_t val = (uint32_t)uc->uc_mcontext->__ss.__x[rn];
        int bits = wide ? 16 : 8;
        uint32_t nzcv = (uint32_t)uc->uc_mcontext->__ss.__cpsr & ~(0xfu << 28);
        if (val & (1u << (bits - 1))) nzcv |= 1u << 31;
        if ((val & ((1u << bits) - 1)) == 0) nzcv |= 1u << 30;
        uc->uc_mcontext->__ss.__cpsr = nzcv;
        uc->uc_mcontext->__ss.__pc += 4;
        return emu_log_once(5, wide ? "SETF16" : "SETF8", insn);
    }
    return 0;
}

static struct sigaction prior_ill, prior_bus, prior_segv;
static void on_ill(int sig, siginfo_t *info, void *ctx) {
    ucontext_t *uc = ctx;
    uint64_t pc = uc->uc_mcontext->__ss.__pc, rx = (uint64_t)(uintptr_t)m.jit.base, size = (uint64_t)m.jit.capacity * 4;
    uint64_t used = (uint64_t)m.jit.used * 4;
    int in_rx = pc >= rx && pc < rx + size;
    if (sig == SIGILL && in_rx && a12z_emulate(uc, *(const uint32_t *)(uintptr_t)pc)) return;
    int fetch = (uint64_t)(uintptr_t)info->si_addr == pc;
    if (sig == SIGILL || in_rx || fetch) {
        fprintf(stderr, "hengevm: signal %d in translated code: pc %llx (rx %llx size %llx used %llx, pc is rx%+lld), full flushes %llu, lr %llx, addr %p\n",
                sig, (unsigned long long)pc, (unsigned long long)rx, (unsigned long long)size, (unsigned long long)used, (long long)(pc - rx),
                (unsigned long long)m.stats.block_flushes, (unsigned long long)uc->uc_mcontext->__ss.__lr, info->si_addr);
        for (int i = 0; i < 29; i++) fprintf(stderr, "x%d=%llx%c", i, (unsigned long long)uc->uc_mcontext->__ss.__x[i], i % 6 == 5 ? '\n' : ' ');
        fprintf(stderr, "\n");
        fprintf(stderr, "sp=%llx ram %llx size %llx\n", (unsigned long long)uc->uc_mcontext->__ss.__sp, (unsigned long long)(uintptr_t)board.ram, (unsigned long long)board.ram_size);
        {
            uint64_t x7 = uc->uc_mcontext->__ss.__x[7], x28 = uc->uc_mcontext->__ss.__x[28];
            if (x7 >= x28 && x7 < x28 + sizeof(HvCpu)) {
                const uint64_t *ent = (const uint64_t *)(uintptr_t)(x7 + 0x500);
                fprintf(stderr, "tlb entry at +%llx:", (unsigned long long)(x7 - x28));
                for (int i = 0; i < 16; i++) fprintf(stderr, " %llx", (unsigned long long)ent[i]);
                fprintf(stderr, "\n");
            }
        }
        for (int i = 0; i < ncpus; i++)
            fprintf(stderr, "  cpu %d: guest pc %llx el%u miss site %llx\n", i, (unsigned long long)cpus[i].pc, cpus[i].el, (unsigned long long)cpus[i].miss_site);
        if (in_rx) { /* the code it ran up to here, as it stands */
            uint64_t from = pc - 0x300 < rx ? rx : pc - 0x300;
            fprintf(stderr, "  words from rx+%llx:", (unsigned long long)(from - rx));
            for (uint64_t at = from; at < pc + 0x600 && at < rx + size; at += 4) {
                if (((at - from) & 0x1f) == 0) fprintf(stderr, "\n   ");
                fprintf(stderr, " %08x", *(const uint32_t *)(uintptr_t)at);
            }
            fprintf(stderr, "\n");
        }
        { /* x15 after a chained exit's check: the literal it loaded. Which exits, and where do they go now? */
            uint64_t x15 = uc->uc_mcontext->__ss.__x[15];
            const uint32_t *w15 = (const uint32_t *)(uintptr_t)rx;
            uint64_t n15 = used / 4 < m.jit.capacity ? used / 4 : m.jit.capacity;
            int shown = 0;
            for (uint64_t k = 0; k + 8 < n15 && shown < 12; k++) {
                if ((w15[k] & 0xff00001fu) != 0x5800000fu) continue; /* ldr x15, literal */
                int64_t lo = (int64_t)(int32_t)(w15[k] << 8) >> 13;
                uint64_t at = k + (uint64_t)lo;
                if (at + 1 >= n15) continue;
                uint64_t lit = w15[at] | (uint64_t)w15[at + 1] << 32;
                if (lit != x15) continue;
                /* eor x6; orr; cbnz; B */
                uint32_t b = w15[k + 4];
                if ((b & 0xfc000000u) != 0x14000000u) continue;
                int64_t off = (int64_t)(b << 6) >> 6;
                fprintf(stderr, "  exit at rx+%llx: B word %08x to rx+%llx\n", (unsigned long long)(k + 4) * 4, b, (unsigned long long)((int64_t)(k + 4) + off) * 4);
                shown++;
            }
        }
        if (!in_rx || pc >= rx + used) {
            /* Who branches there? */
            const uint32_t *w = (const uint32_t *)(uintptr_t)rx;
            int found = 0;
            uint64_t words = used / 4 < m.jit.capacity ? used / 4 : m.jit.capacity;
            for (uint64_t k = 0; k < words && found < 8; k++) {
                uint32_t i = w[k];
                int64_t off;
                if ((i & 0x7c000000u) == 0x14000000u) off = (int64_t)(i << 6) >> 6;
                else if ((i & 0xff000010u) == 0x54000000u || (i & 0x7e000000u) == 0x34000000u) off = (int64_t)(int32_t)(i << 8) >> 13;
                else if ((i & 0x7e000000u) == 0x36000000u) off = (int64_t)(int32_t)(i << 13) >> 18;
                else continue;
                if (rx + k * 4 + (uint64_t)(off * 4) != pc && rx + k * 4 + (uint64_t)(off * 4) != pc - 4) continue;
                found++;
                fprintf(stderr, "  branch at rx+%llx (word %08x) leads there; around it:", (unsigned long long)k * 4, i);
                for (int64_t d = -6; d <= 3; d++)
                    if ((int64_t)k + d >= 0 && (uint64_t)((int64_t)k + d) < words) fprintf(stderr, " %08x", w[k + d]);
                fprintf(stderr, "\n");
            }
            if (!found) fprintf(stderr, "  no direct branch in %llu MB of code leads there\n", (unsigned long long)(used >> 20));
            /* Which slot or cache entry holds it? */
            for (uint32_t k = 0; k < m.max_slots; k++)
                if (m.slots && m.slots[k] == pc) fprintf(stderr, "  chain slot %u holds it\n", k);
        }
        fflush(stderr);
    }
    struct sigaction *prior = sig == SIGILL ? &prior_ill : sig == SIGBUS ? &prior_bus : &prior_segv;
    sigaction(sig, prior, NULL);
}

void (*hv_prof_register)(void);

void hv_vm_set_display_layer(void *layer) {
    CFTypeRef retained = layer ? CFRetain(layer) : NULL;
    os_unfair_lock_lock(&display_lock);
    CFTypeRef previous = display_layer;
    display_layer = retained;
    display_layer_set = 1;
    HvPvgLite *pvg = atomic_load_explicit(&display_pvg, memory_order_acquire);
    if (pvg) hv_pvg_lite_set_layer(pvg, layer);
    os_unfair_lock_unlock(&display_lock);
    if (previous) CFRelease(previous);
}

uint64_t hv_vm_gpu_frames(void) {
    HvPvgLite *pvg = atomic_load_explicit(&display_pvg, memory_order_acquire);
    return pvg ? hv_pvg_lite_gpu_frames(pvg) : 0;
}

int hv_vm_create(const HvVmConfig *c, char *err, size_t errlen) {
    if (machine_created) return fail(err, errlen, "The previous machine has not been released.");
    if (primary_started) {
        pthread_join(primary_thread, NULL);
        primary_started = 0;
    }
    if (!c->rom || !c->disk || !c->aux) return fail(err, errlen, "The ROM, disk and auxiliary storage are all needed.");
    machine_created = 1;
    struct sigaction ill = {.sa_flags = SA_SIGINFO | SA_ONSTACK};
    ill.sa_sigaction = on_ill;
    if (!signals_installed) {
        sigaction(SIGILL, &ill, &prior_ill);
        sigaction(SIGBUS, &ill, &prior_bus);
        sigaction(SIGSEGV, &ill, &prior_segv);
        signals_installed = 1;
    }
    signal(SIGPIPE, SIG_IGN); /* a guest connection closing at the far end must not end the machine */
    if (hv_disk_open(&disk, c->disk, 0, 0) != 0) return fail(err, errlen, "Cannot open the disk image.");
    if (hv_disk_open(&aux, c->aux, c->aux_offset ? c->aux_offset : 16384, 0) != 0)
        return fail(err, errlen, "Cannot open the auxiliary storage.");
    size_t jit = c->jit_bytes ? c->jit_bytes : (size_t)768 << 20;
    int r = c->jit_rx ? hv_machine_init_jit(&m, c->jit_rx, c->jit_rw, jit) : hv_machine_init(&m, jit);
    if (r != 0) return fail(err, errlen, "Cannot set up the JIT region.");
    m.log = c->log;
    m.gen_checks = getenv("HV_JIT_POISON") != NULL;
    if (getenv("HV_SLOW_MEM")) m.slow_mem = 1; /* debugging: every load and store through the helper */
    ncpus = c->ncpus < 1 ? 1 : c->ncpus > HV_MAX_CPUS ? HV_MAX_CPUS : c->ncpus;
    m.big_lock_on = ncpus > 1 && getenv("HV_BIG_LOCK"); /* debugging: one CPU in guest code at a time */
    uint8_t mac[6];
    if (c->has_mac_en0) memcpy(mac, c->mac_en0, 6);
    else hv_platform_mac_from_ecid(c->ecid, mac);
    HvPlatformId id;
    hv_platform_from_ecid(&id, c->ecid, mac, c->serial);
    if (c->model && *c->model) hv_platform_model(&id, c->model);
    if (c->product_name && *c->product_name)
        snprintf(id.product_name, sizeof id.product_name, "%s", c->product_name);
    if (c->soc_name && *c->soc_name)
        snprintf(id.soc_name, sizeof id.soc_name, "%s", c->soc_name);
    if (c->mlb && hv_platform_mlb_valid(c->mlb) && strncmp(c->mlb, id.serial, 5) == 0)
        snprintf(id.mlb, sizeof id.mlb, "%s", c->mlb);
    HvCfgParams cfg = {.nr_cpus = (uint32_t)ncpus, .ecid = c->ecid, .seed = c->seed,
                       .serial = id.serial, .model = id.model, .mlb = id.mlb, .soc_name = id.soc_name};
    memcpy(cfg.mac_en0, mac, 6);
    if (c->has_mac_en0) {
        memcpy(cfg.mac_en1, mac, 6);
        cfg.mac_en1[5] = (uint8_t)(mac[5] + 1);
        memcpy(cfg.mac_wifi0, mac, 6);
        cfg.mac_wifi0[5] = (uint8_t)(mac[5] + 2);
        memcpy(cfg.mac_bt0, mac, 6);
        cfg.mac_bt0[5] = (uint8_t)(mac[5] + 3);
    }
    if (c->installer) cfg.run_installer1 = cfg.run_installer2 = 1;
    if (getenv("HV_RUN_INSTALLER")) { /* experiment: "a,b" for the two installer words */
        unsigned a = 0, b2 = 0;
        sscanf(getenv("HV_RUN_INSTALLER"), "%u,%u", &a, &b2);
        cfg.run_installer1 = a, cfg.run_installer2 = b2;
    }
    if (hv_vmapple_create(&board, &m, cpus, (c->ram_mb ? c->ram_mb : 2048) << 20, &disk, &aux, &cfg, mac) != 0)
        return fail(err, errlen, "Cannot build the machine (not enough memory for the guest's RAM?).");
    if (hv_vmapple_load_rom(&board, c->rom) != 0) return fail(err, errlen, "Cannot read the ROM (AVPBooter.vmapple2.bin).");
    hv_vmapple_reset_cpu(&board);
    int account_compat = c->account_compat && !c->installer;
    if (getenv("HV_ACCOUNT_COMPAT")) account_compat = !c->installer; /* bring-up and tests */
    if (account_compat) hv_legacy_vmm_configure(&m);
    hv_dt_fixup_set_identity(c->installer ? NULL : &id);
    dt_fixup_on = !c->installer && hv_dt_fixup_start(board.ram, board.ram_size, VMAPPLE_MEM,
                                                     c->product_name && *c->product_name ? c->product_name : id.product_name,
                                                     c->model_id && *c->model_id ? c->model_id : id.model);
    if (dt_fixup_on) hv_dt_fixup_run();
    if (board.net && !c->no_net) {
        if (hv_net_attach(&m, board.net) != 0) fprintf(stderr, "hengevm: user-mode network unavailable\n");
        else net_on = 1;
    }
    sound_on = board.snd && !c->no_sound;
    if (sound_on) hv_audio_attach(board.snd);
    pause_state = 0;
    board.poll = board_poll;
    if (board.vusb && getenv("HV_VUSB_PROBE")) hv_usb_probe_start(board.vusb);
    // The setter and publication share this lock: an older preboot target can
    // never overwrite a monitor change made while the board was being built.
    os_unfair_lock_lock(&display_lock);
    if (display_layer_set && board.pvg) hv_pvg_lite_set_layer(board.pvg, (void *)display_layer);
    atomic_store_explicit(&display_pvg, board.pvg, memory_order_release);
    os_unfair_lock_unlock(&display_lock);
    atomic_store(&input_stopping, 0);
    return 0;
}

void hv_vm_destroy(void) {
    if (primary_started && !pthread_equal(primary_thread, pthread_self())) {
        pthread_join(primary_thread, NULL);
        primary_started = 0;
    }
    if (!machine_created) return;
    /* The bridge excludes readers. Unpublish the display before draining
       queued GPU work; completion callbacks still need the GIC and RAM. */
    os_unfair_lock_lock(&display_lock);
    atomic_store_explicit(&display_pvg, NULL, memory_order_release);
    os_unfair_lock_unlock(&display_lock);
    stop_pointer();
    hv_net_detach();
    net_on = 0;
    hv_audio_detach();
    /* The identity scan reads guest RAM from its own thread: it must be gone
       before the RAM is, even when the guest never drew a frame to stop it. */
    hv_dt_fixup_join();
    dt_fixup_on = 0;
    hv_vmapple_destroy(&board);
    hv_disk_close(&disk);
    hv_disk_close(&aux);
    hv_machine_free(&m);
    memset(cpus, 0, sizeof cpus);
    ncpus = 0;
    boot_args_offset = 0;
    boot_last_scan = 0;
    extra_poll = NULL;
    machine_created = 0;
}

static void *kicker_thread(void *unused) {
    (void)unused;
    while (!atomic_load(&kicker_stopped)) {
        usleep(1000);
        hv_machine_kick_all(&m);
    }
    return NULL;
}

/* A thread that runs guest code. While a block runs its SP register holds the
   guest's SP, a guest address, so the kernel must never push a signal frame
   there: other threads take the asynchronous signals, and a handler that does
   run here (a fault) gets a stack of its own. */
static pthread_key_t stack_key;
static pthread_once_t stack_key_once = PTHREAD_ONCE_INIT;
static void free_cpu_stack(void *memory) {
    stack_t disabled = {.ss_flags = SS_DISABLE};
    sigaltstack(&disabled, NULL);
    free(memory);
}
static void make_stack_key(void) { pthread_key_create(&stack_key, free_cpu_stack); }

void hv_vm_prepare_cpu_thread(void) {
    static __thread int done;
    if (done) return;
    done = 1;
    if (hv_prof_register) hv_prof_register();
    stack_t ss = {.ss_sp = malloc(1u << 16), .ss_size = 1u << 16, .ss_flags = 0};
    if (ss.ss_sp) {
        sigaltstack(&ss, NULL);
        pthread_once(&stack_key_once, make_stack_key);
        pthread_setspecific(stack_key, ss.ss_sp);
    }
    sigset_t set;
    sigfillset(&set);
    sigdelset(&set, SIGSEGV), sigdelset(&set, SIGBUS), sigdelset(&set, SIGILL), sigdelset(&set, SIGTRAP), sigdelset(&set, SIGFPE);
    pthread_sigmask(SIG_BLOCK, &set, NULL);
}

/* iOS parks default-QoS threads on efficiency cores readily; the guest's CPUs are what the user waits on. */
void hv_vm_cpu_qos(void) {
    hv_vm_prepare_cpu_thread();
    /* HV_QOS=ui|init|default (testing): the class the guest's CPUs run at. */
    const char *q = getenv("HV_QOS");
#if TARGET_OS_IPHONE
    qos_class_t c = QOS_CLASS_USER_INITIATED;
#else
    qos_class_t c = QOS_CLASS_DEFAULT;
#endif
    if (q && !strcmp(q, "ui")) c = QOS_CLASS_USER_INTERACTIVE;
    else if (q && !strcmp(q, "init")) c = QOS_CLASS_USER_INITIATED;
    else if (q && !strcmp(q, "default")) c = QOS_CLASS_DEFAULT;
    if (c != QOS_CLASS_DEFAULT) pthread_set_qos_class_self_np(c, 0);
}

/* CPUs 1 and up: run whenever PSCI CPU_ON starts them; the machine stops with CPU 0. */
static void *secondary_thread(void *arg) {
    HvCpu *c = arg;
    hv_vm_cpu_qos();
    int r = hv_run(c);
    if (!c->halted)
        fprintf(stderr, "hengevm: cpu %u stopped (%s) at pc %llx el%u\n", c->index, hv_vm_reason_name(r),
                (unsigned long long)c->pc, c->el);
    return NULL;
}

/* The network cable out for a moment and back in, as a Mac waking from sleep sees its network come back: macOS
   renews its address and lets connections that died while it was saved go at once. */
void hv_vm_link_flap(void) {
    if (!machine_created || !board.net) return;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 1500 * NSEC_PER_MSEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
        if (!machine_created || !board.net || hv_vm_paused()) return;
        hv_dev_lock(&m);
        hv_virtio_net_set_link(board.net, 0);
        hv_dev_unlock(&m);
        fprintf(stderr, "hengevm: network link down (after a resume)\n");
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 2 * NSEC_PER_SEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
            if (!machine_created || !board.net) return;
            hv_dev_lock(&m);
            hv_virtio_net_set_link(board.net, 1);
            hv_dev_unlock(&m);
            fprintf(stderr, "hengevm: network link up\n");
        });
    });
}

int hv_vm_disk_identity(char *out, size_t n) {
    struct stat a, b;
    if (disk.fd < 0 || aux.fd < 0 || fstat(disk.fd, &a) != 0 || fstat(aux.fd, &b) != 0) return -1;
    snprintf(out, n, "disk %llu %lld %ld.%09ld aux %llu %lld %ld.%09ld", (unsigned long long)a.st_ino, (long long)a.st_size,
             (long)a.st_mtimespec.tv_sec, (long)a.st_mtimespec.tv_nsec, (unsigned long long)b.st_ino, (long long)b.st_size,
             (long)b.st_mtimespec.tv_sec, (long)b.st_mtimespec.tv_nsec);
    return 0;
}

void hv_vm_flush_disks(void) {
    hv_disk_flush(&disk);
    hv_disk_flush(&aux);
}

int hv_vm_run_cpu0(void) {
    return hv_run(&cpus[0]);
}

int hv_vm_paused(void);
static void set_pause_state(int v) {
    pthread_mutex_lock(&pause_mu);
    pause_state = v;
    pthread_cond_broadcast(&pause_cv);
    pthread_mutex_unlock(&pause_mu);
}

/* Every CPU halted to be saved (a CPU stopping the machine itself at the same moment keeps its own reason). */
static int all_saving(void) {
    for (int i = 0; i < ncpus; i++)
        if (atomic_load(&cpus[i].halted) != HV_HALT_SAVE) return 0;
    return 1;
}

int hv_vm_finish_pause(void) {
    atomic_store(&kicker_stopped, 1);
    for (int i = 1; i < ncpus; i++)
        if (secondary_started[i]) pthread_join(secondary_threads[i], NULL);
    if (kicker_started) pthread_join(kicker, NULL);
    kicker_started = 0;
    memset(secondary_started, 0, sizeof secondary_started);
    if (!all_saving()) return -1;
    paused_counter = hv_counter() - m.cntvoff;
    struct timespec now;
    clock_gettime(CLOCK_REALTIME, &now);
    paused_wall_ns = (int64_t)now.tv_sec * 1000000000 + now.tv_nsec;
    hv_virtio_blk_stop(board.root_blk);
    hv_virtio_blk_stop(board.aux_blk);
    if (sound_on) hv_audio_detach(); /* the host's player stops; the stream's state stays in the device */
    hv_pvg_lite_quiesce(board.pvg);
    hv_dev_lock(&m);
    int idle = hv_virtio_blk_idle(board.root_blk) && hv_virtio_blk_idle(board.aux_blk);
    hv_dev_unlock(&m);
    if (!idle) fprintf(stderr, "hengevm: pause: disk requests still in flight; it cannot be saved like this\n");
    pause_clean = idle;
    hv_vm_flush_disks();
    set_pause_state(2);
    return 0;
}

int hv_vm_pause_clean(void) { return hv_vm_paused() && pause_clean; }

/* Where the guest's counter goes on from after a pause or a restore: as much later as the wall clock moved meanwhile, so
   its clock is right at once (macOS then also checks it with the network) -- the counter on a host (an iPhone asleep)
   stops for longer than the wall clock does. A jump of 10 minutes was seen to do no harm beyond what a Mac left alone
   that long does (its display goes off for being idle: hv_vm_start nudges the pointer after it). HV_RESUME_CLOCK=
   continuous: no time passes for the guest at all (its clock is then behind until macOS sets it, which can be hours). */
uint64_t hv_vm_resume_counter(uint64_t counter, int64_t wall_ns) {
    const char *how = getenv("HV_RESUME_CLOCK");
    if (how && !strcmp(how, "continuous")) return counter;
    struct timespec now;
    clock_gettime(CLOCK_REALTIME, &now);
    int64_t gone = (int64_t)now.tv_sec * 1000000000 + now.tv_nsec - wall_ns;
    if (getenv("HV_RESUME_SKEW")) gone += (int64_t)atoll(getenv("HV_RESUME_SKEW")) * 1000000000; /* testing: as if away longer */
    atomic_store(&nudge_after_start, 1);
    return gone > 0 ? counter + (uint64_t)gone / 125 * 3 : counter; /* 24 MHz: 3 ticks every 125 ns */
}
uint64_t hv_vm_paused_counter(void) { return paused_counter; }
int64_t hv_vm_paused_wall_ns(void) { return paused_wall_ns; }

int hv_vm_pause(void) {
    pthread_mutex_lock(&pause_mu);
    if (pause_state == 2) {
        pthread_mutex_unlock(&pause_mu);
        return 0;
    }
    if (run_ended) {
        pthread_mutex_unlock(&pause_mu);
        return -1;
    }
    pause_state = 1;
    pthread_mutex_unlock(&pause_mu);
    atomic_store(&input_stopping, 1);
    hv_machine_halt(&m, HV_HALT_SAVE);
    pthread_mutex_lock(&pause_mu);
    while (pause_state == 1) pthread_cond_wait(&pause_cv, &pause_mu);
    int r = pause_state == 2 ? 0 : -1;
    pthread_mutex_unlock(&pause_mu);
    return r;
}

int hv_vm_paused(void) {
    pthread_mutex_lock(&pause_mu);
    int r = pause_state == 2;
    pthread_mutex_unlock(&pause_mu);
    return r;
}

int hv_vm_continue(void) {
    pthread_mutex_lock(&pause_mu);
    int paused = pause_state == 2;
    pthread_mutex_unlock(&pause_mu);
    if (!paused) return -1;
    if (cpu0_ours && primary_started && !pthread_equal(primary_thread, pthread_self())) {
        pthread_join(primary_thread, NULL);
        primary_started = 0;
    }
    m.cntvoff = hv_counter() - hv_vm_resume_counter(paused_counter, paused_wall_ns);
    for (int i = 0; i < ncpus; i++) {
        cpus[i].cntvoff = m.cntvoff;
        atomic_store(&cpus[i].halted, HV_HALT_NONE);
    }
    hv_virtio_blk_start(board.root_blk);
    hv_virtio_blk_start(board.aux_blk);
    if (sound_on) {
        hv_audio_attach(board.snd);
        hv_virtio_snd_resume(board.snd);
    }
    atomic_store(&input_stopping, 0);
    set_pause_state(0);
    return hv_vm_start(cpu0_ours, exit_cb);
}

static void *cpu0_thread(void *unused) {
    (void)unused;
    hv_vm_cpu_qos();
    int r = hv_vm_run_cpu0();
    if (atomic_load(&cpus[0].halted) == HV_HALT_SAVE && hv_vm_finish_pause() == 0) return NULL;
    pthread_mutex_lock(&pause_mu);
    run_ended = 1;
    if (pause_state == 1) pause_state = 3, pthread_cond_broadcast(&pause_cv);
    pthread_mutex_unlock(&pause_mu);
    /* Finish CPU activity before flushing or telling the UI the Mac stopped.
       CPU 0 can also leave for a fatal execution error. */
    hv_machine_halt(&m, HV_HALT_HOST);
    atomic_store(&kicker_stopped, 1);
    for (int i = 1; i < ncpus; i++)
        if (secondary_started[i]) pthread_join(secondary_threads[i], NULL);
    if (kicker_started) pthread_join(kicker, NULL);
    kicker_started = 0;
    memset(secondary_started, 0, sizeof secondary_started);
    /* A DMA worker can still be writing after the guest CPUs have exited. */
    hv_virtio_blk_stop(board.root_blk);
    hv_virtio_blk_stop(board.aux_blk);
    hv_audio_detach();
    hv_vm_flush_disks();
    if (exit_cb) exit_cb(r);
    return NULL;
}

int hv_vm_start(int cpu0, void (*on_exit)(int reason)) {
    exit_cb = on_exit;
    cpu0_ours = cpu0;
    if (atomic_exchange(&nudge_after_start, 0)) /* someone is back: macOS counts the time away as idle (display off) */
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 200 * NSEC_PER_MSEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
            hv_vm_mouse_move(1, 0);
            hv_vm_mouse_move(-1, 0);
        });
    pthread_mutex_lock(&pause_mu);
    run_ended = 0;
    pthread_mutex_unlock(&pause_mu);
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 8u << 20);
    atomic_store(&kicker_stopped, 0);
    /* Publish all join handles before CPU 0 can reach its exit callback. */
    for (int i = 1; i < ncpus; i++) {
        secondary_started[i] = pthread_create(&secondary_threads[i], &attr, secondary_thread, &cpus[i]) == 0;
        if (!secondary_started[i]) goto failed;
    }
    kicker_started = pthread_create(&kicker, NULL, kicker_thread, NULL) == 0;
    if (!kicker_started) goto failed;
    if (cpu0) {
        primary_started = pthread_create(&primary_thread, &attr, cpu0_thread, NULL) == 0;
        if (!primary_started) goto failed;
    }
    pthread_attr_destroy(&attr);
    return 0;
failed:
    pthread_attr_destroy(&attr);
    hv_machine_halt(&m, HV_HALT_HOST);
    atomic_store(&kicker_stopped, 1);
    for (int i = 1; i < ncpus; i++)
        if (secondary_started[i]) pthread_join(secondary_threads[i], NULL);
    memset(secondary_started, 0, sizeof secondary_started);
    if (kicker_started) pthread_join(kicker, NULL);
    kicker_started = 0;
    return -1;
}

void hv_vm_stop(void) {
    hv_machine_halt(&m, HV_HALT_HOST);
}

/* macOS's virtio mouse driver drops BTN_RIGHT, so the right button is a Control-click, with the right
   Control. The USB keyboard is read every 10 ms and the click goes over virtio, so Control goes down
   50 ms before the click and comes up 50 ms after it. The waits run on a serial queue that the pointer's
   moves and buttons all go through, so they stay in order and the caller (often the main thread) never
   waits. The guest's right Control and left button each have two owners, and stay down while either holds them. */
#define HID_RIGHT_CONTROL 0xe4
#define LINUX_KEY_RIGHTCTRL 97
static os_unfair_lock rctrl_lock = OS_UNFAIR_LOCK_INIT;
static int rctrl_user, rctrl_click;
static int left_user, left_click, left_sent; /* only the pointer queue touches these */

static dispatch_queue_t pointer_queue(void) {
    static dispatch_queue_t q;
    static dispatch_once_t once;
    dispatch_once(&once, ^{ q = dispatch_queue_create("henge.pointer", DISPATCH_QUEUE_SERIAL); });
    return q;
}

static void stop_pointer(void) {
    atomic_store(&input_stopping, 1);
    /* The bridge excludes new input. Finish a click already in progress and
       discard queued input before releasing the keyboard and mouse. */
    dispatch_sync(pointer_queue(), ^{
        left_user = left_click = left_sent = 0;
        os_unfair_lock_lock(&rctrl_lock);
        rctrl_user = rctrl_click = 0;
        os_unfair_lock_unlock(&rctrl_lock);
    });
}

static void rctrl_hold(int *owner, int down) {
    os_unfair_lock_lock(&rctrl_lock);
    *owner = down;
    hv_xhci_key(board.usb, HID_RIGHT_CONTROL, rctrl_user || rctrl_click);
    os_unfair_lock_unlock(&rctrl_lock);
}

void hv_vm_key(uint16_t code, int down) {
    if (code == LINUX_KEY_RIGHTCTRL) rctrl_hold(&rctrl_user, down);
    else hv_xhci_key_linux(board.usb, code, down);
}

void hv_vm_key_hid(uint8_t usage, int down) {
    if (usage == HID_RIGHT_CONTROL) rctrl_hold(&rctrl_user, down);
    else hv_xhci_key(board.usb, usage, down);
}

static void move_now(void *ctx) {
    if (atomic_load(&input_stopping)) return;
    int64_t packed = (int64_t)(intptr_t)ctx;
    int32_t dx = (int32_t)(packed >> 32), dy = (int32_t)packed;
    /* Always both axes. macOS's virtio mouse keeps the last value of an axis a report leaves out,
       so a report without X or Y moved the pointer by the previous amount again (the pointer kept drifting the
       last way it went while a page scrolled). */
    hv_virtio_input_send(board.mouse, HV_EV_REL, HV_REL_X, dx);
    hv_virtio_input_send(board.mouse, HV_EV_REL, HV_REL_Y, dy);
    hv_virtio_input_send(board.mouse, HV_EV_SYN, 0, 0);
}

void hv_vm_mouse_move(int dx, int dy) {
    int64_t packed = (int64_t)((uint64_t)(uint32_t)dx << 32 | (uint32_t)dy);
    dispatch_async_f(pointer_queue(), (void *)(intptr_t)packed, move_now);
}

static void zero_motion(void) { /* see move_now: a report must say "no motion", or the last motion repeats */
    hv_virtio_input_send(board.mouse, HV_EV_REL, HV_REL_X, 0);
    hv_virtio_input_send(board.mouse, HV_EV_REL, HV_REL_Y, 0);
}

static void left_update(void) {
    int down = left_user || left_click;
    if (down == left_sent) return;
    left_sent = down;
    zero_motion();
    hv_virtio_input_send(board.mouse, HV_EV_KEY, HV_BTN_LEFT, down);
    hv_virtio_input_send(board.mouse, HV_EV_SYN, 0, 0);
}

static void button_now(void *ctx) {
    if (atomic_load(&input_stopping)) return;
    intptr_t v = (intptr_t)ctx;
    int button = (int)(v >> 1), down = (int)(v & 1);
    if (button == 0) {
        left_user = down;
        left_update();
    } else if (button == 1 && down != left_click) {
        if (down) {
            rctrl_hold(&rctrl_click, 1);
            usleep(50000);
        }
        left_click = down;
        left_update();
        if (!down) {
            usleep(50000);
            rctrl_hold(&rctrl_click, 0);
        }
    } else if (button == 2) {
        zero_motion();
        hv_virtio_input_send(board.mouse, HV_EV_KEY, HV_BTN_MIDDLE, down);
        hv_virtio_input_send(board.mouse, HV_EV_SYN, 0, 0);
    }
}

void hv_vm_mouse_button(int button, int down) {
    if (button < 0 || button > 2) return;
    dispatch_async_f(pointer_queue(), (void *)(intptr_t)(button << 1 | !!down), button_now);
}

/* The guest takes a wheel event as 8 bits: -200 arrives as +56, the wrong way. So big moves go in pieces. */
static void wheel(uint16_t axis, int amount) {
    while (amount) {
        int piece = amount > 100 ? 100 : amount < -100 ? -100 : amount;
        zero_motion();
        hv_virtio_input_send(board.mouse, HV_EV_REL, axis, piece);
        hv_virtio_input_send(board.mouse, HV_EV_SYN, 0, 0);
        amount -= piece;
    }
}

/* The wheel goes through the pointer queue too, so its events stay in order with motion and buttons. */
static void wheel_now(void *ctx) {
    if (atomic_load(&input_stopping)) return;
    int64_t packed = (int64_t)(intptr_t)ctx;
    wheel((uint16_t)(packed & 0xffff), (int32_t)(packed >> 32));
}
static void wheel_async(uint16_t axis, int amount) {
    int64_t packed = (int64_t)((uint64_t)(uint32_t)amount << 32 | axis);
    dispatch_async_f(pointer_queue(), (void *)(intptr_t)packed, wheel_now);
}
void hv_vm_mouse_wheel(int dy) { wheel_async(HV_REL_WHEEL, dy); }
void hv_vm_mouse_hwheel(int dx) { wheel_async(HV_REL_HWHEEL, dx); }

void hv_vm_touch(int id, int phase, int x, int y, uint32_t ts_ms) {
    if (x < 0) x = 0;
    if (x > HV_TP_SENSOR_X) x = HV_TP_SENSOR_X;
    if (y < 0) y = 0;
    if (y > HV_TP_SENSOR_Y) y = HV_TP_SENSOR_Y;
    hv_xhci_touch(board.usb, id, phase, x, y, ts_ms);
}

void hv_vm_touch_frame(uint32_t ts_ms) { hv_xhci_touch_frame(board.usb, ts_ms); }

void hv_vm_touch_button(int down) { hv_xhci_touch_button(board.usb, down); }

int hv_vm_pointer(int *x, int *y) {
    HvPvgLite *pvg = atomic_load_explicit(&display_pvg, memory_order_acquire);
    const uint8_t *page = pvg ? hv_pvg_lite_display_page(pvg) : NULL;
    if (!page) return -1;
    uint32_t at = *(const volatile uint32_t *)(page + 0xe00);
    if (at == 0xffffffff) return -1;
    *x = (int)(at & 0xffff), *y = (int)(at >> 16);
    return 0;
}

int hv_vm_snapshot(uint8_t *bgra, int width, int height) {
    HvPvgLite *pvg = atomic_load_explicit(&display_pvg, memory_order_acquire);
    if (!pvg || width <= 0 || height <= 0) return -1;
    return hv_pvg_lite_snapshot(pvg, bgra, (uint32_t)width, (uint32_t)height);
}
