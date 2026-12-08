#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "hw/misc/simbricks_helper.h"
#include "hw/core/cpu.h"
#include "exec/cpu-common.h"
#include "system/cpus.h"
#include "exec/icount.h"

/******************************************************************************/
/* Per-vCPU state */

typedef struct SimbricksCpu {
    /* Retired instructions. Only the vCPU thread reads and writes it. */
    uint64_t insns;
    /* Written with the BQL held or by the vCPU's own thread, read by the vCPU
     * thread without the BQL. The reply the vCPU waits for is published by
     * the BQL, under which simbricks_sync_read() reads it, so plain atomics
     * suffice. */
    SimbricksCpuState state;
} SimbricksCpu;

/* Indexed by vCPU, not __thread: with icount one host thread runs all vCPUs
 * round-robin. Allocated when the first sync-mode device connects. */
static SimbricksCpu *simbricks_cpus;
static unsigned simbricks_cpus_len;

void simbricks_cpus_init(unsigned ncpus) {
    if (!simbricks_cpus) {
        simbricks_cpus = g_new(SimbricksCpu, ncpus);
        for (unsigned i = 0; i < ncpus; i++) {
            simbricks_cpus[i] = (SimbricksCpu) {
                .insns = 0,
                .state = SIMBRICKS_CPU_RUNNING,
            };
        }
        simbricks_cpus_len = ncpus;
    }
    assert(ncpus <= simbricks_cpus_len);
}

/* @cpu's state, or NULL if it has none (no sync-mode device, or a vCPU added
 * later) */
static SimbricksCpu *simbricks_cpu(CPUState *cpu) {
    if (!simbricks_cpus || cpu->cpu_index < 0 ||
        (unsigned) cpu->cpu_index >= simbricks_cpus_len) {
        return NULL;
    }
    return &simbricks_cpus[cpu->cpu_index];
}

/******************************************************************************/
/* Parking a vCPU in the middle of an instruction */

G_NORETURN void simbricks_suspend_cpu(CPUState *cpu, uintptr_t ra) {
    SimbricksCpu *c = simbricks_cpu(cpu);

    assert(c && cpu == current_cpu && ra);

    qatomic_set(&c->state, SIMBRICKS_CPU_PARKED);
    cpu->halted = 1;
    cpu->exception_index = EXCP_HALTED;

    /* back to the start of the instruction, with guest state synced to it */
    cpu_loop_exit_restore(cpu, ra);
}

void simbricks_resume_cpu(CPUState *cpu) {
    SimbricksCpu *c = simbricks_cpu(cpu);

    if (c && qatomic_read(&c->state) == SIMBRICKS_CPU_PARKED) {
        qatomic_set(&c->state, SIMBRICKS_CPU_RESUMED);
        /* the round-robin thread may be sleeping because all vCPUs were idle */
        qemu_cpu_kick(cpu);
    }
}

SimbricksCpuState simbricks_cpu_state(CPUState *cpu) {
    SimbricksCpu *c = simbricks_cpu(cpu);

    return c ? qatomic_read(&c->state) : SIMBRICKS_CPU_RUNNING;
}

void simbricks_cpu_unpark(CPUState *cpu) {
    SimbricksCpu *c = simbricks_cpu(cpu);

    if (c) {
        qatomic_set(&c->state, SIMBRICKS_CPU_RUNNING);
    }
}

/******************************************************************************/
/* Per-vCPU instruction identity */

void simbricks_account_insns(CPUState *cpu, int64_t executed) {
    SimbricksCpu *c = simbricks_cpu(cpu);

    if (c) {
        /* modulo 2^64, so a negative delta (after an unwind) subtracts */
        c->insns += executed;
    }
}

uint64_t simbricks_insn_id(CPUState *cpu) {
    SimbricksCpu *c = simbricks_cpu(cpu);

    assert(c && cpu == current_cpu);

    /* accounts what current_cpu executed so far (simbricks_account_insns) */
    icount_get_raw();
    return c->insns;
}
