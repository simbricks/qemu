#include "qemu/osdep.h"
#include "hw/misc/simbricks_helper.h"
#include "hw/core/cpu.h"
#include "exec/cpu-common.h"
#include "system/cpus.h"
#include "exec/icount.h"

/* Thread-local storage guarantees safety across multiple vCPUs */
static __thread uintptr_t simbricks_current_retaddr = 0;

void simbricks_set_tcg_retaddr(uintptr_t retaddr) {
    simbricks_current_retaddr = retaddr;
}

uintptr_t simbricks_get_tcg_retaddr(void) {
    return simbricks_current_retaddr;
}

G_NORETURN void simbricks_suspend_cpu(CPUState *cpu) {
    assert(cpu);

    cpu->halted = 1;
    cpu->exception_index = EXCP_HALTED;

    uintptr_t retaddr = simbricks_get_tcg_retaddr();

    /* The longjmp below skips the caller's simbricks_set_tcg_retaddr(0), so
     * clear it here; otherwise a later non-TCG access would unwind to a stale
     * return address. */
    simbricks_set_tcg_retaddr(0);

    if (retaddr != 0) {
        /* Safely syncs guest state up to the exact instruction boundary */
        cpu_loop_exit_restore(cpu, retaddr);
    } else {
        cpu_loop_exit(cpu);
    }
}

void simbricks_resume_cpu(CPUState *cpu) {
    assert(cpu);
    cpu->halted = 0;
    cpu->exception_index = -1;
}

/******************************************************************************/
/* Per-vCPU instruction identity */

/* Indexed by vCPU, not __thread: with icount one host thread runs all vCPUs
 * round-robin, and only that thread reads and writes these. */
static uint64_t *simbricks_insns;
static unsigned simbricks_insns_len;

void simbricks_insn_counter_init(unsigned ncpus) {
    if (!simbricks_insns) {
        simbricks_insns = g_new0(uint64_t, ncpus);
        simbricks_insns_len = ncpus;
    }
    assert(ncpus <= simbricks_insns_len);
}

void simbricks_account_insns(CPUState *cpu, int64_t executed) {
    if (simbricks_insns && cpu->cpu_index >= 0 && (unsigned) cpu->cpu_index < simbricks_insns_len) {
        /* modulo 2^64, so a negative delta (after an unwind) subtracts */
        simbricks_insns[cpu->cpu_index] += executed;
    }
}

uint64_t simbricks_insn_id(CPUState *cpu) {
    assert(cpu && cpu == current_cpu && cpu->cpu_index >= 0 &&
           (unsigned) cpu->cpu_index < simbricks_insns_len);

    /* accounts what current_cpu executed so far (simbricks_account_insns) */
    icount_get_raw();
    return simbricks_insns[cpu->cpu_index];
}
