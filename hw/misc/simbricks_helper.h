#ifndef SIMBRICKS_HELPER_H
#define SIMBRICKS_HELPER_H

#include "qemu/osdep.h"
#include "qemu/int128.h"
#include "exec/hwaddr.h"

/*
 * SimBricks TCG Synchronization Helpers to bridge QEMU's Tiny Code Generator
 * (TCG) execution engine with SimBricks' synchronous, lockstep MMIO
 * requirements.
 */

/**
 * Per-vCPU state (sync mode)
 */

/* Allocate the per-vCPU state (park state, instruction count) for vCPUs with
 * cpu_index < ncpus. The first call allocates; later calls (one per sync-mode
 * device) must not need more. vCPUs without state count as never parked. */
void simbricks_cpus_init(unsigned ncpus);


/**
 * Parking a vCPU in the middle of an instruction (sync mode)
 *
 * A device read in sync mode completes only when the device simulator replies,
 * later in simulated time. Until then the vCPU is parked: halted, and unwound
 * to the start of the instruction. Once the reply is there it is resumed and
 * re-executes the instruction, which now gets the reply (simbricks_pci.c).
 *
 * Like a real CPU stalled on a load, a parked vCPU takes no interrupts:
 * - nothing but simbricks_resume_cpu() wakes it, and it counts as idle, so
 *   icount advances virtual time to the reply;
 * - once resumed, it re-executes the instruction before it takes any
 *   interrupt that came meanwhile.
 * This is done in QEMU's generic vCPU loop (the hooks below), so it holds for
 * every target.
 */

/* Park @cpu (current_cpu, during a device access by the guest instruction at
 * TCG host return address @ra, which must not be 0) and unwind it to the start
 * of the instruction. Does not return. */
G_NORETURN void simbricks_suspend_cpu(CPUState *cpu, uintptr_t ra);

/* Let a parked @cpu run again. Does nothing if @cpu isn't parked: it was reset
 * meanwhile, and the late reply must not wake it. Call with the BQL held. */
void simbricks_resume_cpu(CPUState *cpu);

typedef enum SimbricksCpuState {
    SIMBRICKS_CPU_RUNNING,      /* not parked */
    SIMBRICKS_CPU_PARKED,       /* halted until simbricks_resume_cpu() */
    SIMBRICKS_CPU_RESUMED,      /* still halted, must re-execute the
                                 * instruction next */
} SimbricksCpuState;

/* For cpu_handle_halt() (accel/tcg/cpu-exec.c) and cpu_thread_is_idle()
 * (system/cpus.c). Safe without the BQL. */
SimbricksCpuState simbricks_cpu_state(CPUState *cpu);

/* End @cpu's park, whatever its state. Called by @cpu's own thread or with the
 * BQL held:
 * - cpu_handle_halt(): a resumed @cpu leaves the halt to re-execute the
 *   instruction;
 * - cpu_exec_reset_hold() (system/cpus.c): a CPU reset ends a park, so a late
 *   reply finds @cpu not parked and doesn't wake it. */
void simbricks_cpu_unpark(CPUState *cpu);


/**
 * Per-vCPU instruction identity
 *
 * In sync mode a device read suspends the vCPU and re-executes the whole guest
 * instruction once the reply is there. To serve the retried instruction from
 * the replies it already received, without ever serving a later instruction
 * from them, the adapter needs to know whether two accesses belong to the same
 * dynamic instruction.
 *
 * We count retired instructions per vCPU from icount's accounting. Under icount
 * an MMIO access is always the last instruction of its TB, and unwinding the
 * TB on suspend un-counts the unfinished instruction, so a retry observes the
 * same count while any later instruction observes a larger one. QEMU itself
 * only keeps a global count, which other vCPUs advance while one is parked.
 */

/* Called from icount_update_locked() with this vCPU's newly executed
 * instructions (negative after an unwind). No-op for vCPUs without state. */
void simbricks_account_insns(CPUState *cpu, int64_t executed);

/* ID of the guest instruction @cpu is executing: its retired-instruction count,
 * which includes that instruction. The same on every retry of the instruction,
 * larger for every later one. Brings the count up to date itself.
 * @cpu must be current_cpu, and the call must come from one of its MMIO
 * accesses: icount_get_raw() only brings current_cpu's count up to date, and
 * requires that I/O is allowed. */
uint64_t simbricks_insn_id(CPUState *cpu);


/**
 * Whole MMIO accesses (sync mode)
 *
 * The CPU normally reaches a device register through QEMU's memory API: cputlb
 * splits each guest load/store into naturally aligned pieces of at most 8 bytes
 * and passes each piece to memory_region_dispatch_read/write(), which calls the
 * region's MemoryRegionOps .read/.write. Accesses that do not come from the CPU
 * (DMA from other devices, gdbstub, monitor) take the same path.
 *
 * For SimBricks BARs in sync mode, cputlb calls the two functions below
 * instead, before it splits. So the device sees each guest access whole, as
 * one transaction like on real hardware: up to 16 bytes, possibly misaligned.
 * An access that crosses a page is still one access per page. For any other
 * region, in unsync mode and for dummy BARs they return false, and cputlb takes
 * its usual path.
 *
 * In sync mode these are the only way a guest load or store reaches a BAR. A
 * BAR access through MemoryRegionOps is not one, cannot wait for the device
 * simulator, and stops QEMU with an error (simbricks_pci.c).
 *
 * Implemented in simbricks_pci.c. The values follow cputlb's conventions (see
 * do_ld_mmio_beN() and do_st_mmio_leN() in accel/tcg/cputlb.c).
 */

/* Load @size (1..16) bytes at @off in @mr. On success *ret holds @ret_be's
 * 8 bytes (what earlier pages of the access loaded), followed by the loaded
 * bytes, as a big-endian number cut to its last 16 bytes. @ra is the TCG host
 * return address the vCPU is parked and unwound to while the device replies;
 * a load without one (0) stops QEMU with an error. */
bool simbricks_mmio_load(MemoryRegion *mr, hwaddr off, unsigned size,
                         uint64_t ret_be, Int128 *ret, uintptr_t ra);

/* Store the first @size (1..16) bytes of @val_le (little-endian, i.e. in
 * address order) at @off in @mr. On success *rest holds the next 8 bytes of
 * @val_le: what is left to store on the next page. */
bool simbricks_mmio_store(MemoryRegion *mr, hwaddr off, unsigned size,
                          Int128 val_le, uint64_t *rest);

#endif /* SIMBRICKS_HELPER_H */
