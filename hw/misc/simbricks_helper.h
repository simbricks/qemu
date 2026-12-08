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
 * TCG Return Address Tracking
 *
 * During synchronous MMIO operations, we must violently exit the TCG execution loop
 * to wait for the simulator. To prevent guest register corruption,
 * we capture the exact host assembly instruction pointer (retaddr / ra) right
 * before the memory dispatch occurs.
 *
 * These functions safely stash and retrieve this state using thread-local
 * storage (__thread) to guarantee thread safety across multiple vCPUs.
 *
 * For their usage see the functions 'int_st_mmio_leN' (called before mmio
 * write) and 'int_ld_mmio_beN' (called before mmio read) in
 * accel/tcg/cputlb.c, and simbricks_mmio_load/store() below.
 */

/* Captures the active TCG JIT host return address for the current vCPU thread. */
void simbricks_set_tcg_retaddr(uintptr_t retaddr);

/* Retrieves the active TCG JIT host return address for the current vCPU thread. */
uintptr_t simbricks_get_tcg_retaddr(void);


/**
 * Unified CPU Suspend / Resume Wrappers
 */

/**
 * simbricks_suspend_cpu() - Safely pauses a vCPU mid-instruction.
 *
 * Places the CPU into QEMU's internal pseudo-halted state (EXCP_HALTED) so time
 * can natively advance without injecting guest OS faults.
 *
 * It consumes the saved TCG return address to natively unwind and synchronize
 * the guest OS registers before yielding control to the main loop.
 *
 * Does not return: it longjmps back into the vCPU loop, which re-executes the
 * guest instruction once the CPU is resumed.
 *
 * @cpu: The vCPU thread to suspend.
 */
G_NORETURN void simbricks_suspend_cpu(CPUState *cpu);

/**
 * simbricks_resume_cpu() - Wakes a suspended vCPU.
 *
 * Clears the artificial halted state and wipes the pseudo-exception, ensuring
 * the TCG engine boots up completely clean.
 *
 * @cpu: The vCPU thread to resume.
 */
void simbricks_resume_cpu(CPUState *cpu);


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

/* Allocate zeroed counters for vCPUs with cpu_index < ncpus. The first call
 * allocates; later calls (one per sync-mode device) must not need more. */
void simbricks_insn_counter_init(unsigned ncpus);

/* Called from icount_update_locked() with this vCPU's newly executed
 * instructions (negative after an unwind). No-op before init. */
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
 * Implemented in simbricks_pci.c. The values follow cputlb's conventions (see
 * do_ld_mmio_beN() and do_st_mmio_leN() in accel/tcg/cputlb.c).
 */

/* Load @size (1..16) bytes at @off in @mr. On success *ret holds @ret_be's
 * 8 bytes (what earlier pages of the access loaded), followed by the loaded
 * bytes, as a big-endian number cut to its last 16 bytes. */
bool simbricks_mmio_load(MemoryRegion *mr, hwaddr off, unsigned size,
                         uint64_t ret_be, Int128 *ret, uintptr_t ra);

/* Store the first @size (1..16) bytes of @val_le (little-endian, i.e. in
 * address order) at @off in @mr. On success *rest holds the next 8 bytes of
 * @val_le: what is left to store on the next page. */
bool simbricks_mmio_store(MemoryRegion *mr, hwaddr off, unsigned size,
                          Int128 val_le, uint64_t *rest, uintptr_t ra);

#endif /* SIMBRICKS_HELPER_H */
