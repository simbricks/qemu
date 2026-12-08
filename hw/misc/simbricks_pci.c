/*
 * Co-simulation PCI device
 *
 * Copyright (c) 2020-2022 Max Planck Institute for Software Systems
 * Copyright (c) 2020-2022 National University of Singapore
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#include "assert.h"
#include "qemu/osdep.h"
#include "qemu/units.h"
#include "hw/pci/pci.h"
#include "hw/core/qdev-properties.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/pci/pcie.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h" /* iothread mutex */
#include "qemu/module.h"
#include "chardev/char-fe.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "system/cpus.h"
#include "hw/core/cpu.h"
#include "exec/cpu-common.h"
#include "exec/icount.h"
#include "qemu/bswap.h"

#include "hw/misc/simbricks_helper.h"

#include <simbricks/pcie/if.h>

//#define DEBUG_PRINTS

#define SIMBRICKS_CLOCK QEMU_CLOCK_VIRTUAL

#define TYPE_PCI_SIMBRICKS_DEVICE "simbricks-pci"
#define SIMBRICKS_PCI(obj) \
    OBJECT_CHECK(SimbricksPciState, obj, TYPE_PCI_SIMBRICKS_DEVICE)
#define SIMBRICKS_PCI_CLASS(klass) \
    OBJECT_CLASS_CHECK(SimbricksPciClass, klass, TYPE_PCI_SIMBRICKS_DEVICE)
#define SIMBRICKS_PCI_GET_CLASS(obj) \
    OBJECT_GET_CLASS(SimbricksPciClass, obj, TYPE_PCI_SIMBRICKS_DEVICE)

typedef struct SimbricksPciBarInfo {
    struct SimbricksPciState *simbricks;
    uint8_t index;
    bool is_io;
    bool is_dummy;
} SimbricksPciBarInfo;

/* Most device reads one guest instruction may need in sync mode; see
 * "Replaying the reads of an instruction" below. */
#define SIMBRICKS_INSN_READS 4
#define SIMBRICKS_MAX_ACCESS 16

/* A device read of the current instruction, with its reply (sync mode). */
typedef struct SimbricksPciInsnRead {
    uint64_t addr;
    uint8_t bar;
    uint8_t size;
    uint8_t data[SIMBRICKS_MAX_ACCESS];
} SimbricksPciInsnRead;

/* The device reads of a vCPU's current instruction (sync mode); see
 * "Replaying the reads of an instruction" below. */
typedef struct SimbricksPciInsnReads {
    uint64_t id;            /* the instruction they belong to (if n > 0) */
    unsigned n;             /* reads the instruction issued so far: e[0..n) */
    unsigned pos;           /* how many of them the current attempt got */
    SimbricksPciInsnRead e[SIMBRICKS_INSN_READS];
} SimbricksPciInsnReads;

typedef struct SimbricksPciRequest {
    CPUState *cpu;          /* CPU associated with this request */
    QemuCond cond;
    uint64_t addr;
    uint8_t bar;
    uint64_t value;         /* value read/to be written */
    unsigned size;
    bool processing;        /* a read of this CPU is in flight */
    SimbricksPciInsnReads insn;     /* sync mode */
} SimbricksPciRequest;

typedef struct SimbricksPciState {
    PCIDevice pdev;

    QemuThread thread;
    volatile bool stopping;

    /* config parameters */
    char *socket_path;      /* path to ux socket to connect to */
    uint64_t pci_latency;
    uint64_t sync_period;
    bool pcie;              /* expose a PCI Express capability */

    MemoryRegion mmio_bars[6];
    SimbricksPciBarInfo bar_info[6];

    struct SimbricksPcieIf pcieif;
    struct SimbricksProtoPcieDevIntro dev_intro;

    bool sync_ts_bumped;

    /* communication bewteen main io thread and worker thread
     * (protected by thr_mutex). */
    size_t reqs_len;
    SimbricksPciRequest *reqs;

    /* timers for synchronization etc. */
    bool sync;
    int sync_mode;
    int64_t ts_base;
    QEMUTimer *timer_dummy;
    QEMUTimer *timer_sync;
    QEMUTimer *timer_poll;

    struct SimbricksPciState *next_simbricks;
} SimbricksPciState;

typedef struct SimbricksPciClass {
    PCIDeviceClass parent_class;
    /* Chained to set cap_present after properties are applied, but before
     * pci_qdev_realize() sizes the config space (as virtio-pci does). */
    DeviceRealize parent_dc_realize;
} SimbricksPciClass;

static SimbricksPciState *simbricks_all = NULL;
void simbricks_cleanup(void);

static void panic(const char *msg, ...) G_GNUC_PRINTF(1, 2) __attribute__((noreturn));

static void panic(const char *msg, ...)
{
    va_list ap;

    va_start(ap, msg);
    error_vreport(msg, ap);
    va_end(ap);

    abort();
}

/******************************************************************************/
/* Sync mode: replaying the reads of an instruction */

/*
 * In sync mode the vCPU must not run ahead of the device, so a device read
 * cannot simply block. It sends the read, parks the vCPU and unwinds it to the
 * start of the guest instruction. Once the reply has arrived, the instruction
 * runs again from its start (simbricks_sync_read, simbricks_comm_d2h_rcomp).
 *
 * One instruction may read the device several times, and every run of it (an
 * "attempt") issues its reads again. So each vCPU keeps the reads of its
 * current instruction, with their replies, in req->insn:
 *
 *   e[0..n)  the reads the instruction issued so far, in order
 *   pos      how many of them the current attempt has been given
 *   id       the instruction (simbricks_insn_id()); a new one empties the list
 *
 * Example: vmovdqu ymm0, [bar + 0x100] is two 16-byte loads.
 *
 *   attempt 1  0x100: not stored              -> add, send, park
 *                                                e = [0x100*]
 *   attempt 2  0x100: e[0], replay (pos 1)
 *              0x110: not stored              -> add, send, park
 *                                                e = [0x100, 0x110*]
 *   attempt 3  0x100: e[0], replay (pos 1)
 *              0x110: e[1], replay (pos 2)    -> the instruction retires
 *
 *   (* = reply outstanding; parking rewinds pos to 0)
 *
 * The device sees each read once. A parked vCPU takes no interrupts, so each
 * attempt directly follows the previous one (simbricks_helper.h). The next
 * instruction has a different id, so its first read empties the list: a
 * polling loop gets a fresh value from the device on every iteration.
 *
 * A retry may skip reads whose result the instruction has already written to
 * CPU state. QEMU's gathers (vpgather*) store each element and clear its mask
 * bit as they go, as x86 does, so a restarted gather loads only the remaining
 * elements. Entries an attempt skipped are dropped:
 *
 *   attempt 2  elem 0, 0x400: e[0], replay (pos 1)
 *              elem 1, 0x404: not stored      -> add, send, park
 *                                                e = [0x400, 0x404*]
 *   attempt 3  elem 0: skipped (mask bit clear)
 *              elem 1, 0x404: e[1]; drop e[0], replay (pos 1)
 *                                                e = [0x404]
 *              elem 2, 0x408: not stored      -> add, send, park
 *                                                e = [0x404, 0x408*]
 *
 * Why SIMBRICKS_INSN_READS = 4: loads reach the device whole (see
 * simbricks_mmio_load), so a load is one entry, two if it crosses a page. A
 * ymm load needs 2 (3 if it crosses a page), cmps 2 (4 if both operands
 * cross), a gather holds at most two elements at a time (4 if both cross).
 * QEMU's masked loads (vpmaskmov) load the whole operand. Instructions that
 * read more (frstor, fxrstor, xrstor from a BAR) stop QEMU with an error.
 */

/* A new instruction starts with an empty list. */
static void insn_reads_start(SimbricksPciInsnReads *r, uint64_t id)
{
    if (id != r->id) {
        r->id = id;
        r->n = 0;
        r->pos = 0;
    }
}

/* The stored read, if an earlier attempt issued it, else NULL. Entries before
 * it were skipped by this attempt and are dropped. */
static const SimbricksPciInsnRead *insn_reads_replay(SimbricksPciInsnReads *r,
                                                     uint8_t bar, hwaddr addr,
                                                     unsigned size)
{
    unsigned i;

    for (i = r->pos; i < r->n; i++) {
        if (r->e[i].bar == bar && r->e[i].addr == addr &&
            r->e[i].size == size) {
            break;
        }
    }
    if (i == r->n) {
        return NULL;
    }

    if (i > r->pos) {
        /* drop the skipped entries e[pos..i) */
        memmove(&r->e[r->pos], &r->e[i], (r->n - i) * sizeof(r->e[0]));
        r->n -= i - r->pos;
    }
    return &r->e[r->pos++];
}

/* Record a read no earlier attempt issued. The entries this attempt was not
 * given belong to a path it did not take and are dropped. */
static void insn_reads_add(SimbricksPciInsnReads *r, uint8_t bar, hwaddr addr,
                           unsigned size)
{
    SimbricksPciInsnRead *e;

    r->n = r->pos;
    if (r->n == SIMBRICKS_INSN_READS) {
        panic("simbricks: a guest instruction needs more than %d device reads "
              "(bar %u, offset 0x%" HWADDR_PRIx ", size %u); "
              "raise SIMBRICKS_INSN_READS", SIMBRICKS_INSN_READS, bar, addr,
              size);
    }

    e = &r->e[r->n++];
    e->addr = addr;
    e->bar = bar;
    e->size = size;
}

/* The read whose reply is outstanding: the last one added. */
static SimbricksPciInsnRead *insn_reads_pending(SimbricksPciInsnReads *r)
{
    assert(r->n > 0);
    return &r->e[r->n - 1];
}

/* A new attempt is given the stored reads from the start again. */
static void insn_reads_rewind(SimbricksPciInsnReads *r)
{
    r->pos = 0;
}

static inline uint64_t ts_to_proto(SimbricksPciState *simbricks,
                                   int64_t qemu_ts)
{
    return (qemu_ts - simbricks->ts_base) * 1000;
}

static inline int64_t ts_from_proto(SimbricksPciState *simbricks,
                                    uint64_t proto_ts)
{
    return (proto_ts / 1000) + simbricks->ts_base;
}

static inline volatile union SimbricksProtoPcieH2D *simbricks_comm_h2d_alloc(
        SimbricksPciState *simbricks,
        uint64_t ts)
{
    volatile union SimbricksProtoPcieH2D *msg;
    while (!(msg = SimbricksPcieIfH2DOutAlloc(&simbricks->pcieif,
                                              ts_to_proto(simbricks, ts))));

    // whenever we send a message, we need to reschedule our sync timer
    simbricks->sync_ts_bumped = true;
    return msg;
}

/******************************************************************************/
/* Worker thread */

static void simbricks_comm_d2h_dma_read(
        SimbricksPciState *simbricks,
        int64_t ts,
        volatile struct SimbricksProtoPcieD2HRead *read)
{
    volatile union SimbricksProtoPcieH2D *h2d;
    volatile struct SimbricksProtoPcieH2DReadcomp *rc;

    /* allocate completion */
    h2d = simbricks_comm_h2d_alloc(simbricks, ts);
    rc = &h2d->readcomp;

    assert(read->len <=
        SimbricksPcieIfH2DOutMsgLen(&simbricks->pcieif) - sizeof (*rc));

    /* perform dma read */
    pci_dma_read(&simbricks->pdev, read->offset, (void *) rc->data, read->len);

    /* return completion */
    rc->req_id = read->req_id;
    SimbricksPcieIfH2DOutSend(&simbricks->pcieif, h2d,
        SIMBRICKS_PROTO_PCIE_H2D_MSG_READCOMP);
}

static void simbricks_comm_d2h_dma_write(
        SimbricksPciState *simbricks,
        int64_t ts,
        volatile struct SimbricksProtoPcieD2HWrite *write)
{
    volatile union SimbricksProtoPcieH2D *h2d;
    volatile struct SimbricksProtoPcieH2DWritecomp *wc;

    /* allocate completion */
    h2d = simbricks_comm_h2d_alloc(simbricks, ts);
    wc = &h2d->writecomp;

    /* perform dma write */
    pci_dma_write(&simbricks->pdev, write->offset, (void *) write->data,
            write->len);

    /* return completion */
    wc->req_id = write->req_id;
    SimbricksPcieIfH2DOutSend(&simbricks->pcieif, h2d,
        SIMBRICKS_PROTO_PCIE_H2D_MSG_WRITECOMP);
}

static void simbricks_comm_d2h_interrupt(SimbricksPciState *simbricks,
        volatile struct SimbricksProtoPcieD2HInterrupt *interrupt)
{
    if (interrupt->inttype == SIMBRICKS_PROTO_PCIE_INT_MSI) {
        if (interrupt->vector >= 32) {
            warn_report("simbricks_comm_d2h_interrupt: invalid MSI vector (%u)",
                    interrupt->vector);
            return;
        }
        msi_notify(&simbricks->pdev, interrupt->vector);
    } else if (interrupt->inttype == SIMBRICKS_PROTO_PCIE_INT_MSIX) {
        if (interrupt->vector >= simbricks->dev_intro.pci_msix_nvecs) {
            warn_report("simbricks_comm_d2h_interrupt: invalid MSI-X vector "
                        "(%u)", interrupt->vector);
            return;
        }
        msix_notify(&simbricks->pdev, interrupt->vector);
    } else if (interrupt->inttype == SIMBRICKS_PROTO_PCIE_INT_LEGACY_HI) {
        pci_irq_assert(&simbricks->pdev);
    } else if (interrupt->inttype == SIMBRICKS_PROTO_PCIE_INT_LEGACY_LO) {
        pci_irq_deassert(&simbricks->pdev);
    } else {
        warn_report("simbricks_comm_d2h_interrupt: not yet implented int type "
                    "(%u) TODO", interrupt->inttype);
    }
}

static void simbricks_comm_d2h_rcomp(SimbricksPciState *simbricks,
                                     uint64_t cur_ts,
                                     uint64_t req_id,
                                     const void *data)
{
    SimbricksPciRequest *req;
    CPUState *cpu;

    if (req_id >= simbricks->reqs_len) {
        panic("simbricks_comm_d2h_rcomp: invalid request id %" PRIu64,
              req_id);
    }
    req = simbricks->reqs + req_id;

    if (!req->processing) {
        panic("simbricks_comm_d2h_rcomp: no request currently processing");
    }

    if (simbricks->sync) {
        SimbricksPciInsnRead *rd = insn_reads_pending(&req->insn);

        memcpy(rd->data, data, rd->size);
        req->processing = false;

        cpu = req->cpu;

#ifdef DEBUG_PRINTS
        warn_report("simbricks_comm_d2h_rcomp: kicking cpu %lu ts=%lu",
                req_id, cur_ts);
#endif

        simbricks_resume_cpu(cpu);
    } else {
        /* copy read value from message */
        req->value = 0;
        memcpy(&req->value, data, req->size);

        req->processing = false;

        qemu_cond_broadcast(&req->cond);
    }
}

/* process and complete message */
static void simbricks_comm_d2h_process(
        SimbricksPciState *simbricks,
        int64_t ts,
        volatile union SimbricksProtoPcieD2H *msg)
{
    uint8_t type;

    type = SimbricksPcieIfD2HInType(&simbricks->pcieif, msg);
#ifdef DEBUG_PRINTS
    warn_report("simbricks_comm_d2h_process: ts=%ld type=%u", ts, type);
#endif

    switch (type) {
        case SIMBRICKS_PROTO_MSG_TYPE_SYNC:
            /* nop */
            break;

        case SIMBRICKS_PROTO_PCIE_D2H_MSG_READ:
            simbricks_comm_d2h_dma_read(simbricks, ts, &msg->read);
            break;

        case SIMBRICKS_PROTO_PCIE_D2H_MSG_WRITE:
            simbricks_comm_d2h_dma_write(simbricks, ts, &msg->write);
            break;

        case SIMBRICKS_PROTO_PCIE_D2H_MSG_INTERRUPT:
            simbricks_comm_d2h_interrupt(simbricks, &msg->interrupt);
            break;

        case SIMBRICKS_PROTO_PCIE_D2H_MSG_READCOMP:
            simbricks_comm_d2h_rcomp(simbricks, ts, msg->readcomp.req_id,
                    (void *) msg->readcomp.data);
            break;

        case SIMBRICKS_PROTO_PCIE_D2H_MSG_WRITECOMP:
            /* we treat writes as posted, so nothing we need to do here */
            break;

        default:
            panic("simbricks_comm_poll_d2h: unhandled type");
    }

    SimbricksPcieIfD2HInDone(&simbricks->pcieif, msg);
}

static void simbricks_timer_dummy(void *data)
{
}

static void simbricks_timer_poll(void *data)
{
    SimbricksPciState *simbricks = data;
    volatile union SimbricksProtoPcieD2H *msg;
    volatile union SimbricksProtoPcieD2H *next_msg;
    int64_t cur_ts, next_ts, proto_ts;

    cur_ts = qemu_clock_get_ns(SIMBRICKS_CLOCK);
    proto_ts = ts_to_proto(simbricks, cur_ts + 1); // + 1 to avoid getting stuck
                                                   // on off by ones due to of
                                                   // rounding
#ifdef DEBUG_PRINTS
    uint64_t poll_ts = SimbricksPcieIfD2HInTimestamp(&simbricks->pcieif);
    if (proto_ts > poll_ts + 1 || proto_ts < poll_ts)
        warn_report("simbricks_timer_poll: expected_ts=%lu cur_ts=%lu",
                    poll_ts, cur_ts);
    warn_report("simbricks_timer_poll: ts=%ld sync_ts=%ld", cur_ts,
                timer_expire_time_ns(simbricks->timer_sync));
#endif

    /* poll until we have a message (should not usually spin) */
    do {
        msg = SimbricksPcieIfD2HInPoll(&simbricks->pcieif, proto_ts);
    } while (msg == NULL);

    /* wait for next message so we know its timestamp and when to schedule the
     * timer. */
    do {
        next_msg = SimbricksPcieIfD2HInPeek(&simbricks->pcieif, proto_ts);
        next_ts = SimbricksPcieIfD2HInTimestamp(&simbricks->pcieif);
    } while (!next_msg && next_ts <= proto_ts);

    /* set timer for next message */
    /* we need to do this before actually processing the message, in order to
     * have a timer set to prevent the clock from running away from us. We set a
     * dummy timer with the current ts to prevent the clock from jumping */
    timer_mod_ns(simbricks->timer_dummy, cur_ts);
    timer_mod_ns(simbricks->timer_poll, ts_from_proto(simbricks, next_ts));
    if (simbricks->sync_ts_bumped) {
        timer_mod_ns(simbricks->timer_sync,
            ts_from_proto(simbricks,
                SimbricksBaseIfOutNextSync(&simbricks->pcieif.base)));
        simbricks->sync_ts_bumped = false;
    }

    /* now process the message */
    simbricks_comm_d2h_process(simbricks, cur_ts, msg);

#ifdef DEBUG_PRINTS
    int64_t now_ts = qemu_clock_get_ns(SIMBRICKS_CLOCK);
    if (cur_ts != now_ts)
        warn_report("simbricks_timer_poll: time advanced from %lu to %lu",
                    cur_ts, now_ts);

    warn_report("simbricks_timer_poll: done, next=%ld", next_ts);
#endif
}

static void simbricks_timer_sync(void *data)
{
    SimbricksPciState *simbricks = data;
    int64_t cur_ts;
    uint64_t proto_ts;

    cur_ts = qemu_clock_get_ns(SIMBRICKS_CLOCK);
    proto_ts = ts_to_proto(simbricks, cur_ts);

#ifdef DEBUG_PRINTS
    uint64_t sync_ts = SimbricksPcieIfH2DOutNextSync(&simbricks->pcieif);
    if (proto_ts > sync_ts + 1)
        warn_report("simbricks_timer_sync: expected_ts=%lu cur_ts=%lu",
                    sync_ts, proto_ts);

    warn_report("simbricks_timer_sync: ts=%lu pts=%lu npts=%lu", cur_ts,
            proto_ts, sync_ts);
#endif

    while (SimbricksPcieIfH2DOutSync(&simbricks->pcieif, proto_ts));

#ifdef DEBUG_PRINTS
    int64_t now_ts = qemu_clock_get_ns(SIMBRICKS_CLOCK);
    if (cur_ts != now_ts)
        warn_report("simbricks_timer_poll: time advanced from %lu to %lu",
                    cur_ts, now_ts);
#endif
    uint64_t next_sync_pts = SimbricksPcieIfH2DOutNextSync(&simbricks->pcieif);
    uint64_t next_sync_ts = ts_from_proto(simbricks, next_sync_pts);
#ifdef DEBUG_PRINTS
    warn_report("simbricks_timer_sync: next pts=%lu ts=%lu", next_sync_pts,
        next_sync_ts);
#endif
    timer_mod_ns(simbricks->timer_sync, next_sync_ts);
}

static void *simbricks_poll_thread(void *opaque)
{
    SimbricksPciState *simbricks = opaque;
    volatile union SimbricksProtoPcieD2H *msg;

    assert(!simbricks->sync);

    while (!simbricks->stopping) {
        msg = SimbricksPcieIfD2HInPoll(&simbricks->pcieif, 0);
        if (!msg)
            continue;

        /* actually process the operation. this needs to be done with the I/O
         * lock held. */
        bql_lock();
        simbricks_comm_d2h_process(simbricks, 0, msg);
        bql_unlock();
    }

    return NULL;
}

/******************************************************************************/
/* MMIO interface */

static SimbricksPciRequest *simbricks_cpu_req(SimbricksPciState *simbricks,
                                              CPUState *cpu)
{
    SimbricksPciRequest *req;

    assert(simbricks->reqs_len > cpu->cpu_index);
    req = simbricks->reqs + cpu->cpu_index;
    assert(req->cpu == cpu);
    return req;
}

static void simbricks_send_read(SimbricksPciState *simbricks, int64_t ts,
                                uint64_t req_id, uint8_t bar, hwaddr addr,
                                unsigned size)
{
    volatile union SimbricksProtoPcieH2D *msg;
    volatile struct SimbricksProtoPcieH2DRead *read;

    /* allocate host-to-device queue entry */
    msg = simbricks_comm_h2d_alloc(simbricks, ts);

    read = &msg->read;
    read->req_id = req_id;
    read->offset = addr;
    read->len = size;
    read->bar = bar;

    SimbricksPcieIfH2DOutSend(&simbricks->pcieif, msg,
        SIMBRICKS_PROTO_PCIE_H2D_MSG_READ);

#ifdef DEBUG_PRINTS
    warn_report("simbricks: read (%lu) bar=%u addr=%lx size=%x", ts, bar,
                addr, size);
#endif
}

/* writes are posted: we don't wait for the completion */
static void simbricks_send_write(SimbricksPciState *simbricks, int64_t ts,
                                 uint64_t req_id, uint8_t bar, hwaddr addr,
                                 unsigned size, const void *data)
{
    volatile union SimbricksProtoPcieH2D *msg;
    volatile struct SimbricksProtoPcieH2DWrite *write;

    /* allocate host-to-device queue entry */
    msg = simbricks_comm_h2d_alloc(simbricks, ts);

    write = &msg->write;
    write->req_id = req_id;
    write->offset = addr;
    write->len = size;
    write->bar = bar;

    assert(size <=
        SimbricksPcieIfH2DOutMsgLen(&simbricks->pcieif) - sizeof (*write));
    memcpy((void *) write->data, data, size);

    SimbricksPcieIfH2DOutSend(&simbricks->pcieif, msg,
        SIMBRICKS_PROTO_PCIE_H2D_MSG_WRITE);

#ifdef DEBUG_PRINTS
    warn_report("simbricks: write (%lu) bar=%u addr=%lx size=%x", ts, bar,
                addr, size);
#endif
}

/*
 * Sync mode: reads park the vCPU and replay (see "Replaying the reads of an
 * instruction" above); writes are posted.
 */

/* Park @cpu until its read completes and unwind it to the start of the
 * instruction (TCG host return address @ra). Does not return: the instruction
 * then runs again from its start, so every SimBricks device gives it the stored
 * reads from the start. */
static G_NORETURN void simbricks_park(CPUState *cpu, uintptr_t ra)
{
    SimbricksPciState *s;

    for (s = simbricks_all; s != NULL; s = s->next_simbricks) {
        if (s->sync && s->reqs_len > cpu->cpu_index) {
            insn_reads_rewind(&s->reqs[cpu->cpu_index].insn);
        }
    }
    simbricks_suspend_cpu(cpu, ra);
}

/* A guest load by current_cpu, at TCG host return address @ra */
static void simbricks_sync_read(SimbricksPciState *simbricks, uint8_t bar,
                                hwaddr addr, unsigned size, uint8_t *buf,
                                uintptr_t ra)
{
    SimbricksPciRequest *req = simbricks_cpu_req(simbricks, current_cpu);
    const SimbricksPciInsnRead *rd;

    assert(size > 0 && size <= SIMBRICKS_MAX_ACCESS);
    /* a vCPU waiting for a read stays parked, so it makes no other access */
    assert(!req->processing);

    /* a new instruction starts with an empty list */
    insn_reads_start(&req->insn, simbricks_insn_id(req->cpu));

    /* issued and answered on an earlier attempt: replay the reply */
    rd = insn_reads_replay(&req->insn, bar, addr, size);
    if (rd) {
        memcpy(buf, rd->data, size);
        return;
    }

    /* a new read: record it, send it, park until the reply is there */
    insn_reads_add(&req->insn, bar, addr, size);
    simbricks_send_read(simbricks, qemu_clock_get_ns(SIMBRICKS_CLOCK),
                        req - simbricks->reqs, bar, addr, size);
    req->processing = true;
    simbricks_park(req->cpu, ra);
}

/* A guest store by current_cpu */
static void simbricks_sync_write(SimbricksPciState *simbricks, uint8_t bar,
                                 hwaddr addr, unsigned size,
                                 const uint8_t *buf)
{
    SimbricksPciRequest *req = simbricks_cpu_req(simbricks, current_cpu);

    assert(size > 0 && size <= SIMBRICKS_MAX_ACCESS);

    simbricks_send_write(simbricks, qemu_clock_get_ns(SIMBRICKS_CLOCK),
                         req - simbricks->reqs, bar, addr, size, buf);
}

/*
 * Unsynchronized mode: submit a bar read or write to the device; for a read,
 * wait (BQL dropped) until the worker thread delivers the completion.
 */
static void simbricks_mmio_rw_unsync(SimbricksPciState *simbricks,
                                     uint8_t bar,
                                     hwaddr addr,
                                     unsigned size,
                                     uint64_t *val,
                                     bool is_write)
{
    CPUState *cpu = current_cpu;
    SimbricksPciRequest *req = simbricks_cpu_req(simbricks, cpu);
    int64_t cur_ts = qemu_clock_get_ns(SIMBRICKS_CLOCK);

    assert(!req->processing);

    if (is_write) {
        /* FIXME: this probably only works for LE */
        simbricks_send_write(simbricks, cur_ts, cpu->cpu_index, bar, addr,
                             size, val);
        return;
    }

    simbricks_send_read(simbricks, cur_ts, req - simbricks->reqs, bar, addr,
                        size);

    /* start processing request */
    req->processing = true;
    req->addr = addr;
    req->bar = bar;
    req->size = size;

    while (req->processing) {
        qemu_cond_wait_bql(&req->cond);
    }

    *val = req->value;
}

/*
 * MemoryRegion callbacks: unsynchronized mode only. In sync mode a guest load
 * or store reaches a BAR through simbricks_mmio_load/store() below. What comes
 * this way instead (DMA from another device, the monitor, gdbstub, instruction
 * fetch, port I/O, an access made by another device's register handler) is not
 * a guest load or store and cannot wait for the device simulator.
 */
static G_NORETURN void simbricks_sync_unsupported(SimbricksPciBarInfo *bar,
                                                  hwaddr addr, bool is_write)
{
    panic("simbricks: %s of bar %u offset 0x%" HWADDR_PRIx " is not a guest "
          "load or store (DMA, monitor, gdbstub, instruction fetch, port "
          "I/O, ...); not supported in sync mode",
          is_write ? "write" : "read", bar->index, addr);
}

static uint64_t simbricks_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    SimbricksPciBarInfo *bar = opaque;
    SimbricksPciState *simbricks = bar->simbricks;
    uint64_t ret = 0;

    if (bar->is_dummy) {
        return 0;
    }
    if (simbricks->sync) {
        simbricks_sync_unsupported(bar, addr, false);
    }

    simbricks_mmio_rw_unsync(simbricks, bar->index, addr, size, &ret, false);
    return ret;
}

static void simbricks_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                unsigned size)
{
    SimbricksPciBarInfo *bar = opaque;
    SimbricksPciState *simbricks = bar->simbricks;

    if (bar->is_dummy)
        return;
    if (simbricks->sync) {
        simbricks_sync_unsupported(bar, addr, true);
    }

    simbricks_mmio_rw_unsync(simbricks, bar->index, addr, size, &val, true);
}

static const MemoryRegionOps simbricks_mmio_ops = {
    .read = simbricks_mmio_read,
    .write = simbricks_mmio_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.max_access_size = 64,
    .impl.max_access_size = 64,
    .valid.unaligned = true,
    .impl.unaligned = true,
};

/******************************************************************************/
/* Whole accesses from cputlb (sync mode, see simbricks_helper.h) */

/* The BAR @mr is, if cputlb should hand it whole accesses: a SimBricks BAR that
 * is not a dummy, of a device in sync mode. Else NULL. */
static SimbricksPciBarInfo *simbricks_sync_bar(MemoryRegion *mr)
{
    SimbricksPciBarInfo *bar;

    if (mr->ops != &simbricks_mmio_ops) {
        return NULL;
    }
    bar = mr->opaque;
    return bar->simbricks->sync && !bar->is_dummy ? bar : NULL;
}

bool simbricks_mmio_load(MemoryRegion *mr, hwaddr off, unsigned size,
                         uint64_t ret_be, Int128 *ret, uintptr_t ra)
{
    SimbricksPciBarInfo *bar = simbricks_sync_bar(mr);
    /* big-endian number: ret_be's 8 bytes, then the loaded bytes at the end */
    uint8_t b[8 + 16] = { 0 };

    if (!bar) {
        return false;
    }
    assert(size >= 1 && size <= 16);
    if (!ra) {
        /* a target helper loading without a return address can't be unwound */
        panic("simbricks: load from bar %u offset 0x%" HWADDR_PRIx " without "
              "a TCG return address; not supported in sync mode",
              bar->index, off);
    }

    stq_be_p(b + 16 - size, ret_be);
    simbricks_sync_read(bar->simbricks, bar->index, off, size, b + 24 - size,
                        ra);

    /* its last 16 bytes */
    *ret = int128_make128(ldq_be_p(b + 16), ldq_be_p(b + 8));
    return true;
}

bool simbricks_mmio_store(MemoryRegion *mr, hwaddr off, unsigned size,
                          Int128 val_le, uint64_t *rest)
{
    SimbricksPciBarInfo *bar = simbricks_sync_bar(mr);
    /* val_le's 16 bytes in address order, then 8 zero bytes */
    uint8_t b[16 + 8] = { 0 };

    if (!bar) {
        return false;
    }
    assert(size >= 1 && size <= 16);

    stq_le_p(b, int128_getlo(val_le));
    stq_le_p(b + 8, int128_gethi(val_le));
    simbricks_sync_write(bar->simbricks, bar->index, off, size, b);

    /* the 8 bytes after the stored ones */
    *rest = ldq_le_p(b + size);
    return true;
}


static void simbricks_config_write(PCIDevice *dev,
                                   uint32_t address,
                                   uint32_t val,
                                   int len)
{
    SimbricksPciState *simbricks = SIMBRICKS_PCI(dev);
    volatile union SimbricksProtoPcieH2D *msg;
    volatile struct SimbricksProtoPcieH2DDevctrl *devctrl;
    bool intx_before, intx_after;
    bool msi_before, msi_after;
    bool msix_before, msix_after;

    intx_before = !pci_irq_disabled(dev);
    msi_before = msi_enabled(dev);
    msix_before = msix_enabled(dev);

    pci_default_write_config(dev, address, val, len);

    intx_after = !pci_irq_disabled(dev);
    msi_after = msi_enabled(dev);
    msix_after = msix_enabled(dev);

    if (intx_before != intx_after || msi_before != msi_after ||
            msix_before != msix_after)
    {
        msg = simbricks_comm_h2d_alloc(simbricks,
                                       qemu_clock_get_ns(SIMBRICKS_CLOCK));
        devctrl = &msg->devctrl;

        devctrl->flags = 0;
        if (intx_after)
            devctrl->flags |= SIMBRICKS_PROTO_PCIE_CTRL_INTX_EN;
        if (msi_after)
            devctrl->flags |= SIMBRICKS_PROTO_PCIE_CTRL_MSI_EN;
        if (msix_after)
            devctrl->flags |= SIMBRICKS_PROTO_PCIE_CTRL_MSIX_EN;

        SimbricksPcieIfH2DOutSend(&simbricks->pcieif, msg,
            SIMBRICKS_PROTO_PCIE_H2D_MSG_DEVCTRL);
    }
}


/******************************************************************************/
/* Initialization */

static int simbricks_connect(SimbricksPciState *simbricks, Error **errp)
{
    struct SimbricksProtoPcieDevIntro *d_i = &simbricks->dev_intro;
    struct SimbricksProtoPcieHostIntro host_intro;
    struct SimbricksBaseIfParams params;
    size_t len;
    CPUState *cpu;
    uint8_t *pci_conf = simbricks->pdev.config;
    uint64_t first_sync_ts = 0, first_msg_ts = 0;
    volatile union SimbricksProtoPcieD2H *msg;
    struct SimbricksBaseIf *base_if = &simbricks->pcieif.base;

    if (!simbricks->socket_path) {
        error_setg(errp, "socket path not set but required");
        return 0;
    }

    SimbricksPcieIfDefaultParams(&params);
    params.link_latency = simbricks->pci_latency;
    params.sync_interval = simbricks->sync_period;
    params.blocking_conn = true;
    params.sock_path = simbricks->socket_path;
    params.sync_mode = (simbricks->sync ? kSimbricksBaseIfSyncRequired :
        kSimbricksBaseIfSyncDisabled);

    if (SimbricksBaseIfInit(base_if, &params)) {
        error_setg(errp, "SimbricksBaseIfInit failed");
        return 0;
    }

    if (SimbricksBaseIfConnect(base_if)) {
        error_setg(errp, "SimbricksBaseIfConnect failed");
        return 0;
    }

    if (SimbricksBaseIfConnected(base_if)) {
        error_setg(errp, "SimbricksBaseIfConnected indicates unconnected");
        return 0;
    }

    /* prepare & send host intro */
    memset(&host_intro, 0, sizeof(host_intro));
    if (SimbricksBaseIfIntroSend(base_if, &host_intro,
                                 sizeof(host_intro))) {
        error_setg(errp, "SimbricksBaseIfIntroSend failed");
        return 0;
    }

    /* receive device intro */
    len = sizeof(*d_i);
    if (SimbricksBaseIfIntroRecv(base_if, d_i, &len)) {
        error_setg(errp, "SimbricksBaseIfIntroRecv failed");
        return 0;
    }
    if (len != sizeof(*d_i)) {
        error_setg(errp, "rx dev intro: length is not as expected");
        return 0;
    }

    if (simbricks->sync) {
        /* send a first sync */
        if (SimbricksPcieIfH2DOutSync(&simbricks->pcieif, 0)) {
            error_setg(errp, "sending initial sync failed");
            return 0;
        }
        first_sync_ts = SimbricksPcieIfH2DOutNextSync(&simbricks->pcieif);

        /* wait for first message so we know its timestamp */
        do {
            msg = SimbricksPcieIfD2HInPeek(&simbricks->pcieif, 0);
            first_msg_ts = SimbricksPcieIfD2HInTimestamp(&simbricks->pcieif);
        } while (!msg && !first_msg_ts);
    }
    simbricks->reqs_len = 0;
    CPU_FOREACH(cpu) {
        simbricks->reqs_len++;
    }
    simbricks->reqs = calloc(simbricks->reqs_len, sizeof(*simbricks->reqs));
    CPU_FOREACH(cpu) {
        simbricks->reqs[cpu->cpu_index].cpu = cpu;
        qemu_cond_init(&simbricks->reqs[cpu->cpu_index].cond);
    }
    if (simbricks->sync) {
        simbricks_cpus_init(simbricks->reqs_len);
    }

    if (simbricks->sync) {
        simbricks->timer_dummy =
            timer_new_ns(SIMBRICKS_CLOCK, simbricks_timer_dummy, simbricks);

        simbricks->ts_base = qemu_clock_get_ns(SIMBRICKS_CLOCK);
        simbricks->timer_sync =
            timer_new_ns(SIMBRICKS_CLOCK, simbricks_timer_sync, simbricks);
        timer_mod_ns(simbricks->timer_sync,
            ts_from_proto(simbricks, first_sync_ts));
        simbricks->timer_poll =
            timer_new_ns(SIMBRICKS_CLOCK, simbricks_timer_poll, simbricks);
        timer_mod_ns(simbricks->timer_poll,
            ts_from_proto(simbricks, first_msg_ts));
    } else {
        qemu_thread_create(&simbricks->thread, "simbricks-poll",
                simbricks_poll_thread, simbricks, QEMU_THREAD_JOINABLE);
    }

    /* set vendor, device, revision, and class id */
    pci_config_set_vendor_id(pci_conf, d_i->pci_vendor_id);
    pci_config_set_device_id(pci_conf, d_i->pci_device_id);
    pci_config_set_revision(pci_conf, d_i->pci_revision);
    pci_config_set_class(pci_conf,
            ((uint16_t) d_i->pci_class << 8) | d_i->pci_subclass);
    pci_config_set_prog_interface(pci_conf, d_i->pci_progif);

    return 1;
}

static void pci_simbricks_realize(PCIDevice *pdev, Error **errp)
{
    SimbricksPciState *simbricks = SIMBRICKS_PCI(pdev);
    size_t i;
    uint64_t len, flags;
    uint8_t attr;
    const char *label;
    uint8_t *pci_conf = pdev->config;

    /* Sync mode identifies guest instructions by icount's per-vCPU
     * accounting (see simbricks_sync_read), and needs a deterministic clock. */
    if (simbricks->sync && !icount_enabled()) {
        error_setg(errp, "simbricks-pci: sync=on requires -icount");
        return;
    }

    if (!simbricks_connect(simbricks, errp)) {
      return;
    }

    pci_config_set_interrupt_pin(pci_conf, 1);
    if (simbricks->dev_intro.pci_msi_nvecs > 0) {
        if (msi_init(pdev, 0, simbricks->dev_intro.pci_msi_nvecs, true, false,
                    errp))
        {
            return;
        }
    }

    for (i = 0; i < 6; i++) {
        len = simbricks->dev_intro.bars[i].len;
        flags = simbricks->dev_intro.bars[i].flags;

        /* skip empty bars */
        if (len == 0) {
            continue;
        }

        simbricks->bar_info[i].simbricks = simbricks;
        simbricks->bar_info[i].index = i;

        if (!(flags & SIMBRICKS_PROTO_PCIE_BAR_IO)) {
            /* memory bar */
            simbricks->bar_info[i].is_io = false;

            attr = PCI_BASE_ADDRESS_SPACE_MEMORY;
            if ((flags & SIMBRICKS_PROTO_PCIE_BAR_64)) {
                attr |= PCI_BASE_ADDRESS_MEM_TYPE_64;
            } else {
                attr |= PCI_BASE_ADDRESS_MEM_TYPE_32;
            }
            if ((flags & SIMBRICKS_PROTO_PCIE_BAR_PF)) {
                attr |= PCI_BASE_ADDRESS_MEM_PREFETCH;
            }
            label = "simbricks-bar-mmio";
        } else {
            /* I/O port bar */
            simbricks->bar_info[i].is_io = true;

            label = "simbricks-bar-ioport";
            attr = PCI_BASE_ADDRESS_SPACE_IO;
        }

        if ((flags & SIMBRICKS_PROTO_PCIE_BAR_DUMMY))
            simbricks->bar_info[i].is_dummy = true;

        memory_region_init_io(&simbricks->mmio_bars[i], OBJECT(simbricks),
                &simbricks_mmio_ops, &simbricks->bar_info[i], label, len);

        /* For devices designed to perform re-entrant IO into their own IO MRs.
         * Here we disable QEMU's strict re-entrancy guard to allow concurrent 
         * vCPU accesses while the BQL is dropped waiting for the simulator.
         *
         * This happens e.g. when 'simbricks_mmio_rw' is called by different vCPUs
         * to read a device register and drops the global QEMU lock
         * ('qemu_cond_wait_bql') waiting for an answer from an attached simulator. 
        */
        simbricks->mmio_bars[i].disable_reentrancy_guard = true;

        pci_register_bar(pdev, i, attr, &simbricks->mmio_bars[i]);
    }

    if (simbricks->dev_intro.pci_msix_nvecs > 0) {
        if (msix_init(pdev, simbricks->dev_intro.pci_msix_nvecs,
                &simbricks->mmio_bars[simbricks->dev_intro.pci_msix_table_bar],
                simbricks->dev_intro.pci_msix_table_bar,
                simbricks->dev_intro.pci_msix_table_offset,
                &simbricks->mmio_bars[simbricks->dev_intro.pci_msix_pba_bar],
                simbricks->dev_intro.pci_msix_pba_bar,
                simbricks->dev_intro.pci_msix_pba_offset,
                simbricks->dev_intro.psi_msix_cap_offset, errp))
        {
            return;
        }

        for (i = 0; i < simbricks->dev_intro.pci_msix_nvecs; i++) {
            msix_vector_use(pdev, i);
        }
    }

    if (pci_is_express(pdev)) {
        /* Initialized last, with offset 0, so QEMU places it clear of the
         * MSI/MSI-X capabilities above -- the MSI-X offset comes from the
         * device intro and is typically hardcoded by the simulator.
         *
         * Synthesized by QEMU: link speed/width come from the PCIESlot
         * defaults, not from the device at the far end -- the SimBricks PCIe
         * intro cannot carry capabilities. */
        if (pcie_endpoint_cap_init(pdev, 0) < 0) {
            error_setg(errp, "failed to initialize PCIe capability");
            return;
        }
    }

    simbricks->next_simbricks = simbricks_all;
    simbricks_all = simbricks;
}

static void pci_simbricks_uninit(PCIDevice *pdev)
{
    SimbricksPciState *simbricks = SIMBRICKS_PCI(pdev);
    CPUState *cpu;

    if (!simbricks->sync) {
        simbricks->stopping = true;
        qemu_thread_join(&simbricks->thread);
    }

    CPU_FOREACH(cpu) {
        qemu_cond_destroy(&simbricks->reqs[cpu->cpu_index].cond);
    }
    free(simbricks->reqs);

    if (simbricks->sync) {
        timer_del(simbricks->timer_dummy);
        timer_free(simbricks->timer_dummy);
        timer_del(simbricks->timer_sync);
        timer_free(simbricks->timer_sync);
        timer_del(simbricks->timer_poll);
        timer_free(simbricks->timer_poll);
    }

    if (simbricks->dev_intro.pci_msi_nvecs > 0)
        msi_uninit(pdev);

    SimbricksBaseIfClose(&simbricks->pcieif.base);
}

static void simbricks_pci_instance_init(Object *obj)
{
}

static const Property simbricks_pci_dev_properties[] = {
  DEFINE_PROP_STRING("socket", SimbricksPciState, socket_path),
  DEFINE_PROP_BOOL("sync", SimbricksPciState, sync, false),
  DEFINE_PROP_INT32("sync-mode", SimbricksPciState, sync_mode,
      SIMBRICKS_PROTO_SYNC_SIMBRICKS),
  DEFINE_PROP_UINT64("pci-latency", SimbricksPciState, pci_latency, 500000),
  DEFINE_PROP_UINT64("sync-period", SimbricksPciState, sync_period, 500000),
  /* Present as a PCI Express endpoint instead of a conventional PCI device.
   * Off by default, as it changes what the guest sees on the bus. */
  DEFINE_PROP_BOOL("pcie", SimbricksPciState, pcie, false),
};

static void simbricks_pci_dc_realize(DeviceState *qdev, Error **errp)
{
    SimbricksPciClass *sklass = SIMBRICKS_PCI_GET_CLASS(qdev);
    SimbricksPciState *simbricks = SIMBRICKS_PCI(qdev);

    /* pci_qdev_realize() sets QEMU_PCI_CAP_EXPRESS itself only for classes
     * that are exclusively INTERFACE_PCIE_DEVICE. We declare both interfaces,
     * so the flag is ours to set, before the parent sizes the config space. */
    if (simbricks->pcie) {
        PCI_DEVICE(qdev)->cap_present |= QEMU_PCI_CAP_EXPRESS;
    }

    sklass->parent_dc_realize(qdev, errp);
}

static void simbricks_pci_class_init(ObjectClass *class, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(class);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(class);
    SimbricksPciClass *sklass = SIMBRICKS_PCI_CLASS(class);

    device_class_set_props(dc, simbricks_pci_dev_properties);
    device_class_set_parent_realize(dc, simbricks_pci_dc_realize,
                                    &sklass->parent_dc_realize);

    k->realize = pci_simbricks_realize;
    k->exit = pci_simbricks_uninit;
    k->config_write = simbricks_config_write;

    /* TODO: how can we parametrize these? */
    k->vendor_id = 0x10EE; /* xilinx */
    k->device_id = 0x1234;
    k->revision = 0x10;
    k->class_id = PCI_CLASS_OTHERS;

    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    dc->desc = "Co-Simulation PCI adapter";
}

static void pci_simbricks_register_types(void)
{
    static InterfaceInfo interfaces[] = {
        /* Both, so the device can sit on either kind of bus. */
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { INTERFACE_PCIE_DEVICE },
        { },
    };
    static const TypeInfo simbricks_info = {
        .name          = TYPE_PCI_SIMBRICKS_DEVICE,
        .parent        = TYPE_PCI_DEVICE,
        .instance_size = sizeof(SimbricksPciState),
        .class_size    = sizeof(SimbricksPciClass),
        .instance_init = simbricks_pci_instance_init,
        .class_init    = simbricks_pci_class_init,
        .interfaces = interfaces,
    };

    type_register_static(&simbricks_info);
}
type_init(pci_simbricks_register_types)

void simbricks_cleanup(void)
{
    SimbricksPciState *sbs;
    for (sbs = simbricks_all; sbs != NULL; sbs = sbs->next_simbricks)
        pci_simbricks_uninit(&sbs->pdev);
}