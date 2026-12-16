/*
 * QEMU Sun4u/Sun4v System Emulator common routines
 *
 * Copyright (c) 2005 Fabrice Bellard
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */


#include "qemu/osdep.h"
#include "qemu/main-loop.h"
#include "qapi/error.h"
#include "target/sparc/cpu.h"
#include "hw/core/boards.h"
#include "hw/sparc/sparc64.h"
#include "qemu/timer.h"
#include "system/reset.h"
#include "trace.h"


#define TICK_MAX             0x7fffffffffffffffULL

static void sparc64_cpu_ivec_deliver(CPUState *cs, const uint64_t *data)
{
    CPUSPARCState *env = cpu_env(cs);

    env->ivec_data[0] = data[0];
    env->ivec_data[1] = data[1];
    env->ivec_data[2] = data[2];
    env->interrupt_index = TT_IVEC;
    env->ivec_status |= 0x20;
    trace_sparc64_cpu_ivec_deliver(env->upa_portid, data[0]);
    cs->halted = 0;
    cpu_interrupt(cs, CPU_INTERRUPT_HARD);
    qemu_cpu_kick(cs);
}

void sparc64_cpu_ivec_drain(CPUState *cs)
{
    CPUSPARCState *env = cpu_env(cs);
    CPUState *scs;
    uint64_t data[3];
    int irq;

    g_assert(bql_locked());
    if (env->ivec_status & 0x20) {
        return;
    }

    CPU_FOREACH(scs) {
        CPUSPARCState *senv = &SPARC_CPU(scs)->env;

        if (senv->pending_ivec_valid &&
            senv->pending_ivec_portid == env->upa_portid) {
            senv->pending_ivec_valid = false;
            senv->intr_dispatch_stat = 0;
            trace_sparc64_cpu_ivec_dispatch(senv->upa_portid, env->upa_portid,
                                            7, env->ivec_status,
                                            env->interrupt_index,
                                            cs->interrupt_request, 0);
            sparc64_cpu_ivec_deliver(cs, senv->pending_ivec_data);
            return;
        }
    }

    irq = ctz64(env->ivec_irq_deferred);
    if (irq < IVEC_MAX) {
        env->ivec_irq_deferred &= ~(1ULL << irq);
        data[0] = (0x1f << 6) | irq;
        data[1] = 0;
        data[2] = 0;
        trace_sparc64_cpu_ivec_raise_irq(irq);
        sparc64_cpu_ivec_deliver(cs, data);
    } else {
        cpu_check_irqs(env);
    }
}

static void cpu_kick_irq(SPARCCPU *cpu)
{
    CPUState *cs = CPU(cpu);
    CPUSPARCState *env = &cpu->env;

    cs->halted = 0;
    cpu_check_irqs(env);
    qemu_cpu_kick(cs);
}

void sparc64_cpu_set_ivec_irq(void *opaque, int irq, int level)
{
    SPARCCPU *cpu = opaque;
    CPUState *cs = CPU(cpu);
    CPUSPARCState *env = &cpu->env;
    uint64_t data[3] = { (0x1f << 6) | irq, 0, 0 };

    g_assert(bql_locked());
    if (level) {
        if (!(env->ivec_status & 0x20)) {
            trace_sparc64_cpu_ivec_raise_irq(irq);
            sparc64_cpu_ivec_deliver(cs, data);
        } else {
            env->ivec_irq_deferred |= 1ULL << irq;
        }
    } else {
        env->ivec_irq_deferred &= ~(1ULL << irq);
        if ((env->ivec_status & 0x20) && env->ivec_data[0] == data[0]) {
            trace_sparc64_cpu_ivec_lower_irq(irq);
            env->ivec_status &= ~0x20;
            cpu_check_irqs(env);
            sparc64_cpu_ivec_drain(cs);
        }
    }
}

typedef struct ResetData {
    SPARCCPU *cpu;
    uint64_t prom_addr;
} ResetData;

static CPUTimer *cpu_timer_create(const char *name, SPARCCPU *cpu,
                                  QEMUBHFunc *cb, uint32_t frequency,
                                  uint64_t disabled_mask, uint64_t npt_mask)
{
    CPUTimer *timer = g_new0(CPUTimer, 1);

    timer->name = name;
    timer->frequency = frequency;
    timer->disabled_mask = disabled_mask;
    timer->npt_mask = npt_mask;

    timer->disabled = 1;
    timer->npt = 1;
    timer->clock_offset = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    timer->qtimer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cb, cpu);

    return timer;
}

static void cpu_timer_reset(CPUTimer *timer)
{
    timer->disabled = 1;
    timer->clock_offset = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    timer_del(timer->qtimer);
}

static void main_cpu_reset(void *opaque)
{
    ResetData *s = (ResetData *)opaque;
    CPUSPARCState *env = &s->cpu->env;
    static unsigned int nr_resets;

    cpu_reset(CPU(s->cpu));

    cpu_timer_reset(env->tick);
    cpu_timer_reset(env->stick);
    cpu_timer_reset(env->hstick);

    env->gregs[1] = 0; /* Memory start */
    env->gregs[2] = current_machine->ram_size; /* Memory size */
    env->gregs[3] = 0; /* Machine description XXX */
    if (nr_resets++ == 0 || cpu_has_hypervisor(env)) {
        /* Power on reset; on sun4v all strands start at POR and elect a master */
        env->pc = s->prom_addr + 0x20ULL;
    } else {
        env->pc = s->prom_addr + 0x40ULL;
    }
    env->npc = env->pc + 4;
}

static void tick_irq(void *opaque)
{
    SPARCCPU *cpu = opaque;
    CPUSPARCState *env = &cpu->env;

    CPUTimer *timer = env->tick;

    if (timer->disabled) {
        trace_sparc64_cpu_tick_irq_disabled();
        return;
    } else {
        trace_sparc64_cpu_tick_irq_fire();
    }

    env->softint |= SOFTINT_TIMER;
    cpu_kick_irq(cpu);
}

static void stick_irq(void *opaque)
{
    SPARCCPU *cpu = opaque;
    CPUSPARCState *env = &cpu->env;

    CPUTimer *timer = env->stick;

    if (timer->disabled) {
        trace_sparc64_cpu_stick_irq_disabled();
        return;
    } else {
        trace_sparc64_cpu_stick_irq_fire();
    }

    env->softint |= SOFTINT_STIMER;
    cpu_kick_irq(cpu);
}

static void hstick_irq(void *opaque)
{
    SPARCCPU *cpu = opaque;
    CPUSPARCState *env = &cpu->env;

    CPUTimer *timer = env->hstick;

    if (timer->disabled) {
        trace_sparc64_cpu_hstick_irq_disabled();
        return;
    } else {
        trace_sparc64_cpu_hstick_irq_fire();
    }

    env->softint |= SOFTINT_STIMER;
    cpu_kick_irq(cpu);
}

static int64_t cpu_to_timer_ticks(int64_t cpu_ticks, uint32_t frequency)
{
    return muldiv64(cpu_ticks, NANOSECONDS_PER_SECOND, frequency);
}

static uint64_t timer_to_cpu_ticks(int64_t timer_ticks, uint32_t frequency)
{
    return muldiv64(timer_ticks, frequency, NANOSECONDS_PER_SECOND);
}

void cpu_tick_set_count(CPUTimer *timer, uint64_t count)
{
    uint64_t real_count = count & ~timer->npt_mask;
    uint64_t npt_bit = count & timer->npt_mask;

    int64_t vm_clock_offset = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                    cpu_to_timer_ticks(real_count, timer->frequency);

    trace_sparc64_cpu_tick_set_count(timer->name, real_count,
                                     timer->npt ? "disabled" : "enabled",
                                     timer);

    timer->npt = npt_bit ? 1 : 0;
    timer->clock_offset = vm_clock_offset;
}

uint64_t cpu_tick_get_count(CPUTimer *timer)
{
    uint64_t real_count = timer_to_cpu_ticks(
                    qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - timer->clock_offset,
                    timer->frequency);

    trace_sparc64_cpu_tick_get_count(timer->name, real_count,
                                     timer->npt ? "disabled" : "enabled",
                                     timer);

    if (timer->npt) {
        real_count |= timer->npt_mask;
    }

    return real_count;
}

void cpu_tick_set_limit(CPUTimer *timer, uint64_t limit)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    uint64_t real_limit = limit & ~timer->disabled_mask;
    timer->disabled = (limit & timer->disabled_mask) ? 1 : 0;

    int64_t expires = cpu_to_timer_ticks(real_limit, timer->frequency) +
                    timer->clock_offset;

    if (expires < now) {
        expires = now + 1;
    }

    trace_sparc64_cpu_tick_set_limit(timer->name, real_limit,
                                     timer->disabled ? "disabled" : "enabled",
                                     timer, limit,
                                     timer_to_cpu_ticks(
                                         now - timer->clock_offset,
                                         timer->frequency
                                     ),
                                     timer_to_cpu_ticks(
                                         expires - now, timer->frequency
                                     ));

    if (!real_limit) {
        trace_sparc64_cpu_tick_set_limit_zero(timer->name);
        timer_del(timer->qtimer);
    } else if (timer->disabled) {
        timer_del(timer->qtimer);
    } else {
        timer_mod(timer->qtimer, expires);
    }
}

void sparc64_cpu_ivec_dispatch(CPUSPARCState *env, uint64_t addr, uint64_t val)
{
    CPUState *cs;
    uint32_t portid = (addr >> 14) & 0x1f;
    unsigned int reg = (addr >> 4) & 0x7;

    switch (reg) {
    case 4:
    case 5:
    case 6:
        env->out_ivec_data[reg - 4] = val;
        return;
    case 7:
        bql_lock();
        env->pending_ivec_portid = portid;
        memcpy(env->pending_ivec_data, env->out_ivec_data,
               sizeof(env->pending_ivec_data));
        env->pending_ivec_valid = true;
        env->intr_dispatch_stat = 0x1;
        CPU_FOREACH(cs) {
            CPUSPARCState *tenv = &SPARC_CPU(cs)->env;

            if (tenv->upa_portid != portid) {
                continue;
            }
            if (!(tenv->ivec_status & 0x20)) {
                env->pending_ivec_valid = false;
                env->intr_dispatch_stat = 0;
                trace_sparc64_cpu_ivec_dispatch(env->upa_portid, portid, reg,
                                                tenv->ivec_status,
                                                tenv->interrupt_index,
                                                cs->interrupt_request, 0);
                sparc64_cpu_ivec_deliver(cs, env->pending_ivec_data);
            } else {
                trace_sparc64_cpu_ivec_dispatch(env->upa_portid, portid, reg,
                                                tenv->ivec_status,
                                                tenv->interrupt_index,
                                                cs->interrupt_request, 1);
            }
            bql_unlock();
            return;
        }
        env->pending_ivec_valid = false;
        env->intr_dispatch_stat = 0x2;
        trace_sparc64_cpu_ivec_dispatch(env->upa_portid, portid, reg,
                                        0, 0, 0, 2);
        bql_unlock();
        break;
    default:
        break;
    }
}

void sparc64_cpu_uvec_dispatch(CPUSPARCState *env, uint64_t val)
{
    uint32_t portid = (val >> 8) & 0x1f;
    uint64_t data[3] = { val & 0xff, 0, 0 };
    CPUState *cs;

    bql_lock();
    CPU_FOREACH(cs) {
        CPUSPARCState *tenv = &SPARC_CPU(cs)->env;

        if (tenv->upa_portid != portid) {
            continue;
        }
        if (tenv->ivec_status & 0x20) {
            env->pending_ivec_portid = portid;
            memcpy(env->pending_ivec_data, data, sizeof(data));
            env->pending_ivec_valid = true;
            env->intr_dispatch_stat = 0x1;
        } else {
            env->intr_dispatch_stat = 0;
            sparc64_cpu_ivec_deliver(cs, data);
        }
        trace_sparc64_cpu_uvec_dispatch(env->upa_portid, portid, val,
                                        tenv->ivec_status,
                                        env->intr_dispatch_stat);
        bql_unlock();
        return;
    }
    env->intr_dispatch_stat = 0x2;
    trace_sparc64_cpu_uvec_dispatch(env->upa_portid, portid, val, 0, 2);
    bql_unlock();
}

SPARCCPU *sparc64_cpu_devinit(const char *cpu_type, uint64_t prom_addr,
                              uint32_t upa_portid, bool start_powered_off)
{
    SPARCCPU *cpu;
    CPUSPARCState *env;
    ResetData *reset_info;

    uint32_t   tick_frequency = 100 * 1000000;
    uint32_t  stick_frequency = 100 * 1000000;
    uint32_t hstick_frequency = 100 * 1000000;

    cpu = SPARC_CPU(object_new(cpu_type));
    if (cpu_has_hypervisor(&cpu->env)) {
        stick_frequency = 5 * 1000000;
        hstick_frequency = 5 * 1000000;
    }
    object_property_set_uint(OBJECT(cpu), "upa-portid", upa_portid,
                             &error_abort);
    object_property_set_bool(OBJECT(cpu), "start-powered-off",
                             start_powered_off, &error_abort);
    qdev_init_gpio_in_named(DEVICE(cpu), sparc64_cpu_set_ivec_irq,
                            "ivec-irq", IVEC_MAX);
    qdev_realize(DEVICE(cpu), NULL, &error_fatal);
    env = &cpu->env;

    env->tick = cpu_timer_create("tick", cpu, tick_irq,
                                  tick_frequency, TICK_INT_DIS,
                                  TICK_NPT_MASK);

    env->stick = cpu_timer_create("stick", cpu, stick_irq,
                                   stick_frequency, TICK_INT_DIS,
                                   TICK_NPT_MASK);

    env->hstick = cpu_timer_create("hstick", cpu, hstick_irq,
                                    hstick_frequency, TICK_INT_DIS,
                                    TICK_NPT_MASK);

    reset_info = g_new0(ResetData, 1);
    reset_info->cpu = cpu;
    reset_info->prom_addr = prom_addr;
    qemu_register_reset(main_cpu_reset, reset_info);

    return cpu;
}
