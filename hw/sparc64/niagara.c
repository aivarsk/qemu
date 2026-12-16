/*
 * QEMU Sun4v/Niagara System Emulator
 *
 * Copyright (c) 2016 Artyom Tarasenko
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
#include "block/block_int-common.h"
#include "qemu/units.h"
#include "target/sparc/cpu.h"
#include "hw/core/boards.h"
#include "hw/char/serial-mm.h"
#include "hw/misc/unimp.h"
#include "hw/core/loader.h"
#include "hw/sparc/sparc64.h"
#include "hw/rtc/sun4v-rtc.h"
#include "system/block-backend.h"
#include "qemu/error-report.h"
#include "system/qtest.h"
#include "system/reset.h"
#include "system/system.h"
#include "qapi/error.h"
#include "trace.h"

#define NIAGARA_MAX_CPUS    32
#define NIAGARA_HV_TRAP_BASE 0x400000ULL

#define IOB_INT_VEC_DIS     0x800
#define INT_VEC_DIS_TYPE_SHIFT 16
#define INT_VEC_DIS_VCID_SHIFT 8
#define INT_VEC_DIS_TYPE_IDLE   0x2
#define INT_VEC_DIS_TYPE_RESUME 0x3

typedef struct NiagaraBoardState {
    MemoryRegion hv_ram;
    MemoryRegion nvram;
    MemoryRegion md_rom;
    MemoryRegion hv_rom;
    MemoryRegion vdisk_ram;
    MemoryRegion prom;
    MemoryRegion iob;
    unsigned int num_cpus;
    bool cpu_released[NIAGARA_MAX_CPUS];
} NiagaraBoardState;

#define NIAGARA_HV_RAM_BASE 0x100000ULL
#define NIAGARA_HV_RAM_SIZE 0x3f00000ULL /* 63 MiB */

#define NIAGARA_PARTITION_RAM_BASE 0x80000000ULL

#define NIAGARA_UART_BASE   0x1f10000000ULL

#define NIAGARA_NVRAM_BASE  0x1f11000000ULL
#define NIAGARA_NVRAM_SIZE  0x2000

#define NIAGARA_MD_ROM_BASE 0x1f12000000ULL
#define NIAGARA_MD_ROM_SIZE 0x4000

#define NIAGARA_HV_ROM_BASE 0x1f12080000ULL
#define NIAGARA_HV_ROM_SIZE 0x2000

#define NIAGARA_IOBBASE     0x9800000000ULL
#define NIAGARA_IOBSIZE     0x0100000000ULL

#define NIAGARA_VDISK_BASE  0x1f40000000ULL
#define NIAGARA_RTC_BASE    0xfff0c1fff8ULL

/* Firmware layout
 *
 * |------------------|
 * |   openboot.bin   |
 * |------------------| PROM_ADDR + OBP_OFFSET
 * |      q.bin       |
 * |------------------| PROM_ADDR + Q_OFFSET
 * |     reset.bin    |
 * |------------------| PROM_ADDR
 */
#define NIAGARA_PROM_BASE   0xfff0000000ULL
#define NIAGARA_Q_OFFSET    0x10000ULL
#define NIAGARA_OBP_OFFSET  0x80000ULL
#define PROM_SIZE_MAX       (4 * MiB)

static uint64_t niagara_iob_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void niagara_iob_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    NiagaraBoardState *s = opaque;
    unsigned int type, vcid;

    trace_niagara_iob_write(addr, val, size);
    if (addr != IOB_INT_VEC_DIS + 4 && addr != IOB_INT_VEC_DIS) {
        return;
    }
    if (!((addr & 4) && size == 4) && !(!(addr & 7) && size == 8)) {
        return;
    }

    type = (val >> INT_VEC_DIS_TYPE_SHIFT) & 0xf;
    vcid = (val >> INT_VEC_DIS_VCID_SHIFT) & (NIAGARA_MAX_CPUS - 1);

    if (vcid == 0 || vcid >= s->num_cpus) {
        return;
    }

    if (type == INT_VEC_DIS_TYPE_RESUME && !s->cpu_released[vcid]) {
        CPUState *cs = qemu_get_cpu(vcid);
        CPUSPARCState *env = cpu_env(cs);

        s->cpu_released[vcid] = true;
        env->gregs[1] = NIAGARA_HV_TRAP_BASE;
        env->gregs[2] = 0x3bffffc0;
        env->gregs[3] = NIAGARA_HV_ROM_BASE;
        env->hpstate = HS_PRIV | (1 << 11);
        env->tl = 1;
        env->gl = 1;
        env->cwp = 0;
        env->regwptr = env->regbase;
        env->cansave = 6;
        env->cleanwin = 6;
        env->canrestore = 0;
        env->otherwin = 0;
        env->wstate = 0;
        env->pc = NIAGARA_HV_TRAP_BASE + 0x30;
        env->npc = env->pc + 4;
        cs->halted = 0;
        qemu_cpu_kick(cs);
    } else if (type == INT_VEC_DIS_TYPE_IDLE && !s->cpu_released[vcid]) {
        qemu_get_cpu(vcid)->halted = 1;
    }
}

static const MemoryRegionOps niagara_iob_ops = {
    .read = niagara_iob_read,
    .write = niagara_iob_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
};

static void niagara_reset(void *opaque)
{
    NiagaraBoardState *s = opaque;
    unsigned int i;

    for (i = 1; i < s->num_cpus; i++) {
        s->cpu_released[i] = false;
        qemu_get_cpu(i)->halted = 1;
    }
}

static void add_rom_or_fail(const char *file, const hwaddr addr)
{
    /* XXX remove qtest_enabled() check once firmware files are
     * in the qemu tree
     */
    if (!qtest_enabled() && rom_add_file_fixed(file, addr, -1)) {
        error_report("Unable to load a firmware for -M niagara");
        exit(1);
    }

}
/* Niagara hardware initialisation */
static void niagara_init(MachineState *machine)
{
    NiagaraBoardState *s = g_new(NiagaraBoardState, 1);
    DriveInfo *dinfo = drive_get(IF_PFLASH, 0, 0);
    MemoryRegion *sysmem = get_system_memory();
    const char *cfg = "1up";
    char md_file[32], hv_file[32];
    unsigned int i;

    if (machine->smp.cpus == 2) {
        cfg = "1g2p";
    } else if (machine->smp.cpus > 2) {
        cfg = "1g32p";
    }
    snprintf(md_file, sizeof(md_file), "%s-md.bin", cfg);
    snprintf(hv_file, sizeof(hv_file), "%s-hv.bin", cfg);

    /* init CPUs */
    s->num_cpus = machine->smp.cpus;
    for (i = 0; i < machine->smp.cpus; i++) {
        sparc64_cpu_devinit(machine->cpu_type, NIAGARA_PROM_BASE, i, false);
    }
    qemu_register_reset(niagara_reset, s);
    /* set up devices */
    memory_region_init_ram(&s->hv_ram, NULL, "sun4v-hv.ram",
                           NIAGARA_HV_RAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, NIAGARA_HV_RAM_BASE, &s->hv_ram);

    memory_region_add_subregion(sysmem, NIAGARA_PARTITION_RAM_BASE,
                                machine->ram);

    memory_region_init_ram(&s->nvram, NULL, "sun4v.nvram", NIAGARA_NVRAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, NIAGARA_NVRAM_BASE, &s->nvram);
    memory_region_init_ram(&s->md_rom, NULL, "sun4v-md.rom",
                           NIAGARA_MD_ROM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, NIAGARA_MD_ROM_BASE, &s->md_rom);
    memory_region_init_ram(&s->hv_rom, NULL, "sun4v-hv.rom",
                           NIAGARA_HV_ROM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, NIAGARA_HV_ROM_BASE, &s->hv_rom);
    memory_region_init_ram(&s->prom, NULL, "sun4v.prom", PROM_SIZE_MAX,
                           &error_fatal);
    memory_region_add_subregion(sysmem, NIAGARA_PROM_BASE, &s->prom);

    add_rom_or_fail("nvram1", NIAGARA_NVRAM_BASE);
    add_rom_or_fail(md_file, NIAGARA_MD_ROM_BASE);
    add_rom_or_fail(hv_file, NIAGARA_HV_ROM_BASE);

    add_rom_or_fail("reset.bin", NIAGARA_PROM_BASE);
    add_rom_or_fail("q.bin", NIAGARA_PROM_BASE + NIAGARA_Q_OFFSET);
    add_rom_or_fail("openboot.bin", NIAGARA_PROM_BASE + NIAGARA_OBP_OFFSET);

    /* the virtual disk resides outside of the partition RAM */
    if (dinfo) {
        BlockBackend *blk = blk_by_legacy_dinfo(dinfo);
        BlockDriverState *bs = blk_bs(blk);
        int64_t size = blk_getlength(blk);
        if (size <= 0) {
            error_report("could not load disk '%s'", bs->filename);
            exit(1);
        }
        if (bs->drv == &bdrv_raw) {
            uint32_t flags = RAM_SHARED | RAM_NAMED_FILE;

            if (bdrv_is_read_only(bs)) {
                flags |= RAM_READONLY;
            }
            memory_region_init_ram_from_file(&s->vdisk_ram, NULL,
                                             "sun4v_vdisk.ram", size, 0, flags,
                                             bs->filename, 0, &error_fatal);
            memory_region_add_subregion(sysmem, NIAGARA_VDISK_BASE,
                                        &s->vdisk_ram);
            dinfo->is_default = 1;
        } else {
            warn_report("virtual disk on niagara requires a raw image for "
                        "persistent writes; using volatile RAM disk");
            memory_region_init_ram(&s->vdisk_ram, NULL, "sun4v_vdisk.ram", size,
                                   &error_fatal);
            memory_region_add_subregion(sysmem, NIAGARA_VDISK_BASE,
                                        &s->vdisk_ram);
            dinfo->is_default = 1;
            rom_add_file_fixed(bs->filename, NIAGARA_VDISK_BASE, -1);
        }
    }
    serial_mm_init(sysmem, NIAGARA_UART_BASE, 0, NULL,
                   115200, serial_hd(0), DEVICE_BIG_ENDIAN);
    memory_region_init_io(&s->iob, NULL, &niagara_iob_ops, s, "sun4v-iob",
                          0x1000);
    memory_region_add_subregion(sysmem, NIAGARA_IOBBASE, &s->iob);
    create_unimplemented_device("sun4v-dram", 0x9700000000ULL, 0x4000);
    create_unimplemented_device("sun4v-l2c", 0xa900000000ULL, 0x100);
    create_unimplemented_device("sun4v-l2-een", 0xaa00000000ULL, 0x100);
    create_unimplemented_device("sun4v-l2-esr", 0xab00000000ULL, 0x100);
    create_unimplemented_device("sun4v-l2-ear", 0xac00000000ULL, 0x100);
    create_unimplemented_device("sun4v-ssi", 0xff00000000ULL, 0x20000);
    create_unimplemented_device("sun4v-hv-uart", 0xfff0c2c000ULL, 0x100);
    sun4v_rtc_init(NIAGARA_RTC_BASE);
}

static void niagara_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Sun4v platform, Niagara";
    mc->init = niagara_init;
    mc->max_cpus = NIAGARA_MAX_CPUS;
    mc->default_boot_order = "c";
    mc->default_cpu_type = SPARC_CPU_TYPE_NAME("Sun-UltraSparc-T1");
    mc->default_ram_id = "sun4v-partition.ram";
}

static const TypeInfo niagara_type = {
    .name = MACHINE_TYPE_NAME("niagara"),
    .parent = TYPE_MACHINE,
    .class_init = niagara_class_init,
};

static void niagara_register_types(void)
{
    type_register_static(&niagara_type);
}

type_init(niagara_register_types)
