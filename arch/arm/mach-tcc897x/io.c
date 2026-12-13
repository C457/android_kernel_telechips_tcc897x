/*
 * linux/arch/arm/mach-tcc897x/io.c
 *
 * Author: <linux@telechips.com>
 * Created: April, 2015
 * Description: TCC897x mapping code
 *
 * Copyright (C) Telechips, Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/bootmem.h>
#include <linux/init.h>
#include <linux/memblock.h>
#include <linux/platform_device.h>
#include <linux/pstore_ram.h>
#include <linux/sizes.h>

#include <asm/tlb.h>
#include <asm/mach/map.h>
#include <asm/io.h>

#include <mach/bsp.h>
#include <mach/tcc_sram.h>
#include <soc/tcc/pmap.h>

#ifdef CONFIG_ARM_TRUSTZONE
#include <mach/smc.h>
#endif

void __cpu_early_init(void);

#if defined(__TODO__)
extern void IO_UTIL_ReadECID(void);
#endif
#ifdef CONFIG_OF
extern int pmap_early_init(void);
#endif

#ifdef CONFIG_SUPPORT_TCC_NSK
#define NSK_MEMBLOCK_START	0x83800000
#define NSK_MEMBLOCK_SIZE	0x01800000 //24MB Block For NSK 
#endif

/*
 * The machine specific code may provide the extra mapping besides the
 * default mapping provided here.
 */
static struct map_desc tcc897x_io_desc[] __initdata = {
	{
		.virtual	= 0xF0000000,
		.pfn		= __phys_to_pfn(0x10000000), //Internel SRAM
		.length		= 0x00010000,	/* 64KB */
		.type		= MT_MEMORY_TCC
	},
	{
		.virtual	= 0xF1000000,
		.pfn		= __phys_to_pfn(0x70000000), //Graphic Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xF2000000,
		.pfn		= __phys_to_pfn(0x71000000), //HSIO Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xF3000000,
		.pfn		= __phys_to_pfn(0x72000000), //Display Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xF4000000,
		.pfn		= __phys_to_pfn(0x73000000), //Memory Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xF5000000,
		.pfn		= __phys_to_pfn(0x74000000), //SMU Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xF6000000,
		.pfn		= __phys_to_pfn(0x75000000), //Video Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xF7000000,
		.pfn		= __phys_to_pfn(0x76000000), //IO Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xF8000000,
		.pfn		= __phys_to_pfn(0x77000000), //CPU Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xF9000000,
		.pfn		= __phys_to_pfn(0x78000000), //DAP(Debug)
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
	{
		.virtual	= 0xFA000000,
		.pfn		= __phys_to_pfn(0x79000000), //Cortex-M4 Bus
		.length		= 0x01000000,
		.type		= MT_DEVICE
	},
};

static void __init tcc_reserve_sdram(void)
{
	pmap_t pmap;
	unsigned long start, size;

#ifdef CONFIG_ARM_TRUSTZONE
	if (memblock_remove(TZ_SECUREOS_BASE, TZ_SECUREOS_SIZE))
		BUG_ON(1);
#endif

#ifdef CONFIG_SUPPORT_TCC_NSK
	if(memblock_remove(NSK_MEMBLOCK_START, NSK_MEMBLOCK_SIZE))
		BUG_ON(1);
#endif

#ifdef CONFIG_OF
	pmap_early_init();
#endif

	if(pmap_get_info("total", &pmap)){
		start = pmap.base; 
		size = pmap.size;

		if (memblock_remove(start, size) == 0) {
			printk(KERN_INFO "Total reserved memory: base=0x%lx, size=0x%lx\n", start, size);
		} else {
			printk(KERN_INFO "Can't reserve memory (base=0x%lx, size=0x%lx)\n", start, size);
		}
	}
}

#ifdef CONFIG_TCC_DAUDIO_RAMOOPS
/*
 * LK supplies a separate DTB. Keep a fixed address above the boot images
 * and below both LK's early camera buffers and the kernel's AVN PMAP.
 */
#define DAUDIO_RAMOOPS_BASE	0xa2000000

static struct ramoops_platform_data daudio_ramoops __initdata = {
	.mem_size	= SZ_1M,
	.record_size	= SZ_128K,
#ifdef CONFIG_PSTORE_CONSOLE
	.console_size	= SZ_512K,
#endif
	.dump_oops	= 1,
	.ecc_info.ecc_size = 16,
};

static void __init daudio_reserve_ramoops(void)
{
	phys_addr_t base = DAUDIO_RAMOOPS_BASE;
	phys_addr_t size = daudio_ramoops.mem_size;

	if (!memblock_is_region_memory(base, size) ||
	    memblock_is_region_reserved(base, size) ||
	    memblock_reserve(base, size)) {
		pr_err("D-Audio: cannot reserve ramoops at %pa\n", &base);
		return;
	}

	daudio_ramoops.mem_address = base;
}

static int __init daudio_register_ramoops(void)
{
	struct ramoops_platform_data *data = &daudio_ramoops;
	struct platform_device *pdev;

	if (!data->mem_address)
		return 0;

	pdev = platform_device_register_data(NULL, "ramoops",
					     PLATFORM_DEVID_NONE, data,
					     sizeof(*data));
	if (IS_ERR(pdev))
		pr_err("ramoops: registration failed: %ld\n", PTR_ERR(pdev));

	return PTR_ERR_OR_ZERO(pdev);
}
arch_initcall(daudio_register_ramoops);
#endif

void __init tcc_mem_reserve(void)
{
	tcc_reserve_sdram();
#ifdef CONFIG_TCC_DAUDIO_RAMOOPS
	daudio_reserve_ramoops();
#endif
}

/*
 * Maps common IO regions for tcc897x.
 */
void __init tcc_map_common_io(void)
{
	iotable_init(tcc897x_io_desc, ARRAY_SIZE(tcc897x_io_desc));

	/* Normally devicemaps_init() would flush caches and tlb after
	 * mdesc->map_io(), but we must also do it here because of the CPU
	 * revision check below.
	 */
	local_flush_tlb_all();
	flush_cache_all();

	__cpu_early_init();
	tcc_sram_init();

#if defined(__TODO__)
	IO_UTIL_ReadECID();
#endif
}
