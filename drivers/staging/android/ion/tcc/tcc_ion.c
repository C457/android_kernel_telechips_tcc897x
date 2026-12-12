/****************************************************************************
linux/driver/gpu/ion/tcc/tcc_ion.c
Description: TCC ION device driver

Copyright (C) 2013 Telechips Inc.

This program is free software; you can redistribute it and/or modify it under the terms
of the GNU General Public License as published by the Free Software Foundation;
either version 2 of the License, or (at your option) any later version.

This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR
PURPOSE. See the GNU General Public License for more details.

You should have received a copy of the GNU General Public License along with
this program; if not, write to the Free Software Foundation, Inc., 59 Temple Place,
Suite 330, Boston, MA 02111-1307 USA
****************************************************************************/

#include <linux/module.h>
#include <linux/err.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include "../../uapi/ion.h"
#include "../ion_priv.h"
#include <soc/tcc/pmap.h>

struct tcc_ion_device {
	struct ion_device *idev;
	unsigned int nr;
	struct ion_heap *heaps[];
};

static struct ion_platform_data *tcc_ion_parse_dt(struct platform_device *pdev)
{
	struct device_node *node = pdev->dev.of_node;
	struct device_node *child;
	struct ion_platform_data *pdata;
	int ret;

	pdata = devm_kzalloc(&pdev->dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return ERR_PTR(-ENOMEM);

	pdata->heaps = devm_kcalloc(&pdev->dev, of_get_child_count(node),
				    sizeof(*pdata->heaps), GFP_KERNEL);
	if (!pdata->heaps)
		return ERR_PTR(-ENOMEM);

	for_each_child_of_node(node, child) {
		struct ion_platform_heap *heap = &pdata->heaps[pdata->nr];
		u32 type;

		ret = of_property_read_u32(child, "reg", &type);
		if (ret)
			goto put_child;

		heap->id = pdata->nr;
		heap->type = type;
		ret = of_property_read_string(child, "telechips,ion-heap-name",
					      &heap->name);
		if (ret)
			goto put_child;

		if (heap->type == ION_HEAP_TYPE_CARVEOUT) {
			pmap_t reserved;

			if (!pmap_get_info("ump_reserved", &reserved) ||
			    !reserved.size) {
				ret = -ENODEV;
				goto put_child;
			}
			heap->base = reserved.base;
			heap->size = reserved.size;
		}
		pdata->nr++;
	}
	return pdata;

put_child:
	of_node_put(child);
	return ERR_PTR(ret);
}

static void tcc_ion_destroy_heaps(struct tcc_ion_device *tcc)
{
	while (tcc->nr)
		ion_heap_destroy(tcc->heaps[--tcc->nr]);
}

static int tcc_ion_probe(struct platform_device *pdev)
{
	struct ion_platform_data *pdata = dev_get_platdata(&pdev->dev);
	struct tcc_ion_device *tcc;
	int i, err;

	if (pdev->dev.of_node) {
		pdata = tcc_ion_parse_dt(pdev);
		if (IS_ERR(pdata))
			return PTR_ERR(pdata);
	}
	if (!pdata || !pdata->heaps || pdata->nr <= 0 ||
	    pdata->nr > ION_NUM_HEAP_IDS)
		return -EINVAL;

	tcc = devm_kzalloc(&pdev->dev, sizeof(*tcc) +
			   pdata->nr * sizeof(*tcc->heaps), GFP_KERNEL);
	if (!tcc)
		return -ENOMEM;

	/* Build all heaps before publishing any of them to ION. */
	for (i = 0; i < pdata->nr; i++) {
		struct ion_platform_heap *data = &pdata->heaps[i];
		struct ion_heap *heap;

		/* Legacy DTs include the disabled system-contiguous heap.
		 * Keep the original IDs: userspace selects carveout by bit 2.
		 */
		if (data->type == ION_HEAP_TYPE_SYSTEM_CONTIG) {
			dev_info(&pdev->dev, "skipping disabled heap %s\n",
				 data->name);
			continue;
		}

		heap = ion_heap_create(data);
		if (IS_ERR_OR_NULL(heap)) {
			err = heap ? PTR_ERR(heap) : -ENOMEM;
			goto err_heaps;
		}
		tcc->heaps[tcc->nr++] = heap;
	}
	if (!tcc->nr)
		return -ENODEV;

	tcc->idev = ion_device_create(NULL);
	if (IS_ERR_OR_NULL(tcc->idev)) {
		err = tcc->idev ? PTR_ERR(tcc->idev) : -ENOMEM;
		goto err_heaps;
	}

	for (i = 0; i < tcc->nr; i++)
		ion_device_add_heap(tcc->idev, tcc->heaps[i]);

	platform_set_drvdata(pdev, tcc);
	return 0;

err_heaps:
	tcc_ion_destroy_heaps(tcc);
	return err;
}

static int tcc_ion_remove(struct platform_device *pdev)
{
	struct tcc_ion_device *tcc = platform_get_drvdata(pdev);

	ion_device_destroy(tcc->idev);
	tcc_ion_destroy_heaps(tcc);
	return 0;
}

#ifdef CONFIG_OF
static struct of_device_id tcc_ion_of_match[] = {
	{ .compatible = "telechips,tcc-ion" },
	{},
};
MODULE_DEVICE_TABLE(of, tcc_ion_of_match);
#endif

static struct platform_driver tcc_ion_driver = {
	.probe = tcc_ion_probe,
	.remove = tcc_ion_remove,
	.driver = {
		.name = "ion-tcc",
		.owner = THIS_MODULE,
		.of_match_table = of_match_ptr(tcc_ion_of_match),
	},
};

static int __init ion_init(void)
{
	printk("ion_init\n");
	return platform_driver_register(&tcc_ion_driver);
}

subsys_initcall(ion_init);
