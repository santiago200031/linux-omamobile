// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PCIe MSI controller (qcom,pci-msi)
 *
 * Stock Qualcomm ARM64 SoCs (SM8250 and relatives) do not use the DesignWare
 * iMSI-RX for their PCIe root complexes. Each root complex has a memory
 * doorbell register (all instances share the address 0x17a10040 on SM8250)
 * with its own bank of 32 parent SPIs; the bank is selected by the root
 * complex the MSI TLP arrived on, i.e. by the physical path, not by the
 * address. The endpoint performs a normal translated DMA write to the
 * doorbell and the block raises the selected SPI.
 *
 * This driver exposes one such bank as a hierarchical MSI parent domain on
 * top of the GIC, modeled on irq-gic-v3-mbi.c (doorbell + SPI bitmap +
 * iommu_dma_prepare_msi() in alloc, msi_msg_set_addr() in compose). A PCIe
 * root complex points at its bank with "msi-parent", which also turns the
 * DesignWare iMSI-RX off for that host (dw_pcie_host_init() only uses
 * iMSI-RX when there is no msi-parent/msi-map and no msi_init op).
 *
 * Message data convention: data_base ORed with the bank offset. Stock
 * names this bank's vectors gic_msm_pci_msi 0x10080000+i, so the base is
 * 0x10080000 for the 0x340 bank. A wrong value here is safe: the doorbell
 * is real memory, so the write either raises the wrong SPI (visible in
 * /proc/interrupts) or none at all.
 *
 * Copyright (C) 2026 The Omarchy Mobile Authors
 */

#include <linux/bitmap.h>
#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/kernel.h>
#include <linux/msi.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include <linux/irqchip/irq-msi-lib.h>

struct qcom_pci_msi {
	struct device	*dev;
	void __iomem	*base;
	phys_addr_t	doorbell;
	u32		spi_start;
	u32		nr_spis;
	u32		data_base;	/* bank prefix ORed with the vector offset */
	unsigned long	*bm;
	struct mutex	lock;		/* guards the vector bitmap */
};

static struct irq_chip qcom_pci_msi_irq_chip = {
	.name			= "QCOM-PCI-MSI",
	.irq_mask		= irq_chip_mask_parent,
	.irq_unmask		= irq_chip_unmask_parent,
	.irq_eoi		= irq_chip_eoi_parent,
	.irq_set_affinity	= irq_chip_set_affinity_parent,
};

static int qcom_pci_msi_gic_domain_alloc(struct irq_domain *domain,
					 unsigned int virq,
					 irq_hw_number_t hwirq)
{
	struct irq_fwspec fwspec;
	struct irq_data *d;
	int err;

	if (!is_of_node(domain->parent->fwnode))
		return -EINVAL;

	/*
	 * The parent SPIs are edge-triggered MSIs, same as MBI/GICv2m.
	 * param[0] = 0 selects SPI, param[1] is the SPI number.
	 */
	fwspec.fwnode = domain->parent->fwnode;
	fwspec.param_count = 3;
	fwspec.param[0] = 0;
	fwspec.param[1] = hwirq;
	fwspec.param[2] = IRQ_TYPE_EDGE_RISING;

	err = irq_domain_alloc_irqs_parent(domain, virq, 1, &fwspec);
	if (err)
		return err;

	d = irq_domain_get_irq_data(domain->parent, virq);

	return d->chip->irq_set_type(d, IRQ_TYPE_EDGE_RISING);
}

static int qcom_pci_msi_domain_alloc(struct irq_domain *domain,
				     unsigned int virq, unsigned int nr_irqs,
				     void *args)
{
	msi_alloc_info_t *info = args;
	struct qcom_pci_msi *msi = domain->host_data;
	unsigned long offset;
	int i, err = 0;

	mutex_lock(&msi->lock);
	offset = bitmap_find_free_region(msi->bm, msi->nr_spis,
					 get_count_order(nr_irqs));
	mutex_unlock(&msi->lock);

	if (offset >= msi->nr_spis)
		return -ENOSPC;

	/*
	 * The middle-domain hwirq is the vector offset within the bank
	 * (0-31). The endpoint sends data_base ORed with that offset and
	 * the block raises the bank's (offset)th parent SPI, i.e.
	 * spi_start + offset on the GIC side. Classic multi-message MSI
	 * shares one data value across vectors with the device ORing in
	 * the vector number, and the bitmap alignment above keeps the low
	 * bits clear for that. Stock names the modem's ten MHI vectors
	 * gic_msm_pci_msi 0x10080000+i and the Wi-Fi vectors 0x80000+i, so
	 * the base is 0x80000 with the bank number in bit 28. A bare
	 * offset or an absolute SPI number is silently dropped by the
	 * block: no fault, no interrupt.
	 */

	/*
	 * The doorbell is real memory (a register the endpoint writes),
	 * so the message address needs a mapping in the endpoint's IOMMU
	 * domain. This is the iommu_dma_prepare_msi() case that is correct:
	 * GIC ITS, MBI and GICv2m all do the same. It must NOT be combined
	 * with a DesignWare iMSI-RX PCIE_MSI_ADDR, which matches the
	 * address inside the controller instead.
	 */
	err = iommu_dma_prepare_msi(info->desc, msi->doorbell);
	if (err)
		goto err_free_bitmap;

	for (i = 0; i < nr_irqs; i++) {
		err = qcom_pci_msi_gic_domain_alloc(domain, virq + i,
						    msi->spi_start + offset + i);
		if (err)
			goto err_free_parent;

		irq_domain_set_hwirq_and_chip(domain, virq + i, offset + i,
					      &qcom_pci_msi_irq_chip, msi);
	}

	return 0;

err_free_parent:
	irq_domain_free_irqs_parent(domain, virq, i);
err_free_bitmap:
	mutex_lock(&msi->lock);
	bitmap_release_region(msi->bm, offset, get_count_order(nr_irqs));
	mutex_unlock(&msi->lock);

	return err;
}

static void qcom_pci_msi_domain_free(struct irq_domain *domain,
				     unsigned int virq, unsigned int nr_irqs)
{
	struct irq_data *d = irq_domain_get_irq_data(domain, virq);
	struct qcom_pci_msi *msi = irq_data_get_irq_chip_data(d);

	irq_domain_free_irqs_parent(domain, virq, nr_irqs);

	mutex_lock(&msi->lock);
	bitmap_release_region(msi->bm, d->hwirq,
			      get_count_order(nr_irqs));
	mutex_unlock(&msi->lock);
}

static const struct irq_domain_ops qcom_pci_msi_domain_ops = {
	.select	= msi_lib_irq_domain_select,
	.alloc	= qcom_pci_msi_domain_alloc,
	.free	= qcom_pci_msi_domain_free,
};

static void qcom_pci_msi_compose_msg(struct irq_data *data, struct msi_msg *msg)
{
	/*
	 * Like MBI, this runs on the leaf (PCI device domain) irq_data: the
	 * per-device chip copy carries this callback, so the bank state and
	 * the allocated SPI live on the middle-domain irq_data, i.e.
	 * data->parent_data. A first version of this driver read them off
	 * data itself and oopsed on NULL chip_data in pcie_portdrv_probe's
	 * async MSI allocation at boot (Stage 4).
	 */
	struct irq_data *parent = data->parent_data;
	struct qcom_pci_msi *msi = irq_data_get_irq_chip_data(parent);

	/* The endpoint sends data_base ORed with the bank offset. */
	msg->data = msi->data_base | parent->hwirq;
	msi_msg_set_addr(irq_data_get_msi_desc(data), msg, msi->doorbell);
}

static bool qcom_pci_msi_init_dev_msi_info(struct device *dev,
					   struct irq_domain *domain,
					   struct irq_domain *real_parent,
					   struct msi_domain_info *info)
{
	if (!msi_lib_init_dev_msi_info(dev, domain, real_parent, info))
		return false;

	switch (info->bus_token) {
	case DOMAIN_BUS_PCI_DEVICE_MSI:
	case DOMAIN_BUS_PCI_DEVICE_MSIX:
		info->chip->irq_compose_msi_msg = qcom_pci_msi_compose_msg;
		return true;

	default:
		WARN_ON_ONCE(1);
		return false;
	}
}

#define QCOM_PCI_MSI_FLAGS_REQUIRED	(MSI_FLAG_USE_DEF_DOM_OPS |	\
					 MSI_FLAG_USE_DEF_CHIP_OPS |	\
					 MSI_FLAG_PCI_MSI_MASK_PARENT)

#define QCOM_PCI_MSI_FLAGS_SUPPORTED	(MSI_GENERIC_FLAGS_MASK |	\
					 MSI_FLAG_PCI_MSIX |		\
					 MSI_FLAG_MULTI_PCI_MSI)

static const struct msi_parent_ops qcom_pci_msi_parent_ops = {
	.supported_flags	= QCOM_PCI_MSI_FLAGS_SUPPORTED,
	.required_flags	= QCOM_PCI_MSI_FLAGS_REQUIRED,
	.chip_flags		= MSI_CHIP_FLAG_SET_EOI,
	.bus_select_token	= DOMAIN_BUS_NEXUS,
	.bus_select_mask	= MATCH_PCI_MSI,
	.prefix			= "QCOM-PCI-MSI-",
	.init_dev_msi_info	= qcom_pci_msi_init_dev_msi_info,
};

/*
 * Offline bring-up knob (Stage 4): writing a value here performs the
 * same 32-bit write the endpoint would do, straight from the AP. It
 * answers "which data value raises which SPI" without a modem rebind:
 * watch the per-vector counts in /proc/interrupts. A spurious MHI BHI
 * interrupt is benign — its handler reads the EE and, with the device
 * in SBL, creates the Sahara channels, which is the goal anyway.
 */
static int qcom_pci_msi_fire_set(void *data, u64 val)
{
	struct qcom_pci_msi *msi = data;

	writel((u32)val, msi->base);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(qcom_pci_msi_fire_fops, NULL,
			 qcom_pci_msi_fire_set, "%llu\n");

/*
 * Control experiment: the GICD's own SETSPI register raises a parent SPI
 * directly, bypassing the doorbell block. If writing an allocated SPI
 * number here increments its /proc/interrupts count, the GIC side
 * (parent mapping, unmask, handler) is proven and only the doorbell
 * block is suspect. If it stays silent too, the GIC delivery itself is
 * broken.
 */
#define GICD_SETSPI_NSR 0x40

static void __iomem *qcom_pci_msi_gicd;

static int qcom_pci_msi_setspi_set(void *data, u64 val)
{
	if (!qcom_pci_msi_gicd)
		return -ENODEV;

	writel((u32)val, qcom_pci_msi_gicd + GICD_SETSPI_NSR);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(qcom_pci_msi_setspi_fops, NULL,
			 qcom_pci_msi_setspi_set, "%llu\n");

static const struct of_device_id qcom_pci_msi_of_match[] = {
	{ .compatible = "qcom,pci-msi" },
	{},
};

static int qcom_pci_msi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *gic_node;
	struct qcom_pci_msi *msi;
	struct resource *res;
	struct irq_domain *gic_domain;
	struct irq_domain_info info;
	u32 type, first, count;
	int i, ret;

	if (!of_property_read_bool(np, "msi-controller")) {
		dev_err(dev, "missing msi-controller property\n");
		return -ENODEV;
	}

	msi = devm_kzalloc(dev, sizeof(*msi), GFP_KERNEL);
	if (!msi)
		return -ENOMEM;

	msi->dev = dev;
	mutex_init(&msi->lock);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		dev_err(dev, "missing doorbell reg\n");
		return -ENODEV;
	}
	msi->doorbell = res->start;

	msi->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(msi->base))
		return PTR_ERR(msi->base);

	/*
	 * The parent SPIs come from the "interrupts" list: one <type num
	 * flags> triplet per vector. Stock lists 32 contiguous SPIs per
	 * root complex (0x340-0x35f for PCIe2, the modem link).
	 */
	count = of_irq_count(np);
	if (count < 1) {
		dev_err(dev, "no parent interrupts\n");
		return -ENODEV;
	}

	ret = of_property_read_u32_index(np, "interrupts", 0, &type);
	ret |= of_property_read_u32_index(np, "interrupts", 1, &first);
	if (ret || type != 0) {
		dev_err(dev, "parent interrupts are not SPIs\n");
		return -EINVAL;
	}

	for (i = 1; i < count; i++) {
		u32 t, n;

		ret = of_property_read_u32_index(np, "interrupts", 3 * i, &t);
		ret |= of_property_read_u32_index(np, "interrupts", 3 * i + 1, &n);
		if (ret || t != 0 || n != first + i) {
			dev_err(dev, "parent SPIs are not contiguous\n");
			return -EINVAL;
		}
	}

	msi->spi_start = first;
	msi->nr_spis = count;

	/*
	 * The message data is data_base ORed with the bank offset. Stock
	 * names this bank's (0x340-0x35f, the modem link) vectors
	 * gic_msm_pci_msi 0x10080000+i, so the base is 0x10080000. Only
	 * this bank exists in mainline; a second bank would need its own
	 * base read off stock's interrupt list, not a formula.
	 */
	if (first != 0x340 || count != 32) {
		dev_err(dev, "only the 0x340 bank is known\n");
		return -EINVAL;
	}
	msi->data_base = 0x10080000;

	msi->bm = devm_bitmap_zalloc(dev, msi->nr_spis, GFP_KERNEL);
	if (!msi->bm)
		return -ENOMEM;

	/*
	 * One debug read proves Linux can touch the doorbell before any
	 * endpoint mapping exists. The doorbell is outside the GICD
	 * (0x17a00000-0x17a0ffff) and GICR (0x17a60000+) windows and no
	 * mainline driver owns it.
	 */
	dev_info(dev, "doorbell %pa reads %#x, %u SPIs from %u\n",
		 &msi->doorbell, readl_relaxed(msi->base),
		 msi->nr_spis, msi->spi_start);

	gic_node = of_irq_find_parent(np);
	if (!gic_node) {
		dev_err(dev, "failed to find parent irq controller\n");
		return -ENODEV;
	}

	gic_domain = irq_find_host(gic_node);
	of_node_put(gic_node);
	if (!gic_domain) {
		dev_err(dev, "failed to find GIC domain\n");
		return -ENXIO;
	}

	memset(&info, 0, sizeof(info));
	info.fwnode = of_fwnode_handle(np);
	info.ops = &qcom_pci_msi_domain_ops;
	info.host_data = msi;
	info.parent = gic_domain;

	if (!msi_create_parent_irq_domain(&info, &qcom_pci_msi_parent_ops)) {
		dev_err(dev, "failed to create MSI domain\n");
		return -ENOMEM;
	}

	platform_set_drvdata(pdev, msi);

	debugfs_create_file("qcom-pci-msi-fire", 0200, NULL, msi,
			    &qcom_pci_msi_fire_fops);

	/*
	 * The GICD base (0x17a00000) is SoC-fixed; the doorbell sits just
	 * past its 64 KiB window at 0x17a10040, which is why the probe was
	 * able to confirm no mainline driver owns it.
	 */
	if (!qcom_pci_msi_gicd)
		qcom_pci_msi_gicd = ioremap(0x17a00000, SZ_64K);
	if (qcom_pci_msi_gicd)
		debugfs_create_file("qcom-pci-msi-setspi", 0200, NULL, msi,
				    &qcom_pci_msi_setspi_fops);

	return 0;
}

static struct platform_driver qcom_pci_msi_driver = {
	.probe	= qcom_pci_msi_probe,
	.driver	= {
		.name		= "qcom-pci-msi",
		.of_match_table	= qcom_pci_msi_of_match,
	},
};
builtin_platform_driver(qcom_pci_msi_driver);
