// SPDX-License-Identifier: GPL-2.0-only
/*
 * extcon-max77705.c - Maxim MAX77705 integrated MUIC/USBC extcon driver
 *
 * This driver manages the MAX77705's internal USBC/CCIC block (I2C address
 * 0x25) which is a companion I2C slave of the main PMIC (0x66). It provides
 * extcon notifications for USB cable detection (USB, USB_HOST, charger types)
 * and jig detection via ADC-based cable resistance measurement.
 *
 * The USBC block communicates via direct register reads from the I2C slave
 * at address 0x25. BC 1.2 detection, CC status, and UIDADC are read from
 * the USBC status registers to determine cable type and orientation.
 *
 * Copyright (C) 2017 Samsung Electronics, Inc.
 * Copyright (C) 2017 Maxim Integrated Products, Inc.
 * Copyright (C) 2025 Omarchy Mobile contributors
 */

#include <linux/delay.h>
#include <linux/extcon-provider.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/mfd/max77693-common.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>

/* USBC block I2C slave address (companion of main PMIC at 0x66) */
#define MAX77705_USBC_I2C_ADDR		0x25

/* USBC register addresses (direct I2C access) */
#define MAX77705_USBC_REG_UIC_INT		0x02
#define MAX77705_USBC_REG_CC_INT		0x03
#define MAX77705_USBC_REG_PD_INT		0x04
#define MAX77705_USBC_REG_VDM_INT		0x05
#define MAX77705_USBC_REG_USBC_STATUS1		0x06
#define MAX77705_USBC_REG_USBC_STATUS2		0x07
#define MAX77705_USBC_REG_BC_STATUS		0x08
#define MAX77705_USBC_REG_CC_STATUS0		0x0A
#define MAX77705_USBC_REG_CC_STATUS1		0x0B
#define MAX77705_USBC_REG_PD_STATUS0		0x0C
#define MAX77705_USBC_REG_PD_STATUS1		0x0D
#define MAX77705_USBC_REG_UIC_INT_M		0x0E
#define MAX77705_USBC_REG_CC_INT_M		0x0F
#define MAX77705_USBC_REG_PD_INT_M		0x10
#define MAX77705_USBC_REG_VDM_INT_M		0x11

/* BC_STATUS register bits */
#define MAX77705_USBC_BC_VBUSDET			BIT(7)
#define MAX77705_USBC_BC_CHGTYP_MASK		GENMASK(1, 0)

/* CC_STATUS0/1 bits */
#define MAX77705_USBC_CC_CCSTAT_MASK		GENMASK(2, 0)
#define MAX77705_USBC_CC_CCISTAT_MASK		GENMASK(5, 4)
#define MAX77705_USBC_CC_CCPINSTAT_MASK		GENMASK(7, 6)

/* USBC_STATUS1 bits */
#define MAX77705_USBC_UIDADC_MASK			GENMASK(2, 0)
#define MAX77705_USBC_VBADC_MASK			GENMASK(7, 4)

/* Interrupt masks (initial values) */
#define MAX77705_USBC_UIC_INT_M_INIT		0x04
#define MAX77705_USBC_CC_INT_M_INIT		0x20
#define MAX77705_USBC_PD_INT_M_INIT		0x00
#define MAX77705_USBC_VDM_INT_M_INIT		0xF0

/* CC Pin states */
#define MAX77705_USBC_CC_NO_CONNECTION		0
#define MAX77705_USBC_CC_SINK			1
#define MAX77705_USBC_CC_SOURCE			2
#define MAX77705_USBC_CC_AUDIO_ACCESSORY	3
#define MAX77705_USBC_CC_DEBUG_ACCESSORY	4
#define MAX77705_USBC_CC_ERROR			5

/* CCI (allowed VBUS current in UFP mode) */
#define MAX77705_USBC_CCI_NOT_IN_UFP		0
#define MAX77705_USBC_CCI_500MA			1
#define MAX77705_USBC_CCI_1_5A			2
#define MAX77705_USBC_CCI_3_0A			3
#define MAX77705_USBC_CCI_SHORT			4

/* Charge type (BC 1.2 detection) */
#define MAX77705_USBC_CHGTYP_NOTHING		0
#define MAX77705_USBC_CHGTYP_USB_SDP		1
#define MAX77705_USBC_CHGTYP_CDP			2
#define MAX77705_USBC_CHGTYP_DCP			3

/* UIDADC values (cable resistance detection) */
#define MAX77705_USBC_UID_GND			0
#define MAX77705_USBC_UID_255KOHM		3
#define MAX77705_USBC_UID_301KOHM		4
#define MAX77705_USBC_UID_523KOHM		5
#define MAX77705_USBC_UID_619KOHM		6
#define MAX77705_USBC_UID_OPEN			7

/* Maximum I2C read length for status registers */
#define MAX77705_USBC_MAX_READ_LEN		16

/* Delay for cable detection debounce */
#define MAX77705_USBC_DETECT_DELAY_MS		100

/*
 * struct max77705_muic_info - MAX77705 MUIC/USBC driver context
 *
 * @dev: device pointer
 * @i2c: I2C client for the USBC block (0x25)
 * @max77705: parent MFD device
 * @irq_data: regmap IRQ chip data (for IRQ mapping)
 * @edev: extcon device
 * @lock: protects cable state and I2C access
 * @irq: threaded IRQ number
 * @irq_work: work for processing IRQ events
 * @wq_detcable: delayed work for cable detection debounce
 *
 * @prev_cable_type: previously reported cable type
 * @prev_chg_type: previously reported charger type
 * @prev_gnd_type: previously reported ground type
 *
 * @status: cached USBC register values
 */
struct max77705_muic_info {
	struct device *dev;
	struct i2c_client *i2c;
	struct max77693_dev *max77705;
	struct regmap_irq_chip_data *irq_data;
	struct extcon_dev *edev;

	struct mutex lock; /* protects cable state and I2C access */
	int irq;
	struct work_struct irq_work;
	struct delayed_work wq_detcable;

	int prev_cable_type;
	int prev_chg_type;
	int prev_gnd_type;

	u8 status[MAX77705_USBC_MAX_READ_LEN];
};

/* Extcon cable IDs supported by this driver */
static const unsigned int max77705_muic_cable[] = {
	EXTCON_USB,
	EXTCON_USB_HOST,
	EXTCON_CHG_USB_SDP,
	EXTCON_CHG_USB_DCP,
	EXTCON_CHG_USB_CDP,
	EXTCON_JIG,
	EXTCON_NONE,
};

/*
 * max77705_usbc_reg_write - Write a register on the USBC block
 * @info: driver context
 * @reg: register address
 * @val: value to write
 */
static int max77705_usbc_reg_write(struct max77705_muic_info *info,
				   u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(info->i2c, reg, val);
}

/*
 * max77705_usbc_bulk_read - Read multiple registers from the USBC block
 * @info: driver context
 * @reg: starting register address
 * @len: number of bytes to read
 * @buf: output buffer
 *
 * Reads consecutive registers from the USBC block.
 * Reads STATUS1, STATUS2, BC_STATUS, CC_INT_M,
 * CC_STATUS0, CC_STATUS1, PD_STATUS0, PD_STATUS1,
 * UIC_INT_M, UIC_INT, CC_INT (11 bytes total).
 */
static int max77705_usbc_bulk_read(struct max77705_muic_info *info,
				   u8 reg, int len, u8 *buf)
{
	struct i2c_client *i2c = info->i2c;
	struct i2c_msg msgs[2];
	u8 reg_addr = reg;
	int ret;

	/* Write register address */
	msgs[0].addr = i2c->addr;
	msgs[0].flags = 0;
	msgs[0].len = 1;
	msgs[0].buf = &reg_addr;

	/* Read data */
	msgs[1].addr = i2c->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len;
	msgs[1].buf = buf;

	ret = i2c_transfer(i2c->adapter, msgs, 2);
	if (ret != 2) {
		if (ret >= 0)
			ret = -EIO;
		dev_err(info->dev, "i2c read failed: reg=0x%02x len=%d ret=%d\n",
			reg, len, ret);
		return ret;
	}

	return 0;
}

/*
 * max77705_muic_read_status - Read USBC status registers
 * @info: driver context
 *
 * Reads the core status registers (USBC_STATUS1, USBC_STATUS2, BC_STATUS,
 * CC_STATUS0, CC_STATUS1) to determine cable state.
 */
static int max77705_muic_read_status(struct max77705_muic_info *info)
{
	int ret;

	/* Read 11 bytes: STATUS1, STATUS2, BC_STATUS, CC_INT_M,
	 * CC_STATUS0, CC_STATUS1, PD_STATUS0, PD_STATUS1,
	 * UIC_INT_M, UIC_INT, CC_INT
	 */
	ret = max77705_usbc_bulk_read(info, MAX77705_USBC_REG_USBC_STATUS1,
				      11, info->status);
	if (ret)
		return ret;

	return 0;
}

/*
 * max77705_muic_parse_cable - Determine cable type from status registers
 * @info: driver context
 * @cable_type: output extcon cable type
 * @chg_type: output charger type
 * @gnd_type: output ground type
 *
 * Parses the USBC status registers to determine what cable is attached.
 *
 * Returns 0 on success, negative errno on failure.
 *
 * Note: VBUS is not present when no cable is plugged in, and also when
 * an unpowered OTG hub/device is connected (CCSTAT == SOURCE, VBUS
 * remains off until we enable the OTG boost). So we must check CC_STATUS
 * and UIDADC regardless of VBUSDET to detect OTG host mode and jig
 * adapters that don't supply VBUS.
 */
static int max77705_muic_parse_cable(struct max77705_muic_info *info,
				     int *cable_type, int *chg_type,
				     int *gnd_type)
{
	u8 bc_status, cc_status0, cc_status1, uidadc;
	int cc_pin_state;

	if (!cable_type || !chg_type || !gnd_type)
		return -EINVAL;

	bc_status = info->status[2]; /* BC_STATUS */
	cc_status0 = info->status[4]; /* CC_STATUS0 */
	cc_status1 = info->status[5]; /* CC_STATUS1 */
	uidadc = info->status[0] & MAX77705_USBC_UIDADC_MASK; /* USBC_STATUS1 */

	/* Determine ground type from UIDADC first (works with or without VBUS) */
	switch (uidadc) {
	case MAX77705_USBC_UID_GND:
		*gnd_type = EXTCON_USB_HOST;
		break;
	case MAX77705_USBC_UID_255KOHM:
	case MAX77705_USBC_UID_301KOHM:
	case MAX77705_USBC_UID_523KOHM:
	case MAX77705_USBC_UID_619KOHM:
		*gnd_type = EXTCON_JIG;
		break;
	default:
		*gnd_type = EXTCON_NONE;
		break;
	}

	/* Determine CC pin state from CC_STATUS registers */
	cc_pin_state = (cc_status1 & MAX77705_USBC_CC_CCSTAT_MASK);
	switch (cc_pin_state) {
	case MAX77705_USBC_CC_NO_CONNECTION:
	case MAX77705_USBC_CC_AUDIO_ACCESSORY:
	case MAX77705_USBC_CC_DEBUG_ACCESSORY:
	case MAX77705_USBC_CC_ERROR:
		*cable_type = EXTCON_NONE;
		break;
	case MAX77705_USBC_CC_SINK:
		*cable_type = EXTCON_USB;
		break;
	case MAX77705_USBC_CC_SOURCE:
		*cable_type = EXTCON_USB_HOST;
		break;
	default:
		*cable_type = EXTCON_NONE;
		break;
	}

	/*
	 * If VBUS is detected, refine the cable type from BC 1.2 detection.
	 * Without VBUS, CC_SOURCE still means OTG host mode (unpowered hub).
	 */
	if (bc_status & MAX77705_USBC_BC_VBUSDET) {
		*chg_type = bc_status & MAX77705_USBC_BC_CHGTYP_MASK;

		/* Map charger type to extcon charger cable */
		switch (*chg_type) {
		case MAX77705_USBC_CHGTYP_USB_SDP:
			*cable_type = EXTCON_USB;
			break;
		case MAX77705_USBC_CHGTYP_CDP:
			*cable_type = EXTCON_USB;
			break;
		case MAX77705_USBC_CHGTYP_DCP:
			*cable_type = EXTCON_USB;
			break;
		case MAX77705_USBC_CHGTYP_NOTHING:
			if (*cable_type == EXTCON_NONE)
				*cable_type = EXTCON_NONE;
			break;
		default:
			*cable_type = EXTCON_USB;
			break;
		}
	} else {
		*chg_type = MAX77705_USBC_CHGTYP_NOTHING;
		/*
		 * No VBUS: if CC pin indicates a connection, it could be
		 * an unpowered OTG device (CC_SOURCE = host mode) or a
		 * jig adapter. Keep the CC-based cable_type as-is.
		 */
	}

	return 0;
}

/*
 * max77705_muic_report_cable - Report cable state via extcon
 * @info: driver context
 *
 * Compares current cable state with previous state and reports
 * changes via extcon_set_state_sync().
 *
 * Logs old -> new cable type for visibility.
 */
static void max77705_muic_report_cable(struct max77705_muic_info *info)
{
	int cable_type, chg_type, gnd_type;
	int ret;

	ret = max77705_muic_parse_cable(info, &cable_type, &chg_type,
					&gnd_type);
	if (ret)
		return;

	/* Save old cable type before updating so the log reads old -> new */
	int old_cable = info->prev_cable_type;

	/* Report cable type change */
	if (cable_type != info->prev_cable_type) {
		extcon_set_state_sync(info->edev, info->prev_cable_type, false);
		extcon_set_state_sync(info->edev, cable_type, true);
		info->prev_cable_type = cable_type;
		dev_info(info->dev, "cable: %d -> %d\n", old_cable,
			 cable_type);
	}

	/* Report ground type change (for USB_HOST / JIG) */
	if (gnd_type != info->prev_gnd_type) {
		extcon_set_state_sync(info->edev, info->prev_gnd_type, false);
		extcon_set_state_sync(info->edev, gnd_type, true);
		info->prev_gnd_type = gnd_type;
	}

	/* Charger type tracking (for future use) */
	if (chg_type != info->prev_chg_type)
		info->prev_chg_type = chg_type;
}

/*
 * max77705_muic_detect_cable_work - Delayed cable detection work
 * @work: delayed work struct
 *
 * Called after a debounce delay to re-read status and report changes.
 */
static void max77705_muic_detect_cable_work(struct work_struct *work)
{
	struct max77705_muic_info *info = container_of(work, typeof(*info),
						       wq_detcable.work);

	mutex_lock(&info->lock);
	max77705_muic_read_status(info);
	max77705_muic_report_cable(info);
	mutex_unlock(&info->lock);
}

/*
 * max77705_muic_irq_thread - Threaded IRQ handler
 * @irq: IRQ number
 * *dev_id: driver context
 *
 * Processes USBC interrupt events: reads status, debounces, and reports.
 * Runs in process context, so mutex is safe (no spin_lock needed).
 */
static irqreturn_t max77705_muic_irq_thread(int irq, void *dev_id)
{
	struct max77705_muic_info *info = dev_id;

	queue_delayed_work(system_wq, &info->wq_detcable,
			   msecs_to_jiffies(MAX77705_USBC_DETECT_DELAY_MS));

	return IRQ_HANDLED;
}

/*
 * max77705_muic_init_registers - Initialize USBC block registers
 * @info: driver context
 *
 * Sets up interrupt masks and enables the USB detection interrupt.
 */
static int max77705_muic_init_registers(struct max77705_muic_info *info)
{
	int ret;

	/* Set initial interrupt masks */
	ret = max77705_usbc_reg_write(info, MAX77705_USBC_REG_UIC_INT_M,
				      MAX77705_USBC_UIC_INT_M_INIT);
	if (ret)
		return ret;

	ret = max77705_usbc_reg_write(info, MAX77705_USBC_REG_CC_INT_M,
				      MAX77705_USBC_CC_INT_M_INIT);
	if (ret)
		return ret;

	ret = max77705_usbc_reg_write(info, MAX77705_USBC_REG_PD_INT_M,
				      MAX77705_USBC_PD_INT_M_INIT);
	if (ret)
		return ret;

	ret = max77705_usbc_reg_write(info, MAX77705_USBC_REG_VDM_INT_M,
				      MAX77705_USBC_VDM_INT_M_INIT);
	if (ret)
		return ret;

	/* Initial status read */
	return max77705_muic_read_status(info);
}

/*
 * max77705_muic_probe - Probe function for the MUIC platform device
 * @pdev: platform device
 *
 * Creates the I2C client for the USBC block (0x25), initializes
 * registers, registers the extcon device, and requests the IRQ.
 */
static int max77705_muic_probe(struct platform_device *pdev)
{
	struct max77693_dev *max77705 = dev_get_drvdata(pdev->dev.parent);
	struct max77705_muic_info *info;
	struct extcon_dev *edev;
	struct device *dev = &pdev->dev;
	int ret, irq;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->max77705 = max77705;
	info->irq_data = max77705->irq_data_topsys;
	platform_set_drvdata(pdev, info);
	mutex_init(&info->lock);

	/*
	 * Create a companion I2C client for the USBC block at 0x25.
	 * This is a virtual I2C device that the USBC block responds to.
	 * Uses the same I2C adapter as the parent PMIC.
	 */
	info->i2c = devm_i2c_new_dummy_device(dev, max77705->i2c->adapter,
					      MAX77705_USBC_I2C_ADDR);
	if (IS_ERR(info->i2c)) {
		ret = PTR_ERR(info->i2c);
		dev_err(dev, "failed to create USBC I2C client: %d\n", ret);
		return ret;
	}

	/* Initialize USBC block registers */
	ret = max77705_muic_init_registers(info);
	if (ret) {
		dev_err(dev, "failed to initialize USBC registers: %d\n", ret);
		return ret;
	}

	/*
	 * Request IRQ from parent MFD's USBC interrupt line.
	 * The top-level IRQ chip has 4 sources (CHG=0, TOP=1, FG=2, USBC=3).
	 * USBC is index 3 in the regmap_irq_chip's irq[] array.
	 */
	irq = regmap_irq_get_virq(info->irq_data, 3);
	if (irq < 0) {
		dev_err(dev, "failed to get USBC IRQ: %d\n", irq);
		return irq;
	}
	info->irq = irq;

	/* Request threaded IRQ */
	ret = devm_request_threaded_irq(dev, irq, NULL,
					max77705_muic_irq_thread,
					IRQF_ONESHOT, "max77705-muic", info);
	if (ret) {
		dev_err(dev, "failed to request IRQ: %d\n", ret);
		return ret;
	}

	/* Setup delayed work for cable detection debounce */
	INIT_DELAYED_WORK(&info->wq_detcable, max77705_muic_detect_cable_work);

	/* Initialize extcon device */
	edev = devm_extcon_dev_allocate(dev, max77705_muic_cable);
	if (IS_ERR(edev)) {
		ret = PTR_ERR(edev);
		dev_err(dev, "failed to allocate extcon device: %d\n", ret);
		return ret;
	}

	info->edev = edev;

	ret = devm_extcon_dev_register(dev, edev);
	if (ret) {
		dev_err(dev, "failed to register extcon device: %d\n", ret);
		return ret;
	}

	/* Initial cable detection */
	max77705_muic_read_status(info);
	max77705_muic_report_cable(info);

	dev_info(dev, "MAX77705 MUIC/USBC registered (I2C 0x%02x)\n",
		 MAX77705_USBC_I2C_ADDR);

	return 0;
}

/*
 * max77705_muic_remove - Remove function
 * @pdev: platform device
 */
static void max77705_muic_remove(struct platform_device *pdev)
{
	struct max77705_muic_info *info = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&info->wq_detcable);
}

static const struct of_device_id max77705_muic_of_match[] = {
	{ .compatible = "maxim,max77705-muic" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77705_muic_of_match);

static struct platform_driver max77705_muic_driver = {
	.probe = max77705_muic_probe,
	.remove = max77705_muic_remove,
	.driver = {
		.name = "max77705-muic",
		.of_match_table = max77705_muic_of_match,
	},
};
module_platform_driver(max77705_muic_driver);

MODULE_AUTHOR("Omarchy Mobile contributors");
MODULE_DESCRIPTION("Maxim MAX77705 integrated MUIC/USBC extcon driver");
MODULE_LICENSE("GPL");
