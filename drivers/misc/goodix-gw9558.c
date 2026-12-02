// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goodix GW9558 optical under-display fingerprint sensor (AP side)
 *
 * On the Samsung Galaxy S20 FE (r8q, SM8250), Qualcomm TrustZone (QSEE TA
 * "securefp") owns the XPU-protected QUP7 SPI bus (GPIO 20..23). Linux only
 * controls the sensor power LDO GPIO (gpio67) and reset GPIO (gpio131), and
 * exposes the /dev/goodix_fp ioctl interface and /sys/class/fingerprint
 * attributes expected by Samsung's biometric userspace stack (libbauthserver).
 *
 * Derived from Samsung's GPL-2.0 gw9558x_common.c and Omamobile's goodix-fp.c.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/uaccess.h>

#define GW9558_DEV_NAME			"goodix_fp"
#define GW9558_CLASS_NAME		"fingerprint"
#define GW9558_DEFAULT_SPI_SPEED	25000000
#define GW9558_MODEL_INFO_LEN		10

#define GF_IOC_MAGIC			'g'
#define GF_IOC_INIT			_IOR(GF_IOC_MAGIC, 0, u8)
#define GF_IOC_RESERVED01		_IO(GF_IOC_MAGIC, 1)
#define GF_IOC_RESET			_IO(GF_IOC_MAGIC, 2)
#define GF_IOC_RESERVED02		_IO(GF_IOC_MAGIC, 3)
#define GF_IOC_RESERVED03		_IO(GF_IOC_MAGIC, 4)
#define GF_IOC_ENABLE_SPI_CLK		_IOW(GF_IOC_MAGIC, 5, u32)
#define GF_IOC_DISABLE_SPI_CLK		_IO(GF_IOC_MAGIC, 6)
#define GF_IOC_ENABLE_POWER		_IO(GF_IOC_MAGIC, 7)
#define GF_IOC_DISABLE_POWER		_IO(GF_IOC_MAGIC, 8)
#define GF_IOC_RESERVED04		_IO(GF_IOC_MAGIC, 10)
#define GF_IOC_GET_FW_INFO		_IOR(GF_IOC_MAGIC, 11, u8)
#define GF_IOC_RESERVED05		_IO(GF_IOC_MAGIC, 12)
#define GF_IOC_SET_SENSOR_TYPE		_IOW(GF_IOC_MAGIC, 18, unsigned int)
#define GF_IOC_POWER_CONTROL		_IOW(GF_IOC_MAGIC, 19, unsigned int)
#define GF_IOC_SPEEDUP			_IOW(GF_IOC_MAGIC, 20, unsigned int)
#define GF_IOC_RESERVED06		_IOW(GF_IOC_MAGIC, 21, unsigned int)
#define GF_IOC_RESERVED07		_IOR(GF_IOC_MAGIC, 22, unsigned int)
#define GF_MODEL_INFO			_IOR(GF_IOC_MAGIC, 23, unsigned int)

/* Matches Samsung fingerprint.h sensor status codes */
#define SENSOR_STATUS_UNKNOWN		0
#define SENSOR_STATUS_OK		1

struct gw9558_data {
	struct device *dev;
	struct miscdevice misc;
	struct class *fp_class;
	struct device *fp_dev;
	struct gpio_desc *pwr_gpio;
	struct gpio_desc *reset_gpio;
	struct wakeup_source *ws;
	struct mutex lock; /* serializes power, reset and open count */
	unsigned int users;
	unsigned int reset_count;
	int sensor_type;
	u32 spi_speed;
	bool ldo_on;
	bool spi_clk_held;
	const char *chip_id;
	const char *position;
	const char *rb;
	const char *model_info;
};

static void gw9558_power_set_locked(struct gw9558_data *gw, bool enable)
{
	lockdep_assert_held(&gw->lock);

	if (enable && !gw->ldo_on) {
		if (gw->pwr_gpio)
			gpiod_set_value_cansleep(gw->pwr_gpio, 1);
		usleep_range(11000, 11100);
		if (gw->reset_gpio)
			gpiod_set_value_cansleep(gw->reset_gpio, 1);
		gw->ldo_on = true;
	} else if (!enable && gw->ldo_on) {
		if (gw->reset_gpio) {
			gpiod_set_value_cansleep(gw->reset_gpio, 0);
			usleep_range(11000, 11100);
		}
		if (gw->pwr_gpio)
			gpiod_set_value_cansleep(gw->pwr_gpio, 0);
		gw->ldo_on = false;
	}
}

static void gw9558_reset_locked(struct gw9558_data *gw)
{
	lockdep_assert_held(&gw->lock);

	if (!gw->reset_gpio)
		return;

	gpiod_set_value_cansleep(gw->reset_gpio, 0);
	usleep_range(3000, 3100);
	gpiod_set_value_cansleep(gw->reset_gpio, 1);
	gw->reset_count++;
}

static void gw9558_spi_clk_set_locked(struct gw9558_data *gw, bool enable)
{
	lockdep_assert_held(&gw->lock);

	if (enable && !gw->spi_clk_held) {
		if (gw->ws)
			__pm_stay_awake(gw->ws);
		gw->spi_clk_held = true;
	} else if (!enable && gw->spi_clk_held) {
		if (gw->ws)
			__pm_relax(gw->ws);
		gw->spi_clk_held = false;
	}
}

/* Sysfs attributes under /sys/class/fingerprint/fingerprint/ */
static ssize_t bfs_values_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct gw9558_data *gw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "\"FP_SPICLK\":\"%u\"\n", gw->spi_speed);
}
static DEVICE_ATTR_RO(bfs_values);

static ssize_t type_check_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct gw9558_data *gw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", gw->sensor_type);
}
static DEVICE_ATTR_RO(type_check);

static ssize_t vendor_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "GOODIX\n");
}
static DEVICE_ATTR_RO(vendor);

static ssize_t name_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct gw9558_data *gw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", gw->chip_id);
}
static DEVICE_ATTR_RO(name);

static ssize_t adm_show(struct device *dev,
			struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1\n");
}
static DEVICE_ATTR_RO(adm);

static ssize_t resetcnt_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct gw9558_data *gw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", gw->reset_count);
}

static ssize_t resetcnt_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct gw9558_data *gw = dev_get_drvdata(dev);

	if (sysfs_streq(buf, "c")) {
		mutex_lock(&gw->lock);
		gw->reset_count = 0;
		mutex_unlock(&gw->lock);
	}

	return count;
}
static DEVICE_ATTR_RW(resetcnt);

static ssize_t position_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct gw9558_data *gw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", gw->position);
}
static DEVICE_ATTR_RO(position);

static ssize_t rb_show(struct device *dev,
		       struct device_attribute *attr, char *buf)
{
	struct gw9558_data *gw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", gw->rb);
}
static DEVICE_ATTR_RO(rb);

static struct attribute *gw9558_fp_attrs[] = {
	&dev_attr_bfs_values.attr,
	&dev_attr_type_check.attr,
	&dev_attr_vendor.attr,
	&dev_attr_name.attr,
	&dev_attr_adm.attr,
	&dev_attr_resetcnt.attr,
	&dev_attr_position.attr,
	&dev_attr_rb.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gw9558_fp);

static int gw9558_open(struct inode *inode, struct file *filp)
{
	struct gw9558_data *gw = container_of(filp->private_data,
					      struct gw9558_data, misc);

	filp->private_data = gw;
	mutex_lock(&gw->lock);
	gw->users++;
	mutex_unlock(&gw->lock);

	return 0;
}

static int gw9558_release(struct inode *inode, struct file *filp)
{
	struct gw9558_data *gw = filp->private_data;

	mutex_lock(&gw->lock);
	if (gw->users && --gw->users == 0) {
		gw9558_spi_clk_set_locked(gw, false);
		gw9558_power_set_locked(gw, false);
	}
	mutex_unlock(&gw->lock);

	return 0;
}

static long gw9558_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gw9558_data *gw = filp->private_data;
	void __user *uarg = (void __user *)arg;
	char model[GW9558_MODEL_INFO_LEN] = {};
	unsigned int val;
	u8 tmp;

	if (_IOC_TYPE(cmd) != GF_IOC_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case GF_IOC_INIT:
		tmp = 0;
		return copy_to_user(uarg, &tmp, sizeof(tmp)) ? -EFAULT : 0;

	case GF_IOC_RESET:
		mutex_lock(&gw->lock);
		gw9558_reset_locked(gw);
		mutex_unlock(&gw->lock);
		return 0;

	case GF_IOC_ENABLE_SPI_CLK:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		mutex_lock(&gw->lock);
		if (val)
			gw->spi_speed = val;
		gw9558_spi_clk_set_locked(gw, true);
		mutex_unlock(&gw->lock);
		return 0;

	case GF_IOC_DISABLE_SPI_CLK:
		mutex_lock(&gw->lock);
		gw9558_spi_clk_set_locked(gw, false);
		mutex_unlock(&gw->lock);
		return 0;

	case GF_IOC_ENABLE_POWER:
		mutex_lock(&gw->lock);
		gw9558_power_set_locked(gw, true);
		mutex_unlock(&gw->lock);
		return 0;

	case GF_IOC_DISABLE_POWER:
		mutex_lock(&gw->lock);
		gw9558_power_set_locked(gw, false);
		mutex_unlock(&gw->lock);
		return 0;

	case GF_IOC_POWER_CONTROL:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		if (val > 1)
			return -EINVAL;
		mutex_lock(&gw->lock);
		gw9558_power_set_locked(gw, val != 0);
		mutex_unlock(&gw->lock);
		return 0;

	case GF_IOC_GET_FW_INFO:
		tmp = 1;
		return copy_to_user(uarg, &tmp, sizeof(tmp)) ? -EFAULT : 0;

	case GF_IOC_SET_SENSOR_TYPE:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		mutex_lock(&gw->lock);
		gw->sensor_type = (int)val;
		mutex_unlock(&gw->lock);
		return 0;

	case GF_IOC_SPEEDUP:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		return 0;

	case GF_MODEL_INFO:
		strscpy(model, gw->model_info, sizeof(model));
		return copy_to_user(uarg, model, sizeof(model)) ? -EFAULT : 0;

	case GF_IOC_RESERVED01:
	case GF_IOC_RESERVED02:
	case GF_IOC_RESERVED03:
	case GF_IOC_RESERVED04:
	case GF_IOC_RESERVED05:
	case GF_IOC_RESERVED06:
	case GF_IOC_RESERVED07:
		return 0;

	default:
		return -ENOTTY;
	}
}

static const struct file_operations gw9558_fops = {
	.owner		= THIS_MODULE,
	.open		= gw9558_open,
	.release	= gw9558_release,
	.unlocked_ioctl	= gw9558_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static int gw9558_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gw9558_data *gw;
	int ret;

	gw = devm_kzalloc(dev, sizeof(*gw), GFP_KERNEL);
	if (!gw)
		return -ENOMEM;

	gw->dev = dev;
	gw->spi_speed = GW9558_DEFAULT_SPI_SPEED;
	gw->sensor_type = SENSOR_STATUS_UNKNOWN;
	mutex_init(&gw->lock);
	platform_set_drvdata(pdev, gw);

	gw->pwr_gpio = devm_gpiod_get_optional(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(gw->pwr_gpio))
		return dev_err_probe(dev, PTR_ERR(gw->pwr_gpio),
				     "failed to get power-gpios\n");

	gw->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(gw->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gw->reset_gpio),
				     "failed to get reset-gpios\n");

	if (of_property_read_string(dev->of_node, "goodix,chip-id", &gw->chip_id))
		gw->chip_id = "GW9558";
	if (of_property_read_string(dev->of_node, "goodix,position", &gw->position))
		gw->position = "11.41,0.00,9.10,9.10,14.80,14.80,12.00,12.00,5.00";
	if (of_property_read_string(dev->of_node, "goodix,rb", &gw->rb))
		gw->rb = "525,215,-1,FFFFFF";
	if (of_property_read_string(dev->of_node, "goodix,model-info", &gw->model_info))
		gw->model_info = "G781";
	of_property_read_u32(dev->of_node, "spi-max-frequency", &gw->spi_speed);

	gw->ws = wakeup_source_register(dev, "gw9558_wake_lock");

	gw->misc.minor = MISC_DYNAMIC_MINOR;
	gw->misc.name = GW9558_DEV_NAME;
	gw->misc.fops = &gw9558_fops;
	ret = misc_register(&gw->misc);
	if (ret) {
		wakeup_source_unregister(gw->ws);
		return dev_err_probe(dev, ret, "failed to register /dev/%s\n",
				     GW9558_DEV_NAME);
	}

	gw->fp_class = class_create(GW9558_CLASS_NAME);
	if (IS_ERR(gw->fp_class)) {
		ret = PTR_ERR(gw->fp_class);
		misc_deregister(&gw->misc);
		wakeup_source_unregister(gw->ws);
		return dev_err_probe(dev, ret, "failed to create %s class\n",
				     GW9558_CLASS_NAME);
	}

	gw->fp_dev = device_create_with_groups(gw->fp_class, dev, 0, gw,
					       gw9558_fp_groups, "fingerprint");
	if (IS_ERR(gw->fp_dev)) {
		ret = PTR_ERR(gw->fp_dev);
		class_destroy(gw->fp_class);
		misc_deregister(&gw->misc);
		wakeup_source_unregister(gw->ws);
		return dev_err_probe(dev, ret, "failed to create sysfs device\n");
	}

	dev_info(dev, "Goodix %s AP fingerprint driver registered (/dev/%s)\n",
		 gw->chip_id, GW9558_DEV_NAME);

	return 0;
}

static void gw9558_remove(struct platform_device *pdev)
{
	struct gw9558_data *gw = platform_get_drvdata(pdev);

	mutex_lock(&gw->lock);
	gw9558_spi_clk_set_locked(gw, false);
	gw9558_power_set_locked(gw, false);
	mutex_unlock(&gw->lock);

	device_destroy(gw->fp_class, 0);
	class_destroy(gw->fp_class);
	misc_deregister(&gw->misc);
	wakeup_source_unregister(gw->ws);
}

static const struct of_device_id gw9558_of_match[] = {
	{ .compatible = "goodix,gw9558x" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gw9558_of_match);

static struct platform_driver gw9558_driver = {
	.probe	= gw9558_probe,
	.remove	= gw9558_remove,
	.driver	= {
		.name		= "goodix-gw9558",
		.of_match_table	= gw9558_of_match,
	},
};
module_platform_driver(gw9558_driver);

MODULE_DESCRIPTION("Goodix GW9558 optical fingerprint sensor (AP power/reset)");
MODULE_LICENSE("GPL");
