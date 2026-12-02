// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm QSEECOM /dev/qseecom userspace interface on mainline qcom_scm
 *
 * Exposes the /dev/qseecom ioctl ABI expected by Qualcomm's libQSEEComAPI.so
 * and qseecomd (TA loading, command dispatch, and listener callbacks) on top
 * of mainline Linux's qcom_scm, qcom_tzmem SHM bridge, and DMA-BUF heaps.
 *
 * Derived from Qualcomm's GPL-2.0 qseecom.c / qseecomi.h and Linux's qcom_scm.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/iosys-map.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "qcom_scm.h"

#define QSEECOM_DEV_NAME		"qseecom"
#define QSEECOM_MAX_ION_FD		4
#define QSEECOM_MAX_APP_NAME		64
#define QSEECOM_IOC_MAGIC		0x97

/* QSEE SCM owners, services and commands (from qseecomi.h) */
#define QSEE_OWNER_TZ_APPS		48
#define QSEE_OWNER_QSEE_OS		50

#define QSEE_SVC_APP_ID_PLACEHOLDER	0
#define QSEE_SVC_APP_MGR		1
#define QSEE_SVC_LISTENER		2

#define QSEE_CMD_APP_START		0x01
#define QSEE_CMD_APP_SHUTDOWN		0x02
#define QSEE_CMD_APP_LOOKUP		0x03
#define QSEE_CMD_APP_REGION_NOTIFY	0x05
#define QSEE_CMD_LOAD_SERV_IMAGE	0x07
#define QSEE_CMD_UNLOAD_SERV_IMAGE	0x08

#define QSEE_CMD_LISTENER_REG		0x01
#define QSEE_CMD_LISTENER_UNREG		0x02
#define QSEE_CMD_LISTENER_RESP		0x03
#define QSEE_CMD_LISTENER_REG_SMCINV	0x06

#define QSEE_CMD_APP_SEND_DATA		0x01

#define QSEE_RESULT_SUCCESS		0
#define QSEE_RESULT_INCOMPLETE		1
#define QSEE_RESULT_FAILURE		0xffffffffU

#define QSEE_RES_APP_ID			0xee01
#define QSEE_RES_LISTENER_ID		0xee02

/* Userspace ABI matching vendor include/uapi/linux/qseecom.h */
struct qseecom_register_listener_req {
	u32 listener_id;
	s32 ifd_data_fd;
	void __user *virt_sb_base;
	u32 sb_size;
};

struct qseecom_send_cmd_req {
	void __user *cmd_req_buf;
	unsigned int cmd_req_len;
	void __user *resp_buf;
	unsigned int resp_len;
};

struct qseecom_ion_fd_info {
	s32 fd;
	u32 cmd_buf_offset;
};

struct qseecom_send_modfd_cmd_req {
	void __user *cmd_req_buf;
	unsigned int cmd_req_len;
	void __user *resp_buf;
	unsigned int resp_len;
	struct qseecom_ion_fd_info ifd_data[QSEECOM_MAX_ION_FD];
};

struct qseecom_send_modfd_listener_resp {
	void __user *resp_buf_ptr;
	unsigned int resp_len;
	struct qseecom_ion_fd_info ifd_data[QSEECOM_MAX_ION_FD];
};

struct qseecom_load_img_req {
	u32 mdt_len;
	u32 img_len;
	s32 ifd_data_fd;
	char img_name[QSEECOM_MAX_APP_NAME];
	u32 app_arch;
	u32 app_id;
};

struct qseecom_set_sb_mem_param_req {
	s32 ifd_data_fd;
	void __user *virt_sb_base;
	u32 sb_len;
};

struct qseecom_qseos_version_req {
	unsigned int qseos_version;
};

struct qseecom_qseos_app_load_query {
	char app_name[QSEECOM_MAX_APP_NAME];
	u32 app_id;
	u32 app_arch;
};

#define QSEECOM_IOCTL_REGISTER_LISTENER_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 1, struct qseecom_register_listener_req)
#define QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ \
	_IO(QSEECOM_IOC_MAGIC, 2)
#define QSEECOM_IOCTL_SEND_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 3, struct qseecom_send_cmd_req)
#define QSEECOM_IOCTL_SEND_MODFD_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 4, struct qseecom_send_modfd_cmd_req)
#define QSEECOM_IOCTL_RECEIVE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 5)
#define QSEECOM_IOCTL_SEND_RESP_REQ \
	_IO(QSEECOM_IOC_MAGIC, 6)
#define QSEECOM_IOCTL_LOAD_APP_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 7, struct qseecom_load_img_req)
#define QSEECOM_IOCTL_SET_MEM_PARAM_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 8, struct qseecom_set_sb_mem_param_req)
#define QSEECOM_IOCTL_UNLOAD_APP_REQ \
	_IO(QSEECOM_IOC_MAGIC, 9)
#define QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 10, struct qseecom_qseos_version_req)
#define QSEECOM_IOCTL_PERF_ENABLE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 11)
#define QSEECOM_IOCTL_PERF_DISABLE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 12)
#define QSEECOM_IOCTL_APP_LOADED_QUERY_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 15, struct qseecom_qseos_app_load_query)
#define QSEECOM_IOCTL_SEND_MODFD_RESP \
	_IOWR(QSEECOM_IOC_MAGIC, 21, struct qseecom_send_modfd_listener_resp)
#define QSEECOM_IOCTL_SET_BUS_SCALING_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 23, int)
#define QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 35, struct qseecom_send_modfd_cmd_req)
#define QSEECOM_IOCTL_SEND_MODFD_RESP_64 \
	_IOWR(QSEECOM_IOC_MAGIC, 36, struct qseecom_send_modfd_listener_resp)

enum qsee_handle_type {
	QSEE_HANDLE_GENERIC = 0,
	QSEE_HANDLE_CLIENT,
	QSEE_HANDLE_LISTENER,
};

struct qsee_dmabuf {
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	struct iosys_map map;
	phys_addr_t phys;
	size_t size;
	u64 shm_handle;
	bool mapped;
	bool shm_created;
};

struct qsee_app_entry {
	struct list_head list;
	char name[QSEECOM_MAX_APP_NAME];
	u32 app_id;
	u32 refcnt;
};

struct qsee_listener_entry {
	struct list_head list;
	struct kref refcount;
	u32 listener_id;
	struct qsee_dmabuf sb;
	unsigned long user_virt_base;
	u32 sb_len;
	wait_queue_head_t rcv_req_wq;
	wait_queue_head_t send_resp_wq;
	bool rcv_req_flag;
	bool send_resp_flag;
	bool abort;
	struct qsee_dmabuf modfd[QSEECOM_MAX_ION_FD];
	unsigned int modfd_count;
};

struct qsee_device {
	struct device *dev;
	struct miscdevice misc;
	struct qcom_tzmem_pool *tzmem_pool;
	u32 qsee_version;
	bool cmnlib32_loaded;
	bool cmnlib64_loaded;
	bool smcinvoke_listener;
	struct mutex cmd_lock;		/* serializes TA & OS SCM operations */
	struct mutex app_lock;		/* protects apps list */
	struct mutex listener_lock;	/* protects listeners list */
	struct list_head apps;
	struct list_head listeners;
};

struct qsee_fd_ctx {
	struct qsee_device *qdev;
	struct mutex lock;		/* protects per-fd state */
	enum qsee_handle_type type;
	u32 app_id;
	struct qsee_dmabuf sb;
	unsigned long user_virt_base;
	u32 sb_len;
	struct qsee_listener_entry *listener;
};

static void qsee_dmabuf_put(struct qsee_device *qdev, struct qsee_dmabuf *buf)
{
	if (!buf->dmabuf)
		return;

	if (buf->shm_created) {
		qcom_tzmem_shm_bridge_delete(buf->shm_handle);
		buf->shm_created = false;
	}
	if (buf->mapped) {
		dma_buf_vunmap_unlocked(buf->dmabuf, &buf->map);
		buf->mapped = false;
	}
	if (buf->sgt) {
		dma_buf_unmap_attachment_unlocked(buf->attach, buf->sgt,
						  DMA_BIDIRECTIONAL);
		buf->sgt = NULL;
	}
	if (buf->attach) {
		dma_buf_detach(buf->dmabuf, buf->attach);
		buf->attach = NULL;
	}
	dma_buf_put(buf->dmabuf);
	buf->dmabuf = NULL;
	buf->phys = 0;
	buf->size = 0;
}

static int qsee_dmabuf_get(struct qsee_device *qdev, int fd, bool need_vmap,
			   struct qsee_dmabuf *buf)
{
	int ret;

	memset(buf, 0, sizeof(*buf));

	buf->dmabuf = dma_buf_get(fd);
	if (IS_ERR(buf->dmabuf)) {
		ret = PTR_ERR(buf->dmabuf);
		buf->dmabuf = NULL;
		return ret;
	}

	buf->attach = dma_buf_attach(buf->dmabuf, qdev->dev);
	if (IS_ERR(buf->attach)) {
		ret = PTR_ERR(buf->attach);
		buf->attach = NULL;
		goto err;
	}

	buf->sgt = dma_buf_map_attachment_unlocked(buf->attach,
						   DMA_BIDIRECTIONAL);
	if (IS_ERR(buf->sgt)) {
		ret = PTR_ERR(buf->sgt);
		buf->sgt = NULL;
		goto err;
	}

	if (buf->sgt->nents != 1) {
		dev_err(qdev->dev, "buffer fd %d is non-contiguous (%u nents)\n",
			fd, buf->sgt->nents);
		ret = -EINVAL;
		goto err;
	}

	buf->phys = sg_dma_address(buf->sgt->sgl);
	buf->size = sg_dma_len(buf->sgt->sgl);

	if (need_vmap) {
		ret = dma_buf_vmap_unlocked(buf->dmabuf, &buf->map);
		if (ret)
			goto err;
		buf->mapped = true;
	}

	ret = qcom_tzmem_shm_bridge_create(buf->phys, PAGE_ALIGN(buf->size),
					   &buf->shm_handle);
	if (ret) {
		dev_err(qdev->dev, "SHM bridge create failed for %pa (%zu): %d\n",
			&buf->phys, buf->size, ret);
		goto err;
	}
	buf->shm_created = true;

	return 0;

err:
	qsee_dmabuf_put(qdev, buf);
	return ret;
}

static void qsee_dmabuf_sync_to_tz(struct qsee_device *qdev,
				   struct qsee_dmabuf *buf)
{
	if (buf->dmabuf)
		dma_buf_end_cpu_access(buf->dmabuf, DMA_BIDIRECTIONAL);
	if (buf->sgt)
		dma_sync_sgtable_for_device(qdev->dev, buf->sgt,
					    DMA_BIDIRECTIONAL);
}

static void qsee_dmabuf_sync_from_tz(struct qsee_device *qdev,
				     struct qsee_dmabuf *buf)
{
	if (buf->sgt)
		dma_sync_sgtable_for_cpu(qdev->dev, buf->sgt,
					 DMA_BIDIRECTIONAL);
	if (buf->dmabuf)
		dma_buf_begin_cpu_access(buf->dmabuf, DMA_BIDIRECTIONAL);
}

static void qsee_listener_release(struct kref *kref)
{
	struct qsee_listener_entry *l = container_of(kref, typeof(*l), refcount);

	kfree(l);
}

static void qsee_listener_free_modfds(struct qsee_device *qdev,
				      struct qsee_listener_entry *l)
{
	unsigned int i;

	for (i = 0; i < l->modfd_count; i++)
		qsee_dmabuf_put(qdev, &l->modfd[i]);
	l->modfd_count = 0;
}

static int qsee_handle_incomplete(struct qsee_device *qdev, u64 *result,
				  u64 *resp_type, u64 *data)
{
	while (*result == QSEE_RESULT_INCOMPLETE) {
		struct qsee_listener_entry *entry, *svc = NULL;
		u32 lstnr_id = (u32)*data;
		u64 args[2];
		u32 status = QSEE_RESULT_SUCCESS;
		int ret;

		mutex_lock(&qdev->listener_lock);
		list_for_each_entry(entry, &qdev->listeners, list) {
			if (entry->listener_id == lstnr_id) {
				svc = entry;
				kref_get(&svc->refcount);
				break;
			}
		}
		if (svc && !svc->abort) {
			qsee_dmabuf_sync_from_tz(qdev, &svc->sb);
			svc->send_resp_flag = false;
			svc->rcv_req_flag = true;
			wake_up_interruptible(&svc->rcv_req_wq);
		}
		mutex_unlock(&qdev->listener_lock);

		if (!svc || svc->abort) {
			dev_err(qdev->dev, "listener 0x%x not registered\n",
				lstnr_id);
			status = QSEE_RESULT_FAILURE;
		} else {
			ret = wait_event_interruptible(svc->send_resp_wq,
						       svc->send_resp_flag ||
						       svc->abort);
			if (ret || svc->abort)
				status = QSEE_RESULT_FAILURE;
			else
				qsee_dmabuf_sync_to_tz(qdev, &svc->sb);
		}

		args[0] = lstnr_id;
		args[1] = status;
		ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_QSEE_OS,
						QSEE_SVC_LISTENER,
						QSEE_CMD_LISTENER_RESP,
						QCOM_SCM_ARGS(2, QCOM_SCM_VAL,
							      QCOM_SCM_VAL),
						args, 2,
						result, resp_type, data);
		if (svc) {
			qsee_listener_free_modfds(qdev, svc);
			kref_put(&svc->refcount, qsee_listener_release);
		}
		if (ret)
			return ret;
	}

	return 0;
}

static int qsee_load_service_fw(struct qsee_device *qdev, const char *name)
{
	const struct firmware *mdt_fw = NULL;
	char fw_path[128];
	const char *prefix = "qcom/sm8250/samsung/r8q/";
	unsigned char cls;
	unsigned int phnum, i;
	size_t total_len, mdt_len;
	u8 *buf, *p;
	phys_addr_t pa;
	u64 args[3];
	u64 result = 0, resp_type = 0, data = 0;
	int ret;

	snprintf(fw_path, sizeof(fw_path), "%s%s.mdt", prefix, name);
	ret = firmware_request_nowarn(&mdt_fw, fw_path, qdev->dev);
	if (ret) {
		prefix = "";
		snprintf(fw_path, sizeof(fw_path), "%s.mdt", name);
		ret = firmware_request_nowarn(&mdt_fw, fw_path, qdev->dev);
		if (ret) {
			dev_warn(qdev->dev, "service image %s.mdt not found (%d)\n",
				 name, ret);
			return ret;
		}
	}

	if (mdt_fw->size < sizeof(struct elf64_hdr)) {
		release_firmware(mdt_fw);
		return -EINVAL;
	}

	cls = mdt_fw->data[EI_CLASS];
	if (cls == ELFCLASS32) {
		phnum = ((const struct elf32_hdr *)mdt_fw->data)->e_phnum;
	} else if (cls == ELFCLASS64) {
		phnum = ((const struct elf64_hdr *)mdt_fw->data)->e_phnum;
	} else {
		release_firmware(mdt_fw);
		return -EINVAL;
	}

	mdt_len = mdt_fw->size;
	total_len = mdt_len;

	for (i = 0; i < phnum; i++) {
		const struct firmware *seg = NULL;

		snprintf(fw_path, sizeof(fw_path), "%s%s.b%02u",
			 prefix, name, i);
		if (!firmware_request_nowarn(&seg, fw_path, qdev->dev)) {
			total_len += seg->size;
			release_firmware(seg);
		}
	}

	buf = qcom_tzmem_alloc(qdev->tzmem_pool, PAGE_ALIGN(total_len),
			       GFP_KERNEL);
	if (!buf) {
		release_firmware(mdt_fw);
		return -ENOMEM;
	}

	p = buf;
	memcpy(p, mdt_fw->data, mdt_len);
	p += mdt_len;
	release_firmware(mdt_fw);

	for (i = 0; i < phnum; i++) {
		const struct firmware *seg = NULL;

		snprintf(fw_path, sizeof(fw_path), "%s%s.b%02u",
			 prefix, name, i);
		if (!firmware_request_nowarn(&seg, fw_path, qdev->dev)) {
			memcpy(p, seg->data, seg->size);
			p += seg->size;
			release_firmware(seg);
		}
	}

	pa = qcom_tzmem_to_phys(buf);
	args[0] = mdt_len;
	args[1] = total_len;
	args[2] = pa;

	ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_QSEE_OS, QSEE_SVC_APP_MGR,
					QSEE_CMD_LOAD_SERV_IMAGE,
					QCOM_SCM_ARGS(3, QCOM_SCM_VAL,
						      QCOM_SCM_VAL,
						      QCOM_SCM_VAL),
					args, 3, &result, &resp_type, &data);
	if (!ret && result == QSEE_RESULT_INCOMPLETE)
		ret = qsee_handle_incomplete(qdev, &result, &resp_type, &data);

	qcom_tzmem_free(buf);

	if (ret || result != QSEE_RESULT_SUCCESS) {
		dev_err(qdev->dev, "failed to load %s (ret=%d res=0x%llx)\n",
			name, ret, result);
		return ret ? ret : -EIO;
	}

	dev_info(qdev->dev, "loaded QSEE service image %s\n", name);
	return 0;
}

static int qsee_ioctl_get_version(struct qsee_device *qdev, void __user *argp)
{
	struct qseecom_qseos_version_req req = {
		.qseos_version = qdev->qsee_version,
	};

	if (copy_to_user(argp, &req, sizeof(req)))
		return -EFAULT;

	return 0;
}

static int qsee_ioctl_app_loaded_query(struct qsee_fd_ctx *ctx,
				       void __user *argp)
{
	struct qsee_device *qdev = ctx->qdev;
	struct qseecom_qseos_app_load_query req;
	struct qsee_app_entry *entry;
	bool found = false;
	u32 app_id = 0;
	int ret;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;
	req.app_name[QSEECOM_MAX_APP_NAME - 1] = '\0';

	ret = qcom_scm_qseecom_app_get_id(req.app_name, &app_id);
	if (ret == -ENOENT || (!ret && !app_id)) {
		req.app_id = 0;
		if (copy_to_user(argp, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}
	if (ret)
		return ret;

	mutex_lock(&qdev->app_lock);
	list_for_each_entry(entry, &qdev->apps, list) {
		if (entry->app_id == app_id) {
			entry->refcnt++;
			found = true;
			break;
		}
	}
	if (!found) {
		entry = kzalloc_obj(*entry);
		if (entry) {
			strscpy(entry->name, req.app_name, sizeof(entry->name));
			entry->app_id = app_id;
			entry->refcnt = 1;
			list_add_tail(&entry->list, &qdev->apps);
		}
	}
	mutex_unlock(&qdev->app_lock);

	mutex_lock(&ctx->lock);
	ctx->type = QSEE_HANDLE_CLIENT;
	ctx->app_id = app_id;
	mutex_unlock(&ctx->lock);

	req.app_id = app_id;
	if (copy_to_user(argp, &req, sizeof(req)))
		return -EFAULT;

	return -EEXIST;
}

static int qsee_ioctl_set_mem_param(struct qsee_fd_ctx *ctx, void __user *argp)
{
	struct qseecom_set_sb_mem_param_req req;
	int ret;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;
	if (!req.sb_len || req.ifd_data_fd < 0)
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	qsee_dmabuf_put(ctx->qdev, &ctx->sb);

	ret = qsee_dmabuf_get(ctx->qdev, req.ifd_data_fd, true, &ctx->sb);
	if (ret)
		return ret;
	if (req.sb_len > ctx->sb.size) {
		qsee_dmabuf_put(ctx->qdev, &ctx->sb);
		return -EINVAL;
	}

	ctx->user_virt_base = (unsigned long)req.virt_sb_base;
	ctx->sb_len = req.sb_len;

	return 0;
}

static int qsee_ioctl_load_app(struct qsee_fd_ctx *ctx, void __user *argp)
{
	struct qsee_device *qdev = ctx->qdev;
	struct qseecom_load_img_req req;
	struct qsee_app_entry *entry;
	struct qsee_dmabuf img_buf;
	u32 app_id = 0;
	u64 args[3];
	u64 result = 0, resp_type = 0, data = 0;
	int ret;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;
	req.img_name[QSEECOM_MAX_APP_NAME - 1] = '\0';

	guard(mutex)(&qdev->cmd_lock);

	if (req.app_arch == ELFCLASS32 && !qdev->cmnlib32_loaded) {
		if (!qsee_load_service_fw(qdev, "cmnlib"))
			qdev->cmnlib32_loaded = true;
	} else if (req.app_arch != ELFCLASS32 && !qdev->cmnlib64_loaded) {
		if (!qsee_load_service_fw(qdev, "cmnlib64"))
			qdev->cmnlib64_loaded = true;
	}

	ret = qcom_scm_qseecom_app_get_id(req.img_name, &app_id);
	if (ret == 0 && app_id) {
		mutex_lock(&qdev->app_lock);
		list_for_each_entry(entry, &qdev->apps, list) {
			if (entry->app_id == app_id) {
				entry->refcnt++;
				break;
			}
		}
		mutex_unlock(&qdev->app_lock);
	} else {
		void *tzb;
		phys_addr_t tzpa;

		ret = qsee_dmabuf_get(qdev, req.ifd_data_fd, true, &img_buf);
		if (ret)
			return ret;

		if (req.mdt_len > img_buf.size || req.img_len > img_buf.size) {
			qsee_dmabuf_put(qdev, &img_buf);
			return -EINVAL;
		}

		tzb = qcom_tzmem_alloc(qdev->tzmem_pool,
				       PAGE_ALIGN(req.img_len + req.mdt_len),
				       GFP_KERNEL);
		if (!tzb) {
			qsee_dmabuf_put(qdev, &img_buf);
			return -ENOMEM;
		}

		memcpy(tzb, img_buf.map.vaddr, req.img_len);
		qsee_dmabuf_put(qdev, &img_buf);

		tzpa = qcom_tzmem_to_phys(tzb);
		args[0] = req.mdt_len;
		args[1] = req.img_len;
		args[2] = tzpa;
		ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_QSEE_OS,
						QSEE_SVC_APP_MGR,
						QSEE_CMD_APP_START,
						QCOM_SCM_ARGS(3, QCOM_SCM_VAL,
							      QCOM_SCM_VAL,
							      QCOM_SCM_VAL),
						args, 3,
						&result, &resp_type, &data);
		if (!ret && result == QSEE_RESULT_INCOMPLETE)
			ret = qsee_handle_incomplete(qdev, &result,
						     &resp_type, &data);

		qcom_tzmem_free(tzb);

		if (ret || result != QSEE_RESULT_SUCCESS ||
		    resp_type != QSEE_RES_APP_ID) {
			dev_err(qdev->dev, "load app %s failed: ret=%d res=0x%llx type=0x%llx\n",
				req.img_name, ret, result, resp_type);
			return ret ? ret : -EIO;
		}

		app_id = (u32)data;
		entry = kzalloc_obj(*entry);
		if (!entry)
			return -ENOMEM;

		strscpy(entry->name, req.img_name, sizeof(entry->name));
		entry->app_id = app_id;
		entry->refcnt = 1;

		mutex_lock(&qdev->app_lock);
		list_add_tail(&entry->list, &qdev->apps);
		mutex_unlock(&qdev->app_lock);
		dev_info(qdev->dev, "loaded QSEE app %s (id=%u)\n",
			 entry->name, app_id);
	}

	mutex_lock(&ctx->lock);
	ctx->type = QSEE_HANDLE_CLIENT;
	ctx->app_id = app_id;
	mutex_unlock(&ctx->lock);

	req.app_id = app_id;
	if (copy_to_user(argp, &req, sizeof(req)))
		return -EFAULT;

	return 0;
}

static int qsee_unload_app(struct qsee_fd_ctx *ctx)
{
	struct qsee_device *qdev = ctx->qdev;
	struct qsee_app_entry *entry, *tmp, *found = NULL;
	u32 app_id;
	u64 args[1];
	u64 result = 0, resp_type = 0, data = 0;
	int ret = 0;

	mutex_lock(&ctx->lock);
	if (ctx->type != QSEE_HANDLE_CLIENT || !ctx->app_id) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	app_id = ctx->app_id;
	ctx->app_id = 0;
	ctx->type = QSEE_HANDLE_GENERIC;
	mutex_unlock(&ctx->lock);

	guard(mutex)(&qdev->cmd_lock);

	mutex_lock(&qdev->app_lock);
	list_for_each_entry_safe(entry, tmp, &qdev->apps, list) {
		if (entry->app_id == app_id) {
			if (entry->refcnt > 1) {
				entry->refcnt--;
			} else {
				list_del(&entry->list);
				found = entry;
			}
			break;
		}
	}
	mutex_unlock(&qdev->app_lock);

	if (found) {
		args[0] = app_id;
		ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_QSEE_OS,
						QSEE_SVC_APP_MGR,
						QSEE_CMD_APP_SHUTDOWN,
						QCOM_SCM_ARGS(1, QCOM_SCM_VAL),
						args, 1,
						&result, &resp_type, &data);
		if (!ret && result == QSEE_RESULT_INCOMPLETE)
			ret = qsee_handle_incomplete(qdev, &result,
						     &resp_type, &data);
		dev_info(qdev->dev, "unloaded QSEE app %s (id=%u, res=0x%llx)\n",
			 found->name, app_id, result);
		kfree(found);
	}

	return ret;
}

static int qsee_patch_modfds(struct qsee_device *qdev,
			     const struct qseecom_ion_fd_info *ifd_data,
			     u8 *base, size_t max_len, bool is_64bit,
			     struct qsee_dmabuf *out_bufs,
			     unsigned int *out_count)
{
	unsigned int i, count = 0;
	size_t field_sz = is_64bit ? sizeof(u64) : sizeof(u32);
	int ret;

	for (i = 0; i < QSEECOM_MAX_ION_FD; i++) {
		u32 off = ifd_data[i].cmd_buf_offset;

		if (ifd_data[i].fd < 0)
			continue;
		if ((size_t)off + field_sz > max_len) {
			ret = -EINVAL;
			goto err;
		}

		ret = qsee_dmabuf_get(qdev, ifd_data[i].fd, false,
				      &out_bufs[count]);
		if (ret)
			goto err;

		qsee_dmabuf_sync_to_tz(qdev, &out_bufs[count]);
		if (is_64bit) {
			u64 pa = out_bufs[count].phys;

			memcpy(base + off, &pa, sizeof(pa));
		} else {
			u32 pa = (u32)out_bufs[count].phys;

			memcpy(base + off, &pa, sizeof(pa));
		}
		count++;
	}

	*out_count = count;
	return 0;

err:
	while (count--)
		qsee_dmabuf_put(qdev, &out_bufs[count]);
	*out_count = 0;
	return ret;
}

static int qsee_send_cmd_common(struct qsee_fd_ctx *ctx,
				unsigned long req_uaddr, u32 req_len,
				unsigned long rsp_uaddr, u32 rsp_len,
				const struct qseecom_ion_fd_info *ifd_data,
				bool is_64bit)
{
	struct qsee_device *qdev = ctx->qdev;
	struct qsee_dmabuf modfds[QSEECOM_MAX_ION_FD];
	unsigned int modfd_count = 0, i;
	unsigned long req_off, rsp_off;
	phys_addr_t req_phys, rsp_phys;
	u64 args[5];
	u64 result = 0, resp_type = 0, data = 0;
	int ret;

	guard(mutex)(&ctx->lock);
	if (ctx->type != QSEE_HANDLE_CLIENT || !ctx->app_id || !ctx->sb.dmabuf)
		return -EINVAL;
	if (req_uaddr < ctx->user_virt_base || rsp_uaddr < ctx->user_virt_base)
		return -EINVAL;

	req_off = req_uaddr - ctx->user_virt_base;
	rsp_off = rsp_uaddr - ctx->user_virt_base;
	if (req_off > ctx->sb_len || req_len > ctx->sb_len - req_off)
		return -EINVAL;
	if (rsp_off > ctx->sb_len || rsp_len > ctx->sb_len - rsp_off)
		return -EINVAL;

	if (ifd_data && ctx->sb.mapped && !ctx->sb.map.is_iomem) {
		ret = qsee_patch_modfds(qdev, ifd_data,
					(u8 *)ctx->sb.map.vaddr + req_off,
					req_len, is_64bit,
					modfds, &modfd_count);
		if (ret)
			return ret;
	}

	req_phys = ctx->sb.phys + req_off;
	rsp_phys = ctx->sb.phys + rsp_off;

	guard(mutex)(&qdev->cmd_lock);

	qsee_dmabuf_sync_to_tz(qdev, &ctx->sb);

	args[0] = ctx->app_id;
	args[1] = req_phys;
	args[2] = req_len;
	args[3] = rsp_phys;
	args[4] = rsp_len;

	ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_TZ_APPS,
					QSEE_SVC_APP_ID_PLACEHOLDER,
					QSEE_CMD_APP_SEND_DATA,
					QCOM_SCM_ARGS(5, QCOM_SCM_VAL,
						      QCOM_SCM_RW, QCOM_SCM_VAL,
						      QCOM_SCM_RW, QCOM_SCM_VAL),
					args, 5, &result, &resp_type, &data);
	if (!ret && result == QSEE_RESULT_INCOMPLETE)
		ret = qsee_handle_incomplete(qdev, &result, &resp_type, &data);

	qsee_dmabuf_sync_from_tz(qdev, &ctx->sb);

	for (i = 0; i < modfd_count; i++) {
		qsee_dmabuf_sync_from_tz(qdev, &modfds[i]);
		qsee_dmabuf_put(qdev, &modfds[i]);
	}

	if (ret || result != QSEE_RESULT_SUCCESS) {
		dev_err(qdev->dev,
			"send_cmd app=%u failed: ret=%d res=0x%llx type=0x%llx data=0x%llx req=%u rsp=%u\n",
			ctx->app_id, ret, result, resp_type, data, req_len, rsp_len);
		return ret ? ret : -EIO;
	}

	return 0;
}

static int qsee_ioctl_register_listener(struct qsee_fd_ctx *ctx,
					void __user *argp)
{
	struct qsee_device *qdev = ctx->qdev;
	struct qseecom_register_listener_req req;
	struct qsee_listener_entry *l, *entry;
	u64 args[3];
	u64 result = 0, resp_type = 0, data = 0;
	int ret;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;
	if (!req.sb_size || req.ifd_data_fd < 0)
		return -EINVAL;

	l = kzalloc_obj(*l);
	if (!l)
		return -ENOMEM;

	kref_init(&l->refcount);
	init_waitqueue_head(&l->rcv_req_wq);
	init_waitqueue_head(&l->send_resp_wq);
	l->listener_id = req.listener_id;
	l->user_virt_base = (unsigned long)req.virt_sb_base;
	l->sb_len = req.sb_size;

	ret = qsee_dmabuf_get(qdev, req.ifd_data_fd, true, &l->sb);
	if (ret) {
		kfree(l);
		return ret;
	}
	if (req.sb_size > l->sb.size) {
		qsee_dmabuf_put(qdev, &l->sb);
		kfree(l);
		return -EINVAL;
	}

	mutex_lock(&qdev->listener_lock);
	list_for_each_entry(entry, &qdev->listeners, list) {
		if (entry->listener_id == req.listener_id) {
			mutex_unlock(&qdev->listener_lock);
			qsee_dmabuf_put(qdev, &l->sb);
			kfree(l);
			return -EBUSY;
		}
	}
	list_add_tail(&l->list, &qdev->listeners);
	mutex_unlock(&qdev->listener_lock);

	args[0] = l->listener_id;
	args[1] = l->sb.phys;
	args[2] = l->sb.size;

	mutex_lock(&qdev->cmd_lock);
	ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_QSEE_OS, QSEE_SVC_LISTENER,
					QSEE_CMD_LISTENER_REG_SMCINV,
					QCOM_SCM_ARGS(3, QCOM_SCM_VAL,
						      QCOM_SCM_RW,
						      QCOM_SCM_VAL),
					args, 3, &result, &resp_type, &data);
	if (ret == -EOPNOTSUPP || result == QSEE_RESULT_FAILURE) {
		ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_QSEE_OS,
						QSEE_SVC_LISTENER,
						QSEE_CMD_LISTENER_REG,
						QCOM_SCM_ARGS(3, QCOM_SCM_VAL,
							      QCOM_SCM_RW,
							      QCOM_SCM_VAL),
						args, 3,
						&result, &resp_type, &data);
	}
	mutex_unlock(&qdev->cmd_lock);

	if (ret || result != QSEE_RESULT_SUCCESS) {
		mutex_lock(&qdev->listener_lock);
		list_del(&l->list);
		mutex_unlock(&qdev->listener_lock);
		qsee_dmabuf_put(qdev, &l->sb);
		kref_put(&l->refcount, qsee_listener_release);
		dev_err(qdev->dev, "register listener 0x%x failed (ret=%d res=0x%llx)\n",
			req.listener_id, ret, result);
		return ret ? ret : -EIO;
	}

	mutex_lock(&ctx->lock);
	ctx->type = QSEE_HANDLE_LISTENER;
	ctx->listener = l;
	mutex_unlock(&ctx->lock);

	dev_info(qdev->dev, "registered QSEE listener 0x%x\n", l->listener_id);
	return 0;
}

static int qsee_unregister_listener(struct qsee_fd_ctx *ctx)
{
	struct qsee_device *qdev = ctx->qdev;
	struct qsee_listener_entry *l;
	u64 args[1];
	u64 result = 0, resp_type = 0, data = 0;
	int ret = 0, tries;

	mutex_lock(&ctx->lock);
	l = ctx->listener;
	ctx->listener = NULL;
	if (ctx->type == QSEE_HANDLE_LISTENER)
		ctx->type = QSEE_HANDLE_GENERIC;
	mutex_unlock(&ctx->lock);

	if (!l)
		return 0;

	mutex_lock(&qdev->listener_lock);
	l->abort = true;
	list_del(&l->list);
	wake_up_interruptible(&l->rcv_req_wq);
	wake_up_interruptible(&l->send_resp_wq);
	mutex_unlock(&qdev->listener_lock);

	args[0] = l->listener_id;
	for (tries = 0; tries < 5; tries++) {
		mutex_lock(&qdev->cmd_lock);
		ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_QSEE_OS,
						QSEE_SVC_LISTENER,
						QSEE_CMD_LISTENER_UNREG,
						QCOM_SCM_ARGS(1, QCOM_SCM_VAL),
						args, 1,
						&result, &resp_type, &data);
		mutex_unlock(&qdev->cmd_lock);
		if (ret != -EBUSY)
			break;
		msleep(20);
	}

	qsee_listener_free_modfds(qdev, l);
	if (!ret && result == QSEE_RESULT_SUCCESS) {
		qsee_dmabuf_put(qdev, &l->sb);
	} else {
		dev_warn(qdev->dev,
			 "unregister listener 0x%x failed (ret=%d res=0x%llx); keeping SHM bridge\n",
			 l->listener_id, ret, result);
	}
	kref_put(&l->refcount, qsee_listener_release);

	return 0;
}

static int qsee_ioctl_receive_req(struct qsee_fd_ctx *ctx)
{
	struct qsee_listener_entry *l;
	int ret;

	mutex_lock(&ctx->lock);
	l = ctx->listener;
	if (l)
		kref_get(&l->refcount);
	mutex_unlock(&ctx->lock);

	if (!l)
		return -EINVAL;

	ret = wait_event_interruptible(l->rcv_req_wq,
				       l->rcv_req_flag || l->abort);
	if (!ret && l->abort)
		ret = -ENODEV;
	if (!ret)
		l->rcv_req_flag = false;

	kref_put(&l->refcount, qsee_listener_release);
	return ret;
}

static int qsee_ioctl_send_resp(struct qsee_fd_ctx *ctx,
				void __user *argp, bool modfd, bool is_64bit)
{
	struct qsee_device *qdev = ctx->qdev;
	struct qsee_listener_entry *l;
	int ret = 0;

	mutex_lock(&ctx->lock);
	l = ctx->listener;
	if (l)
		kref_get(&l->refcount);
	mutex_unlock(&ctx->lock);

	if (!l)
		return -EINVAL;

	if (modfd) {
		struct qseecom_send_modfd_listener_resp req;
		unsigned long rsp_uaddr, off;

		if (copy_from_user(&req, argp, sizeof(req))) {
			kref_put(&l->refcount, qsee_listener_release);
			return -EFAULT;
		}
		rsp_uaddr = (unsigned long)req.resp_buf_ptr;
		if (rsp_uaddr < l->user_virt_base) {
			kref_put(&l->refcount, qsee_listener_release);
			return -EINVAL;
		}
		off = rsp_uaddr - l->user_virt_base;
		if (off > l->sb_len || req.resp_len > l->sb_len - off) {
			kref_put(&l->refcount, qsee_listener_release);
			return -EINVAL;
		}
		if (l->sb.mapped && !l->sb.map.is_iomem) {
			ret = qsee_patch_modfds(qdev, req.ifd_data,
						(u8 *)l->sb.map.vaddr + off,
						req.resp_len, is_64bit,
						l->modfd, &l->modfd_count);
		}
	}

	l->send_resp_flag = true;
	wake_up_interruptible(&l->send_resp_wq);
	kref_put(&l->refcount, qsee_listener_release);
	return ret;
}

static int qsee_open(struct inode *inode, struct file *filp)
{
	struct qsee_device *qdev = container_of(filp->private_data,
						struct qsee_device, misc);
	struct qsee_fd_ctx *ctx;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->qdev = qdev;
	mutex_init(&ctx->lock);
	filp->private_data = ctx;

	return 0;
}

static int qsee_release(struct inode *inode, struct file *filp)
{
	struct qsee_fd_ctx *ctx = filp->private_data;

	if (!ctx)
		return 0;

	if (ctx->type == QSEE_HANDLE_LISTENER)
		qsee_unregister_listener(ctx);
	else if (ctx->type == QSEE_HANDLE_CLIENT)
		qsee_unload_app(ctx);

	qsee_dmabuf_put(ctx->qdev, &ctx->sb);
	kfree(ctx);

	return 0;
}

static long qsee_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct qsee_fd_ctx *ctx = filp->private_data;
	void __user *argp = (void __user *)arg;

	if (_IOC_TYPE(cmd) != QSEECOM_IOC_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ:
		return qsee_ioctl_get_version(ctx->qdev, argp);

	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ:
		return qsee_ioctl_app_loaded_query(ctx, argp);

	case QSEECOM_IOCTL_SET_MEM_PARAM_REQ:
		return qsee_ioctl_set_mem_param(ctx, argp);

	case QSEECOM_IOCTL_LOAD_APP_REQ:
		return qsee_ioctl_load_app(ctx, argp);

	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
		return qsee_unload_app(ctx);

	case QSEECOM_IOCTL_SEND_CMD_REQ: {
		struct qseecom_send_cmd_req req;

		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;
		return qsee_send_cmd_common(ctx,
					    (unsigned long)req.cmd_req_buf,
					    req.cmd_req_len,
					    (unsigned long)req.resp_buf,
					    req.resp_len, NULL, true);
	}

	case QSEECOM_IOCTL_SEND_MODFD_CMD_REQ:
	case QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ: {
		struct qseecom_send_modfd_cmd_req req;

		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;
		return qsee_send_cmd_common(ctx,
					    (unsigned long)req.cmd_req_buf,
					    req.cmd_req_len,
					    (unsigned long)req.resp_buf,
					    req.resp_len, req.ifd_data,
					    cmd == QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ);
	}

	case QSEECOM_IOCTL_REGISTER_LISTENER_REQ:
		return qsee_ioctl_register_listener(ctx, argp);

	case QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ:
		return qsee_unregister_listener(ctx);

	case QSEECOM_IOCTL_RECEIVE_REQ:
		return qsee_ioctl_receive_req(ctx);

	case QSEECOM_IOCTL_SEND_RESP_REQ:
		return qsee_ioctl_send_resp(ctx, argp, false, true);

	case QSEECOM_IOCTL_SEND_MODFD_RESP:
		return qsee_ioctl_send_resp(ctx, argp, true, false);

	case QSEECOM_IOCTL_SEND_MODFD_RESP_64:
		return qsee_ioctl_send_resp(ctx, argp, true, true);

	case QSEECOM_IOCTL_PERF_ENABLE_REQ:
	case QSEECOM_IOCTL_PERF_DISABLE_REQ:
	case QSEECOM_IOCTL_SET_BUS_SCALING_REQ:
		return 0;

	default:
		return -ENOTTY;
	}
}

static const struct file_operations qsee_fops = {
	.owner		= THIS_MODULE,
	.open		= qsee_open,
	.release	= qsee_release,
	.unlocked_ioctl	= qsee_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static int qsee_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "qcom,scm");
	if (!np || !of_property_read_bool(np, "qcom,appsbl-qseecom-support")) {
		of_node_put(np);
		return -ENODEV;
	}
	of_node_put(np);

	struct qcom_tzmem_pool_config pool_cfg = {
		.initial_size = SZ_1M,
		.policy = QCOM_TZMEM_POLICY_ON_DEMAND,
		.max_size = SZ_32M,
	};
	struct qsee_device *qdev;
	struct resource *res;
	int ret;

	qdev = devm_kzalloc(dev, sizeof(*qdev), GFP_KERNEL);
	if (!qdev)
		return -ENOMEM;

	qdev->dev = dev;
	mutex_init(&qdev->cmd_lock);
	mutex_init(&qdev->app_lock);
	mutex_init(&qdev->listener_lock);
	INIT_LIST_HEAD(&qdev->apps);
	INIT_LIST_HEAD(&qdev->listeners);
	platform_set_drvdata(pdev, qdev);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	ret = qcom_scm_qseecom_get_version(&qdev->qsee_version);
	if (ret)
		return dev_err_probe(dev, ret, "failed to query QSEOS version\n");

	qdev->tzmem_pool = devm_qcom_tzmem_pool_new(dev, &pool_cfg);
	if (IS_ERR(qdev->tzmem_pool))
		return dev_err_probe(dev, PTR_ERR(qdev->tzmem_pool),
				     "failed to create tzmem pool\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res) {
		u64 args[2] = { res->start, resource_size(res) };
		u64 scm_res = 0, scm_type = 0, scm_data = 0;

		ret = qcom_scm_qseecom_raw_call(QSEE_OWNER_QSEE_OS,
						QSEE_SVC_APP_MGR,
						QSEE_CMD_APP_REGION_NOTIFY,
						QCOM_SCM_ARGS(2, QCOM_SCM_RW,
							      QCOM_SCM_VAL),
						args, 2,
						&scm_res, &scm_type, &scm_data);
		dev_info(dev, "secapp-region %pR notify: ret=%d res=0x%llx\n",
			 res, ret, scm_res);
	}

	qdev->misc.minor = MISC_DYNAMIC_MINOR;
	qdev->misc.name = QSEECOM_DEV_NAME;
	qdev->misc.fops = &qsee_fops;
	ret = misc_register(&qdev->misc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register /dev/%s\n",
				     QSEECOM_DEV_NAME);

	dev_info(dev, "QSEECOM userspace interface ready (version 0x%x)\n",
		 qdev->qsee_version);
	return 0;
}

static void qsee_remove(struct platform_device *pdev)
{
	struct qsee_device *qdev = platform_get_drvdata(pdev);

	misc_deregister(&qdev->misc);
}

static const struct of_device_id qsee_of_match[] = {
	{ .compatible = "qcom,qseecom" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, qsee_of_match);

static struct platform_driver qsee_driver = {
	.probe	= qsee_probe,
	.remove	= qsee_remove,
	.driver	= {
		.name		= "qcom-qseecom-user",
		.of_match_table	= qsee_of_match,
	},
};
module_platform_driver(qsee_driver);

MODULE_IMPORT_NS("DMA_BUF");
MODULE_DESCRIPTION("Qualcomm QSEECOM /dev/qseecom userspace interface");
MODULE_LICENSE("GPL");
