// SPDX-License-Identifier: GPL-2.0
/*
 * Anonymous Shared Memory (ashmem) subsystem compatibility driver for Android.
 */

#define pr_fmt(fmt) "ashmem: " fmt

#include <linux/compat.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mman.h>
#include <linux/mutex.h>
#include <linux/shmem_fs.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <uapi/linux/ashmem.h>

#define ASHMEM_NAME_PREFIX "dev/ashmem/"
#define ASHMEM_NAME_PREFIX_LEN (sizeof(ASHMEM_NAME_PREFIX) - 1)
#define ASHMEM_FULL_NAME_LEN (ASHMEM_NAME_LEN + ASHMEM_NAME_PREFIX_LEN)

#define PROT_MASK (PROT_EXEC | PROT_READ | PROT_WRITE)

struct ashmem_area {
	char name[ASHMEM_FULL_NAME_LEN];
	struct file *file;
	size_t size;
	unsigned long prot_mask;
};

static DEFINE_MUTEX(ashmem_mutex);

static inline vm_flags_t calc_vm_may_flags(unsigned long prot)
{
	return _calc_vm_trans(prot, PROT_READ, VM_MAYREAD) |
	       _calc_vm_trans(prot, PROT_WRITE, VM_MAYWRITE) |
	       _calc_vm_trans(prot, PROT_EXEC, VM_MAYEXEC);
}

static int ashmem_open(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma;

	asma = kzalloc(sizeof(*asma), GFP_KERNEL);
	if (!asma)
		return -ENOMEM;

	memcpy(asma->name, ASHMEM_NAME_PREFIX, ASHMEM_NAME_PREFIX_LEN);
	asma->prot_mask = PROT_MASK;
	file->private_data = asma;

	return 0;
}

static int ashmem_release(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma = file->private_data;

	if (asma->file)
		fput(asma->file);
	kfree(asma);

	return 0;
}

static loff_t ashmem_llseek(struct file *file, loff_t offset, int origin)
{
	struct ashmem_area *asma = file->private_data;
	struct file *vmfile;
	loff_t ret;

	mutex_lock(&ashmem_mutex);
	if (!asma->size || !asma->file) {
		mutex_unlock(&ashmem_mutex);
		return -EINVAL;
	}
	vmfile = get_file(asma->file);
	mutex_unlock(&ashmem_mutex);

	ret = vfs_llseek(vmfile, offset, origin);
	if (ret >= 0)
		file->f_pos = vmfile->f_pos;
	fput(vmfile);

	return ret;
}

static int ashmem_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ashmem_area *asma = file->private_data;
	int ret = 0;

	mutex_lock(&ashmem_mutex);

	if (!asma->size) {
		ret = -EINVAL;
		goto out;
	}

	if (vma->vm_end - vma->vm_start > PAGE_ALIGN(asma->size)) {
		ret = -EINVAL;
		goto out;
	}

	if ((vma->vm_flags & ~calc_vm_prot_bits(asma->prot_mask, 0)) &
	    (VM_READ | VM_WRITE | VM_EXEC)) {
		ret = -EPERM;
		goto out;
	}
	vm_flags_clear(vma, ~calc_vm_may_flags(asma->prot_mask) &
			    (VM_MAYREAD | VM_MAYWRITE | VM_MAYEXEC));

	if (!asma->file) {
		char *name = ASHMEM_NAME_DEF;
		struct file *vmfile;

		if (asma->name[ASHMEM_NAME_PREFIX_LEN] != '\0')
			name = asma->name;

		vmfile = shmem_kernel_file_setup(name, asma->size,
						 mk_vma_flags(VMA_NORESERVE_BIT));
		if (IS_ERR(vmfile)) {
			ret = PTR_ERR(vmfile);
			goto out;
		}
		vmfile->f_mode |= FMODE_LSEEK;
		asma->file = vmfile;
	}

	ret = vfs_mmap(asma->file, vma);
	if (!ret)
		vma_set_file(vma, asma->file);

out:
	mutex_unlock(&ashmem_mutex);
	return ret;
}

static int set_name(struct ashmem_area *asma, void __user *name)
{
	char local_name[ASHMEM_NAME_LEN];
	int ret = 0;

	if (copy_from_user(local_name, name, ASHMEM_NAME_LEN))
		return -EFAULT;
	local_name[ASHMEM_NAME_LEN - 1] = '\0';

	mutex_lock(&ashmem_mutex);
	if (asma->file) {
		ret = -EINVAL;
		goto out_unlock;
	}
	strscpy(asma->name + ASHMEM_NAME_PREFIX_LEN, local_name,
		ASHMEM_NAME_LEN);
out_unlock:
	mutex_unlock(&ashmem_mutex);
	return ret;
}

static int get_name(struct ashmem_area *asma, void __user *name)
{
	char local_name[ASHMEM_NAME_LEN];
	size_t len;

	mutex_lock(&ashmem_mutex);
	if (asma->name[ASHMEM_NAME_PREFIX_LEN] != '\0')
		len = strscpy(local_name, asma->name + ASHMEM_NAME_PREFIX_LEN,
			      ASHMEM_NAME_LEN);
	else
		len = strscpy(local_name, ASHMEM_NAME_DEF, ASHMEM_NAME_LEN);
	mutex_unlock(&ashmem_mutex);

	if (copy_to_user(name, local_name, len + 1))
		return -EFAULT;
	return 0;
}

static int set_prot_mask(struct ashmem_area *asma, unsigned long prot)
{
	int ret = 0;

	mutex_lock(&ashmem_mutex);
	if ((asma->prot_mask & prot) != prot)
		ret = -EINVAL;
	else
		asma->prot_mask = prot;
	mutex_unlock(&ashmem_mutex);

	return ret;
}

static int ashmem_pin_unpin(struct ashmem_area *asma, unsigned long cmd,
			    void __user *p)
{
	struct ashmem_pin pin;
	size_t pgstart, pgend;
	int ret = -EINVAL;

	if (copy_from_user(&pin, p, sizeof(pin)))
		return -EFAULT;

	mutex_lock(&ashmem_mutex);
	if (!asma->file)
		goto out_unlock;

	if (!pin.len)
		pin.len = PAGE_ALIGN(asma->size) - pin.offset;

	if ((pin.offset | pin.len) & ~PAGE_MASK)
		goto out_unlock;
	if (U32_MAX - pin.offset < pin.len)
		goto out_unlock;
	if (PAGE_ALIGN(asma->size) < pin.offset + pin.len)
		goto out_unlock;

	pgstart = pin.offset >> PAGE_SHIFT;
	pgend = pgstart + (pin.len >> PAGE_SHIFT) - 1;
	if (pgend < pgstart)
		goto out_unlock;

	ret = (cmd == ASHMEM_PIN) ? ASHMEM_NOT_PURGED : 0;

out_unlock:
	mutex_unlock(&ashmem_mutex);
	return ret;
}

static long ashmem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ashmem_area *asma = file->private_data;
	long ret = -ENOTTY;

	switch (cmd) {
	case ASHMEM_SET_NAME:
		ret = set_name(asma, (void __user *)arg);
		break;
	case ASHMEM_GET_NAME:
		ret = get_name(asma, (void __user *)arg);
		break;
	case ASHMEM_SET_SIZE:
		ret = -EINVAL;
		mutex_lock(&ashmem_mutex);
		if (!asma->file && arg <= SIZE_MAX) {
			asma->size = (size_t)arg;
			ret = 0;
		}
		mutex_unlock(&ashmem_mutex);
		break;
	case ASHMEM_GET_SIZE:
		ret = (long)asma->size;
		break;
	case ASHMEM_SET_PROT_MASK:
		ret = set_prot_mask(asma, arg);
		break;
	case ASHMEM_GET_PROT_MASK:
		ret = (long)asma->prot_mask;
		break;
	case ASHMEM_PIN:
	case ASHMEM_UNPIN:
		ret = ashmem_pin_unpin(asma, cmd, (void __user *)arg);
		break;
	case ASHMEM_GET_PIN_STATUS:
		ret = ASHMEM_IS_PINNED;
		break;
	case ASHMEM_PURGE_ALL_CACHES:
		ret = 0;
		break;
	case ASHMEM_GET_FILE_ID: {
		unsigned long ino;

		mutex_lock(&ashmem_mutex);
		ino = asma->file ? file_inode(asma->file)->i_ino : 0;
		mutex_unlock(&ashmem_mutex);
		if (copy_to_user((void __user *)arg, &ino, sizeof(ino)))
			ret = -EFAULT;
		else
			ret = 0;
		break;
	}
	}

	return ret;
}

#ifdef CONFIG_COMPAT
#define COMPAT_ASHMEM_SET_SIZE		_IOW(__ASHMEMIOC, 3, compat_size_t)
#define COMPAT_ASHMEM_SET_PROT_MASK	_IOW(__ASHMEMIOC, 5, compat_ulong_t)

static long compat_ashmem_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	switch (cmd) {
	case COMPAT_ASHMEM_SET_SIZE:
		cmd = ASHMEM_SET_SIZE;
		break;
	case COMPAT_ASHMEM_SET_PROT_MASK:
		cmd = ASHMEM_SET_PROT_MASK;
		break;
	}

	return ashmem_ioctl(file, cmd, arg);
}
#endif

static const struct file_operations ashmem_fops = {
	.owner = THIS_MODULE,
	.open = ashmem_open,
	.release = ashmem_release,
	.llseek = ashmem_llseek,
	.mmap = ashmem_mmap,
	.unlocked_ioctl = ashmem_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = compat_ashmem_ioctl,
#endif
};

static struct miscdevice ashmem_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ashmem",
	.fops = &ashmem_fops,
};

static int __init ashmem_init(void)
{
	int ret;

	ret = misc_register(&ashmem_misc);
	if (ret)
		pr_err("failed to register misc device: %d\n", ret);

	return ret;
}
device_initcall(ashmem_init);
