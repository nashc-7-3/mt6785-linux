// SPDX-License-Identifier: GPL-2.0-only
/*
 * Poco M5s (rosemary): the modem's channels as userspace devices.
 *
 * Two kinds of channel come out of the CCCI multiplexer: the ones whose
 * protocol lives in userspace (the NVRAM file service, the RPC service, the
 * system and status channels, the log and AGPS channels) are character devices
 * under /dev, and the AT channel is a WWAN port so that ModemManager can drive
 * it. Ports with "user_header" pass whole packets, reads returning the
 * &struct ccci_header followed by the payload; the rest carry payload only and
 * the driver frames each write.
 *
 * Adapted from the cezanne port's port.c (github.com/DrShadow34/
 * cezanne-linux-port, linux/drivers/modem-ccci/port.c). The channel numbers and
 * the device names are the same on both SoCs because they are the modem's, not
 * the SoC's: the table below matches the vendor's port/port_cfg.c:120-230 for
 * the MT6785 (which is where the names ttyC0..ttyC6, ccci_fs, ccci_rpc and
 * ccci_aud that the stock userspace opens come from). The MD3 and C2K, UDC,
 * Wi-Fi-proxy and VT ports that table also has do not exist on this phone
 * (generation 6295, no second modem, no C2K subsystem).
 */
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/kobject.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/wwan.h>

#include <asm/pgtable.h>
#include <uapi/asm/ioctls.h>
#include <uapi/linux/termios.h>

#include "rosemary_ccci.h"

#define CCCI_MTU		(3584 - 128)
#define CCCI_MAGIC		0xffffffff
#define RXQ_MAX			512
#define EARLY_RXQ_MAX		32
#define NO_WWAN			-1
#define MDX_QUEUE_MAX		8

/* CCCI control ioctls used by MTK RIL, muxreport and volte_md_status */
#define CCCI_IOC_MD_RESET		_IO('C', 0)
#define CCCI_IOC_GET_MD_STATE		_IOR('C', 1, int)
#define CCCI_IOC_SEND_STOP_MD_REQ	_IO('C', 4)
#define CCCI_IOC_FORCE_MD_ASSERT	_IO('C', 10)
#define CCCI_IOC_WDT_MD			_IO('C', 11)
#define CCCI_IOC_RELOAD_MD_TYPE		_IO('C', 25)
#define CCCI_IOC_GET_MD_TYPE		_IOR('C', 31, int)
#define CCCI_IOC_STORE_MD_TYPE		_IOW('C', 32, int)
#define CCCI_IOC_SET_EFUN		_IOW('C', 55, int)
#define CCCI_IOC_MD_STA_POLL_START	0x4200U
#define CCCI_IOC_MD_STA_POLL_ACK	0x4201U

/* Match volte_md_status 15-byte table indices */
enum mdx_sta_event {
	MDX_STA_INVALID = 0,
	MDX_STA_RESET = 1,
	MDX_STA_ASSERT_REQ = 2,
	MDX_STA_STOP_REQ = 3,
	MDX_STA_START_REQ = 4,
	MDX_STA_FLIGHTMODE = 5,
	MDX_STA_HS1 = 9,
	MDX_STA_READY = 10,
	MDX_STA_EXCEPTION = 11,
	MDX_STA_STOP = 12,
};

struct mdx_event_entry {
	u64 tv_sec;
	u64 tv_nsec;
	u32 md_id;
	u32 event_type;
	char reason[32];
};

struct ccci_mdx_event_32 {
	s32 tv_sec;
	s32 tv_nsec;
	u32 md_id;
	u32 event_type;
	char reason[32];
} __packed;

struct ccci_mdx_event_64 {
	s64 tv_sec;
	s64 tv_nsec;
	u32 md_id;
	u32 event_type;
	char reason[32];
} __packed;

struct ccci_mdx_client {
	struct list_head node;
	struct ccci_port *port;
	wait_queue_head_t wq;
	struct mdx_event_entry queue[MDX_QUEUE_MAX];
	u8 head, tail, count;
};

static const struct {
	const char *name;
	u16 rx, tx;
	u8 txq;
	enum ccci_port_kind kind;
	bool user_header;
	int wwan;		/* a WWAN port type, or a character device */
	u32 smem_off, smem_size;
} port_cfg[] = {
	{ "ccci_fs", CCCI_FS_RX, CCCI_FS_TX, 4, PORT_KIND_CH, true, NO_WWAN },
	{ "ccci_rpc", CCCI_RPC_RX, CCCI_RPC_TX, 1, PORT_KIND_CH, true, NO_WWAN },
	{ "ccci_sys", CCCI_SYSTEM_RX, CCCI_SYSTEM_TX, 0, PORT_KIND_CH, true, NO_WWAN },
	{ "ccci_status", CCCI_STATUS_RX, CCCI_STATUS_TX, 0, PORT_KIND_CH, true, NO_WWAN },
	{ "ccci_ipc", CCCI_IPC_RX, CCCI_IPC_TX, 1, PORT_KIND_CH, true, NO_WWAN },
	{ "ttyC0", CCCI_UART2_RX, CCCI_UART2_TX, 5, PORT_KIND_TTY, false, NO_WWAN },
	{ "ttyC1", CCCI_MD_LOG_RX, CCCI_MD_LOG_TX, 2, PORT_KIND_TTY, false, NO_WWAN },
	{ "ttyC2", CCCI_IPC_UART_RX, CCCI_IPC_UART_TX, 1, PORT_KIND_TTY, false, NO_WWAN },
	{ "ttyC3", CCCI_UART3_RX, CCCI_UART3_TX, 1, PORT_KIND_TTY, false, NO_WWAN },
	{ "ttyC5", CCCI_TTY5_RX, CCCI_TTY5_TX, 8, PORT_KIND_TTY, false, NO_WWAN },
	{ "ttyC6", CCCI_TTY6_RX, CCCI_TTY6_TX, 1, PORT_KIND_TTY, false, NO_WWAN },
	{ "ccci_md_log_ctrl", CCCI_UART1_RX, CCCI_UART1_TX, 1, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_mdl_monitor", CCCI_MDL_MONITOR_RX, CCCI_MDL_MONITOR_TX, 1, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_imsv", CCCI_IMSV_RX, CCCI_IMSV_TX, 6, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_imsc", CCCI_IMSC_RX, CCCI_IMSC_TX, 6, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_imsa", CCCI_IMSA_RX, CCCI_IMSA_TX, 6, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_imsdc", CCCI_IMSDC_RX, CCCI_IMSDC_TX, 6, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_imsem", CCCI_IMSEM_RX, CCCI_IMSEM_TX, 6, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_imsm", CCCI_IMSM_RX, CCCI_IMSM_TX, 1, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_woa", CCCI_WOA_RX, CCCI_WOA_TX, 1, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_ss_xcap", CCCI_SS_XCAP_RX, CCCI_SS_XCAP_TX, 1, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_bip", CCCI_BIP_RX, CCCI_BIP_TX, 1, PORT_KIND_CH, false, NO_WWAN },
	{ "ccci_aud", CCCI_PCM_RX, CCCI_PCM_TX, 0, PORT_KIND_CH, true, NO_WWAN,
	  NC_AUDIO, NC_AUDIO_SIZE },
	{ "ccci_ioctl0", CCCI_VIRT_CH, CCCI_VIRT_CH, 0, PORT_KIND_IOCTL, false, NO_WWAN },
	{ "ccci_ioctl1", CCCI_VIRT_CH, CCCI_VIRT_CH, 0, PORT_KIND_IOCTL, false, NO_WWAN },
	{ "ccci_ioctl2", CCCI_VIRT_CH, CCCI_VIRT_CH, 0, PORT_KIND_IOCTL, false, NO_WWAN },
	{ "ccci_ioctl3", CCCI_VIRT_CH, CCCI_VIRT_CH, 0, PORT_KIND_IOCTL, false, NO_WWAN },
	{ "ccci_ioctl4", CCCI_VIRT_CH, CCCI_VIRT_CH, 0, PORT_KIND_IOCTL, false, NO_WWAN },
	{ "ccci_mdx_sta", CCCI_VIRT_CH, CCCI_VIRT_CH, 0, PORT_KIND_MDX_STA, false, NO_WWAN },
};

static const struct class ccci_class = { .name = "ccci" };

static bool handshake_port(const struct ccci_port *port)
{
	return port->rx_ch == CCCI_FS_RX || port->rx_ch == CCCI_RPC_RX;
}

void ccci_ports_reset(struct ccci_md *md)
{
	int i;

	for (i = 0; i < md->num_ports; i++) {
		struct ccci_port *port = &md->ports[i];

		if (handshake_port(port))
			skb_queue_purge(&port->rxq);
		wake_up_interruptible(&port->wq);
	}
}

bool ccci_port_recv(struct ccci_md *md, const struct ccci_header *h,
		    const void *pkt, size_t len)
{
	struct ccci_port *port = NULL;
	struct sk_buff *skb;
	bool closed, early;
	int i;

	for (i = 0; i < md->num_ports; i++)
		if (md->ports[i].rx_ch != CCCI_VIRT_CH &&
		    md->ports[i].rx_ch == h->channel)
			port = &md->ports[i];
	if (!port)
		return false;
	/* The modem may block on its first request before /data is mounted.
	 * Retain only a bounded handshake backlog, never an unsolicited AT log.
	 */
	closed = !atomic_read(&port->users);
	early = handshake_port(port) && READ_ONCE(md->state) == MD_STATE_HS1;
	if ((closed && !early) || READ_ONCE(md->stopping) ||
	    skb_queue_len(&port->rxq) >= (closed ? EARLY_RXQ_MAX : RXQ_MAX)) {
		port->rx_drops++;
		if (port->user_header)
			dev_warn_ratelimited(md->dev, "%s: dropped rx (%s)\n",
					     port->name,
					     closed && !early ? "closed" : "full/stopping");
		return true;
	}
	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb)
		return true;
	skb_put_data(skb, pkt, len);
	if (!port->user_header)
		skb_pull(skb, sizeof(*h));
	if (port_cfg[port - md->ports].wwan != NO_WWAN) {
		mutex_lock(&md->ports_lock);
		if (port->wwan)
			wwan_port_rx(port->wwan, skb);
		else
			kfree_skb(skb);
		mutex_unlock(&md->ports_lock);
		return true;
	}
	skb_queue_tail(&port->rxq, skb);
	if (h->channel == CCCI_FS_RX)
		WRITE_ONCE(md->last_fs, jiffies);
	wake_up_interruptible(&port->wq);
	return true;
}

static enum mdx_sta_event ccci_to_mdx_event(enum ccci_state state)
{
	switch (state) {
	case MD_STATE_OFF:
		return MDX_STA_STOP;
	case MD_STATE_BOOTING:
		return MDX_STA_RESET;
	case MD_STATE_HS1:
		return MDX_STA_HS1;
	case MD_STATE_READY:
		return MDX_STA_READY;
	case MD_STATE_EXCEPTION:
		return MDX_STA_EXCEPTION;
	default:
		return MDX_STA_INVALID;
	}
}

static void mdx_client_push_locked(struct ccci_mdx_client *client,
				   enum mdx_sta_event ev, const char *reason)
{
	struct timespec64 ts;
	struct mdx_event_entry *slot;

	ktime_get_real_ts64(&ts);
	if (client->count == MDX_QUEUE_MAX) {
		client->head = (client->head + 1) % MDX_QUEUE_MAX;
		client->count--;
	}
	slot = &client->queue[client->tail];
	slot->tv_sec = ts.tv_sec;
	slot->tv_nsec = ts.tv_nsec;
	slot->md_id = 0;
	slot->event_type = ev;
	strscpy(slot->reason, reason ?: "", sizeof(slot->reason));
	client->tail = (client->tail + 1) % MDX_QUEUE_MAX;
	client->count++;
	wake_up_interruptible(&client->wq);
}

void ccci_mdx_notify(struct ccci_md *md, enum ccci_state state,
		     const char *reason)
{
	enum mdx_sta_event ev = ccci_to_mdx_event(state);
	struct ccci_mdx_client *client;
	unsigned long flags;

	spin_lock_irqsave(&md->mdx_lock, flags);
	list_for_each_entry(client, &md->mdx_clients, node)
		mdx_client_push_locked(client, ev, reason);
	spin_unlock_irqrestore(&md->mdx_lock, flags);
}

static struct ccci_port *file_port(struct file *file)
{
	return container_of(file_inode(file)->i_cdev, struct ccci_port, cdev);
}

static int port_open(struct inode *inode, struct file *file)
{
	struct ccci_port *port = container_of(inode->i_cdev, struct ccci_port,
					      cdev);
	struct ccci_mdx_client *client;
	unsigned long flags;

	if (port->kind == PORT_KIND_MDX_STA) {
		client = kzalloc(sizeof(*client), GFP_KERNEL);
		if (!client)
			return -ENOMEM;
		client->port = port;
		init_waitqueue_head(&client->wq);
		spin_lock_irqsave(&port->md->mdx_lock, flags);
		list_add_tail(&client->node, &port->md->mdx_clients);
		mdx_client_push_locked(client,
				       ccci_to_mdx_event(READ_ONCE(port->md->state)),
				       ccci_state_name(READ_ONCE(port->md->state)));
		spin_unlock_irqrestore(&port->md->mdx_lock, flags);
		atomic_inc(&port->users);
		file->private_data = client;
		return nonseekable_open(inode, file);
	}
	if (port->kind != PORT_KIND_IOCTL) {
		if (atomic_inc_return(&port->users) > 1) {
			atomic_dec(&port->users);
			return -EBUSY;
		}
		if (!handshake_port(port))
			skb_queue_purge(&port->rxq);
		else if (!skb_queue_empty(&port->rxq))
			dev_info(port->md->dev,
				 "%s: delivering %u early packets\n",
				 port->name, skb_queue_len(&port->rxq));
	} else {
		atomic_inc(&port->users);
	}
	file->private_data = port;
	return nonseekable_open(inode, file);
}

static int port_release(struct inode *inode, struct file *file)
{
	struct ccci_port *port = file_port(file);
	unsigned long flags;

	if (port->kind == PORT_KIND_MDX_STA) {
		struct ccci_mdx_client *client = file->private_data;

		spin_lock_irqsave(&port->md->mdx_lock, flags);
		list_del(&client->node);
		spin_unlock_irqrestore(&port->md->mdx_lock, flags);
		kfree(client);
		atomic_dec(&port->users);
		return 0;
	}
	if (port->kind != PORT_KIND_IOCTL)
		skb_queue_purge(&port->rxq);
	atomic_dec(&port->users);
	return 0;
}

static ssize_t mdx_read(struct file *file, char __user *buf, size_t count)
{
	struct ccci_mdx_client *client = file->private_data;
	struct ccci_md *md = client->port->md;
	struct mdx_event_entry ev;
	unsigned long flags;
	bool compat;
	size_t n;
	int ret;

	for (;;) {
		if (READ_ONCE(md->stopping))
			return -ESHUTDOWN;
		spin_lock_irqsave(&md->mdx_lock, flags);
		if (client->count) {
			ev = client->queue[client->head];
			client->head = (client->head + 1) % MDX_QUEUE_MAX;
			client->count--;
			spin_unlock_irqrestore(&md->mdx_lock, flags);
			break;
		}
		spin_unlock_irqrestore(&md->mdx_lock, flags);
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(client->wq,
					       READ_ONCE(client->count) ||
					       READ_ONCE(md->stopping));
		if (ret)
			return ret;
	}

	compat = in_compat_syscall() || count < sizeof(struct ccci_mdx_event_64);
	if (compat) {
		struct ccci_mdx_event_32 e32 = {
			.tv_sec = (s32)ev.tv_sec,
			.tv_nsec = (s32)ev.tv_nsec,
			.md_id = ev.md_id,
			.event_type = ev.event_type,
		};

		memcpy(e32.reason, ev.reason, sizeof(e32.reason));
		n = min(count, sizeof(e32));
		if (copy_to_user(buf, &e32, n))
			return -EFAULT;
		return n;
	} else {
		struct ccci_mdx_event_64 e64 = {
			.tv_sec = (s64)ev.tv_sec,
			.tv_nsec = (s64)ev.tv_nsec,
			.md_id = ev.md_id,
			.event_type = ev.event_type,
		};

		memcpy(e64.reason, ev.reason, sizeof(e64.reason));
		n = min(count, sizeof(e64));
		if (copy_to_user(buf, &e64, n))
			return -EFAULT;
		return n;
	}
}

static ssize_t port_read(struct file *file, char __user *buf, size_t count,
			 loff_t *ppos)
{
	struct ccci_port *port = file_port(file);
	struct sk_buff *skb;
	size_t n;
	int ret;

	if (port->kind == PORT_KIND_MDX_STA)
		return mdx_read(file, buf, count);
	if (port->kind == PORT_KIND_IOCTL)
		return -EINVAL;

	for (;;) {
		if (READ_ONCE(port->md->stopping))
			return -ESHUTDOWN;
		skb = skb_dequeue(&port->rxq);
		if (skb)
			break;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(port->wq,
					       !skb_queue_empty(&port->rxq) ||
					       READ_ONCE(port->md->stopping));
		if (ret)
			return ret;
	}
	n = min_t(size_t, count, skb->len);
	if (copy_to_user(buf, skb->data, n)) {
		skb_queue_head(&port->rxq, skb);
		return -EFAULT;
	}
	if (n < skb->len) {
		skb_pull(skb, n);
		skb_queue_head(&port->rxq, skb);
	} else {
		kfree_skb(skb);
	}
	return n;
}

static int send_wait(struct ccci_md *md, struct ccci_port *port, void *pkt,
		     size_t len, bool block)
{
	int ret, tries = 0;

	for (;;) {
		ret = ccci_send_raw(md, port->txq, pkt, len);
		if (ret != -EAGAIN || !block || ++tries > 1000)
			return ret;
		usleep_range(1000, 2000);	/* ring full: the modem is behind */
	}
}

/* frame count payload bytes that follow the header at h */
static int send_payload(struct ccci_port *port, struct ccci_header *h,
			size_t count, bool block)
{
	h->data[0] = 0;
	h->data[1] = sizeof(*h) + count;
	h->channel = port->tx_ch;
	h->reserved = 0;
	return send_wait(port->md, port, h, sizeof(*h) + count, block);
}

static ssize_t port_write(struct file *file, const char __user *buf,
			  size_t count, loff_t *ppos)
{
	struct ccci_port *port = file_port(file);
	struct ccci_md *md = port->md;
	bool block = !(file->f_flags & O_NONBLOCK);
	size_t hlen = sizeof(struct ccci_header), max;
	struct ccci_header *h;
	int ret;

	if (!count || port->kind == PORT_KIND_IOCTL ||
	    port->kind == PORT_KIND_MDX_STA)
		return -EINVAL;
	/*
	 * During the handshakes only the file service and the RPC service may
	 * talk: that is the order the modem expects (it reads its NVRAM before
	 * it reports the second handshake).
	 */
	if (md->state != MD_STATE_READY &&
	    !(md->state == MD_STATE_HS1 &&
	      (port->tx_ch == CCCI_FS_TX || port->tx_ch == CCCI_RPC_TX)))
		return -ENODEV;
	if (port->user_header) {
		/*
		 * The vendor's limit for a user-header port is CCCI_MTU plus the
		 * header, plus four more bytes on the file-service port:
		 *
		 *   header_len = sizeof(struct ccci_header) +
		 *           (port->rx_ch == CCCI_FS_RX ? sizeof(unsigned int) : 0);
		 *   if (count > (CCCI_MTU + header_len)) ...
		 *   -- port/port_proxy.c:492-499
		 *
		 * so an FS reply may be 3472 bytes, not 3456. The daemon chunks its
		 * replies to 0xd80 = 3456 payload bytes + 16 header = 3472, which is
		 * exactly the vendor's limit and was rejected by four bytes; that
		 * killed the daemon on a large reply (trial 8).
		 */
		max = CCCI_MTU + hlen;
		if (port->rx_ch == CCCI_FS_RX)
			max += sizeof(u32);
		if (count < hlen || count > max)
			return -EMSGSIZE;
		h = memdup_user(buf, count);
		if (IS_ERR(h))
			return PTR_ERR(h);
		if (count == hlen)
			h->data[0] = CCCI_MAGIC;
		else
			h->data[1] = count;
		h->channel = port->tx_ch;
		ret = send_wait(md, port, h, count, block);
		kfree(h);
		return ret < 0 ? ret : count;
	}
	count = min_t(size_t, count, CCCI_MTU);
	h = kmalloc(hlen + count, GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	if (copy_from_user(h + 1, buf, count)) {
		kfree(h);
		return -EFAULT;
	}
	ret = send_payload(port, h, count, block);
	kfree(h);
	return ret < 0 ? ret : count;
}

static __poll_t port_poll(struct file *file, poll_table *wait)
{
	struct ccci_port *port = file_port(file);
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	if (port->kind == PORT_KIND_MDX_STA) {
		struct ccci_mdx_client *client = file->private_data;

		poll_wait(file, &client->wq, wait);
		if (READ_ONCE(port->md->stopping))
			return EPOLLHUP | EPOLLERR;
		return READ_ONCE(client->count) ? (EPOLLIN | EPOLLRDNORM) : 0;
	}
	poll_wait(file, &port->wq, wait);
	if (READ_ONCE(port->md->stopping))
		return EPOLLHUP | EPOLLERR;
	if (!skb_queue_empty(&port->rxq))
		mask |= EPOLLIN | EPOLLRDNORM;
	return mask;
}

static long port_tty_ioctl(struct ccci_port *port, unsigned int cmd,
			   unsigned long arg)
{
	struct termios t = {
		.c_cflag = B115200 | CS8 | CLOCAL | CREAD,
		.c_cc[VMIN] = 1,
	};
	int val;

	switch (cmd) {
	case TCGETS:
		return copy_to_user((void __user *)arg, &t, sizeof(t)) ?
		       -EFAULT : 0;
	case TCSETS:
	case TCSETSW:
	case TCSETSF:
	case TCFLSH:
		return 0;
	case TIOCMGET:
		val = TIOCM_DTR | TIOCM_RTS | TIOCM_CTS | TIOCM_DSR | TIOCM_CD;
		return put_user(val, (int __user *)arg);
	case FIONREAD:
		val = skb_queue_len(&port->rxq);
		return put_user(val, (int __user *)arg);
	default:
		return -ENOTTY;
	}
}

static int ccci_userspace_md_state(enum ccci_state state)
{
	switch (state) {
	case MD_STATE_BOOTING:
	case MD_STATE_HS1:
		return 1;
	case MD_STATE_READY:
		return 2;
	case MD_STATE_EXCEPTION:
		return 3;
	case MD_STATE_OFF:
	default:
		return 4;
	}
}

static long port_unlocked_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct ccci_port *port = file_port(file);
	struct ccci_md *md = port->md;
	int val;

	if (port->kind == PORT_KIND_MDX_STA) {
		if (cmd == CCCI_IOC_MD_STA_POLL_START ||
		    cmd == CCCI_IOC_MD_STA_POLL_ACK)
			return 0;
		return -ENOTTY;
	}

	if (port->kind == PORT_KIND_TTY) {
		long ret = port_tty_ioctl(port, cmd, arg);

		if (ret != -ENOTTY)
			return ret;
	}

	switch (cmd) {
	case CCCI_IOC_GET_MD_STATE:
		val = ccci_userspace_md_state(READ_ONCE(md->state));
		return put_user(val, (int __user *)arg);
	case CCCI_IOC_GET_MD_TYPE:
		val = READ_ONCE(md->md_type);
		return put_user(val, (int __user *)arg);
	case CCCI_IOC_STORE_MD_TYPE:
	case _IOW('C', 25, int):
		if (arg && !get_user(val, (int __user *)arg))
			WRITE_ONCE(md->md_type, val);
		return 0;
	case CCCI_IOC_SET_EFUN:
		if (!get_user(val, (int __user *)arg))
			WRITE_ONCE(md->efun_state, val);
		return 0;
	case CCCI_IOC_MD_RESET:
	case CCCI_IOC_SEND_STOP_MD_REQ:
	case CCCI_IOC_FORCE_MD_ASSERT:
	case CCCI_IOC_WDT_MD:
	case CCCI_IOC_RELOAD_MD_TYPE:
	case _IO('C', 123):
	case _IO('C', 124):
	case _IO('C', 125):
	case _IO('C', 126):
		dev_info(md->dev, "%s: ioctl %#x\n", port->name, cmd);
		return 0;
	default:
		return -ENOTTY;
	}
}

/* the port's share-memory region, uncached like the kernel's own mapping */
static int port_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ccci_port *port = file_port(file);
	struct ccci_md *md = port->md;
	unsigned long len = vma->vm_end - vma->vm_start;

	if (!port->smem_size || vma->vm_pgoff ||
	    len > PAGE_ALIGN(port->smem_size))
		return -EINVAL;
	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return remap_pfn_range(vma, vma->vm_start,
			       (md->nc_phys + port->smem_off) >> PAGE_SHIFT,
			       len, vma->vm_page_prot);
}

static const struct file_operations port_fops = {
	.owner = THIS_MODULE,
	.open = port_open,
	.release = port_release,
	.read = port_read,
	.write = port_write,
	.poll = port_poll,
	.unlocked_ioctl = port_unlocked_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.mmap = port_mmap,
};

static ssize_t version_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "6\n");
}
static struct kobj_attribute ccci_version_attr = __ATTR_RO(version);

static int wwan_start(struct wwan_port *wp)
{
	struct ccci_port *port = wwan_port_get_drvdata(wp);

	atomic_inc(&port->users);
	return 0;
}

static void wwan_stop(struct wwan_port *wp)
{
	struct ccci_port *port = wwan_port_get_drvdata(wp);

	atomic_dec(&port->users);
}

static int wwan_tx(struct wwan_port *wp, struct sk_buff *skb)
{
	struct ccci_port *port = wwan_port_get_drvdata(wp);
	struct ccci_header *h;
	size_t off, n;
	int ret = 0;

	if (port->md->state != MD_STATE_READY)
		return -ENODEV;
	h = kmalloc(sizeof(*h) + CCCI_MTU, GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	for (off = 0; off < skb->len && ret >= 0; off += n) {
		n = min_t(size_t, skb->len - off, CCCI_MTU);
		memcpy(h + 1, skb->data + off, n);
		ret = send_payload(port, h, n, true);
	}
	kfree(h);
	if (ret < 0)
		return ret;
	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops wwan_ops = {
	.start = wwan_start,
	.stop = wwan_stop,
	.tx = wwan_tx,
};

/* create or remove the WWAN ports as the modem becomes ready or leaves it */
void ccci_ports_online(struct ccci_md *md, bool on)
{
	int i;

	mutex_lock(&md->ports_lock);
	for (i = 0; i < md->num_ports; i++) {
		struct ccci_port *port = &md->ports[i];

		if (port_cfg[i].wwan == NO_WWAN || on == !!port->wwan)
			continue;
		if (!on) {
			wwan_remove_port(port->wwan);
			port->wwan = NULL;
			atomic_set(&port->users, 0);
			continue;
		}
		port->wwan = wwan_create_port(md->dev, port_cfg[i].wwan,
					      &wwan_ops, NULL, port);
		if (IS_ERR(port->wwan)) {
			dev_err(md->dev, "%s: WWAN port: %pe\n", port->name,
				port->wwan);
			port->wwan = NULL;
		}
	}
	mutex_unlock(&md->ports_lock);
}

static void port_destroy(struct ccci_md *md, int i)
{
	if (port_cfg[i].wwan != NO_WWAN || !md->ports[i].dev)
		return;
	if (md->ports[i].cdev_added)
		cdev_del(&md->ports[i].cdev);
	device_unregister(md->ports[i].dev);
	md->ports[i].dev = NULL;
	md->ports[i].cdev_added = false;
}

/**
 * ccci_ports_init() - create the channel devices
 * @md: the modem
 *
 * The AT port is created later, when the modem becomes ready; everything else
 * exists from probe on, because the file service has to be openable before the
 * modem boots (the daemon holds it while it waits for the first handshake).
 */
int ccci_ports_init(struct ccci_md *md)
{
	int i, ret;

	mutex_init(&md->ports_lock);
	md->num_ports = ARRAY_SIZE(port_cfg);
	md->ports = devm_kcalloc(md->dev, md->num_ports, sizeof(*md->ports),
				 GFP_KERNEL);
	if (!md->ports)
		return -ENOMEM;
	ret = class_register(&ccci_class);
	if (ret)
		return ret;
	ret = alloc_chrdev_region(&md->devt, 0, md->num_ports, "ccci");
	if (ret)
		goto err_class;
	for (i = 0; i < md->num_ports; i++) {
		struct ccci_port *port = &md->ports[i];

		port->name = port_cfg[i].name;
		port->rx_ch = port_cfg[i].rx;
		port->tx_ch = port_cfg[i].tx;
		port->txq = port_cfg[i].txq;
		port->kind = port_cfg[i].kind;
		port->user_header = port_cfg[i].user_header;
		port->smem_off = port_cfg[i].smem_off;
		port->smem_size = port_cfg[i].smem_size;
		port->md = md;
		skb_queue_head_init(&port->rxq);
		init_waitqueue_head(&port->wq);
		if (port_cfg[i].wwan != NO_WWAN)
			continue;	/* created when the modem is ready */
		cdev_init(&port->cdev, &port_fops);
		port->cdev.owner = THIS_MODULE;
		port->dev = device_create(&ccci_class, md->dev, md->devt + i, port,
					  "%s", port->name);
		if (IS_ERR(port->dev)) {
			port->dev = NULL;
			ret = -ENODEV;
			goto err_ports;
		}
		/*
		 * device_create() has already put the device into sysfs and the
		 * class, so only the character device is registered here.
		 * cdev_device_add() would call device_add() a second time, and
		 * registering the same name twice is what gave -EEXIST on the
		 * phone.
		 */
		ret = cdev_add(&port->cdev, md->devt + i, 1);
		if (ret)
			goto err_ports;
		port->cdev_added = true;
	}
	md->ccci_kobj = kobject_create_and_add("ccci", kernel_kobj);
	if (md->ccci_kobj && sysfs_create_file(md->ccci_kobj,
					       &ccci_version_attr.attr)) {
		kobject_put(md->ccci_kobj);
		md->ccci_kobj = NULL;
	}
	return 0;

err_ports:
	/* port @i itself may already have a device: destroy it too */
	for (; i >= 0; i--)
		port_destroy(md, i);
	unregister_chrdev_region(md->devt, md->num_ports);
err_class:
	class_unregister(&ccci_class);
	return ret;
}

void ccci_ports_exit(struct ccci_md *md)
{
	int i;

	if (!md->ports)
		return;
	if (md->ccci_kobj) {
		sysfs_remove_file(md->ccci_kobj, &ccci_version_attr.attr);
		kobject_put(md->ccci_kobj);
		md->ccci_kobj = NULL;
	}
	ccci_ports_online(md, false);
	for (i = 0; i < md->num_ports; i++) {
		port_destroy(md, i);
		skb_queue_purge(&md->ports[i].rxq);
	}
	unregister_chrdev_region(md->devt, md->num_ports);
	class_unregister(&ccci_class);
}
