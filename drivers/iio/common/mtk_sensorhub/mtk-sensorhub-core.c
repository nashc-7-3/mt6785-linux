// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek SCP sensorhub: the IPI client.
 *
 * The preload steps, in the order the vendor's stack does them
 * (scratch/wt/sensors/tmp/vendor/sensors/SCP_nanoHub.c, and the cezanne port at
 * cezanne-linux-port/linux/drivers/scp/sensor/mtk_nanohub_ipi.c):
 *
 *  1. the AP maps a ring in DRAM and tells the SCP where it is with
 *     SENSOR_HUB_SET_CONFIG (SCP_sensorHub.h:340-354) - the firmware keeps the
 *     address and writes samples there;
 *  2. per sensor, SENSOR_HUB_ACTIVATE and SENSOR_HUB_SET_DELAY or the newer
 *     ConfigCmd with CONFIG_CMD_ENABLE (:58-70), and SENSOR_HUB_SET_CUST for
 *     calibration (:357-370);
 *  3. the SCP raises IPI 8 with SENSOR_HUB_NOTIFY (:495-511) carrying its write
 *     pointer, and the AP copies the frames from its read pointer to that write
 *     pointer and advances the read pointer.
 *
 * This file is the transport and the bookkeeping; the IIO devices that consume
 * the frames come in the next step, which is why every stage logs its own line:
 * on a trial that stalls, dmesg then says which of the three stopped.
 */
#include <linux/debugfs.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/mtk_scp.h>
#include <linux/unaligned.h>

#include "mtk-sensorhub.h"

/* the vendor's IPI id for the hub: enum ipi_id, scp_cm4.h:17-38 */
#define MTK_SH_IPI_ID		8
/* how long an ACK may take before the client gives up on that message */
#define MTK_SH_ACK_TIMEOUT_MS	200
/* the ring the vendor reserves for the hub: SENS_MEM_ID, 1 MiB */
#define MTK_SH_RING_MIN_SIZE	SZ_4K
#define NASHC_SENSOR_RECORD_SIZE	44
#define NASHC_CHRE_IPI		24
#define NASHC_CHRE_CONSUMED_IPI	25
#define NASHC_CHRE_HEADER_SIZE	10
#define NASHC_CHRE_WRITE		0x1091

static void nashc_sensorhub_drain(struct mtk_sh *sh, u32 wp)
{
	struct mtk_sh_ring __iomem *hdr = sh->ring;
	u32 size = rounddown(sh->ring_size - sizeof(*hdr), NASHC_SENSOR_RECORD_SIZE);
	u32 rp = readl(&hdr->rp);
	u8 record[NASHC_SENSOR_RECORD_SIZE];

	if (rp >= size || wp >= size || rp % sizeof(record) || wp % sizeof(record)) {
		dev_warn_ratelimited(sh->dev, "invalid FIFO offsets %u, %u of %u\n", rp, wp, size);
		return;
	}

	while (rp != wp) {
		struct mtk_sh_frame frame;

		memcpy_fromio(record, hdr->data + rp, sizeof(record));
		frame.type = record[0];
		frame.flush = record[1];
		frame.timestamp = get_unaligned_le64(record + 4);
		frame.payload = record + 12;
		frame.payload_len = sizeof(record) - 12;
		/* Stock alspshub reports the near/far field, not the raw step count. */
		if (frame.type == MTK_SH_TYPE_PROXIMITY) {
			frame.payload += sizeof(u32);
			frame.payload_len -= sizeof(u32);
		}
		if (!frame.flush) {
			mtk_sh_iio_push(sh, &frame);
			sh->frames++;
		}
		rp += sizeof(record);
		if (rp == size)
			rp = 0;
	}
	writel(wp, &hdr->rp);
}

static void mtk_sh_note_first_frame(struct mtk_sh *sh, u8 type)
{
	if (type >= MTK_SH_TYPE_MAX || test_and_set_bit(type, sh->first_seen))
		return;

	dev_info(sh->dev, "first frame of sensor type %u arrived\n", type);
}

/*
 * Read the bytes the SCP has written since our read pointer into sh->buf and
 * walk the frames there: the parser needs whole frames, and the ring can wrap,
 * so the copy is what makes the walk linear.
 */
static void mtk_sh_drain(struct mtk_sh *sh)
{
	struct mtk_sh_ring __iomem *hdr = sh->ring;
	u32 rp = readl(&hdr->rp), wp = readl(&hdr->wp), size = readl(&hdr->size);
	size_t len, pos = 0;
	u32 next;
	struct mtk_sh_frame frame;
	int ret;

	if (size > sh->ring_size || mtk_sh_ring_valid(rp, wp, size)) {
		dev_warn_once(sh->dev, "firmware reported an unusable ring\n");
		return;
	}

	if (wp > rp) {
		len = wp - rp;
	} else if (wp < rp) {
		/* wrapped: take the tail now, the head on the next round */
		len = size - rp;
	} else {
		return;
	}

	if (len > sh->ring_size)
		len = sh->ring_size;

	memcpy_fromio(sh->buf, sh->ring + rp, len);

	while (pos < len) {
		ret = mtk_sh_next_frame(sh->buf, len, pos, &frame, &next);
		if (ret) {
			sh->errors++;
			dev_warn_ratelimited(sh->dev,
					     "dropping the ring at %zu (%d)\n",
					     pos, ret);
			pos = (wp < rp) ? size : wp;
			break;
		}
		pos = next;
		sh->frames++;
		mtk_sh_note_first_frame(sh, frame.type);
		mtk_sh_iio_push(sh, &frame);
	}

	if (pos >= len)
		writel((wp < rp) ? 0 : wp, &hdr->rp);

	sh->last_wp = wp;
	dev_dbg(sh->dev, "ring drained to %zu (rp %u wp %u, %u frames, %u errors)\n",
		pos, rp, wp, sh->frames, sh->errors);
}

static void mtk_sh_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_sh *sh = priv;
	const u8 *msg = data;

	if (sh->stock_nanohub) {
		if (len >= 4 && msg[1] == MTK_SH_ACTION_SET_CONFIG) {
			sh->config_error = msg[2];
			complete(&sh->config_reply);
		} else if (len >= 8 && msg[1] == MTK_SH_ACTION_NOTIFY &&
			   (msg[2] == 1 || msg[2] == 4)) {
			nashc_sensorhub_drain(sh, get_unaligned_le32(msg + 4));
		}
		return;
	}

	dev_dbg(sh->dev, "notify, %u bytes\n", len);
	mtk_sh_drain(sh);
}

int mtk_sh_send(struct mtk_sh *sh, const u8 *msg, int len, const char *what)
{
	int ret;

	if (len < 0)
		return len;

	ret = scp_ipi_send(sh->scp, MTK_SH_IPI_ID, msg, len,
			   MTK_SH_ACK_TIMEOUT_MS);
	if (ret)
		dev_warn(sh->dev, "%s: ipi_send failed %d\n", what, ret);
	else
		dev_dbg(sh->dev, "%s sent (%d bytes)\n", what, len);

	return ret;
}

static int nashc_sensorhub_set_config(struct mtk_sh *sh)
{
	/* The vendor's native SET_CONFIG struct aligns its u64 fields to 8 bytes. */
	u8 stock_msg[32] = { 0, MTK_SH_ACTION_SET_CONFIG };
	int ret;

	put_unaligned_le32(sh->ring_phys, stock_msg + 4);
	put_unaligned_le32(sh->ring_size, stock_msg + 8);
	reinit_completion(&sh->config_reply);
	ret = mtk_sh_send(sh, stock_msg, sizeof(stock_msg), "SET_CONFIG");
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&sh->config_reply, msecs_to_jiffies(MTK_SH_ACK_TIMEOUT_MS)))
		return -ETIMEDOUT;
	return sh->config_error ? -EIO : 0;
}

static int mtk_sh_set_config(struct mtk_sh *sh, u8 type)
{
	u8 msg[MTK_SH_SET_CONFIG_LEN];
	int len;

	len = mtk_sh_encode_set_config(msg, sizeof(msg), type,
				       (u32)sh->ring_phys, (u32)sh->ring_size,
				       0, ktime_get_ns());
	return mtk_sh_send(sh, msg, len, "SET_CONFIG");
}

/* Stock CHRE CRC processes each little-endian word from its most significant byte. */
static u32 nashc_chre_crc(const u8 *data, size_t len)
{
	u32 crc = ~0U;
	size_t off;

	for (off = 0; off < len; off += 4) {
		u8 word[4] = { };
		size_t i;

		for (i = 0; i < min_t(size_t, 4, len - off); i++)
			word[3 - i] = data[off + i];
		crc = crc32_be(crc, word, sizeof(word));
	}
	return crc;
}

static void nashc_chre_reply(void *data, unsigned int len, void *priv)
{
	struct mtk_sh *sh = priv;
	const u8 *msg = data;
	size_t crc_offset;

	if (len < NASHC_CHRE_HEADER_SIZE + sizeof(u32))
		return;
	crc_offset = NASHC_CHRE_HEADER_SIZE + msg[9];
	if (msg[0] != 0x31 || crc_offset + sizeof(u32) != len ||
	    get_unaligned_le32(msg + 1) != READ_ONCE(sh->chre_sequence) ||
	    get_unaligned_le32(msg + crc_offset) != nashc_chre_crc(msg, crc_offset))
		return;

	sh->chre_reply_size = len;
	sh->chre_reason = get_unaligned_le32(msg + 5);
	sh->chre_status = msg[9] == 1 ? msg[NASHC_CHRE_HEADER_SIZE] : 0;
	complete(&sh->chre_reply);
}

static int nashc_chre_consume(struct mtk_sh *sh)
{
	__le32 count = cpu_to_le32(sh->chre_reply_size);

	reinit_completion(&sh->chre_reply);
	return scp_ipi_send(sh->scp, NASHC_CHRE_CONSUMED_IPI, &count, sizeof(count),
			    MTK_SH_ACK_TIMEOUT_MS);
}

static int nashc_sensorhub_configure(struct mtk_sh *sh, u8 type, bool enable, u32 rate)
{
	u8 msg[NASHC_CHRE_HEADER_SIZE + sizeof(struct mtk_sh_config_cmd) + sizeof(u32)] = { 0x31 };
	u8 cmd = enable ? MTK_SH_CFG_ENABLE : MTK_SH_CFG_DISABLE;
	int ret;

	mutex_lock(&sh->lock);
	put_unaligned_le32(++sh->chre_sequence, msg + 1);
	put_unaligned_le32(NASHC_CHRE_WRITE, msg + 5);
	msg[9] = sizeof(struct mtk_sh_config_cmd);
	mtk_sh_encode_config_cmd(msg + NASHC_CHRE_HEADER_SIZE, msg[9], type, cmd, rate, 0, 0);
	put_unaligned_le32(nashc_chre_crc(msg, sizeof(msg) - sizeof(u32)),
			   msg + sizeof(msg) - sizeof(u32));

	reinit_completion(&sh->chre_reply);
	ret = scp_ipi_send(sh->scp, NASHC_CHRE_IPI, msg, sizeof(msg), MTK_SH_ACK_TIMEOUT_MS);
	if (ret)
		goto out;
	ret = -ETIMEDOUT;
	if (!wait_for_completion_timeout(&sh->chre_reply, msecs_to_jiffies(MTK_SH_ACK_TIMEOUT_MS)))
		goto out;
	if (sh->chre_reason != 0) {
		nashc_chre_consume(sh);
		ret = -EIO;
		goto out;
	}
	ret = nashc_chre_consume(sh);
	if (ret)
		goto out;
	ret = -ETIMEDOUT;
	if (wait_for_completion_timeout(&sh->chre_reply, msecs_to_jiffies(MTK_SH_ACK_TIMEOUT_MS))) {
		bool accepted = sh->chre_status;

		ret = nashc_chre_consume(sh);
		if (!ret && !accepted)
			ret = -EIO;
	}
out:
	mutex_unlock(&sh->lock);
	return ret;
}

int mtk_sh_activate(struct mtk_sh *sh, u8 type, bool enable)
{
	u8 msg[MTK_SH_ACTIVATE_LEN];
	int len;

	if (sh->stock_nanohub) {
		size_t i;

		for (i = 0; i < sh->num_sensors; i++) {
			struct mtk_sh_sensor *sensor = &sh->sensors[i];
			int ret;

			if (sensor->type != type)
				continue;
			ret = nashc_sensorhub_configure(sh, type, enable, sensor->rate_hz * 1024);
			if (!ret)
				sensor->enabled = enable;
			return ret;
		}
		return -EINVAL;
	}
	len = mtk_sh_encode_activate(msg, sizeof(msg), type, enable);
	return mtk_sh_send(sh, msg, len, enable ? "ACTIVATE on" : "ACTIVATE off");
}

int mtk_sh_set_delay(struct mtk_sh *sh, u8 type, u32 delay_ms)
{
	u8 msg[MTK_SH_SET_DELAY_LEN];
	int len;

	if (!delay_ms)
		return -EINVAL;

	if (sh->stock_nanohub) {
		size_t i;

		for (i = 0; i < sh->num_sensors; i++) {
			const struct mtk_sh_sensor *sensor = &sh->sensors[i];

			if (sensor->type == type)
				return sensor->enabled ?
					nashc_sensorhub_configure(sh, type, true, 1024000 / delay_ms) : 0;
		}
		return -EINVAL;
	}
	len = mtk_sh_encode_set_delay(msg, sizeof(msg), type, delay_ms);
	return mtk_sh_send(sh, msg, len, "SET_DELAY");
}

/*
 * The sensors this board has, from the firmware's own strings: icm40607 (accel
 * and gyro), akm09918 (magnetometer), tsl2540 (light and proximity). The type
 * numbers are MediaTek's SENSOR_TYPE_* from the vendor's hwmsensor.h - branch
 * rosemary-r-oss of MiCode/Xiaomi_Kernel_OpenSource, commit
 * 7094834e4fca19af2ca43a752debf95c0022b949, lines 30-37 - which follow Android's
 * numbering; mtk-sensorhub-ring.h carries them with the same citation.
 */
static struct mtk_sh_sensor mtk_sh_sensors[] = {
	{ "accel", MTK_SH_TYPE_ACCEL, 50 },
	{ "gyro", MTK_SH_TYPE_GYRO, 50 },
	{ "mag", MTK_SH_TYPE_MAG, 10 },
	{ "als", MTK_SH_TYPE_LIGHT, 5 },
	{ "ps", MTK_SH_TYPE_PROXIMITY, 5 },
};

static int mtk_sh_debugfs_show(struct seq_file *s, void *unused)
{
	struct mtk_sh *sh = s->private;
	struct mtk_sh_ring __iomem *hdr = sh->ring;

	seq_printf(s, "ring phys %pa size %zu\n", &sh->ring_phys, sh->ring_size);
	seq_printf(s, "rp %u wp %u size %u last_wp %u\n",
		   readl(&hdr->rp), readl(&hdr->wp), readl(&hdr->size),
		   sh->last_wp);
	seq_printf(s, "frames %u errors %u\n", sh->frames, sh->errors);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_sh_debugfs);

static int mtk_sh_map_ring(struct mtk_sh *sh, struct platform_device *pdev)
{
	struct device_node *np;
	struct reserved_mem *rmem;

	np = of_parse_phandle(sh->dev->of_node, "memory-region", 0);
	if (!np)
		return dev_err_probe(sh->dev, -EINVAL,
				     "no memory-region for the sample ring\n");

	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return dev_err_probe(sh->dev, -EINVAL, "cannot read the ring's region\n");

	sh->ring_size = rmem->size;
	if (sh->ring_size < MTK_SH_RING_MIN_SIZE || rmem->base > U32_MAX ||
	    sh->ring_size - 1 > U32_MAX - rmem->base)
		return dev_err_probe(sh->dev, -EINVAL, "invalid sample ring: %pa, %zu bytes\n",
				     &rmem->base, sh->ring_size);

	sh->buf = devm_kzalloc(sh->dev, sh->ring_size, GFP_KERNEL);
	if (!sh->buf)
		return -ENOMEM;

	sh->ring_phys = rmem->base;
	sh->ring = devm_ioremap(sh->dev, sh->ring_phys, sh->ring_size);
	if (!sh->ring)
		return dev_err_probe(sh->dev, -ENOMEM, "cannot map the ring\n");

	/* a ring left over from a previous boot may hold stale pointers */
	writel(0, &((struct mtk_sh_ring __iomem *)sh->ring)->rp);
	writel(0, &((struct mtk_sh_ring __iomem *)sh->ring)->wp);
	if (sh->stock_nanohub)
		writel(rounddown(sh->ring_size - sizeof(struct mtk_sh_ring),
				 NASHC_SENSOR_RECORD_SIZE),
		       &((struct mtk_sh_ring __iomem *)sh->ring)->size);
	else
		writel(sh->ring_size, &((struct mtk_sh_ring __iomem *)sh->ring)->size);

	dev_info(sh->dev, "ring mapped: %pa, %zu bytes\n", &sh->ring_phys,
		 sh->ring_size);

	return 0;
}

static void mtk_sh_put_scp(void *data)
{
	scp_put(data);
}

static void mtk_sh_shutdown_scp(void *data)
{
	rproc_shutdown(data);
}

static void mtk_sh_unregister_ipi(void *data)
{
	struct mtk_sh *sh = data;

	scp_ipi_unregister(sh->scp, MTK_SH_IPI_ID);
}

static void nashc_chre_unregister(void *data)
{
	struct mtk_sh *sh = data;

	scp_ipi_unregister(sh->scp, NASHC_CHRE_IPI);
}

static void mtk_sh_remove_debugfs(void *data)
{
	debugfs_remove_recursive(data);
}

static int mtk_sh_probe(struct platform_device *pdev)
{
	struct mtk_sh *sh;
	struct rproc *rproc;
	size_t i;
	int ret;

	sh = devm_kzalloc(&pdev->dev, sizeof(*sh), GFP_KERNEL);
	if (!sh)
		return -ENOMEM;

	sh->dev = &pdev->dev;
	sh->sensors = devm_kmemdup(sh->dev, mtk_sh_sensors, sizeof(mtk_sh_sensors), GFP_KERNEL);
	if (!sh->sensors)
		return -ENOMEM;
	sh->num_sensors = ARRAY_SIZE(mtk_sh_sensors);
	sh->stock_nanohub = of_device_is_compatible(sh->dev->of_node, "realme,nashc-sensorhub");
	mutex_init(&sh->lock);
	init_completion(&sh->config_reply);
	init_completion(&sh->chre_reply);

	sh->scp = scp_get(pdev);
	if (!sh->scp)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(sh->dev, mtk_sh_put_scp, sh->scp);
	if (ret)
		return ret;

	ret = mtk_sh_map_ring(sh, pdev);
	if (ret)
		return ret;

	rproc = scp_get_rproc(sh->scp);
	ret = rproc_boot(rproc);
	if (ret)
		return dev_err_probe(sh->dev, ret, "cannot start the sensor hub firmware\n");
	ret = devm_add_action_or_reset(sh->dev, mtk_sh_shutdown_scp, rproc);
	if (ret)
		return ret;

	ret = scp_ipi_register(sh->scp, MTK_SH_IPI_ID, mtk_sh_ipi_handler, sh);
	if (ret) {
		dev_err_probe(sh->dev, ret, "cannot register IPI %d\n",
			      MTK_SH_IPI_ID);
		return ret;
	}
	ret = devm_add_action_or_reset(sh->dev, mtk_sh_unregister_ipi, sh);
	if (ret)
		return ret;
	dev_info(sh->dev, "IPI %d registered\n", MTK_SH_IPI_ID);

	sh->debugfs = debugfs_create_dir(dev_name(sh->dev), NULL);
	ret = devm_add_action_or_reset(sh->dev, mtk_sh_remove_debugfs, sh->debugfs);
	if (ret)
		return ret;
	debugfs_create_file("ring", 0444, sh->debugfs, sh, &mtk_sh_debugfs_fops);

	platform_set_drvdata(pdev, sh);

	/* the ring is handed to the firmware once, before any sensor is used */
	if (sh->stock_nanohub) {
		ret = scp_ipi_register(sh->scp, NASHC_CHRE_IPI, nashc_chre_reply, sh);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(sh->dev, nashc_chre_unregister, sh);
		if (ret)
			return ret;
		for (i = 0; i < 5; i++) {
			ret = nashc_sensorhub_set_config(sh);
			if (!ret)
				break;
			msleep(50);
		}
		if (ret)
			return dev_err_probe(sh->dev, ret, "SCP did not accept the sensor FIFO\n");
	} else {
		for (i = 0; i < sh->num_sensors; i++) {
			ret = mtk_sh_set_config(sh, sh->sensors[i].type);
			if (ret)
				return ret;
		}
	}

	/*
	 * The IIO devices are what the user sees; each sensor is activated when
	 * its buffer is enabled, so nothing is switched on at probe.
	 */
	return mtk_sh_iio_register(sh);
}

static const struct of_device_id mtk_sh_of_match[] = {
	{ .compatible = "mediatek,mt6785-sensorhub" },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_sh_of_match);

static struct platform_driver mtk_sh_driver = {
	.probe = mtk_sh_probe,
	.driver = {
		.name = "mtk6785-sensorhub",
		.of_match_table = mtk_sh_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(mtk_sh_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek SCP sensorhub IPI client");
