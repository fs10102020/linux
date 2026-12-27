// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/* Copyright(c) 2018-2019  Realtek Corporation
 */

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/usb.h>
#include "main.h"
#include "debug.h"
#include "mac.h"
#include "reg.h"
#include "tx.h"
#include "rx.h"
#include "fw.h"
#include "ps.h"
#include "usb.h"

static bool rtw_switch_usb_mode = true;
module_param_named(switch_usb_mode, rtw_switch_usb_mode, bool, 0644);
MODULE_PARM_DESC(switch_usb_mode,
		 "Set to N to disable switching to USB 3 mode to avoid potential interference in the 2.4 GHz band (default: Y)");

#define RTW_USB_MAX_RXQ_LEN	512

struct rtw_usb_txcb {
	struct rtw_dev *rtwdev;
	struct sk_buff_head tx_ack_queue;
	unsigned int nr_frames;
	int ep;
};

static void rtw_usb_fill_tx_checksum(struct rtw_usb *rtwusb,
				     struct sk_buff *skb, int agg_num)
{
	struct rtw_tx_desc *tx_desc = (struct rtw_tx_desc *)skb->data;
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	struct rtw_tx_pkt_info pkt_info;

	le32p_replace_bits(&tx_desc->w7, agg_num, RTW_TX_DESC_W7_DMA_TXAGG_NUM);
	pkt_info.pkt_offset = le32_get_bits(tx_desc->w1, RTW_TX_DESC_W1_PKT_OFFSET);
	rtw_tx_fill_txdesc_checksum(rtwdev, &pkt_info, skb->data);
}

static void rtw_usb_reg_sec(struct rtw_dev *rtwdev, u32 addr, __le32 *data)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct usb_device *udev = rtwusb->udev;
	bool reg_on_section = false;
	u16 t_reg = 0x4e0;
	u8 t_len = 1;
	int status;

	/* There are three sections:
	 * 1. on (0x00~0xFF; 0x1000~0x10FF): this section is always powered on
	 * 2. off (< 0xFE00, excluding "on" section): this section could be
	 *    powered off
	 * 3. local (>= 0xFE00): usb specific registers section
	 */
	if (addr <= 0xff || (addr >= 0x1000 && addr <= 0x10ff))
		reg_on_section = true;

	if (!reg_on_section)
		return;

	status = usb_control_msg(udev, usb_sndctrlpipe(udev, 0),
				 RTW_USB_CMD_REQ, RTW_USB_CMD_WRITE,
				 t_reg, 0, data, t_len, 500);

	if (status != t_len && status != -ENODEV &&
	    !test_bit(RTW_FLAG_SWITCHING_USB_MODE, rtwdev->flags))
		rtw_err(rtwdev, "%s: reg 0x%x, usb write %u fail, status: %d\n",
			__func__, t_reg, t_len, status);
}

static u32 rtw_usb_read(struct rtw_dev *rtwdev, u32 addr, u16 len)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct usb_device *udev = rtwusb->udev;
	__le32 *data;
	unsigned long flags;
	int idx, ret;
	static int count;

	spin_lock_irqsave(&rtwusb->usb_lock, flags);

	idx = rtwusb->usb_data_index;
	rtwusb->usb_data_index = (idx + 1) & (RTW_USB_MAX_RXTX_COUNT - 1);

	spin_unlock_irqrestore(&rtwusb->usb_lock, flags);

	data = &rtwusb->usb_data[idx];

	ret = usb_control_msg(udev, usb_rcvctrlpipe(udev, 0),
			      RTW_USB_CMD_REQ, RTW_USB_CMD_READ, addr,
			      RTW_USB_VENQT_CMD_IDX, data, len, 1000);
	if (ret < 0 && ret != -ENODEV &&
	    !test_bit(RTW_FLAG_SWITCHING_USB_MODE, rtwdev->flags) &&
	    count++ < 4)
		rtw_err(rtwdev, "read register 0x%x failed with %d\n",
			addr, ret);

	if (rtwdev->chip->id == RTW_CHIP_TYPE_8822C ||
	    rtwdev->chip->id == RTW_CHIP_TYPE_8822B ||
	    rtwdev->chip->id == RTW_CHIP_TYPE_8821C)
		rtw_usb_reg_sec(rtwdev, addr, data);

	return le32_to_cpu(*data);
}

static u8 rtw_usb_read8(struct rtw_dev *rtwdev, u32 addr)
{
	return (u8)rtw_usb_read(rtwdev, addr, 1);
}

static u16 rtw_usb_read16(struct rtw_dev *rtwdev, u32 addr)
{
	return (u16)rtw_usb_read(rtwdev, addr, 2);
}

static u32 rtw_usb_read32(struct rtw_dev *rtwdev, u32 addr)
{
	return (u32)rtw_usb_read(rtwdev, addr, 4);
}

static void rtw_usb_write(struct rtw_dev *rtwdev, u32 addr, u32 val, int len)
{
	struct rtw_usb *rtwusb = (struct rtw_usb *)rtwdev->priv;
	struct usb_device *udev = rtwusb->udev;
	unsigned long flags;
	__le32 *data;
	int idx, ret;
	static int count;

	spin_lock_irqsave(&rtwusb->usb_lock, flags);

	idx = rtwusb->usb_data_index;
	rtwusb->usb_data_index = (idx + 1) & (RTW_USB_MAX_RXTX_COUNT - 1);

	spin_unlock_irqrestore(&rtwusb->usb_lock, flags);

	data = &rtwusb->usb_data[idx];

	*data = cpu_to_le32(val);

	ret = usb_control_msg(udev, usb_sndctrlpipe(udev, 0),
			      RTW_USB_CMD_REQ, RTW_USB_CMD_WRITE,
			      addr, 0, data, len, 500);
	if (ret < 0 && ret != -ENODEV &&
	    !test_bit(RTW_FLAG_SWITCHING_USB_MODE, rtwdev->flags) &&
	    count++ < 4)
		rtw_err(rtwdev, "write register 0x%x failed with %d\n",
			addr, ret);

	if (rtwdev->chip->id == RTW_CHIP_TYPE_8822C ||
	    rtwdev->chip->id == RTW_CHIP_TYPE_8822B ||
	    rtwdev->chip->id == RTW_CHIP_TYPE_8821C)
		rtw_usb_reg_sec(rtwdev, addr, data);
}

static void rtw_usb_write8(struct rtw_dev *rtwdev, u32 addr, u8 val)
{
	rtw_usb_write(rtwdev, addr, val, 1);
}

static void rtw_usb_write16(struct rtw_dev *rtwdev, u32 addr, u16 val)
{
	rtw_usb_write(rtwdev, addr, val, 2);
}

static void rtw_usb_write32(struct rtw_dev *rtwdev, u32 addr, u32 val)
{
	rtw_usb_write(rtwdev, addr, val, 4);
}

static void rtw_usb_write_firmware_page(struct rtw_dev *rtwdev, u32 page,
					const u8 *data, u32 size)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct usb_device *udev = rtwusb->udev;
	u32 addr = FW_START_ADDR_LEGACY;
	u8 *data_dup, *buf;
	u32 n, block_size;
	int ret;

	switch (rtwdev->chip->id) {
	case RTW_CHIP_TYPE_8723D:
		block_size = 254;
		break;
	default:
		block_size = 196;
		break;
	}

	data_dup = kmemdup(data, size, GFP_KERNEL);
	if (!data_dup)
		return;

	buf = data_dup;

	rtw_write32_mask(rtwdev, REG_MCUFW_CTRL, BIT_ROM_PGE, page);

	while (size > 0) {
		if (size >= block_size)
			n = block_size;
		else if (size >= 8)
			n = 8;
		else
			n = 1;

		ret = usb_control_msg(udev, usb_sndctrlpipe(udev, 0),
				      RTW_USB_CMD_REQ, RTW_USB_CMD_WRITE,
				      addr, 0, buf, n, 500);
		if (ret != n) {
			if (ret != -ENODEV)
				rtw_err(rtwdev,
					"write 0x%x len %d failed: %d\n",
					addr, n, ret);
			break;
		}

		addr += n;
		buf += n;
		size -= n;
	}

	kfree(data_dup);
}

static int dma_mapping_to_ep(enum rtw_dma_mapping dma_mapping)
{
	switch (dma_mapping) {
	case RTW_DMA_MAPPING_HIGH:
		return 0;
	case RTW_DMA_MAPPING_NORMAL:
		return 1;
	case RTW_DMA_MAPPING_LOW:
		return 2;
	case RTW_DMA_MAPPING_EXTRA:
		return 3;
	default:
		return -EINVAL;
	}
}

static int rtw_usb_parse(struct rtw_dev *rtwdev,
			 struct usb_interface *interface)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct usb_host_interface *host_interface = &interface->altsetting[0];
	struct usb_interface_descriptor *interface_desc = &host_interface->desc;
	struct usb_endpoint_descriptor *endpoint;
	int num_out_pipes = 0;
	int i;
	u8 num;
	const struct rtw_chip_info *chip = rtwdev->chip;
	const struct rtw_rqpn *rqpn;

	for (i = 0; i < interface_desc->bNumEndpoints; i++) {
		endpoint = &host_interface->endpoint[i].desc;
		num = usb_endpoint_num(endpoint);

		if (!num) {
			rtw_err(rtwdev, "invalid endpoint number 0\n");
			return -EINVAL;
		}

		if (usb_endpoint_xfer_bulk(endpoint) &&
		    !usb_endpoint_maxp(endpoint)) {
			rtw_err(rtwdev, "invalid zero maxpacket on bulk ep %u\n",
				num);
			return -EINVAL;
		}

		if (usb_endpoint_dir_in(endpoint) &&
		    usb_endpoint_xfer_bulk(endpoint)) {
			if (rtwusb->pipe_in) {
				rtw_err(rtwdev, "IN pipes overflow\n");
				return -EINVAL;
			}

			rtwusb->pipe_in = num;
		}

		if (usb_endpoint_dir_in(endpoint) &&
		    usb_endpoint_xfer_int(endpoint)) {
			if (rtwusb->pipe_interrupt) {
				rtw_err(rtwdev, "INT pipes overflow\n");
				return -EINVAL;
			}

			rtwusb->pipe_interrupt = num;
		}

		if (usb_endpoint_dir_out(endpoint) &&
		    usb_endpoint_xfer_bulk(endpoint)) {
			if (num_out_pipes >= ARRAY_SIZE(rtwusb->out_ep)) {
				rtw_err(rtwdev, "OUT pipes overflow\n");
				return -EINVAL;
			}

			rtwusb->out_ep[num_out_pipes++] = num;
		}
	}

	rtwdev->hci.bulkout_num = num_out_pipes;

	if (!rtwusb->pipe_in) {
		rtw_err(rtwdev, "missing bulk IN endpoint\n");
		return -EINVAL;
	}

	if (num_out_pipes < 2 || num_out_pipes > 4) {
		rtw_err(rtwdev, "invalid number of endpoints %d\n", num_out_pipes);
		return -EINVAL;
	}

	rqpn = &chip->rqpn_table[num_out_pipes];

	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID0] = dma_mapping_to_ep(rqpn->dma_map_be);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID1] = dma_mapping_to_ep(rqpn->dma_map_bk);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID2] = dma_mapping_to_ep(rqpn->dma_map_bk);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID3] = dma_mapping_to_ep(rqpn->dma_map_be);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID4] = dma_mapping_to_ep(rqpn->dma_map_vi);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID5] = dma_mapping_to_ep(rqpn->dma_map_vi);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID6] = dma_mapping_to_ep(rqpn->dma_map_vo);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID7] = dma_mapping_to_ep(rqpn->dma_map_vo);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID8] = -EINVAL;
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID9] = -EINVAL;
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID10] = -EINVAL;
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID11] = -EINVAL;
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID12] = -EINVAL;
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID13] = -EINVAL;
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID14] = -EINVAL;
	rtwusb->qsel_to_ep[TX_DESC_QSEL_TID15] = -EINVAL;
	rtwusb->qsel_to_ep[TX_DESC_QSEL_BEACON] = dma_mapping_to_ep(rqpn->dma_map_hi);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_HIGH] = dma_mapping_to_ep(rqpn->dma_map_hi);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_MGMT] = dma_mapping_to_ep(rqpn->dma_map_mg);
	rtwusb->qsel_to_ep[TX_DESC_QSEL_H2C] = dma_mapping_to_ep(rqpn->dma_map_hi);

	for (i = 0; i < ARRAY_SIZE(rtwusb->qsel_to_ep); i++) {
		int ep = rtwusb->qsel_to_ep[i];

		if (ep < 0)
			continue;

		if (ep >= num_out_pipes || !rtwusb->out_ep[ep]) {
			rtw_err(rtwdev, "invalid ep mapping %d for qsel %d\n",
				ep, i);
			return -EINVAL;
		}
	}

	return 0;
}

static void rtw_usb_tx_purge_skb(struct rtw_dev *rtwdev, struct sk_buff *skb)
{
	struct rtw_usb_tx_data *tx_data = rtw_usb_get_tx_data(skb);

	skb_pull(skb, rtwdev->chip->tx_pkt_desc_sz);
	if (tx_data->drv_frame)
		dev_consume_skb_any(skb);
	else
		ieee80211_free_txskb(rtwdev->hw, skb);
}

static void rtw_usb_tx_purge_queue(struct rtw_dev *rtwdev,
				   struct sk_buff_head *queue)
{
	struct sk_buff *skb;

	while ((skb = skb_dequeue(queue)))
		rtw_usb_tx_purge_skb(rtwdev, skb);
}

static void rtw_usb_tx_kick_off(struct rtw_dev *rtwdev);

static int qsel_to_ep(struct rtw_usb *rtwusb, unsigned int qsel)
{
	if (qsel >= ARRAY_SIZE(rtwusb->qsel_to_ep))
		return -EINVAL;

	return rtwusb->qsel_to_ep[qsel];
}

static bool rtw_usb_tx_stopped(struct rtw_usb *rtwusb)
{
	return test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags) ||
	       test_bit(RTW_USB_FLAG_TX_STOPPING, &rtwusb->flags);
}

static bool rtw_usb_tx_ep_paused(struct rtw_usb *rtwusb, int ep)
{
	return test_bit(ep, rtwusb->tx_halt_mask) ||
	       test_bit_acquire(ep, rtwusb->tx_pause_mask);
}

static bool rtw_usb_ep_has_ctrl_tx(struct rtw_usb *rtwusb, int ep)
{
	return ep == qsel_to_ep(rtwusb, TX_DESC_QSEL_H2C) ||
	       ep == qsel_to_ep(rtwusb, TX_DESC_QSEL_BEACON);
}

static const u8 rtw_usb_ac_to_qsel[IEEE80211_NUM_ACS] = {
	[IEEE80211_AC_VO] = TX_DESC_QSEL_TID6,
	[IEEE80211_AC_VI] = TX_DESC_QSEL_TID4,
	[IEEE80211_AC_BE] = TX_DESC_QSEL_TID0,
	[IEEE80211_AC_BK] = TX_DESC_QSEL_TID1,
};

static bool rtw_usb_ep_has_ac(struct rtw_usb *rtwusb, int ep)
{
	int ac;

	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
		if (qsel_to_ep(rtwusb, rtw_usb_ac_to_qsel[ac]) == ep)
			return true;
	}

	return false;
}

static unsigned int rtw_usb_tx_ep_pending(struct rtw_usb *rtwusb, int ep)
{
	return skb_queue_len(&rtwusb->tx_queue[ep]) +
	       atomic_read(&rtwusb->tx_inflight[ep]);
}

static void rtw_usb_tx_stop_ep_queues(struct rtw_dev *rtwdev, int ep)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	unsigned long flags;
	bool stopped = false;
	int ac;

	if (ep < 0 || ep >= RTW_USB_EP_MAX ||
	    test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return;

	spin_lock_irqsave(&rtwusb->tx_queue[ep].lock, flags);
	spin_lock(&rtwdev->scan_info.lock);
	if (rtwusb->tx_ep_wake_gen[ep] != rtwdev->scan_info.queue_wake_gen) {
		rtwusb->tx_ep_stopped[ep] = false;
		rtwusb->tx_ep_wake_gen[ep] = rtwdev->scan_info.queue_wake_gen;
	}
	if (!rtwusb->tx_ep_stopped[ep] &&
	    !rtwdev->scan_info.queue_stop_mask &&
	    rtw_usb_tx_ep_pending(rtwusb, ep) >= RTW_USB_TX_QUEUE_HIWATER) {
		for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
			if (qsel_to_ep(rtwusb, rtw_usb_ac_to_qsel[ac]) == ep) {
				ieee80211_stop_queue(rtwdev->hw, ac);
				stopped = true;
			}
		}
		rtwusb->tx_ep_stopped[ep] = stopped;
	}
	spin_unlock(&rtwdev->scan_info.lock);
	spin_unlock_irqrestore(&rtwusb->tx_queue[ep].lock, flags);
}

static void rtw_usb_tx_wake_ep_queues(struct rtw_dev *rtwdev, int ep,
				      bool force)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	unsigned long flags;
	int ac;

	if (ep < 0 || ep >= RTW_USB_EP_MAX ||
	    test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags) ||
	    test_bit(ep, rtwusb->tx_halt_mask))
		return;

	spin_lock_irqsave(&rtwusb->tx_queue[ep].lock, flags);
	spin_lock(&rtwdev->scan_info.lock);
	if (rtwusb->tx_ep_wake_gen[ep] != rtwdev->scan_info.queue_wake_gen) {
		rtwusb->tx_ep_stopped[ep] = false;
		rtwusb->tx_ep_wake_gen[ep] = rtwdev->scan_info.queue_wake_gen;
	}
	if (rtwusb->tx_ep_stopped[ep] &&
	    (force ||
	     rtw_usb_tx_ep_pending(rtwusb, ep) <= RTW_USB_TX_QUEUE_LOWATER)) {
		rtwusb->tx_ep_stopped[ep] = false;
		if (!rtwdev->scan_info.queue_stop_mask) {
			for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
				if (qsel_to_ep(rtwusb,
					       rtw_usb_ac_to_qsel[ac]) == ep)
					ieee80211_wake_queue(rtwdev->hw, ac);
			}
		}
	}
	spin_unlock(&rtwdev->scan_info.lock);
	spin_unlock_irqrestore(&rtwusb->tx_queue[ep].lock, flags);
}

static void rtw_usb_arm_tx_recovery_locked(struct rtw_usb *rtwusb,
					   unsigned long deadline)
{
	unsigned long now = jiffies;
	unsigned long delay;

	lockdep_assert_held(&rtwusb->tx_recovery_lock);

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags) ||
	    test_bit(RTW_USB_FLAG_TX_STOPPING, &rtwusb->flags))
		return;

	if (!rtwusb->tx_recovery_armed ||
	    time_before(deadline, rtwusb->tx_recovery_at)) {
		delay = time_after(deadline, now) ? deadline - now : 0;
		rtwusb->tx_recovery_at = deadline;
		rtwusb->tx_recovery_armed = true;
		mod_delayed_work(system_percpu_wq, &rtwusb->tx_recovery_work,
				 delay);
	}
}

static void rtw_usb_schedule_tx_recovery(struct rtw_usb *rtwusb, int ep)
{
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	unsigned long flags, delay, deadline;
	unsigned int delay_ms;
	int cnt;

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return;

	spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags) ||
	    test_bit(ep, rtwusb->tx_halt_mask)) {
		spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);
		return;
	}

	cnt = atomic_inc_return(&rtwusb->tx_halt_cnt[ep]);
	if (cnt > RTW_USB_MAX_TX_HALT_RETRIES) {
		delay = 0;
	} else {
		delay_ms = RTW_USB_TX_RETRY_DELAY_MS <<
			   min_t(unsigned int, cnt - 1, 5);
		delay_ms = min_t(unsigned int, delay_ms,
				 RTW_USB_TX_RETRY_MAX_DELAY_MS);
		delay = msecs_to_jiffies(delay_ms);
	}

	deadline = jiffies + delay;
	rtwusb->tx_retry_at[ep] = deadline;
	set_bit(ep, rtwusb->tx_halt_mask);
	rtw_usb_arm_tx_recovery_locked(rtwusb, deadline);
	spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

	if (cnt > RTW_USB_MAX_TX_HALT_RETRIES)
		dev_err_ratelimited(rtwdev->dev,
				    "too many consecutive TX halts on ep %u (%d), purging queue\n",
				    rtwusb->out_ep[ep], cnt);
}

static void rtw_usb_rearm_tx_recovery(struct rtw_usb *rtwusb)
{
	unsigned long flags, earliest = 0;
	bool have_pending = false;
	int ep;

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags) ||
	    test_bit(RTW_USB_FLAG_TX_STOPPING, &rtwusb->flags))
		return;

	spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
	for_each_set_bit(ep, rtwusb->tx_halt_mask, RTW_USB_EP_MAX) {
		if (!have_pending ||
		    time_before(rtwusb->tx_retry_at[ep], earliest)) {
			earliest = rtwusb->tx_retry_at[ep];
			have_pending = true;
		}
	}
	if (have_pending)
		rtw_usb_arm_tx_recovery_locked(rtwusb, earliest);
	spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);
}

static int rtw_usb_tx_clear_halt_ep_locked(struct rtw_usb *rtwusb, int ep,
					   bool purge)
{
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	bool ctrl_ep = rtw_usb_ep_has_ctrl_tx(rtwusb, ep);
	int ret;

	lockdep_assert_held(&rtwusb->tx_ep_mutex);

	/* Drain any in-flight tx_work before poisoning the anchor */
	flush_delayed_work(&rtwusb->tx_work);
	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return -ENODEV;

	usb_poison_anchored_urbs(&rtwusb->tx_anchor[ep]);
	if (ctrl_ep)
		usb_poison_anchored_urbs(&rtwusb->ctrl_tx_anchor);

	if (purge)
		rtw_usb_tx_purge_queue(rtwdev, &rtwusb->tx_queue[ep]);

	ret = usb_clear_halt(rtwusb->udev,
			     usb_sndbulkpipe(rtwusb->udev, rtwusb->out_ep[ep]));
	if (ret == -ENODEV || ret == -ESHUTDOWN) {
		set_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags);
		return ret;
	}

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return -ENODEV;

	usb_unpoison_anchored_urbs(&rtwusb->tx_anchor[ep]);
	if (ctrl_ep)
		usb_unpoison_anchored_urbs(&rtwusb->ctrl_tx_anchor);

	if (ret)
		dev_warn_ratelimited(rtwdev->dev,
				     "failed to clear TX ep %u halt: %d\n",
				     rtwusb->out_ep[ep], ret);

	return ret;
}

static void rtw_usb_tx_recovery_work(struct work_struct *work)
{
	struct rtw_usb *rtwusb = container_of(work, struct rtw_usb,
					      tx_recovery_work.work);
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	unsigned long flags, now;
	bool kicked = false;
	int ep, ret;

	spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
	rtwusb->tx_recovery_armed = false;
	spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

	mutex_lock(&rtwusb->tx_ep_mutex);

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		goto out_unlock;

	now = jiffies;

	for (ep = 0; ep < RTW_USB_EP_MAX; ep++) {
		unsigned long retry_at;
		bool exhausted;

		if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
			break;

		spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
		if (!test_bit(ep, rtwusb->tx_halt_mask)) {
			spin_unlock_irqrestore(&rtwusb->tx_recovery_lock,
					       flags);
			continue;
		}
		retry_at = rtwusb->tx_retry_at[ep];
		spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

		if (time_before(now, retry_at))
			continue;

		if (!rtwusb->out_ep[ep]) {
			spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
			clear_bit(ep, rtwusb->tx_halt_mask);
			spin_unlock_irqrestore(&rtwusb->tx_recovery_lock,
					       flags);
			continue;
		}

		exhausted = atomic_read(&rtwusb->tx_halt_cnt[ep]) >
			    RTW_USB_MAX_TX_HALT_RETRIES;

		ret = rtw_usb_tx_clear_halt_ep_locked(rtwusb, ep, exhausted);
		now = jiffies;
		if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
			break;

		if (ret) {
			unsigned int delay_ms;
			int cnt;

			spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
			cnt = atomic_read(&rtwusb->tx_halt_cnt[ep]);
			if (cnt <= RTW_USB_MAX_TX_HALT_RETRIES)
				cnt = atomic_inc_return(&rtwusb->tx_halt_cnt[ep]);
			delay_ms = RTW_USB_TX_RETRY_DELAY_MS <<
				   min_t(unsigned int, max(cnt - 1, 0), 5);
			delay_ms = min_t(unsigned int, delay_ms,
					 RTW_USB_TX_RETRY_MAX_DELAY_MS);
			rtwusb->tx_retry_at[ep] = now +
						  msecs_to_jiffies(delay_ms);
			spin_unlock_irqrestore(&rtwusb->tx_recovery_lock,
					       flags);
			continue;
		}

		atomic_set(&rtwusb->tx_io_err[ep], 0);
		if (exhausted)
			atomic_set(&rtwusb->tx_halt_cnt[ep], 0);
		spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
		clear_bit(ep, rtwusb->tx_halt_mask);
		spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);
		rtw_usb_tx_wake_ep_queues(rtwdev, ep, exhausted);
		kicked = true;
	}

out_unlock:
	mutex_unlock(&rtwusb->tx_ep_mutex);

	rtw_usb_rearm_tx_recovery(rtwusb);

	if (kicked && !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		rtw_usb_tx_kick_off(rtwdev);
}

static void rtw_usb_write_port_tx_complete(struct urb *urb)
{
	struct rtw_usb_txcb *txcb = urb->context;
	struct rtw_dev *rtwdev = txcb->rtwdev;
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct ieee80211_hw *hw = rtwdev->hw;
	int status = urb->status;
	int ep = txcb->ep;

	while (true) {
		struct sk_buff *skb = skb_dequeue(&txcb->tx_ack_queue);
		struct ieee80211_tx_info *info;
		struct rtw_usb_tx_data *tx_data;

		if (!skb)
			break;

		info = IEEE80211_SKB_CB(skb);
		tx_data = rtw_usb_get_tx_data(skb);

		skb_pull(skb, rtwdev->chip->tx_pkt_desc_sz);

		if (tx_data->drv_frame) {
			dev_consume_skb_any(skb);
			continue;
		}

		/* enqueue to wait for tx report only when URB succeeded */
		if (info->flags & IEEE80211_TX_CTL_REQ_TX_STATUS) {
			if (status == 0) {
				rtw_tx_report_enqueue(rtwdev, skb, tx_data->sn);
				continue;
			}
			ieee80211_tx_info_clear_status(info);
			ieee80211_tx_status_irqsafe(hw, skb);
			continue;
		}

		ieee80211_tx_info_clear_status(info);
		if (status == 0) {
			if (info->flags & IEEE80211_TX_CTL_NO_ACK)
				info->flags |= IEEE80211_TX_STAT_NOACK_TRANSMITTED;
			else
				info->flags |= IEEE80211_TX_STAT_ACK;
		}

		ieee80211_tx_status_irqsafe(hw, skb);
	}

	atomic_sub(txcb->nr_frames, &rtwusb->tx_inflight[ep]);

	if (status == 0) {
		atomic_set(&rtwusb->tx_io_err[ep], 0);
		atomic_set(&rtwusb->tx_halt_cnt[ep], 0);
	} else {
		switch (status) {
		case -ENOENT:
		case -ECONNRESET:
		case -ESHUTDOWN:
		case -ENODEV:
			break;
		case -EPIPE:
		case -EILSEQ:
			dev_err_ratelimited(rtwdev->dev,
					    "tx urb halted/error on ep %u: %d\n",
					    rtwusb->out_ep[ep], status);
			rtw_usb_schedule_tx_recovery(rtwusb, ep);
			break;
		case -EPROTO:
		case -ETIME:
			dev_err_ratelimited(rtwdev->dev,
					    "tx urb failed on ep %u: %d\n",
					    rtwusb->out_ep[ep], status);
			if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags) &&
			    atomic_inc_return(&rtwusb->tx_io_err[ep]) >=
			    RTW_USB_MAX_TX_IO_ERR)
				rtw_usb_schedule_tx_recovery(rtwusb, ep);
			break;
		default:
			dev_err_ratelimited(rtwdev->dev,
					    "tx urb error on ep %u: %d\n",
					    rtwusb->out_ep[ep], status);
			break;
		}
	}

	rtw_usb_tx_wake_ep_queues(rtwdev, ep, false);

	kfree(txcb);
}

static int rtw_usb_write_port(struct rtw_dev *rtwdev, u8 qsel, struct sk_buff *skb,
			      usb_complete_t cb, void *context,
			      struct usb_anchor *anchor)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct usb_device *usbd = rtwusb->udev;
	struct urb *urb;
	unsigned int pipe;
	int ret;
	int ep = qsel_to_ep(rtwusb, qsel);

	if (ep < 0)
		return ep;

	pipe = usb_sndbulkpipe(usbd, rtwusb->out_ep[ep]);
	urb = usb_alloc_urb(0, GFP_ATOMIC);
	if (!urb)
		return -ENOMEM;

	usb_fill_bulk_urb(urb, usbd, pipe, skb->data, skb->len, cb, context);
	urb->transfer_flags |= URB_ZERO_PACKET;
	if (anchor)
		usb_anchor_urb(urb, anchor);
	ret = usb_submit_urb(urb, GFP_ATOMIC);
	if (ret && anchor)
		usb_unanchor_urb(urb);

	usb_free_urb(urb);

	return ret;
}

static void rtw_usb_write_port_sync_complete(struct urb *urb)
{
	complete(urb->context);
}

static int rtw_usb_ctrl_prepare_ep_locked(struct rtw_usb *rtwusb, int ep,
					  bool *kick_tx)
{
	unsigned long flags;
	bool halted;
	int ret;

	lockdep_assert_held(&rtwusb->tx_ep_mutex);

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return -ENODEV;

	if (ep < 0 || ep >= RTW_USB_EP_MAX || !rtwusb->out_ep[ep])
		return 0;

	spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
	halted = test_bit(ep, rtwusb->tx_halt_mask);
	spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

	if (!halted)
		return 0;

	ret = rtw_usb_tx_clear_halt_ep_locked(rtwusb, ep, false);
	if (ret)
		return ret;

	atomic_set(&rtwusb->tx_io_err[ep], 0);
	spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
	clear_bit(ep, rtwusb->tx_halt_mask);
	spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);
	rtw_usb_tx_wake_ep_queues(rtwusb->rtwdev, ep, false);
	*kick_tx = true;

	return 0;
}

static int rtw_usb_write_port_sync(struct rtw_dev *rtwdev, u8 qsel,
				   struct sk_buff *skb)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct usb_device *usbd = rtwusb->udev;
	int ep = qsel_to_ep(rtwusb, qsel);
	DECLARE_COMPLETION_ONSTACK(done);
	bool kick_tx = false;
	unsigned int pipe;
	struct urb *urb;
	int ret;

	if (ep < 0)
		return ep;

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return -ENODEV;

	pipe = usb_sndbulkpipe(usbd, rtwusb->out_ep[ep]);
	urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!urb)
		return -ENOMEM;

	usb_fill_bulk_urb(urb, usbd, pipe, skb->data, skb->len,
			  rtw_usb_write_port_sync_complete, &done);
	urb->transfer_flags |= URB_ZERO_PACKET;

	mutex_lock(&rtwusb->tx_ep_mutex);
	ret = rtw_usb_ctrl_prepare_ep_locked(rtwusb, ep, &kick_tx);
	if (ret) {
		mutex_unlock(&rtwusb->tx_ep_mutex);
		goto out;
	}

	usb_anchor_urb(urb, &rtwusb->ctrl_tx_anchor);
	ret = usb_submit_urb(urb, GFP_KERNEL);
	if (ret)
		usb_unanchor_urb(urb);
	mutex_unlock(&rtwusb->tx_ep_mutex);
	if (kick_tx && !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		rtw_usb_tx_kick_off(rtwdev);
	if (ret)
		goto out;

	if (wait_for_completion_timeout(&done, secs_to_jiffies(5))) {
		ret = urb->status;
		if (ret == 0) {
			atomic_set(&rtwusb->tx_io_err[ep], 0);
			atomic_set(&rtwusb->tx_halt_cnt[ep], 0);
		}
	} else {
		/* timed out; usb_kill_urb() waits for the completion handler */
		usb_kill_urb(urb);
		ret = urb->status == -ENOENT ? -ETIMEDOUT : urb->status;
	}

out:
	usb_free_urb(urb);

	return ret;
}

static int rtw_usb_tx_agg_skb(struct rtw_usb *rtwusb,
			      struct sk_buff_head *list, int ep)
{
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	struct rtw_tx_desc *tx_desc;
	struct rtw_usb_txcb *txcb;
	struct sk_buff *skb_head;
	struct sk_buff *skb_iter;
	unsigned long flags;
	int agg_num = 0;
	unsigned int align_next = 0;
	u8 qsel;
	int ret;

	if (skb_queue_empty(list))
		return 0;

	txcb = kmalloc_obj(*txcb, GFP_KERNEL);
	if (!txcb)
		return -ENOMEM;

	txcb->rtwdev = rtwdev;
	txcb->ep = ep;
	txcb->nr_frames = 0;
	skb_queue_head_init(&txcb->tx_ack_queue);

	spin_lock_irqsave(&list->lock, flags);
	skb_iter = __skb_dequeue(list);
	if (skb_iter)
		atomic_inc(&rtwusb->tx_inflight[ep]);
	spin_unlock_irqrestore(&list->lock, flags);
	if (!skb_iter) {
		kfree(txcb);
		return 0;
	}

	if (skb_queue_empty(list)) {
		skb_head = skb_iter;
		txcb->nr_frames = 1;
		goto queue;
	}

	skb_head = alloc_skb(RTW_USB_MAX_XMITBUF_SZ,
			     GFP_NOIO | __GFP_NORETRY);
	if (!skb_head) {
		skb_head = skb_iter;
		txcb->nr_frames = 1;
		goto queue;
	}

	/* report TX status only for the original frames */
	rtw_usb_get_tx_data(skb_head)->drv_frame = true;

	while (skb_iter) {
		skb_put_zero(skb_head, align_next);
		skb_put_data(skb_head, skb_iter->data, skb_iter->len);

		align_next = ALIGN(skb_iter->len, 8) - skb_iter->len;

		agg_num++;

		skb_queue_tail(&txcb->tx_ack_queue, skb_iter);

		spin_lock_irqsave(&list->lock, flags);

		skb_iter = skb_peek(list);

		if (skb_iter &&
		    skb_iter->len + skb_head->len + align_next <= RTW_USB_MAX_XMITBUF_SZ &&
		    agg_num < rtwdev->chip->usb_tx_agg_desc_num) {
			__skb_unlink(skb_iter, list);
			atomic_inc(&rtwusb->tx_inflight[ep]);
		} else {
			skb_iter = NULL;
		}
		spin_unlock_irqrestore(&list->lock, flags);
	}

	txcb->nr_frames = agg_num;

	if (agg_num > 1)
		rtw_usb_fill_tx_checksum(rtwusb, skb_head, agg_num);

queue:
	skb_queue_tail(&txcb->tx_ack_queue, skb_head);
	tx_desc = (struct rtw_tx_desc *)skb_head->data;
	qsel = le32_get_bits(tx_desc->w1, RTW_TX_DESC_W1_QSEL);

	ret = rtw_usb_write_port(rtwdev, qsel, skb_head,
				 rtw_usb_write_port_tx_complete, txcb,
				 &rtwusb->tx_anchor[ep]);
	if (ret) {
		atomic_sub(txcb->nr_frames, &rtwusb->tx_inflight[ep]);
		rtw_usb_tx_purge_queue(rtwdev, &txcb->tx_ack_queue);
		kfree(txcb);
		if (ret != -ENODEV && ret != -ESHUTDOWN &&
		    ret != -EPERM && ret != -ENOENT &&
		    ret != -ENOEXEC && ret != -EMSGSIZE &&
		    ret != -ENOMEM && ret != -EAGAIN &&
		    !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
			dev_err_ratelimited(rtwdev->dev,
					    "tx urb submit error on ep %u: %d\n",
					    rtwusb->out_ep[ep], ret);
			if (ret == -EINVAL ||
			    atomic_inc_return(&rtwusb->tx_io_err[ep]) >=
			    RTW_USB_MAX_TX_IO_ERR)
				rtw_usb_schedule_tx_recovery(rtwusb, ep);
		}
		if (ret != -ENODEV && ret != -ESHUTDOWN && ret != -EPERM)
			rtw_usb_tx_wake_ep_queues(rtwdev, ep, false);
		return ret;
	}

	return 1;
}

static void rtw_usb_tx_handler(struct work_struct *work)
{
	struct rtw_usb *rtwusb = container_of(work, struct rtw_usb,
					      tx_work.work);
	bool retry_later = false;
	bool more = false;
	int i, limit;

	if (rtw_usb_tx_stopped(rtwusb))
		return;

	for (i = ARRAY_SIZE(rtwusb->tx_queue) - 1; i >= 0; i--) {
		if (rtw_usb_tx_stopped(rtwusb))
			return;

		if (rtw_usb_tx_ep_paused(rtwusb, i))
			continue;

		for (limit = 0; limit < 200; limit++) {
			struct sk_buff_head *list = &rtwusb->tx_queue[i];
			int ret;

			if (rtw_usb_tx_stopped(rtwusb))
				return;

			if (rtw_usb_tx_ep_paused(rtwusb, i))
				break;

			ret = rtw_usb_tx_agg_skb(rtwusb, list, i);
			if (ret == 0)
				break;
			if (ret < 0) {
				if (ret == -ENODEV || ret == -ESHUTDOWN)
					return;
				if (ret != -EPERM && ret != -ENOEXEC &&
				    ret != -EMSGSIZE &&
				    !rtw_usb_tx_ep_paused(rtwusb, i) &&
				    !skb_queue_empty(list))
					retry_later = true;
				break;
			}
		}

		if (limit == 200 && !skb_queue_empty(&rtwusb->tx_queue[i]) &&
		    !rtw_usb_tx_ep_paused(rtwusb, i))
			more = true;
	}

	if (rtw_usb_tx_stopped(rtwusb))
		return;

	if (more)
		mod_delayed_work(rtwusb->txwq, &rtwusb->tx_work, 0);
	else if (retry_later)
		queue_delayed_work(rtwusb->txwq, &rtwusb->tx_work,
				   msecs_to_jiffies(RTW_USB_TX_RETRY_DELAY_MS));
}

static void rtw_usb_tx_queue_purge(struct rtw_usb *rtwusb)
{
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	int i;

	for (i = 0; i < ARRAY_SIZE(rtwusb->tx_queue); i++)
		rtw_usb_tx_purge_queue(rtwdev, &rtwusb->tx_queue[i]);
}

struct rtw_usb_ctrl_tx_data {
	struct rtw_usb *rtwusb;
	int ep;
};

static void rtw_usb_write_port_complete(struct urb *urb)
{
	struct sk_buff *skb = urb->context;
	struct rtw_usb_ctrl_tx_data *cb = (void *)skb->cb;
	struct rtw_usb *rtwusb = cb->rtwusb;
	int status = urb->status;
	int ep = cb->ep;

	if (status == 0) {
		if (rtwusb && ep >= 0 && ep < RTW_USB_EP_MAX) {
			atomic_set(&rtwusb->tx_io_err[ep], 0);
			atomic_set(&rtwusb->tx_halt_cnt[ep], 0);
		}
	} else if (status != -ENOENT && status != -ECONNRESET &&
		   status != -ESHUTDOWN && status != -ENODEV) {
		dev_err_ratelimited(&urb->dev->dev,
				    "ctrl tx urb error on ep %u: %d\n",
				    usb_pipeendpoint(urb->pipe), status);
		if (rtwusb && ep >= 0 && ep < RTW_USB_EP_MAX &&
		    !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
			if (status == -EPIPE || status == -EILSEQ ||
			    ((status == -EPROTO || status == -ETIME) &&
			     atomic_inc_return(&rtwusb->tx_io_err[ep]) >=
			     RTW_USB_MAX_TX_IO_ERR))
				rtw_usb_schedule_tx_recovery(rtwusb, ep);
		}
	}

	dev_kfree_skb_any(skb);
}

static int rtw_usb_write_data(struct rtw_dev *rtwdev,
			      struct rtw_tx_pkt_info *pkt_info,
			      u8 *buf, bool sync)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	const struct rtw_chip_info *chip = rtwdev->chip;
	struct rtw_usb_ctrl_tx_data *cb;
	struct sk_buff *skb;
	unsigned int size;
	u8 qsel;
	int ret;

	BUILD_BUG_ON(sizeof(*cb) > sizeof(skb->cb));

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return -ENODEV;

	size = pkt_info->tx_pkt_size;
	qsel = pkt_info->qsel;

	skb = dev_alloc_skb(chip->tx_pkt_desc_sz + size);
	if (unlikely(!skb))
		return -ENOMEM;

	skb_reserve(skb, chip->tx_pkt_desc_sz);
	skb_put_data(skb, buf, size);
	skb_push(skb, chip->tx_pkt_desc_sz);
	memset(skb->data, 0, chip->tx_pkt_desc_sz);
	rtw_tx_fill_tx_desc(rtwdev, pkt_info, skb);
	rtw_tx_fill_txdesc_checksum(rtwdev, pkt_info, skb->data);

	cb = (void *)skb->cb;
	cb->rtwusb = rtwusb;
	cb->ep = qsel_to_ep(rtwusb, qsel);

	if (sync) {
		ret = rtw_usb_write_port_sync(rtwdev, qsel, skb);
	} else {
		bool kick_tx = false;

		mutex_lock(&rtwusb->tx_ep_mutex);
		ret = rtw_usb_ctrl_prepare_ep_locked(rtwusb, cb->ep, &kick_tx);
		if (!ret)
			ret = rtw_usb_write_port(rtwdev, qsel, skb,
						 rtw_usb_write_port_complete,
						 skb, &rtwusb->ctrl_tx_anchor);
		mutex_unlock(&rtwusb->tx_ep_mutex);
		if (kick_tx && !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
			rtw_usb_tx_kick_off(rtwdev);
	}
	if (unlikely(ret)) {
		if (ret != -ENODEV &&
		    !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
			rtw_err(rtwdev, "failed to do USB write, ret=%d\n", ret);
		if (cb->ep >= 0 && cb->ep < RTW_USB_EP_MAX &&
		    !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
			bool need_recovery =
				ret == -EPIPE || ret == -EPROTO ||
				ret == -EILSEQ || ret == -ETIME ||
				ret == -ETIMEDOUT || ret == -EINVAL ||
				(ret != -ENODEV && ret != -ESHUTDOWN &&
				 ret != -EPERM && ret != -ENOENT &&
				 ret != -ENOEXEC && ret != -EMSGSIZE &&
				 ret != -ENOMEM && ret != -EAGAIN &&
				 atomic_inc_return(&rtwusb->tx_io_err[cb->ep]) >=
				 RTW_USB_MAX_TX_IO_ERR);

			if (need_recovery)
				rtw_usb_schedule_tx_recovery(rtwusb, cb->ep);
		}
	}

	if (ret || sync)
		dev_kfree_skb_any(skb);

	return ret;
}

static int rtw_usb_write_data_rsvd_page(struct rtw_dev *rtwdev, u8 *buf,
					u32 size)
{
	const struct rtw_chip_info *chip = rtwdev->chip;
	struct rtw_tx_pkt_info pkt_info = {0};

	pkt_info.tx_pkt_size = size;
	pkt_info.qsel = TX_DESC_QSEL_BEACON;
	pkt_info.offset = chip->tx_pkt_desc_sz;
	pkt_info.ls = true;

	/* the caller checks BCN_VALID right after this, so wait for the URB */
	return rtw_usb_write_data(rtwdev, &pkt_info, buf, true);
}

static int rtw_usb_write_data_h2c(struct rtw_dev *rtwdev, u8 *buf, u32 size)
{
	struct rtw_tx_pkt_info pkt_info = {0};

	pkt_info.tx_pkt_size = size;
	pkt_info.qsel = TX_DESC_QSEL_H2C;

	return rtw_usb_write_data(rtwdev, &pkt_info, buf, false);
}

static u8 rtw_usb_tx_queue_mapping_to_qsel(struct rtw_dev *rtwdev,
					   struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	__le16 fc = hdr->frame_control;
	u8 qsel;

	if (unlikely(ieee80211_is_mgmt(fc) || ieee80211_is_ctl(fc)))
		qsel = TX_DESC_QSEL_MGMT;
	else if (is_broadcast_ether_addr(hdr->addr1) ||
		 is_multicast_ether_addr(hdr->addr1))
		qsel = rtw_tx_bmc_use_hiq(rtwdev, skb) ?
		       TX_DESC_QSEL_HIGH : skb->priority;
	else if (skb_get_queue_mapping(skb) <= IEEE80211_AC_BK)
		qsel = skb->priority;
	else
		qsel = TX_DESC_QSEL_BEACON;

	return qsel;
}

static bool rtw_usb_tx_skb_matches_drop(struct rtw_usb *rtwusb, int ep,
					struct sk_buff *skb)
{
	u16 q;

	if (rtwusb->tx_drop_all[ep])
		return true;

	if (!rtwusb->tx_drop_queues[ep])
		return false;

	q = skb_get_queue_mapping(skb);
	return q < IEEE80211_NUM_ACS &&
	       (rtwusb->tx_drop_queues[ep] & BIT(q));
}

static int rtw_usb_tx_write(struct rtw_dev *rtwdev,
			    struct rtw_tx_pkt_info *pkt_info,
			    struct sk_buff *skb)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	const struct rtw_chip_info *chip = rtwdev->chip;
	struct sk_buff_head *queue;
	struct rtw_usb_tx_data *tx_data;
	bool drop, overflow = false, has_ac, ep_controls_skb_q;
	unsigned long flags;
	u8 *pkt_desc;
	u16 q;
	int ep;

	if (rtw_usb_tx_stopped(rtwusb))
		return -ENODEV;

	pkt_info->qsel = rtw_usb_tx_queue_mapping_to_qsel(rtwdev, skb);
	ep = qsel_to_ep(rtwusb, pkt_info->qsel);
	if (ep < 0)
		return ep;

	pkt_desc = skb_push(skb, chip->tx_pkt_desc_sz);
	memset(pkt_desc, 0, chip->tx_pkt_desc_sz);
	rtw_tx_fill_tx_desc(rtwdev, pkt_info, skb);
	rtw_tx_fill_txdesc_checksum(rtwdev, pkt_info, skb->data);
	tx_data = rtw_usb_get_tx_data(skb);
	tx_data->sn = pkt_info->sn;
	tx_data->drv_frame = false;

	has_ac = rtw_usb_ep_has_ac(rtwusb, ep);
	q = skb_get_queue_mapping(skb);
	ep_controls_skb_q = q < IEEE80211_NUM_ACS &&
			    qsel_to_ep(rtwusb, rtw_usb_ac_to_qsel[q]) == ep;

	queue = &rtwusb->tx_queue[ep];
	spin_lock_irqsave(&queue->lock, flags);
	drop = rtw_usb_tx_skb_matches_drop(rtwusb, ep, skb);
	if (!drop && !ep_controls_skb_q &&
	    rtw_usb_tx_ep_pending(rtwusb, ep) >= RTW_USB_TX_NON_AC_QUEUE_MAX) {
		drop = true;
		overflow = true;
	}
	if (!drop)
		__skb_queue_tail(queue, skb);
	spin_unlock_irqrestore(&queue->lock, flags);

	if (drop) {
		if (overflow)
			dev_warn_ratelimited(rtwdev->dev,
					     "unthrottled tx ep %d queue full (%u), dropping frame\n",
					     ep, RTW_USB_TX_NON_AC_QUEUE_MAX);
		rtw_usb_tx_purge_skb(rtwdev, skb);
		return 0;
	}

	if (has_ac)
		rtw_usb_tx_stop_ep_queues(rtwdev, ep);

	return 0;
}

static void rtw_usb_tx_kick_off(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);

	if (rtw_usb_tx_stopped(rtwusb))
		return;

	mod_delayed_work(rtwusb->txwq, &rtwusb->tx_work, 0);
}

static bool rtw_usb_all_queues_selected(struct rtw_dev *rtwdev, u32 queues)
{
	u32 all_mask;

	if (!rtwdev->hw->queues || rtwdev->hw->queues >= BITS_PER_TYPE(u32))
		return queues == ~0U;

	all_mask = BIT(rtwdev->hw->queues) - 1;
	return (queues & all_mask) == all_mask;
}

static unsigned long rtw_usb_queues_to_ep_mask(struct rtw_dev *rtwdev,
					       u32 queues)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	unsigned long ep_mask = 0;
	int ac, ep;

	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
		if (!(queues & BIT(ac)))
			continue;

		ep = qsel_to_ep(rtwusb, rtw_usb_ac_to_qsel[ac]);
		if (ep >= 0 && ep < RTW_USB_EP_MAX)
			ep_mask |= BIT(ep);
	}

	if (rtw_usb_all_queues_selected(rtwdev, queues)) {
		static const u8 extra_qsels[] = {
			TX_DESC_QSEL_MGMT,
			TX_DESC_QSEL_HIGH,
			TX_DESC_QSEL_BEACON,
		};
		int i;

		for (i = 0; i < ARRAY_SIZE(extra_qsels); i++) {
			ep = qsel_to_ep(rtwusb, extra_qsels[i]);
			if (ep >= 0 && ep < RTW_USB_EP_MAX)
				ep_mask |= BIT(ep);
		}
	}

	return ep_mask;
}

static void rtw_usb_purge_tx_queue_ep(struct rtw_dev *rtwdev, int ep,
				      u32 queues, bool all_queues)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct sk_buff_head *queue = &rtwusb->tx_queue[ep];
	struct sk_buff_head purge;
	struct sk_buff *skb, *tmp;
	unsigned long flags;

	if (all_queues) {
		rtw_usb_tx_purge_queue(rtwdev, queue);
		return;
	}

	skb_queue_head_init(&purge);

	spin_lock_irqsave(&queue->lock, flags);
	skb_queue_walk_safe(queue, skb, tmp) {
		u16 q = skb_get_queue_mapping(skb);

		if (q < IEEE80211_NUM_ACS && (queues & BIT(q))) {
			__skb_unlink(skb, queue);
			__skb_queue_tail(&purge, skb);
		}
	}
	spin_unlock_irqrestore(&queue->lock, flags);

	rtw_usb_tx_purge_queue(rtwdev, &purge);
}

static void rtw_usb_pending_ep_skbs(struct rtw_usb *rtwusb,
				    unsigned long ep_mask,
				    unsigned int *unpaused_pending,
				    unsigned int *halted_pending)
{
	unsigned int unpaused = 0;
	unsigned int halted = 0;
	int ep;

	for_each_set_bit(ep, &ep_mask, RTW_USB_EP_MAX) {
		unsigned int len = skb_queue_len(&rtwusb->tx_queue[ep]);

		if (!len)
			continue;

		if (test_bit(ep, rtwusb->tx_halt_mask))
			halted += len;
		else if (!test_bit(ep, rtwusb->tx_pause_mask))
			unpaused += len;
	}

	*unpaused_pending = unpaused;
	*halted_pending = halted;
}

static void rtw_usb_flush_queues(struct rtw_dev *rtwdev, u32 queues, bool drop)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	bool all_queues = rtw_usb_all_queues_selected(rtwdev, queues);
	bool need_kick = false;
	unsigned long ep_mask;
	int ep;

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return;

	ep_mask = rtw_usb_queues_to_ep_mask(rtwdev, queues);
	if (!ep_mask)
		return;

	if (drop) {
		unsigned long deadline =
			jiffies + msecs_to_jiffies(RTW_USB_FLUSH_TIMEOUT_MS);

		mutex_lock(&rtwusb->tx_ep_mutex);
		if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
			mutex_unlock(&rtwusb->tx_ep_mutex);
			return;
		}

		for_each_set_bit(ep, &ep_mask, RTW_USB_EP_MAX) {
			unsigned long flags;

			spin_lock_irqsave(&rtwusb->tx_queue[ep].lock, flags);
			rtwusb->tx_drop_queues[ep] |= queues;
			rtwusb->tx_drop_all[ep] = all_queues;
			spin_unlock_irqrestore(&rtwusb->tx_queue[ep].lock,
					       flags);
			set_bit(ep, rtwusb->tx_pause_mask);
		}
		/* Order pause/drop state before flushing TX work */
		smp_mb__after_atomic();

		/* Drain pending iTXQ and inline VO frames before purge */
		flush_work(&rtwdev->tx_work);
		spin_lock_bh(&rtwdev->txq_lock);
		spin_unlock_bh(&rtwdev->txq_lock);
		flush_delayed_work(&rtwusb->tx_work);

		for_each_set_bit(ep, &ep_mask, RTW_USB_EP_MAX)
			rtw_usb_purge_tx_queue_ep(rtwdev, ep, queues,
						  all_queues);

		for_each_set_bit(ep, &ep_mask, RTW_USB_EP_MAX) {
			unsigned long now = jiffies;
			unsigned long rem = 0;

			if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
				break;

			if (time_before(now, deadline))
				rem = jiffies_to_msecs(deadline - now);

			if (!usb_wait_anchor_empty_timeout(&rtwusb->tx_anchor[ep],
							   max_t(unsigned long,
								 rem, 1))) {
				if (all_queues) {
					dev_warn_ratelimited(rtwdev->dev,
							     "timed out waiting for tx ep %d during drop, poisoning\n",
							     ep);
					usb_poison_anchored_urbs(&rtwusb->tx_anchor[ep]);
					if (!test_bit(RTW_USB_FLAG_STOPPED,
						      &rtwusb->flags))
						usb_unpoison_anchored_urbs(&rtwusb->tx_anchor[ep]);
				} else {
					dev_warn_ratelimited(rtwdev->dev,
							     "timed out waiting for tx ep %d during partial drop\n",
							     ep);
				}
			}
		}

		for_each_set_bit(ep, &ep_mask, RTW_USB_EP_MAX) {
			unsigned long flags;

			spin_lock_irqsave(&rtwusb->tx_queue[ep].lock, flags);
			rtwusb->tx_drop_queues[ep] = 0;
			rtwusb->tx_drop_all[ep] = false;
			spin_unlock_irqrestore(&rtwusb->tx_queue[ep].lock,
					       flags);
			clear_bit_unlock(ep, rtwusb->tx_pause_mask);
		}
		/* Ensure tx_work observes cleared pause bits */
		smp_mb__after_atomic();

		mutex_unlock(&rtwusb->tx_ep_mutex);

		for (ep = 0; ep < RTW_USB_EP_MAX; ep++) {
			if (!skb_queue_empty(&rtwusb->tx_queue[ep])) {
				need_kick = true;
				break;
			}
		}
	} else {
		unsigned long deadline =
			jiffies + msecs_to_jiffies(RTW_USB_FLUSH_TIMEOUT_MS);
		unsigned int unpaused_pending, halted_pending;

		/* Drain pending iTXQ and inline VO frames into tx_queue[] */
		flush_work(&rtwdev->tx_work);
		spin_lock_bh(&rtwdev->txq_lock);
		spin_unlock_bh(&rtwdev->txq_lock);

		while (time_before(jiffies, deadline) &&
		       !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
			unsigned int prev_unpaused;

			rtw_usb_pending_ep_skbs(rtwusb, ep_mask,
						&unpaused_pending,
						&halted_pending);
			if (!unpaused_pending && !halted_pending)
				break;

			if (unpaused_pending) {
				prev_unpaused = unpaused_pending;
				mod_delayed_work(rtwusb->txwq, &rtwusb->tx_work,
						 0);
				flush_delayed_work(&rtwusb->tx_work);

				rtw_usb_pending_ep_skbs(rtwusb, ep_mask,
							&unpaused_pending,
							&halted_pending);
				if (!unpaused_pending && !halted_pending)
					break;
				if (unpaused_pending &&
				    unpaused_pending < prev_unpaused)
					continue;
			}

			usleep_range(1000, 2000);
		}

		if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
			flush_delayed_work(&rtwusb->tx_work);

		for_each_set_bit(ep, &ep_mask, RTW_USB_EP_MAX) {
			unsigned long now = jiffies;
			unsigned long rem = 0;

			if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
				break;

			if (time_before(now, deadline))
				rem = jiffies_to_msecs(deadline - now);

			if (!usb_wait_anchor_empty_timeout(&rtwusb->tx_anchor[ep],
							   max_t(unsigned long,
								 rem, 1)))
				rtw_dbg(rtwdev, RTW_DBG_USB,
					"timed out flushing tx ep %d\n", ep);
			else if (!skb_queue_empty(&rtwusb->tx_queue[ep]))
				rtw_dbg(rtwdev, RTW_DBG_USB,
					"tx ep %d still has %u queued skbs after flush\n",
					ep, skb_queue_len(&rtwusb->tx_queue[ep]));
		}
	}

	for_each_set_bit(ep, &ep_mask, RTW_USB_EP_MAX)
		rtw_usb_tx_wake_ep_queues(rtwdev, ep, false);

	if (need_kick)
		rtw_usb_tx_kick_off(rtwdev);
}

static bool rtw_usb_has_pending_tx(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	int ep;

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return false;

	if (work_busy(&rtwusb->tx_work.work))
		return true;

	for (ep = 0; ep < RTW_USB_EP_MAX; ep++) {
		unsigned long flags;
		bool pending;

		spin_lock_irqsave(&rtwusb->tx_queue[ep].lock, flags);
		pending = rtw_usb_tx_ep_pending(rtwusb, ep) > 0;
		spin_unlock_irqrestore(&rtwusb->tx_queue[ep].lock, flags);

		if (pending || !usb_anchor_empty(&rtwusb->tx_anchor[ep]))
			return true;
	}

	return false;
}

static void rtw_usb_rx_handler(struct work_struct *work)
{
	struct rtw_usb *rtwusb = container_of(work, struct rtw_usb, rx_work);
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	struct ieee80211_rx_status rx_status;
	struct rtw_rx_pkt_stat pkt_stat;
	struct sk_buff *rx_skb;
	struct sk_buff *skb;
	u32 pkt_desc_sz = rtwdev->chip->rx_pkt_desc_sz;
	u32 max_skb_len = pkt_desc_sz + PHY_STATUS_SIZE * 8 +
			  IEEE80211_MAX_MPDU_LEN_VHT_11454;
	u32 pkt_offset, next_pkt, skb_len;
	int limit, ret;
	u8 *rx_desc;

	for (limit = 0; limit < 200; limit++) {
		rx_skb = skb_dequeue(&rtwusb->rx_queue);
		if (!rx_skb)
			break;

		if (skb_queue_len(&rtwusb->rx_queue) >= RTW_USB_MAX_RXQ_LEN) {
			dev_dbg_ratelimited(rtwdev->dev, "failed to get rx_queue, overflow\n");
			dev_kfree_skb_any(rx_skb);
			continue;
		}

		rx_desc = rx_skb->data;

		do {
			ret = rtw_rx_query_rx_desc(rtwdev, rx_desc,
						   &pkt_stat, &rx_status);
			if (ret)
				break;

			pkt_offset = pkt_desc_sz + pkt_stat.drv_info_sz +
				     pkt_stat.shift;

			skb_len = pkt_stat.pkt_len + pkt_offset;
			if (skb_len > max_skb_len) {
				rtw_dbg(rtwdev, RTW_DBG_USB,
					"skipping too big packet: %u\n",
					skb_len);
				goto skip_packet;
			}

			if (unlikely(rx_desc + skb_len > rx_skb->data + rx_skb->len)) {
				rtw_dbg(rtwdev, RTW_DBG_USB,
					"oversized RX packet: %u, %td bytes left\n",
					skb_len, rx_skb->data + rx_skb->len - rx_desc);
				break;
			}

			skb = alloc_skb(skb_len, GFP_ATOMIC);
			if (!skb) {
				rtw_dbg(rtwdev, RTW_DBG_USB,
					"failed to allocate RX skb of size %u\n",
					skb_len);
				goto skip_packet;
			}

			skb_put_data(skb, rx_desc, skb_len);

			if (pkt_stat.is_c2h) {
				rtw_fw_c2h_cmd_rx_irqsafe(rtwdev, pkt_offset, skb);
			} else {
				if (!test_bit(RTW_FLAG_RUNNING, rtwdev->flags)) {
					dev_kfree_skb_any(skb);
					goto skip_packet;
				}

				skb_pull(skb, pkt_offset);
				rtw_update_rx_freq_for_invalid(rtwdev, skb,
							       &rx_status,
							       &pkt_stat);
				rtw_rx_stats(rtwdev, pkt_stat.vif, skb);
				memcpy(skb->cb, &rx_status, sizeof(rx_status));
				ieee80211_rx_irqsafe(rtwdev->hw, skb);
			}

skip_packet:
			next_pkt = round_up(skb_len, 8);
			rx_desc += next_pkt;
		} while (rx_desc + pkt_desc_sz < rx_skb->data + rx_skb->len);

		if (skb_queue_len(&rtwusb->rx_free_queue) >= RTW_USB_RX_SKB_NUM)
			dev_kfree_skb_any(rx_skb);
		else
			skb_queue_tail(&rtwusb->rx_free_queue, rx_skb);
	}

	if (limit == 200 && !skb_queue_empty(&rtwusb->rx_queue) &&
	    !test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		queue_work(rtwusb->rxwq, &rtwusb->rx_work);
}

static void rtw_usb_read_port_complete(struct urb *urb);

static void rtw_usb_rx_recycle_skb(struct rtw_usb *rtwusb, struct sk_buff *skb)
{
	if (!skb)
		return;

	if (skb_queue_len(&rtwusb->rx_free_queue) >= RTW_USB_RX_SKB_NUM)
		dev_kfree_skb_any(skb);
	else
		skb_queue_tail(&rtwusb->rx_free_queue, skb);
}

static void rtw_usb_schedule_rx_retry(struct rtw_usb *rtwusb,
				      struct rx_usb_ctrl_block *rxcb,
				      unsigned long delay)
{
	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return;

	set_bit(rxcb->idx, rtwusb->rx_retry_mask);
	schedule_delayed_work(&rtwusb->rx_recovery_work, delay);
}

static unsigned int rtw_usb_rx_err_backoff_ms(struct rtw_usb *rtwusb,
					      int err_cnt)
{
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	unsigned int delay_ms;

	if (err_cnt > RTW_USB_MAX_RX_IO_ERR) {
		/* Throttle to a slow probe interval instead of abandoning the
		 * RX ring permanently so RX self-recovers if the bus returns.
		 */
		dev_err_ratelimited(rtwdev->dev,
				    "consecutive RX URB errors (%d), throttling recovery\n",
				    err_cnt);
		return RTW_USB_RX_RETRY_CAP_DELAY_MS;
	}

	delay_ms = RTW_USB_RX_RETRY_DELAY_MS <<
		   min_t(unsigned int, max(err_cnt - 1, 0), 5);
	return min_t(unsigned int, delay_ms, RTW_USB_RX_RETRY_MAX_DELAY_MS);
}

static void rtw_usb_rx_schedule_err_recovery(struct rtw_usb *rtwusb,
					     struct rx_usb_ctrl_block *rxcb,
					     int status)
{
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	unsigned int delay_ms;
	int err_cnt;

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return;

	if (status == -EPIPE) {
		set_bit(RTW_USB_FLAG_RX_CLEAR_HALT, &rtwusb->flags);
	} else if (status == -EPROTO || status == -EOVERFLOW) {
		if (!test_and_set_bit(RTW_USB_FLAG_RX_PROTO_WAVE,
				      &rtwusb->flags) &&
		    atomic_inc_return(&rtwusb->rx_proto_err) >=
		    RTW_USB_RX_PROTO_HALT_TH)
			set_bit(RTW_USB_FLAG_RX_CLEAR_HALT, &rtwusb->flags);
	}

	if (status)
		dev_warn_ratelimited(rtwdev->dev,
				     "rx urb failed with status %d, scheduling recovery\n",
				     status);

	if (!test_and_set_bit(RTW_USB_FLAG_RX_ERR_WAVE, &rtwusb->flags)) {
		err_cnt = atomic_read(&rtwusb->rx_io_err);
		if (err_cnt <= RTW_USB_MAX_RX_IO_ERR)
			err_cnt = atomic_inc_return(&rtwusb->rx_io_err);
	} else {
		err_cnt = max(atomic_read(&rtwusb->rx_io_err), 1);
	}

	delay_ms = rtw_usb_rx_err_backoff_ms(rtwusb, err_cnt);
	rtw_usb_schedule_rx_retry(rtwusb, rxcb, msecs_to_jiffies(delay_ms));
}

static void rtw_usb_rx_resubmit(struct rtw_usb *rtwusb,
				struct rx_usb_ctrl_block *rxcb,
				gfp_t gfp)
{
	struct sk_buff *rx_skb;
	int error;

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return;

	if (test_and_set_bit(rxcb->idx, rtwusb->rx_active_mask))
		return;

	rx_skb = skb_dequeue(&rtwusb->rx_free_queue);
	if (!rx_skb)
		rx_skb = alloc_skb(RTW_USB_MAX_RECVBUF_SZ, gfp);

	if (!rx_skb) {
		rxcb->rx_skb = NULL;
		clear_bit_unlock(rxcb->idx, rtwusb->rx_active_mask);
		/* Ensure recovery work sees rx_active_mask cleared before retry bit */
		smp_mb__after_atomic();
		rtw_usb_schedule_rx_retry(rtwusb, rxcb,
					  msecs_to_jiffies(RTW_USB_RX_RETRY_DELAY_MS));
		return;
	}

	skb_reset_tail_pointer(rx_skb);
	rx_skb->len = 0;

	rxcb->rx_skb = rx_skb;

	usb_fill_bulk_urb(rxcb->rx_urb, rtwusb->udev,
			  usb_rcvbulkpipe(rtwusb->udev, rtwusb->pipe_in),
			  rxcb->rx_skb->data, RTW_USB_MAX_RECVBUF_SZ,
			  rtw_usb_read_port_complete, rxcb);

	usb_anchor_urb(rxcb->rx_urb, &rtwusb->rx_anchor);
	error = usb_submit_urb(rxcb->rx_urb, gfp);
	if (error) {
		usb_unanchor_urb(rxcb->rx_urb);
		rxcb->rx_skb = NULL;
		rtw_usb_rx_recycle_skb(rtwusb, rx_skb);
		clear_bit_unlock(rxcb->idx, rtwusb->rx_active_mask);
		/* Ensure recovery work sees rx_active_mask cleared before retry bit */
		smp_mb__after_atomic();

		if (error == -ENOMEM || error == -EAGAIN) {
			rtw_usb_schedule_rx_retry(rtwusb, rxcb,
						  msecs_to_jiffies(RTW_USB_RX_RETRY_DELAY_MS));
		} else if (error != -ENODEV && error != -EPERM &&
			   error != -ESHUTDOWN && error != -ENOENT &&
			   error != -ENOEXEC && error != -EMSGSIZE) {
			if (error == -EINVAL)
				set_bit(RTW_USB_FLAG_RX_CLEAR_HALT,
					&rtwusb->flags);
			rtw_usb_rx_schedule_err_recovery(rtwusb, rxcb, error);
		}
	}
}

static int rtw_usb_rx_clear_halt_locked(struct rtw_usb *rtwusb)
{
	struct rtw_dev *rtwdev = rtwusb->rtwdev;
	int i, ret;

	lockdep_assert_held(&rtwusb->rx_ep_mutex);

	for (i = 0; i < RTW_USB_RXCB_NUM; i++)
		usb_poison_urb(rtwusb->rx_cb[i].rx_urb);

	/* All RX URBs are drained and poisoned; clear wave/halt/retry flags
	 * now so sibling completions during poison cannot re-trigger recovery.
	 */
	clear_bit(RTW_USB_FLAG_RX_CLEAR_HALT, &rtwusb->flags);
	clear_bit(RTW_USB_FLAG_RX_ERR_WAVE, &rtwusb->flags);
	clear_bit(RTW_USB_FLAG_RX_PROTO_WAVE, &rtwusb->flags);
	bitmap_zero(rtwusb->rx_retry_mask, RTW_USB_RXCB_NUM);

	ret = usb_clear_halt(rtwusb->udev,
			     usb_rcvbulkpipe(rtwusb->udev, rtwusb->pipe_in));
	if (ret == -ENODEV || ret == -ESHUTDOWN) {
		set_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags);
		return ret;
	}

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return -ENODEV;

	for (i = 0; i < RTW_USB_RXCB_NUM; i++)
		usb_unpoison_urb(rtwusb->rx_cb[i].rx_urb);

	if (ret) {
		dev_warn_ratelimited(rtwdev->dev,
				     "failed to clear RX ep halt: %d\n", ret);
		set_bit(RTW_USB_FLAG_RX_CLEAR_HALT, &rtwusb->flags);
		return ret;
	}

	atomic_set(&rtwusb->rx_proto_err, 0);

	return 0;
}

static void rtw_usb_rx_recovery_work(struct work_struct *work)
{
	struct rtw_usb *rtwusb = container_of(work, struct rtw_usb,
					      rx_recovery_work.work);
	bool resubmit_all = false;
	int i;

	mutex_lock(&rtwusb->rx_ep_mutex);

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		goto out_unlock;

	if (test_bit(RTW_USB_FLAG_RX_CLEAR_HALT, &rtwusb->flags)) {
		if (rtw_usb_rx_clear_halt_locked(rtwusb)) {
			if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
				int err_cnt = atomic_read(&rtwusb->rx_io_err);
				unsigned int delay_ms;

				if (err_cnt <= RTW_USB_MAX_RX_IO_ERR)
					err_cnt = atomic_inc_return(&rtwusb->rx_io_err);
				delay_ms = rtw_usb_rx_err_backoff_ms(rtwusb,
								     err_cnt);
				mod_delayed_work(system_percpu_wq,
						 &rtwusb->rx_recovery_work,
						 msecs_to_jiffies(delay_ms));
			}
			goto out_unlock;
		}
		resubmit_all = true;
	} else {
		clear_bit(RTW_USB_FLAG_RX_ERR_WAVE, &rtwusb->flags);
		clear_bit(RTW_USB_FLAG_RX_PROTO_WAVE, &rtwusb->flags);
	}

	for (i = 0; i < RTW_USB_RXCB_NUM; i++) {
		if (test_and_clear_bit(i, rtwusb->rx_retry_mask) ||
		    resubmit_all)
			rtw_usb_rx_resubmit(rtwusb, &rtwusb->rx_cb[i],
					    GFP_KERNEL);
	}

out_unlock:
	mutex_unlock(&rtwusb->rx_ep_mutex);
}

static void rtw_usb_read_port_complete(struct urb *urb)
{
	struct rx_usb_ctrl_block *rxcb = urb->context;
	struct rtw_dev *rtwdev = rxcb->rtwdev;
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct sk_buff *skb = rxcb->rx_skb;
	unsigned int actual_length = urb->actual_length;
	int status = urb->status;

	rxcb->rx_skb = NULL;

	if (status == 0 && actual_length >= 24 &&
	    actual_length < RTW_USB_MAX_RECVBUF_SZ) {
		atomic_set(&rtwusb->rx_io_err, 0);
		atomic_set(&rtwusb->rx_proto_err, 0);

		skb_put(skb, actual_length);
		skb_queue_tail(&rtwusb->rx_queue, skb);
		queue_work(rtwusb->rxwq, &rtwusb->rx_work);
		clear_bit_unlock(rxcb->idx, rtwusb->rx_active_mask);
		rtw_usb_rx_resubmit(rtwusb, rxcb, GFP_ATOMIC);
		return;
	}

	rtw_usb_rx_recycle_skb(rtwusb, skb);
	clear_bit_unlock(rxcb->idx, rtwusb->rx_active_mask);
	/* Ensure recovery work sees rx_active_mask cleared before retry bit */
	smp_mb__after_atomic();

	switch (status) {
	case 0:
		dev_err_ratelimited(rtwdev->dev, "failed to get urb length:%u\n",
				    actual_length);
		rtw_usb_rx_schedule_err_recovery(rtwusb, rxcb, 0);
		break;
	case -ENOENT:
	case -ECONNRESET:
	case -ESHUTDOWN:
	case -ENODEV:
	case -EINPROGRESS:
		break;
	case -EINVAL:
		if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
			set_bit(RTW_USB_FLAG_RX_CLEAR_HALT, &rtwusb->flags);
			rtw_usb_rx_schedule_err_recovery(rtwusb, rxcb, status);
		}
		break;
	case -EPIPE:
	case -EPROTO:
	case -EILSEQ:
	case -ETIME:
	case -ECOMM:
	case -EOVERFLOW:
	case -ENOSR:
		rtw_usb_rx_schedule_err_recovery(rtwusb, rxcb, status);
		break;
	default:
		dev_err_ratelimited(rtwdev->dev, "rx urb status %d\n", status);
		rtw_usb_rx_schedule_err_recovery(rtwusb, rxcb, status);
		break;
	}
}

static void rtw_usb_cancel_rx_bufs(struct rtw_usb *rtwusb)
{
	mutex_lock(&rtwusb->rx_ep_mutex);
	usb_poison_anchored_urbs(&rtwusb->rx_anchor);
	mutex_unlock(&rtwusb->rx_ep_mutex);
}

static void rtw_usb_free_rx_bufs(struct rtw_usb *rtwusb)
{
	struct rx_usb_ctrl_block *rxcb;
	int i;

	for (i = 0; i < RTW_USB_RXCB_NUM; i++) {
		rxcb = &rtwusb->rx_cb[i];
		usb_kill_urb(rxcb->rx_urb);
		usb_free_urb(rxcb->rx_urb);
	}
}

static int rtw_usb_alloc_rx_bufs(struct rtw_usb *rtwusb)
{
	int i;

	for (i = 0; i < RTW_USB_RXCB_NUM; i++) {
		struct rx_usb_ctrl_block *rxcb = &rtwusb->rx_cb[i];

		rxcb->rtwdev = rtwusb->rtwdev;
		rxcb->idx = i;
		rxcb->rx_urb = usb_alloc_urb(0, GFP_KERNEL);
		if (!rxcb->rx_urb)
			goto err;
	}

	return 0;
err:
	rtw_usb_free_rx_bufs(rtwusb);
	return -ENOMEM;
}

static int rtw_usb_setup(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);

	if ((rtwdev->chip->id == RTW_CHIP_TYPE_8822B ||
	     rtwdev->chip->id == RTW_CHIP_TYPE_8822C) &&
	    rtwusb->udev->speed == USB_SPEED_SUPER)
		rtw_write8_set(rtwdev, REG_USB_DMA_AGG_TO,
			       BIT_USB_DMA_AGG_TO_U3);

	return 0;
}

static int rtw_usb_start(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	bool need_tx_recovery = false;
	unsigned long flags;
	int i, ret = 0;

	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		return -ENODEV;

	cancel_delayed_work_sync(&rtwusb->rx_recovery_work);
	cancel_delayed_work_sync(&rtwusb->tx_recovery_work);

	mutex_lock(&rtwusb->tx_ep_mutex);
	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
		mutex_unlock(&rtwusb->tx_ep_mutex);
		return -ENODEV;
	}
	spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
	clear_bit(RTW_USB_FLAG_TX_STOPPING, &rtwusb->flags);
	rtwusb->tx_recovery_armed = false;
	spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

	for (i = 0; i < RTW_USB_EP_MAX; i++) {
		bool halted;

		if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
			mutex_unlock(&rtwusb->tx_ep_mutex);
			return -ENODEV;
		}

		spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
		halted = test_bit(i, rtwusb->tx_halt_mask);
		spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

		if (halted && rtwusb->out_ep[i]) {
			ret = rtw_usb_tx_clear_halt_ep_locked(rtwusb, i, false);
			if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
				mutex_unlock(&rtwusb->tx_ep_mutex);
				return ret ? ret : -ENODEV;
			}
			if (ret) {
				unsigned long deadline =
					jiffies +
					msecs_to_jiffies(RTW_USB_TX_RETRY_DELAY_MS);

				spin_lock_irqsave(&rtwusb->tx_recovery_lock,
						  flags);
				rtwusb->tx_retry_at[i] = deadline;
				spin_unlock_irqrestore(&rtwusb->tx_recovery_lock,
						       flags);
				clear_bit_unlock(i, rtwusb->tx_pause_mask);
				need_tx_recovery = true;
				ret = 0;
				continue;
			}
		}

		atomic_set(&rtwusb->tx_io_err[i], 0);
		atomic_set(&rtwusb->tx_halt_cnt[i], 0);
		spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
		clear_bit(i, rtwusb->tx_halt_mask);
		spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);
		clear_bit_unlock(i, rtwusb->tx_pause_mask);
		rtw_usb_tx_wake_ep_queues(rtwdev, i, true);
	}
	mutex_unlock(&rtwusb->tx_ep_mutex);

	if (need_tx_recovery)
		rtw_usb_rearm_tx_recovery(rtwusb);

	mutex_lock(&rtwusb->rx_ep_mutex);
	if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
		ret = -ENODEV;
		goto out_unlock;
	}
	atomic_set(&rtwusb->rx_io_err, 0);
	atomic_set(&rtwusb->rx_proto_err, 0);

	if (test_bit(RTW_USB_FLAG_RX_CLEAR_HALT, &rtwusb->flags)) {
		ret = rtw_usb_rx_clear_halt_locked(rtwusb);
		if (ret) {
			if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags)) {
				mod_delayed_work(system_percpu_wq,
						 &rtwusb->rx_recovery_work,
						 msecs_to_jiffies(RTW_USB_RX_RETRY_DELAY_MS));
				ret = 0;
			}
			goto out_unlock;
		}
	} else {
		clear_bit(RTW_USB_FLAG_RX_ERR_WAVE, &rtwusb->flags);
		clear_bit(RTW_USB_FLAG_RX_PROTO_WAVE, &rtwusb->flags);
	}

	for (i = 0; i < RTW_USB_RXCB_NUM; i++) {
		clear_bit(i, rtwusb->rx_retry_mask);
		/* Order retry clear before testing rx_active_mask */
		smp_mb__after_atomic();
		rtw_usb_rx_resubmit(rtwusb, &rtwusb->rx_cb[i], GFP_KERNEL);
	}

out_unlock:
	mutex_unlock(&rtwusb->rx_ep_mutex);

	return ret;
}

static void rtw_usb_stop(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	unsigned long flags;
	int i, ret;

	spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
	set_bit(RTW_USB_FLAG_TX_STOPPING, &rtwusb->flags);
	spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

	if (rtwdev->hw->queues)
		rtw_usb_flush_queues(rtwdev, BIT(rtwdev->hw->queues) - 1, true);

	if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
		usb_wait_anchor_empty_timeout(&rtwusb->ctrl_tx_anchor,
					      RTW_USB_FLUSH_TIMEOUT_MS);

	cancel_delayed_work_sync(&rtwusb->tx_recovery_work);

	mutex_lock(&rtwusb->tx_ep_mutex);
	spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
	rtwusb->tx_recovery_armed = false;
	spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

	if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags) &&
	    !usb_anchor_empty(&rtwusb->ctrl_tx_anchor)) {
		usb_poison_anchored_urbs(&rtwusb->ctrl_tx_anchor);
		if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
			usb_unpoison_anchored_urbs(&rtwusb->ctrl_tx_anchor);
	}

	for (i = 0; i < RTW_USB_EP_MAX; i++) {
		bool halted;

		if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
			break;

		spin_lock_irqsave(&rtwusb->tx_recovery_lock, flags);
		halted = test_bit(i, rtwusb->tx_halt_mask);
		spin_unlock_irqrestore(&rtwusb->tx_recovery_lock, flags);

		if (halted && rtwusb->out_ep[i]) {
			ret = rtw_usb_tx_clear_halt_ep_locked(rtwusb, i, false);
			if (test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
				break;

			if (!ret) {
				atomic_set(&rtwusb->tx_io_err[i], 0);
				atomic_set(&rtwusb->tx_halt_cnt[i], 0);
				spin_lock_irqsave(&rtwusb->tx_recovery_lock,
						  flags);
				clear_bit(i, rtwusb->tx_halt_mask);
				spin_unlock_irqrestore(&rtwusb->tx_recovery_lock,
						       flags);
			}
		} else if (!usb_anchor_empty(&rtwusb->tx_anchor[i])) {
			usb_poison_anchored_urbs(&rtwusb->tx_anchor[i]);
			if (!test_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags))
				usb_unpoison_anchored_urbs(&rtwusb->tx_anchor[i]);
		}
	}
	mutex_unlock(&rtwusb->tx_ep_mutex);

	cancel_delayed_work_sync(&rtwusb->tx_recovery_work);
}

static void rtw_usb_deep_ps(struct rtw_dev *rtwdev, bool enter)
{
	/* empty function for rtw_hci_ops */
}

static void rtw_usb_link_ps(struct rtw_dev *rtwdev, bool enter)
{
	/* empty function for rtw_hci_ops */
}

static void rtw_usb_init_burst_pkt_len(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	enum usb_device_speed speed = rtwusb->udev->speed;
	u8 rxdma, burst_size;

	rxdma = BIT_DMA_BURST_CNT | BIT_DMA_MODE;

	if (speed == USB_SPEED_SUPER)
		burst_size = BIT_DMA_BURST_SIZE_1024;
	else if (speed == USB_SPEED_HIGH)
		burst_size = BIT_DMA_BURST_SIZE_512;
	else
		burst_size = BIT_DMA_BURST_SIZE_64;

	u8p_replace_bits(&rxdma, burst_size, BIT_DMA_BURST_SIZE);

	rtw_write8(rtwdev, REG_RXDMA_MODE, rxdma);
	rtw_write16_set(rtwdev, REG_TXDMA_OFFSET_CHK, BIT_DROP_DATA_EN);
}

static void rtw_usb_interface_cfg(struct rtw_dev *rtwdev)
{
	rtw_usb_init_burst_pkt_len(rtwdev);
}

static void rtw_usb_dynamic_rx_agg_v1(struct rtw_dev *rtwdev, bool enable)
{
	u8 size, timeout;
	u16 val16;

	rtw_write8_set(rtwdev, REG_TXDMA_PQ_MAP, BIT_RXDMA_AGG_EN);
	rtw_write8_clr(rtwdev, REG_RXDMA_AGG_PG_TH + 3, BIT(7));

	if (enable) {
		size = 0x5;
		timeout = 0x20;
	} else {
		size = 0x0;
		timeout = 0x1;
	}
	val16 = u16_encode_bits(size, BIT_RXDMA_AGG_PG_TH) |
		u16_encode_bits(timeout, BIT_DMA_AGG_TO_V1);

	rtw_write16(rtwdev, REG_RXDMA_AGG_PG_TH, val16);
}

static void rtw_usb_dynamic_rx_agg_v2(struct rtw_dev *rtwdev, bool enable)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	u8 size, timeout;
	u16 val16;

	if (!enable) {
		size = 0x0;
		timeout = 0x1;
	} else if (rtwusb->udev->speed == USB_SPEED_SUPER) {
		size = 0x6;
		timeout = 0x1a;
	} else {
		size = 0x5;
		timeout = 0x20;
	}

	val16 = u16_encode_bits(size, BIT_RXDMA_AGG_PG_TH) |
		u16_encode_bits(timeout, BIT_DMA_AGG_TO_V1);

	rtw_write16(rtwdev, REG_RXDMA_AGG_PG_TH, val16);
	rtw_write8_set(rtwdev, REG_TXDMA_PQ_MAP, BIT_RXDMA_AGG_EN);
}

static void rtw_usb_dynamic_rx_agg(struct rtw_dev *rtwdev, bool enable)
{
	switch (rtwdev->chip->id) {
	case RTW_CHIP_TYPE_8822C:
	case RTW_CHIP_TYPE_8822B:
	case RTW_CHIP_TYPE_8821C:
	case RTW_CHIP_TYPE_8814A:
		rtw_usb_dynamic_rx_agg_v1(rtwdev, enable);
		break;
	case RTW_CHIP_TYPE_8821A:
	case RTW_CHIP_TYPE_8812A:
		rtw_usb_dynamic_rx_agg_v2(rtwdev, enable);
		break;
	case RTW_CHIP_TYPE_8723D:
		/* Doesn't like aggregation. */
		break;
	case RTW_CHIP_TYPE_8703B:
		/* Likely not found in USB devices. */
		break;
	}
}

static const struct rtw_hci_ops rtw_usb_ops = {
	.tx_write = rtw_usb_tx_write,
	.tx_kick_off = rtw_usb_tx_kick_off,
	.flush_queues = rtw_usb_flush_queues,
	.has_pending_tx = rtw_usb_has_pending_tx,
	.setup = rtw_usb_setup,
	.start = rtw_usb_start,
	.stop = rtw_usb_stop,
	.deep_ps = rtw_usb_deep_ps,
	.link_ps = rtw_usb_link_ps,
	.interface_cfg = rtw_usb_interface_cfg,
	.dynamic_rx_agg = rtw_usb_dynamic_rx_agg,
	.write_firmware_page = rtw_usb_write_firmware_page,

	.write8  = rtw_usb_write8,
	.write16 = rtw_usb_write16,
	.write32 = rtw_usb_write32,
	.read8	= rtw_usb_read8,
	.read16 = rtw_usb_read16,
	.read32 = rtw_usb_read32,

	.write_data_rsvd_page = rtw_usb_write_data_rsvd_page,
	.write_data_h2c = rtw_usb_write_data_h2c,
};

static int rtw_usb_init_rx(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct sk_buff *rx_skb;
	int i;

	rtwusb->rxwq = alloc_workqueue("rtw88_usb: rx wq", WQ_BH | WQ_PERCPU,
				       0);
	if (!rtwusb->rxwq) {
		rtw_err(rtwdev, "failed to create RX work queue\n");
		return -ENOMEM;
	}

	mutex_init(&rtwusb->rx_ep_mutex);
	init_usb_anchor(&rtwusb->rx_anchor);
	atomic_set(&rtwusb->rx_io_err, 0);
	atomic_set(&rtwusb->rx_proto_err, 0);
	skb_queue_head_init(&rtwusb->rx_queue);
	skb_queue_head_init(&rtwusb->rx_free_queue);

	INIT_WORK(&rtwusb->rx_work, rtw_usb_rx_handler);
	INIT_DELAYED_WORK(&rtwusb->rx_recovery_work, rtw_usb_rx_recovery_work);

	for (i = 0; i < RTW_USB_RX_SKB_NUM; i++) {
		rx_skb = alloc_skb(RTW_USB_MAX_RECVBUF_SZ, GFP_KERNEL);
		if (rx_skb)
			skb_queue_tail(&rtwusb->rx_free_queue, rx_skb);
	}

	return 0;
}

static void rtw_usb_setup_rx(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	int i;

	mutex_lock(&rtwusb->rx_ep_mutex);
	for (i = 0; i < RTW_USB_RXCB_NUM; i++) {
		struct rx_usb_ctrl_block *rxcb = &rtwusb->rx_cb[i];

		rtw_usb_rx_resubmit(rtwusb, rxcb, GFP_KERNEL);
	}
	mutex_unlock(&rtwusb->rx_ep_mutex);
}

static void rtw_usb_deinit_rx(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);

	set_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags);
	/* Ensure concurrent RX paths observe STOPPED before canceling */
	smp_mb__after_atomic();
	rtw_usb_cancel_rx_bufs(rtwusb);
	cancel_delayed_work_sync(&rtwusb->rx_recovery_work);

	skb_queue_purge(&rtwusb->rx_queue);

	destroy_workqueue(rtwusb->rxwq);

	skb_queue_purge(&rtwusb->rx_free_queue);
	mutex_destroy(&rtwusb->rx_ep_mutex);
}

static int rtw_usb_init_tx(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	int i;

	rtwusb->txwq = create_singlethread_workqueue("rtw88_usb: tx wq");
	if (!rtwusb->txwq) {
		rtw_err(rtwdev, "failed to create TX work queue\n");
		return -ENOMEM;
	}

	mutex_init(&rtwusb->tx_ep_mutex);
	spin_lock_init(&rtwusb->tx_recovery_lock);
	init_usb_anchor(&rtwusb->ctrl_tx_anchor);

	for (i = 0; i < ARRAY_SIZE(rtwusb->tx_queue); i++) {
		skb_queue_head_init(&rtwusb->tx_queue[i]);
		init_usb_anchor(&rtwusb->tx_anchor[i]);
		atomic_set(&rtwusb->tx_io_err[i], 0);
		atomic_set(&rtwusb->tx_halt_cnt[i], 0);
		atomic_set(&rtwusb->tx_inflight[i], 0);
	}

	INIT_DELAYED_WORK(&rtwusb->tx_work, rtw_usb_tx_handler);
	INIT_DELAYED_WORK(&rtwusb->tx_recovery_work, rtw_usb_tx_recovery_work);
	set_bit(RTW_USB_FLAG_TX_STOPPING, &rtwusb->flags);

	return 0;
}

static void rtw_usb_cancel_tx_bufs(struct rtw_usb *rtwusb)
{
	int i;

	mutex_lock(&rtwusb->tx_ep_mutex);
	for (i = 0; i < RTW_USB_EP_MAX; i++)
		usb_poison_anchored_urbs(&rtwusb->tx_anchor[i]);
	usb_poison_anchored_urbs(&rtwusb->ctrl_tx_anchor);
	mutex_unlock(&rtwusb->tx_ep_mutex);
}

static void rtw_usb_deinit_tx(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);

	set_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags);
	/* Ensure TX paths observe STOPPED before canceling work */
	smp_mb__after_atomic();
	cancel_work_sync(&rtwdev->tx_work);
	cancel_delayed_work_sync(&rtwusb->tx_recovery_work);
	cancel_delayed_work_sync(&rtwusb->tx_work);
	rtw_usb_cancel_tx_bufs(rtwusb);
	cancel_delayed_work_sync(&rtwusb->tx_recovery_work);
	destroy_workqueue(rtwusb->txwq);
	rtw_usb_tx_queue_purge(rtwusb);
	mutex_destroy(&rtwusb->tx_ep_mutex);
}

static int rtw_usb_intf_init(struct rtw_dev *rtwdev,
			     struct usb_interface *intf)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	struct usb_device *udev = interface_to_usbdev(intf);
	int ret;

	rtwusb->udev = udev;
	ret = rtw_usb_parse(rtwdev, intf);
	if (ret)
		return ret;

	rtwusb->usb_data = kcalloc(RTW_USB_MAX_RXTX_COUNT, sizeof(u32),
				   GFP_KERNEL);
	if (!rtwusb->usb_data)
		return -ENOMEM;

	usb_set_intfdata(intf, rtwdev->hw);

	SET_IEEE80211_DEV(rtwdev->hw, &intf->dev);
	spin_lock_init(&rtwusb->usb_lock);

	return 0;
}

static void rtw_usb_intf_deinit(struct rtw_dev *rtwdev,
				struct usb_interface *intf)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);

	kfree(rtwusb->usb_data);
	usb_set_intfdata(intf, NULL);
}

static int rtw_usb_switch_mode_old(struct rtw_dev *rtwdev)
{
	struct rtw_usb *rtwusb = rtw_get_usb_priv(rtwdev);
	enum usb_device_speed cur_speed = rtwusb->udev->speed;
	u8 hci_opt;

	if (cur_speed == USB_SPEED_HIGH) {
		hci_opt = rtw_read8(rtwdev, REG_HCI_OPT_CTRL);

		if ((hci_opt & (BIT(2) | BIT(3))) != BIT(3)) {
			rtw_write8(rtwdev, REG_HCI_OPT_CTRL, 0x8);
			rtw_write8(rtwdev, REG_SYS_SDIO_CTRL, 0x2);
			rtw_write8(rtwdev, REG_ACLK_MON, 0x1);
			rtw_write8(rtwdev, 0x3d, 0x3);
			/* usb disconnect */
			rtw_write8(rtwdev, REG_SYS_PW_CTRL + 1, 0x80);
			return 1;
		}
	} else if (cur_speed == USB_SPEED_SUPER) {
		rtw_write8_clr(rtwdev, REG_SYS_SDIO_CTRL, BIT(1));
		rtw_write8_clr(rtwdev, REG_ACLK_MON, BIT(0));
	}

	return 0;
}

static int rtw_usb_switch_mode_new(struct rtw_dev *rtwdev)
{
	enum usb_device_speed cur_speed;
	u8 id = rtwdev->chip->id;
	bool can_switch;
	u32 pad_ctrl2;

	if (rtw_read8(rtwdev, REG_SYS_CFG2 + 3) == 0x20)
		cur_speed = USB_SPEED_SUPER;
	else
		cur_speed = USB_SPEED_HIGH;

	if (cur_speed == USB_SPEED_SUPER)
		return 0;

	pad_ctrl2 = rtw_read32(rtwdev, REG_PAD_CTRL2);

	can_switch = !!(pad_ctrl2 & (BIT_MASK_USB23_SW_MODE_V1 |
				     BIT_USB3_USB2_TRANSITION));

	if (!can_switch) {
		rtw_dbg(rtwdev, RTW_DBG_USB,
			"Switching to USB 3 mode unsupported by the chip\n");
		return 0;
	}

	/* At this point cur_speed is USB_SPEED_HIGH. If we already tried
	 * to switch don't try again - it's a USB 2 port.
	 */
	if (u32_get_bits(pad_ctrl2, BIT_MASK_USB23_SW_MODE_V1) == BIT_USB_MODE_U3)
		return 0;

	/* Enable IO wrapper timeout */
	if (id == RTW_CHIP_TYPE_8822B || id == RTW_CHIP_TYPE_8821C)
		rtw_write8_clr(rtwdev, REG_SW_MDIO + 3, BIT(0));

	u32p_replace_bits(&pad_ctrl2, BIT_USB_MODE_U3, BIT_MASK_USB23_SW_MODE_V1);
	pad_ctrl2 |= BIT_RSM_EN_V1;

	rtw_write32(rtwdev, REG_PAD_CTRL2, pad_ctrl2);
	rtw_write8(rtwdev, REG_PAD_CTRL2 + 1, 4);

	rtw_write16_set(rtwdev, REG_SYS_PW_CTRL, BIT_APFM_OFFMAC);
	usleep_range(1000, 1001);
	rtw_write32_set(rtwdev, REG_PAD_CTRL2, BIT_NO_PDN_CHIPOFF_V1);

	return 1;
}

static bool rtw_usb3_chip_old(u8 chip_id)
{
	return chip_id == RTW_CHIP_TYPE_8812A ||
	       chip_id == RTW_CHIP_TYPE_8814A;
}

static bool rtw_usb3_chip_new(u8 chip_id)
{
	return chip_id == RTW_CHIP_TYPE_8822C ||
	       chip_id == RTW_CHIP_TYPE_8822B;
}

static int rtw_usb_switch_mode(struct rtw_dev *rtwdev)
{
	u8 id = rtwdev->chip->id;
	int ret;

	if (!rtw_usb3_chip_new(id) && !rtw_usb3_chip_old(id))
		return 0;

	if (!rtwdev->efuse.usb_mode_switch) {
		rtw_dbg(rtwdev, RTW_DBG_USB,
			"Switching to USB 3 mode disabled by chip's efuse\n");
		return 0;
	}

	if (!rtw_switch_usb_mode) {
		rtw_dbg(rtwdev, RTW_DBG_USB,
			"Switching to USB 3 mode disabled by module parameter\n");
		return 0;
	}

	set_bit(RTW_FLAG_SWITCHING_USB_MODE, rtwdev->flags);

	if (rtw_usb3_chip_old(id))
		ret = rtw_usb_switch_mode_old(rtwdev);
	else
		ret = rtw_usb_switch_mode_new(rtwdev);

	clear_bit(RTW_FLAG_SWITCHING_USB_MODE, rtwdev->flags);

	return ret;
}

#define USB_REG_PAGE	0xf4
#define USB_PHY_PAGE0	0x9b
#define USB_PHY_PAGE1	0xbb

static void rtw_usb_phy_write(struct rtw_dev *rtwdev, u8 addr, u16 data,
			      enum usb_device_speed speed)
{
	if (speed == USB_SPEED_SUPER) {
		rtw_write8(rtwdev, REG_USB3_PHY_DAT_L, data & 0xff);
		rtw_write8(rtwdev, REG_USB3_PHY_DAT_H, data >> 8);
		rtw_write8(rtwdev, REG_USB3_PHY_ADR, addr | BIT_USB3_PHY_ADR_WR);
	} else if (speed == USB_SPEED_HIGH) {
		rtw_write8(rtwdev, REG_USB2_PHY_DAT, data);
		rtw_write8(rtwdev, REG_USB2_PHY_ADR, addr);
		rtw_write8(rtwdev, REG_USB2_PHY_CMD, BIT_USB2_PHY_CMD_TRG);
	}
}

static void rtw_usb_page_switch(struct rtw_dev *rtwdev,
				enum usb_device_speed speed, u8 page)
{
	if (speed == USB_SPEED_SUPER)
		return;

	rtw_usb_phy_write(rtwdev, USB_REG_PAGE, page, speed);
}

static void rtw_usb_phy_cfg(struct rtw_dev *rtwdev,
			    enum usb_device_speed speed)
{
	const struct rtw_intf_phy_para *para = NULL;
	u16 offset;

	if (!rtwdev->chip->intf_table)
		return;

	if (speed == USB_SPEED_SUPER)
		para = rtwdev->chip->intf_table->usb3_para;
	else if (speed == USB_SPEED_HIGH)
		para = rtwdev->chip->intf_table->usb2_para;

	if (!para)
		return;

	for ( ; para->offset != 0xffff; para++) {
		if (!(para->cut_mask & BIT(rtwdev->hal.cut_version)))
			continue;

		offset = para->offset;

		if (para->ip_sel == RTW_IP_SEL_MAC) {
			rtw_write8(rtwdev, offset, para->value);
		} else {
			if (offset > 0x100)
				rtw_usb_page_switch(rtwdev, speed, USB_PHY_PAGE1);
			else
				rtw_usb_page_switch(rtwdev, speed, USB_PHY_PAGE0);

			offset &= 0xff;

			rtw_usb_phy_write(rtwdev, offset, para->value, speed);
		}
	}
}

int rtw_usb_probe(struct usb_interface *intf, const struct rtw_chip_info *info)
{
	struct rtw_dev *rtwdev;
	struct ieee80211_hw *hw;
	struct rtw_usb *rtwusb;
	int drv_data_size;
	int ret;

	drv_data_size = sizeof(struct rtw_dev) + sizeof(struct rtw_usb);
	hw = ieee80211_alloc_hw(drv_data_size, &rtw_ops);
	if (!hw)
		return -ENOMEM;

	rtwdev = hw->priv;
	rtwdev->hw = hw;
	rtwdev->dev = &intf->dev;
	rtwdev->chip = info;
	rtwdev->hci.ops = &rtw_usb_ops;
	rtwdev->hci.type = RTW_HCI_TYPE_USB;

	rtwusb = rtw_get_usb_priv(rtwdev);
	rtwusb->rtwdev = rtwdev;

	ret = rtw_usb_alloc_rx_bufs(rtwusb);
	if (ret)
		goto err_release_hw;

	ret = rtw_core_init(rtwdev);
	if (ret)
		goto err_free_rx_bufs;

	ret = rtw_usb_intf_init(rtwdev, intf);
	if (ret) {
		rtw_err(rtwdev, "failed to init USB interface\n");
		goto err_deinit_core;
	}

	ret = rtw_usb_init_tx(rtwdev);
	if (ret) {
		rtw_err(rtwdev, "failed to init USB TX\n");
		goto err_destroy_usb;
	}

	ret = rtw_usb_init_rx(rtwdev);
	if (ret) {
		rtw_err(rtwdev, "failed to init USB RX\n");
		goto err_destroy_txwq;
	}

	if (rtwdev->chip->id == RTW_CHIP_TYPE_8822B &&
	    rtwusb->udev->speed >= USB_SPEED_SUPER &&
	    rtwusb->udev->lpm_capable) {
		if (!usb_unlocked_disable_lpm(rtwusb->udev))
			rtwusb->lpm_disabled = true;
		else
			rtw_warn(rtwdev, "failed to disable USB 3.0 LPM\n");
	}

	ret = rtw_chip_info_setup(rtwdev);
	if (ret) {
		rtw_err(rtwdev, "failed to setup chip information\n");
		goto err_enable_lpm;
	}

	rtw_usb_phy_cfg(rtwdev, USB_SPEED_HIGH);
	rtw_usb_phy_cfg(rtwdev, USB_SPEED_SUPER);

	ret = rtw_usb_switch_mode(rtwdev);
	if (ret) {
		/* Not a fail, but we do need to skip rtw_register_hw. */
		rtw_dbg(rtwdev, RTW_DBG_USB, "switching to USB 3 mode\n");
		ret = 0;
		goto err_enable_lpm;
	}

	ret = rtw_register_hw(rtwdev, rtwdev->hw);
	if (ret) {
		rtw_err(rtwdev, "failed to register hw\n");
		goto err_enable_lpm;
	}

	rtw_usb_setup_rx(rtwdev);

	return 0;

err_enable_lpm:
	if (rtwusb->lpm_disabled) {
		usb_unlocked_enable_lpm(rtwusb->udev);
		rtwusb->lpm_disabled = false;
	}

	rtw_usb_deinit_rx(rtwdev);

err_destroy_txwq:
	rtw_usb_deinit_tx(rtwdev);

err_destroy_usb:
	rtw_usb_intf_deinit(rtwdev, intf);

err_deinit_core:
	rtw_core_deinit(rtwdev);

err_free_rx_bufs:
	rtw_usb_free_rx_bufs(rtwusb);

err_release_hw:
	ieee80211_free_hw(hw);

	return ret;
}
EXPORT_SYMBOL(rtw_usb_probe);

void rtw_usb_disconnect(struct usb_interface *intf)
{
	struct ieee80211_hw *hw = usb_get_intfdata(intf);
	struct rtw_dev *rtwdev;
	struct rtw_usb *rtwusb;

	if (!hw)
		return;

	rtwdev = hw->priv;
	rtwusb = rtw_get_usb_priv(rtwdev);

	set_bit(RTW_USB_FLAG_STOPPED, &rtwusb->flags);
	/* Ensure concurrent TX/RX paths observe STOPPED before canceling */
	smp_mb__after_atomic();
	rtw_usb_cancel_rx_bufs(rtwusb);
	cancel_delayed_work_sync(&rtwusb->rx_recovery_work);
	cancel_work_sync(&rtwusb->rx_work);
	cancel_delayed_work_sync(&rtwusb->tx_recovery_work);
	cancel_delayed_work_sync(&rtwusb->tx_work);
	rtw_usb_cancel_tx_bufs(rtwusb);
	cancel_delayed_work_sync(&rtwusb->tx_recovery_work);

	rtw_unregister_hw(rtwdev, hw);
	cancel_work_sync(&rtwdev->tx_work);
	rtw_usb_deinit_tx(rtwdev);
	rtw_usb_deinit_rx(rtwdev);

	if (rtwusb->lpm_disabled) {
		usb_unlocked_enable_lpm(rtwusb->udev);
		rtwusb->lpm_disabled = false;
	}

	if (rtwusb->udev->state != USB_STATE_NOTATTACHED)
		usb_reset_device(rtwusb->udev);

	rtw_usb_free_rx_bufs(rtwusb);

	rtw_usb_intf_deinit(rtwdev, intf);
	rtw_core_deinit(rtwdev);
	ieee80211_free_hw(hw);
}
EXPORT_SYMBOL(rtw_usb_disconnect);

MODULE_AUTHOR("Realtek Corporation");
MODULE_DESCRIPTION("Realtek USB 802.11ac wireless driver");
MODULE_LICENSE("Dual BSD/GPL");
