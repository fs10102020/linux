/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/* Copyright(c) 2018-2019  Realtek Corporation
 */

#ifndef __RTW_USB_H_
#define __RTW_USB_H_

#define FW_8192C_START_ADDRESS		0x1000
#define FW_8192C_END_ADDRESS		0x5fff

#define RTW_USB_MAX_RXTX_COUNT		128
#define RTW_USB_VENQT_MAX_BUF_SIZE	254
#define MAX_USBCTRL_VENDORREQ_TIMES	10

#define RTW_USB_CMD_READ		0xc0
#define RTW_USB_CMD_WRITE		0x40
#define RTW_USB_CMD_REQ			0x05

#define RTW_USB_VENQT_CMD_IDX		0x00

#define RTW_USB_TX_SEL_HQ		BIT(0)
#define RTW_USB_TX_SEL_LQ		BIT(1)
#define RTW_USB_TX_SEL_NQ		BIT(2)
#define RTW_USB_TX_SEL_EQ		BIT(3)

#define RTW_USB_BULK_IN_ADDR		0x80
#define RTW_USB_INT_IN_ADDR		0x81

#define RTW_USB_HW_QUEUE_ENTRY		8

#define RTW_USB_PACKET_OFFSET_SZ	8
#define RTW_USB_MAX_XMITBUF_SZ		(1024 * 20)
#define RTW_USB_MAX_RECVBUF_SZ		32768

#define RTW_USB_RECVBUFF_ALIGN_SZ	8

#define RTW_USB_RXAGG_SIZE		6
#define RTW_USB_RXAGG_TIMEOUT		10

#define RTW_USB_RXCB_NUM		8
#define RTW_USB_RX_SKB_NUM		16
#define RTW_USB_MAX_RX_IO_ERR		16
#define RTW_USB_RX_PROTO_HALT_TH	2
#define RTW_USB_RX_RETRY_DELAY_MS	10
#define RTW_USB_RX_RETRY_MAX_DELAY_MS	320
#define RTW_USB_RX_RETRY_CAP_DELAY_MS	2000
#define RTW_USB_MAX_TX_IO_ERR		3
#define RTW_USB_MAX_TX_HALT_RETRIES	8
#define RTW_USB_TX_RETRY_DELAY_MS	10
#define RTW_USB_TX_RETRY_MAX_DELAY_MS	320
#define RTW_USB_FLUSH_TIMEOUT_MS	200
#define RTW_USB_TX_QUEUE_HIWATER	128
#define RTW_USB_TX_QUEUE_LOWATER	64
#define RTW_USB_TX_NON_AC_QUEUE_MAX	256

#define RTW_USB_EP_MAX			4

#define TX_DESC_QSEL_MAX		20

#define RTW_USB_VENDOR_ID_REALTEK	0x0bda

static inline struct rtw_usb *rtw_get_usb_priv(struct rtw_dev *rtwdev)
{
	return (struct rtw_usb *)rtwdev->priv;
}

enum rtw_usb_flags {
	RTW_USB_FLAG_STOPPED,
	RTW_USB_FLAG_TX_STOPPING,
	RTW_USB_FLAG_RX_CLEAR_HALT,
	RTW_USB_FLAG_RX_ERR_WAVE,
	RTW_USB_FLAG_RX_PROTO_WAVE,
};

struct rx_usb_ctrl_block {
	struct rtw_dev *rtwdev;
	struct urb *rx_urb;
	struct sk_buff *rx_skb;
	u8 idx;
};

struct rtw_usb_tx_data {
	u8 sn;
	bool drv_frame;
};

struct rtw_usb {
	struct rtw_dev *rtwdev;
	struct usb_device *udev;

	/* protects usb_data_index */
	spinlock_t usb_lock;
	__le32 *usb_data;
	unsigned int usb_data_index;

	u8 pipe_interrupt;
	u8 pipe_in;
	u8 out_ep[RTW_USB_EP_MAX];
	int qsel_to_ep[TX_DESC_QSEL_MAX];

	struct workqueue_struct *txwq, *rxwq;

	struct sk_buff_head tx_queue[RTW_USB_EP_MAX];
	struct usb_anchor tx_anchor[RTW_USB_EP_MAX];
	struct usb_anchor ctrl_tx_anchor;
	struct delayed_work tx_work;
	struct delayed_work tx_recovery_work;
	/* serializes tx_anchor poison/unpoison across recovery, flush, disconnect */
	struct mutex tx_ep_mutex;
	/* protects tx_halt_mask, tx_retry_at, tx_recovery_armed, tx_recovery_at */
	spinlock_t tx_recovery_lock;
	DECLARE_BITMAP(tx_halt_mask, RTW_USB_EP_MAX);
	DECLARE_BITMAP(tx_pause_mask, RTW_USB_EP_MAX);
	unsigned long tx_retry_at[RTW_USB_EP_MAX];
	unsigned long tx_recovery_at;
	bool tx_recovery_armed;
	atomic_t tx_io_err[RTW_USB_EP_MAX];
	atomic_t tx_halt_cnt[RTW_USB_EP_MAX];
	/* in-flight TX frames (not URBs) per endpoint */
	atomic_t tx_inflight[RTW_USB_EP_MAX];
	/* protected by tx_queue[ep].lock */
	u32 tx_drop_queues[RTW_USB_EP_MAX];
	bool tx_drop_all[RTW_USB_EP_MAX];
	u32 tx_ep_wake_gen[RTW_USB_EP_MAX];
	bool tx_ep_stopped[RTW_USB_EP_MAX];

	struct rx_usb_ctrl_block rx_cb[RTW_USB_RXCB_NUM];
	struct usb_anchor rx_anchor;
	/* serializes rx_anchor poison/unpoison across recovery and disconnect */
	struct mutex rx_ep_mutex;
	struct sk_buff_head rx_queue;
	struct sk_buff_head rx_free_queue;
	struct work_struct rx_work;
	struct delayed_work rx_recovery_work;
	DECLARE_BITMAP(rx_active_mask, RTW_USB_RXCB_NUM);
	DECLARE_BITMAP(rx_retry_mask, RTW_USB_RXCB_NUM);
	atomic_t rx_io_err;
	atomic_t rx_proto_err;
	unsigned long flags;
	bool lpm_disabled;
};

static inline struct rtw_usb_tx_data *rtw_usb_get_tx_data(struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

	BUILD_BUG_ON(sizeof(struct rtw_usb_tx_data) >
		     sizeof(info->status.status_driver_data));

	return (struct rtw_usb_tx_data *)info->status.status_driver_data;
}

int rtw_usb_probe(struct usb_interface *intf, const struct rtw_chip_info *info);
void rtw_usb_disconnect(struct usb_interface *intf);

#endif
