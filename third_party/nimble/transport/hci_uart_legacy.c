/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <pbl/bluetooth/hci_uart.h>
#include <pbl/board.h>
#include <pbl/drivers/uart/stm32f4.h>
#include <pbl/kernel/assert.h>
#include <pbl/kernel/delay.h>
#include <pbl/kernel/fatal.h>
#include <pbl/kernel/irq.h>
#include <pbl/kernel/mutex.h>
#include <pbl/kernel/sem.h>
#include <pbl/kernel/thread.h>
#include <pbl/kernel/time.h>
#include <pbl/kernel/work.h>
#include <pbl/logging/logging.h>
#include <pbl/task_wdt/task_wdt.h>
#include <pbl/util/math.h>
#ifdef CONFIG_BT_CONTROLLER_DA1468X
#include <pbl/drivers/bluetooth/da1468x.h>
#include <pbl/drivers/rtc.h>
#include <pbl/soc/stm32/sleep.h>

#include <host/ble_hs.h>
#endif
#ifdef CONFIG_BT_CONTROLLER_CC2564
#include <pbl/bluetooth/le_crypto.h>
#include <pbl/drivers/bluetooth/cc2564.h>
#include <pbl/settings/settings.h>
#include <pbl/drivers/rtc.h>
#include <pbl/soc/stm32/sleep.h>

#include <host/ble_gap.h>
#include <host/ble_gatt.h>
#include <host/ble_hs.h>
#include <host/ble_hs_hci.h>
#include <host/ble_store.h>
#ifdef CONFIG_BT_PRF_STORE_IMPORT_STOCK_V2
#include <pbl/bluetooth/prf_store.h>
#endif
#endif
#include <kernel/pebble_tasks.h>

// clang-format off
#include <os/os_mbuf.h>
// clang-format on
#include <nimble/hci_common.h>
#include <nimble/transport.h>
#include <nimble/transport/hci_h4.h>
#include <nimble/transport_impl.h>
#include <os/endian.h>

#if defined(CONFIG_BT_CONTROLLER_DA1468X) || defined(CONFIG_BT_CONTROLLER_CC2564)
// Controller reboots and forced sends belong in the flash log; NimBLE's own logging is too noisy.
PBL_LOG_MODULE_DECLARE(bt, CONFIG_BT_LOG_LEVEL);
#else
PBL_LOG_MODULE_DECLARE(nimble, CONFIG_NIMBLE_LOG_LEVEL);
#endif

// Controllers that only take a static random address as their own (NimBLE
// will not set a resolvable private one either): the transport puts the
// pinned resolvable private address in instead.
#if defined(CONFIG_BT_CONTROLLER_DA1468X) || defined(CONFIG_BT_CONTROLLER_CC2564)
#define HCI_UART_PINNED_RPA 1
#endif

// Boards with split RX/TX UARTs define BT_HCI_USART_TX; BT_HCI_USART receives.
#ifndef BT_HCI_USART_TX
#define BT_HCI_USART_TX BT_HCI_USART
#endif

#define RX_RING_SIZE     1024U
#define EVT_POOL_POLL_MS 5U

static struct pbl_thread s_hci_thread;
PBL_THREAD_STACK_DEFINE(s_hci_task_stack, CONFIG_NIMBLE_HCI_THREAD_STACK_SIZE);
static PBL_SEM_DEFINE(s_rx_ready, 0, 1);
static PBL_SEM_DEFINE(s_acl_pool_avail, 0, 1);
static PBL_MUTEX_DEFINE(s_tx_mutex);
static struct hci_h4_sm s_hci_h4sm;

// Filled by the UART ISR, drained by the HCI task.
static uint8_t s_rx_ring[RX_RING_SIZE];
static volatile uint32_t s_rx_head;
static volatile uint32_t s_rx_tail;
static volatile bool s_rx_paused;

// Set once the controller can take HCI traffic (or never will).
static volatile enum {
  ControllerStatePending,
  ControllerStateReady,
  ControllerStateFailed,
} s_controller_state;

// The last command sent and the last command answered, for diagnostics.
static volatile uint16_t s_last_cmd;
static volatile uint16_t s_last_reply_cmd;
static volatile uint8_t s_last_reply_status;
static volatile uint32_t s_num_evts;
static volatile uint16_t s_last_fail_cmd;
static volatile uint8_t s_last_fail_status;
// ACL packets sent and completed as the controller reports them, and the
// length of the last command reply, to tell which check a host reset tripped.
static volatile uint32_t s_acl_tx;
#ifdef CONFIG_BT_CONTROLLER_DA1468X
// The UART has no flow control: count bytes lost to receive overruns.
static volatile uint32_t s_rx_overruns;
// Times the receive ring filled and CTS held the controller off.
static volatile uint32_t s_rx_pauses;
// Writes forced on a held RTS since the controller last sent anything.
static volatile uint32_t s_tx_stalls;
#define TX_STALLS_MAX 2U
#endif
static volatile uint32_t s_acl_completed;
static volatile uint32_t s_acl_rx;
static volatile uint64_t s_last_acl_ticks;
static volatile uint64_t s_last_acl_tx_ticks;
static volatile uint64_t s_last_acl_done_ticks;
#ifdef CONFIG_BT_CONTROLLER_CC2564
// Bytes received with an overrun or framing error: each may lose a packet.
static volatile uint32_t s_rx_errors;
#endif
static volatile uint8_t s_last_reply_len;
static char s_reset_snapshot[32];

#ifdef CONFIG_BT_CONTROLLER_DIAGNOSTICS
// SMP opcodes seen on the link, oldest first: '<' received, '>' sent, then the
// opcode in hex, for Pairing Failed its reason, and for Pairing Request and
// Response the IO capability and the AuthReq byte (bit 2 MITM, bit 3 SC).
#define SMP_TRACE_LEN    40U
#define L2CAP_CID_SMP    0x0006U
#define SMP_OP_PAIR_REQ  0x01U
#define SMP_OP_PAIR_RSP  0x02U
#define SMP_OP_PAIR_FAIL 0x05U

static char s_smp_trace[SMP_TRACE_LEN + 1];

static void prv_trace_append(const char *entry) {
  pbl_irq_lock();
  size_t len = strlen(s_smp_trace);
  const size_t add = strlen(entry);
  if (len + add > SMP_TRACE_LEN) {
    // Keep the newest entries.
    const size_t drop = len + add - SMP_TRACE_LEN;
    memmove(s_smp_trace, &s_smp_trace[drop], len - drop + 1U);
    len -= drop;
  }
  memcpy(&s_smp_trace[len], entry, add + 1U);
  pbl_irq_unlock();
}

// After an SMP PDU is sent, mark the next few completed packets with '+', to
// show whether the controller got it on air.
#define SMP_TRACE_COMPLETIONS 4U
static volatile uint8_t s_smp_completions_left;

static void prv_note_completed(uint16_t count) {
  while (count-- > 0U && s_smp_completions_left > 0U) {
    s_smp_completions_left--;
    prv_trace_append("+");
  }
}

static void prv_note_smp(char dir, struct os_mbuf *om) {
  // ACL header (handle + flags, length), L2CAP header (length, CID), opcode, reason
  uint8_t hdr[10];

  if (os_mbuf_copydata(om, 0, 9, hdr) != 0) {
    return;
  }
  // Only the first fragment of an L2CAP PDU carries its header.
  if (((hdr[1] >> 4) & 0x3U) == 0x1U) {
    return;
  }
  if ((hdr[6] | (hdr[7] << 8)) != L2CAP_CID_SMP) {
    return;
  }

  static const char hex[] = "0123456789abcdef";
  char entry[6] = {dir, hex[hdr[8] & 0xfU], '\0', '\0', '\0', '\0'};
  uint8_t params[3];
  if (hdr[8] == SMP_OP_PAIR_FAIL && os_mbuf_copydata(om, 9, 1, &hdr[9]) == 0) {
    entry[2] = hex[hdr[9] & 0xfU];
  } else if ((hdr[8] == SMP_OP_PAIR_REQ || hdr[8] == SMP_OP_PAIR_RSP) &&
             os_mbuf_copydata(om, 9, sizeof(params), params) == 0) {
    // IO capability, then AuthReq (params[1] is the OOB flag).
    entry[2] = hex[params[0] & 0xfU];
    entry[3] = hex[params[2] >> 4];
    entry[4] = hex[params[2] & 0xfU];
  }
  prv_trace_append(entry);
  if (dir == '>') {
    s_smp_completions_left = SMP_TRACE_COMPLETIONS;
  }
}

const char *pbl_bt_hci_uart_smp_trace(void) {
  return s_smp_trace;
}
#else
static inline void prv_trace_append(const char *entry) {
}
static inline void prv_note_completed(uint16_t count) {
}
static inline void prv_note_smp(char dir, struct os_mbuf *om) {
}
#endif

#ifdef CONFIG_BT_CONTROLLER_DA1468X
// The DA1468x controller reports more completed ACL packets than were sent
// (seen during pairing), which NimBLE takes as a broken controller and resets
// the host, dropping the link. Track what is outstanding per connection and
// clamp what the controller reports to it.
#define ACL_TRACK_CONNS 4U

static struct {
  bool used;
  uint16_t handle;
  uint16_t outstanding;
} s_acl_track[ACL_TRACK_CONNS];
static volatile uint32_t s_acl_clamped;

// Over the air an LE ACL PDU carries at most 27 bytes without data length
// extension. The controller completes larger HCI ACL packets once per LL
// fragment, which shows as over-reported completed packets, and pairing
// stalls right after the 69-byte SMP public key. Make the host fragment to
// the LL size instead.
#define LE_ACL_MAX_LEN 27U
static uint16_t s_le_acl_len_reported;

static void prv_clamp_le_buffer_size(struct ble_hci_ev *ev) {
  // Command Complete: num_cmds, opcode, status, LE ACL data packet length, ...
  if (ev->length < 6U || ev->data[3] != 0U) {
    return;
  }
  const uint16_t opcode = ev->data[1] | (ev->data[2] << 8);
  if (opcode != BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_RD_BUF_SIZE) &&
      opcode != BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_RD_BUF_SIZE_V2)) {
    return;
  }
  s_le_acl_len_reported = ev->data[4] | (ev->data[5] << 8);
  if (s_le_acl_len_reported > LE_ACL_MAX_LEN) {
    ev->data[4] = LE_ACL_MAX_LEN;
    ev->data[5] = 0U;
  }
}

static void prv_acl_track_sent(uint16_t handle) {
  pbl_irq_lock();
  size_t free_slot = ACL_TRACK_CONNS;
  for (size_t i = 0; i < ACL_TRACK_CONNS; i++) {
    if (s_acl_track[i].used && s_acl_track[i].handle == handle) {
      s_acl_track[i].outstanding++;
      pbl_irq_unlock();
      return;
    }
    if (!s_acl_track[i].used && free_slot == ACL_TRACK_CONNS) {
      free_slot = i;
    }
  }
  if (free_slot < ACL_TRACK_CONNS) {
    s_acl_track[free_slot].used = true;
    s_acl_track[free_slot].handle = handle;
    s_acl_track[free_slot].outstanding = 1U;
  }
  pbl_irq_unlock();
}

static uint16_t prv_acl_track_completed(uint16_t handle, uint16_t count) {
  pbl_irq_lock();
  for (size_t i = 0; i < ACL_TRACK_CONNS; i++) {
    if (s_acl_track[i].used && s_acl_track[i].handle == handle) {
      if (count > s_acl_track[i].outstanding) {
        count = s_acl_track[i].outstanding;
        s_acl_clamped++;
      }
      s_acl_track[i].outstanding -= count;
      pbl_irq_unlock();
      return count;
    }
  }
  pbl_irq_unlock();
  // Nothing was sent on this connection since it was tracked.
  if (count > 0U) {
    s_acl_clamped++;
  }
  return 0U;
}

static void prv_acl_track_forget(uint16_t handle) {
  pbl_irq_lock();
  for (size_t i = 0; i < ACL_TRACK_CONNS; i++) {
    if (s_acl_track[i].used && s_acl_track[i].handle == handle) {
      s_acl_track[i].used = false;
    }
  }
  pbl_irq_unlock();
}

static void prv_acl_track_reset(void) {
  pbl_irq_lock();
  memset(s_acl_track, 0, sizeof(s_acl_track));
  pbl_irq_unlock();
}
#endif

static struct os_mbuf *prv_alloc_acl_from_ll(void) {
  struct os_mbuf *om;

  // A NULL return is a fatal framing error for the H4 state machine, so wait
  // for the host to free a buffer. The UART backpressures meanwhile.
  for (uint32_t waits = 1U; (om = ble_transport_alloc_acl_from_ll()) == NULL; waits++) {
    (void)pbl_sem_take(&s_acl_pool_avail, PBL_MSEC(100));
    if (waits == 20U) {
      PBL_LOG_ERR("No ACL buffer for 2 s: receiving is stuck");
    }
  }

  return om;
}

static os_error_t prv_acl_put_signal(struct os_mempool_ext *mpe, void *data, void *arg) {
  os_error_t err = os_memblock_put_from_cb(&mpe->mpe_mp, data);
  pbl_sem_give(&s_acl_pool_avail);
  return err;
}

//! The HCI task is waiting for the host to free an event buffer.
static volatile bool s_evt_waiting;

static void *prv_alloc_evt(int discardable) {
  void *buf;

  // The H4 state machine drops a discardable event without a buffer, but takes
  // NULL for any other as a fatal framing error: wait for the host to free one.
  while ((buf = ble_transport_alloc_evt(discardable)) == NULL && !discardable) {
    s_evt_waiting = true;
    pbl_thread_sleep(PBL_MSEC(EVT_POOL_POLL_MS));
  }
  s_evt_waiting = false;

  return buf;
}

static const struct hci_h4_allocators s_hci_h4_allocs_from_ll = {
  .acl = prv_alloc_acl_from_ll,
  .evt = prv_alloc_evt,
};

#ifdef HCI_UART_PINNED_RPA
// Pinned resolvable private address wanted on the air in place of the identity address.
static uint8_t s_local_rpa[6];
static volatile bool s_local_rpa_set;
// Random address last sent, and the one the controller accepted (cleared by HCI Reset).
static uint8_t s_rnd_sent[6];
static uint8_t s_rnd_in_use[6];
static volatile bool s_rnd_in_use_valid;

#define HCI_OP_LE_SET_RANDOM_ADDR BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_SET_RAND_ADDR)
#define HCI_OP_RESET              BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND, BLE_HCI_OCF_CB_RESET)
#define LE_CONN_COMPLETE_LEN      19U
#define LE_ENH_CONN_COMPLETE_LEN  31U
// Offset of the connection interval: the enhanced event inserts the local and peer RPAs here.
#define LE_CONN_COMPLETE_ITVL_OFF 12U

static bool prv_addr_is_rpa(const uint8_t *addr) {
  return (addr[5] & 0xc0U) == 0x40U;
}

//! When the controller uses a resolvable private address set as its random address, it reports
//! no local RPA. Report that address as our local RPA, so NimBLE pairs with the address on the
//! air while keeping the identity address. The legacy LE Connection Complete becomes the enhanced
//! one; the enhanced one, sent when the controller resolved the peer, gets the field filled in.
static void prv_conn_complete_add_local_rpa(struct ble_hci_ev *ev) {
  if (!s_rnd_in_use_valid || !prv_addr_is_rpa(s_rnd_in_use) ||
      ev->opcode != BLE_HCI_EVCODE_LE_META) {
    return;
  }
  uint8_t *rpas = &ev->data[LE_CONN_COMPLETE_ITVL_OFF];
  if (ev->length == LE_CONN_COMPLETE_LEN && ev->data[0] == BLE_HCI_LE_SUBEV_CONN_COMPLETE) {
    const size_t tail_len = LE_CONN_COMPLETE_LEN - LE_CONN_COMPLETE_ITVL_OFF;
    memmove(rpas + 12U, rpas, tail_len);
    memset(rpas + 6U, 0, 6U);
    ev->data[0] = BLE_HCI_LE_SUBEV_ENH_CONN_COMPLETE;
    ev->length = LE_ENH_CONN_COMPLETE_LEN;
  } else if (ev->length != LE_ENH_CONN_COMPLETE_LEN ||
             ev->data[0] != BLE_HCI_LE_SUBEV_ENH_CONN_COMPLETE ||
             memcmp(rpas, (const uint8_t[6]){0}, 6U) != 0) {
    return;
  }
  memcpy(rpas, s_rnd_in_use, 6U);
}

static void prv_note_rnd_addr_reply(struct ble_hci_ev *ev) {
  if (ev->opcode != BLE_HCI_EVCODE_COMMAND_COMPLETE || ev->length < 4U ||
      (ev->data[1] | (ev->data[2] << 8)) != HCI_OP_LE_SET_RANDOM_ADDR || ev->data[3] != 0U) {
    return;
  }
  memcpy(s_rnd_in_use, s_rnd_sent, sizeof(s_rnd_in_use));
  s_rnd_in_use_valid = true;
}
#endif

#ifdef CONFIG_BT_CONTROLLER_CC2564
// The CC2564B is a Bluetooth 4.1 controller: no resolving list (LL privacy)
// and no privacy modes. Answer those commands here instead, and resolve
// peers' resolvable private addresses against the bonded IRKs, reporting a
// resolved connection as the enhanced LE Connection Complete a 4.2
// controller would send. NimBLE then finds the bond as usual.
#define H4_SM_IDLE       0U // HCI_H4_SM_W4_PKT_TYPE in hci_h4.c
#define FAKE_REPLIES_MAX 4U

static uint16_t s_fake_replies[FAKE_REPLIES_MAX];
static volatile uint32_t s_fake_head;
static volatile uint32_t s_fake_tail;

static bool prv_is_ll_privacy_cmd(uint16_t opcode) {
  switch (opcode) {
    case BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_ADD_RESOLV_LIST):
    case BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_RMV_RESOLV_LIST):
    case BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_CLR_RESOLV_LIST):
    case BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_SET_ADDR_RES_EN):
    case BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_SET_RPA_TMO):
    case BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_SET_PRIVACY_MODE):
      return true;
    default:
      return false;
  }
}

//! Queue a successful Command Complete for @p opcode. The host waits for
//! each reply before sending the next command, so the queue stays short.
static bool prv_queue_fake_reply(uint16_t opcode) {
  bool queued = false;
  pbl_irq_lock();
  if (s_fake_head - s_fake_tail < FAKE_REPLIES_MAX) {
    s_fake_replies[s_fake_head % FAKE_REPLIES_MAX] = opcode;
    s_fake_head++;
    queued = true;
  }
  pbl_irq_unlock();
  pbl_sem_give(&s_rx_ready);
  return queued;
}

//! Only between packets, so a fake reply cannot split a real one.
static void prv_send_fake_replies(void) {
  while (s_fake_tail != s_fake_head && s_hci_h4sm.state == H4_SM_IDLE) {
    const uint16_t opcode = s_fake_replies[s_fake_tail % FAKE_REPLIES_MAX];
    s_fake_tail++;
    const uint8_t reply[] = {
      HCI_H4_EVT, BLE_HCI_EVCODE_COMMAND_COMPLETE, 4, 1, opcode & 0xffU, opcode >> 8U, 0,
    };
    hci_h4_sm_rx(&s_hci_h4sm, reply, sizeof(reply));
  }
}

struct ResolveContext {
  const uint8_t *rpa;
  ble_addr_t identity;
  bool found;
};

static int prv_resolve_cb(int obj_type, union ble_store_value *val, void *cookie) {
  struct ResolveContext *ctx = cookie;
  if (val->sec.irk_present && pbl_bt_le_irk_resolves(val->sec.irk, ctx->rpa)) {
    ctx->identity = val->sec.peer_addr;
    ctx->found = true;
    return 1;
  }
  return 0;
}

#ifdef CONFIG_BT_PRF_STORE_IMPORT_STOCK_V2
#define LE_LTK_REQ_LEN 13U

static volatile uint32_t s_legacy_ltk_used;
static volatile uint32_t s_legacy_ltk_mismatch;

//! A bond imported from the stock firmware has its LTK regenerated but not
//! the Rand the phone holds (stock never stored it), so it is stored with
//! Rand 0. When the phone asks for that key, regenerate it from the phone's
//! EDIV and Rand as stock does (DIV = EDIV ^ dm(DHK, Rand), LTK =
//! d1(ER, DIV, 0), with stock's DHK, ER and dm) and, if it is the stored
//! one, stand in Rand 0 so NimBLE finds it. Otherwise leave the request
//! alone: NimBLE declines and the phone pairs again.
static void prv_ltk_req_imported_bond(struct ble_hci_ev *ev) {
  if (ev->opcode != BLE_HCI_EVCODE_LE_META || ev->length != LE_LTK_REQ_LEN ||
      ev->data[0] != BLE_HCI_LE_SUBEV_LT_KEY_REQ) {
    return;
  }
  uint64_t rand = 0;
  for (int i = 0; i < 8; i++) {
    rand |= (uint64_t)ev->data[3 + i] << (8 * i);
  }
  const uint16_t ediv = ev->data[11] | (ev->data[12] << 8);
  if (rand == 0U) {
    return;
  }

  struct ble_store_value_sec our;
  uint8_t dhk[PBL_BT_PRF_STORE_KEY_SIZE];
  uint8_t ir[PBL_BT_PRF_STORE_KEY_SIZE];
  if (!pbl_bt_prf_store_get_pairing(nullptr, &our, nullptr) || !our.ltk_present ||
      our.rand_num != 0U || our.ediv != ediv ||
      !pbl_bt_prf_store_get_root_key(PBL_BT_PRF_STORE_ROOT_KEY_ER, dhk) ||
      !pbl_bt_prf_store_get_root_key(PBL_BT_PRF_STORE_ROOT_KEY_IR, ir)) {
    return;
  }

  uint16_t y;
  uint8_t er[16];
  uint8_t ltk[16];
  if (!pbl_bt_le_dm_stock(dhk, rand, &y) || !pbl_bt_le_d1(ir, 3U, 0U, er) ||
      !pbl_bt_le_d1(er, (uint16_t)(ediv ^ y), 0U, ltk)) {
    return;
  }
  if (memcmp(ltk, our.ltk, sizeof(ltk)) != 0) {
    s_legacy_ltk_mismatch++;
    return;
  }
  memset(&ev->data[3], 0, 8U);
  s_legacy_ltk_used++;
}
#endif

static void prv_conn_complete_resolve_peer(struct ble_hci_ev *ev) {
  if (ev->opcode != BLE_HCI_EVCODE_LE_META || ev->length != LE_CONN_COMPLETE_LEN ||
      ev->data[0] != BLE_HCI_LE_SUBEV_CONN_COMPLETE || ev->data[1] != 0U ||
      ev->data[5] != BLE_ADDR_RANDOM || !prv_addr_is_rpa(&ev->data[6])) {
    return;
  }

  uint8_t rpa[6];
  memcpy(rpa, &ev->data[6], sizeof(rpa));
  struct ResolveContext ctx = {.rpa = rpa};
  ble_store_iterate(BLE_STORE_OBJ_TYPE_PEER_SEC, prv_resolve_cb, &ctx);
  if (!ctx.found) {
    return;
  }

  uint8_t *rpas = &ev->data[LE_CONN_COMPLETE_ITVL_OFF];
  memmove(rpas + 12U, rpas, LE_CONN_COMPLETE_LEN - LE_CONN_COMPLETE_ITVL_OFF);
  memset(rpas, 0, 6U);
  memcpy(rpas + 6U, rpa, sizeof(rpa));
  memcpy(&ev->data[6], ctx.identity.val, sizeof(ctx.identity.val));
  ev->data[5] = (ctx.identity.type == BLE_ADDR_PUBLIC) ? BLE_ADDR_PUBLIC_ID : BLE_ADDR_RANDOM_ID;
  ev->data[0] = BLE_HCI_LE_SUBEV_ENH_CONN_COMPLETE;
  ev->length = LE_ENH_CONN_COMPLETE_LEN;
}
#endif

bool pbl_bt_hci_uart_local_addr_outdated(void) {
#ifdef HCI_UART_PINNED_RPA
  if (!s_rnd_in_use_valid) {
    return s_local_rpa_set;
  }
  if (s_local_rpa_set) {
    return memcmp(s_rnd_in_use, s_local_rpa, sizeof(s_local_rpa)) != 0;
  }
  return prv_addr_is_rpa(s_rnd_in_use);
#else
  return false;
#endif
}

void pbl_bt_hci_uart_set_local_rpa(const uint8_t *addr) {
#ifdef HCI_UART_PINNED_RPA
  pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
  s_local_rpa_set = (addr != NULL);
  if (addr != NULL) {
    memcpy(s_local_rpa, addr, sizeof(s_local_rpa));
  }
  pbl_mutex_unlock(&s_tx_mutex);
#endif
}

static void prv_note_evt(struct ble_hci_ev *ev) {
  s_num_evts++;
#ifdef CONFIG_BT_CC2564_LINK_TEST
  if (ev->opcode == BLE_HCI_EVCODE_LE_META && ev->length >= 2U &&
      ev->data[0] == BLE_HCI_LE_SUBEV_RD_REM_USED_FEAT) {
    PBL_LOG_ERR("Features of the phone: status %02x", ev->data[1]);
  }
#endif
#ifdef CONFIG_BT_CONTROLLER_CC2564
  // First, so the local RPA lands in the enhanced event it may make.
  prv_conn_complete_resolve_peer(ev);
#ifdef CONFIG_BT_PRF_STORE_IMPORT_STOCK_V2
  prv_ltk_req_imported_bond(ev);
#endif
#endif
#ifdef HCI_UART_PINNED_RPA
  prv_conn_complete_add_local_rpa(ev);
  prv_note_rnd_addr_reply(ev);
#endif
  if (ev->opcode == BLE_HCI_EVCODE_NUM_COMP_PKTS && ev->length >= 1U) {
    for (uint8_t i = 0; i < ev->data[0] && 1U + 4U * (i + 1U) <= ev->length; i++) {
      uint8_t *entry = &ev->data[1 + 4 * i];
      uint16_t count = entry[2] | (entry[3] << 8);
      s_acl_completed += count;
      s_last_acl_done_ticks = pbl_uptime_ticks();
      prv_note_completed(count);
#ifdef CONFIG_BT_CONTROLLER_DA1468X
      count = prv_acl_track_completed((entry[0] | (entry[1] << 8)) & 0x0fffU, count);
      entry[2] = count & 0xffU;
      entry[3] = count >> 8;
#endif
    }
    return;
  }
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  if (ev->opcode == BLE_HCI_EVCODE_DISCONN_CMP && ev->length >= 3U) {
    prv_acl_track_forget((ev->data[1] | (ev->data[2] << 8)) & 0x0fffU);
#ifdef CONFIG_BT_CONTROLLER_DIAGNOSTICS
    prv_trace_append("x");
    s_smp_completions_left = 0U;
#endif
    return;
  }
#endif
  if (ev->opcode == BLE_HCI_EVCODE_COMMAND_COMPLETE ||
      ev->opcode == BLE_HCI_EVCODE_COMMAND_STATUS) {
    s_last_reply_len = ev->length;
  }
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  if (ev->opcode == BLE_HCI_EVCODE_COMMAND_COMPLETE) {
    prv_clamp_le_buffer_size(ev);
  }
#endif
  if (ev->opcode == BLE_HCI_EVCODE_COMMAND_COMPLETE && ev->length >= 4U) {
    s_last_reply_cmd = ev->data[1] | (ev->data[2] << 8);
    s_last_reply_status = ev->data[3];
  } else if (ev->opcode == BLE_HCI_EVCODE_COMMAND_STATUS && ev->length >= 4U) {
    s_last_reply_cmd = ev->data[2] | (ev->data[3] << 8);
    s_last_reply_status = ev->data[0];
  } else {
    return;
  }
  if (s_last_reply_status != 0U) {
    s_last_fail_cmd = s_last_reply_cmd;
    s_last_fail_status = s_last_reply_status;
  }
}

#ifdef CONFIG_BT_CONTROLLER_CC2564
//! The host gives a command 2 s. It would take a reply that comes later for the
//! next command's, that one's for the one after, and never sync again. Drop it,
//! a little early so that none slips in as the host gives up.
#define CMD_REPLY_MAX_MS 1900U

static volatile uint64_t s_last_cmd_ticks;

static bool prv_is_stale_reply(const struct ble_hci_ev *ev) {
  uint16_t opcode;

  if (ev->opcode == BLE_HCI_EVCODE_COMMAND_COMPLETE && ev->length >= 3U) {
    opcode = ev->data[1] | (ev->data[2] << 8);
  } else if (ev->opcode == BLE_HCI_EVCODE_COMMAND_STATUS && ev->length >= 4U) {
    opcode = ev->data[2] | (ev->data[3] << 8);
  } else {
    return false;
  }
  if (opcode == BLE_HCI_OPCODE_NOP) {
    return false;
  }
  const uint32_t age_ms =
      (uint32_t)(((pbl_uptime_ticks() - s_last_cmd_ticks) * 1000U) / PBL_TICK_HZ);
  if (opcode == s_last_cmd && age_ms < CMD_REPLY_MAX_MS) {
    return false;
  }
  PBL_LOG_ERR("Late HCI reply %04x: last cmd %04x %lu ms ago", opcode, s_last_cmd,
              (unsigned long)age_ms);
  return true;
}
#endif

static int prv_hci_frame_cb(uint8_t pkt_type, void *data) {
  switch (pkt_type) {
    case HCI_H4_EVT:
#ifdef CONFIG_BT_CONTROLLER_CC2564
      if (prv_is_stale_reply(data)) {
        return -1; // freed by the caller
      }
#endif
      prv_note_evt(data);
      return ble_transport_to_hs_evt(data);
    case HCI_H4_ACL:
      s_acl_rx++;
      s_last_acl_ticks = pbl_uptime_ticks();
      prv_note_smp('<', data);
      return ble_transport_to_hs_acl(data);
    default:
      pbl_panic();
  }

  return -1;
}

static void prv_rx_irq_handler(UARTDevice *dev, uint8_t data, const UARTRXErrorFlags *err_flags) {
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  if (err_flags->overrun_error) {
    s_rx_overruns++;
  }
  s_tx_stalls = 0U;
#endif
#ifdef CONFIG_BT_CONTROLLER_CC2564
  if (err_flags->overrun_error || err_flags->framing_error) {
    s_rx_errors++;
  }
#endif
  uint32_t head = s_rx_head;
  uint32_t next = (head + 1U) % RX_RING_SIZE;

  // The byte has already left the UART, so pause while there is still room
  // for it; the rest waits in the UART.
  s_rx_ring[head] = data;
  s_rx_head = next;

  if ((next + 1U) % RX_RING_SIZE == s_rx_tail) {
    s_rx_paused = true;
    uart_set_rx_interrupt_enabled(dev, false);
#ifdef CONFIG_BT_CONTROLLER_DA1468X
    // Hold the controller off rather than lose what it sends meanwhile.
    da1468x_set_cts(false);
    s_rx_pauses++;
#endif
  }

  pbl_sem_give(&s_rx_ready);
}

#ifdef CONFIG_BT_CONTROLLER_DA1468X
// With flow control the controller's RTS gates each byte instead of pacing.
static bool s_flow_control;
static volatile uint32_t s_tx_flow_waits;
static volatile uint32_t s_tx_flow_forced;
static void prv_tx_irq_handler(UARTDevice *dev);
// 89 ms of data at 115200 baud.
static uint8_t s_rx_dma_buf[1024];
#endif

#ifdef CONFIG_BT_CC2564_LINK_TEST
//! Nothing was sent since the init script: the controller is as after a reset.
static volatile bool s_cc2564_fresh;
static uint64_t s_link_since;
#endif

static void prv_uart_start(void) {
#ifdef CONFIG_BT_CC2564_LINK_TEST
  s_cc2564_fresh = true;
#endif
  // A controller driver that boots the controller has set the UART up already.
#if !defined(CONFIG_BT_CONTROLLER_DA1468X) && !defined(CONFIG_BT_CONTROLLER_CC2564)
  if (BT_HCI_USART_TX != BT_HCI_USART) {
    uart_init_rx_only(BT_HCI_USART);
    uart_init_tx_only(BT_HCI_USART_TX);
  } else {
    uart_init(BT_HCI_USART);
  }
#endif
  uart_set_rx_interrupt_handler(BT_HCI_USART, prv_rx_irq_handler);
  uart_set_rx_interrupt_enabled(BT_HCI_USART, true);
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  uart_set_tx_interrupt_handler(BT_HCI_USART_TX, prv_tx_irq_handler);
  // Without flow control, a byte must be read before the next arrives (87 us),
  // which interrupts locked for longer (e.g. flash writes after pairing) broke:
  // receive by DMA where the board has it.
  uart_start_rx_dma(BT_HCI_USART, s_rx_dma_buf, sizeof(s_rx_dma_buf));
  s_flow_control = da1468x_has_flow_control();
#endif
  s_controller_state = ControllerStateReady;
}

#ifdef CONFIG_BT_CONTROLLER_DA1468X
// The DA1468x's DGTL transport also sends its own GTL messages (type 5, e.g.
// stack indications) and possibly other DGTL packet types on the HCI UART.
// NimBLE's H4 parser asserts on any packet type but HCI, so frame the stream
// here, pass HCI events and ACL data on whole, and skip the rest. A byte that
// starts no known packet is dropped to resynchronize.
#define DGTL_PKT_LOG     0x08U
#define DGTL_PKT_APP_RSP 0x07U
#define DGTL_PKT_GTL     0x05U
#define FRAME_MAX        (5U + 300U)

static struct {
  uint8_t buf[FRAME_MAX];
  uint16_t len;
  uint16_t hdr_len;
  uint32_t want; // total frame length once the header is in, else 0
  bool skip;     // a DGTL packet that is not HCI: count bytes but keep none
} s_frame;
static volatile uint32_t s_dgtl_skipped;
static volatile uint32_t s_rx_dropped_bytes;
static volatile uint16_t s_last_gtl_msg_id;
// GAPM_UNKNOWN_TASK_IND: the controller got a message no task handles, which
// leaves an HCI command unanswered. Keep which message and task it was.
#define GTL_GAPM_UNKNOWN_TASK_IND 0x0d1dU
static volatile uint16_t s_unknown_msg_id;
static volatile uint16_t s_unknown_task_id;

// LE Set Privacy Mode is Bluetooth 5.0; the DA14681 (4.2) rejects it, which
// makes NimBLE abandon adding a bonded peer to the resolving list. Without
// privacy modes a 4.2 controller behaves as in network mode, so answer it
// here with success instead.
#define HCI_OP_LE_SET_PRIVACY_MODE 0x204eU
static volatile bool s_fake_privacy_mode_reply;

static uint16_t prv_frame_hdr_len(uint8_t type) {
  switch (type) {
    case HCI_H4_ACL:
      return 5U;
    case HCI_H4_EVT:
      return 3U;
    case DGTL_PKT_GTL:
      return 9U;
    case DGTL_PKT_APP_RSP:
      return 4U;
    case DGTL_PKT_LOG:
      return 2U;
    default:
      return 0U;
  }
}

static uint32_t prv_frame_total_len(const uint8_t *hdr) {
  switch (hdr[0]) {
    case HCI_H4_ACL:
      return 5U + (hdr[3] | (hdr[4] << 8));
    case HCI_H4_EVT:
      return 3U + hdr[2];
    case DGTL_PKT_GTL:
      return 9U + (hdr[7] | (hdr[8] << 8));
    case DGTL_PKT_APP_RSP:
      return 4U + (hdr[2] | (hdr[3] << 8));
    case DGTL_PKT_LOG:
      return 2U + hdr[1];
    default:
      return 0U;
  }
}

static void prv_frame_byte(uint8_t c) {
  if (s_frame.len == 0U) {
    s_frame.hdr_len = prv_frame_hdr_len(c);
    if (s_frame.hdr_len == 0U) {
      s_rx_dropped_bytes++;
      return;
    }
    s_frame.want = 0U;
    s_frame.skip = false;
  }

  if (s_frame.len < sizeof(s_frame.buf)) {
    s_frame.buf[s_frame.len] = c;
  }
  s_frame.len++;

  if (s_frame.want == 0U) {
    if (s_frame.len < s_frame.hdr_len) {
      return;
    }
    s_frame.want = prv_frame_total_len(s_frame.buf);
    const uint8_t type = s_frame.buf[0];
    s_frame.skip = (type != HCI_H4_ACL && type != HCI_H4_EVT) || s_frame.want > FRAME_MAX;
    if (type == DGTL_PKT_GTL) {
      s_last_gtl_msg_id = s_frame.buf[1] | (s_frame.buf[2] << 8);
    }
  }

  if (s_frame.len < s_frame.want) {
    return;
  }

  if (s_frame.skip) {
    s_dgtl_skipped++;
    if (s_frame.buf[0] == DGTL_PKT_GTL && s_last_gtl_msg_id == GTL_GAPM_UNKNOWN_TASK_IND &&
        s_frame.len >= 13U && s_frame.len <= sizeof(s_frame.buf)) {
      s_unknown_msg_id = s_frame.buf[9] | (s_frame.buf[10] << 8);
      s_unknown_task_id = s_frame.buf[11] | (s_frame.buf[12] << 8);
    }
  } else {
    int consumed = hci_h4_sm_rx(&s_hci_h4sm, s_frame.buf, s_frame.len);
    if (consumed != (int)s_frame.len) {
      PBL_LOG_ERR("hci_h4_sm_rx returned %d of %u", consumed, (unsigned)s_frame.len);
    }
  }
  s_frame.len = 0U;
}
#endif

#ifdef CONFIG_BT_CONTROLLER_DA1468X
// STOP mode stops the UART clocks. To allow it while the controller runs, the
// host deasserts CTS after a short idle time, so the controller holds what it
// has, and the controller raises its wake line while it has data, which
// wakes the host to reassert CTS. Awake holds one STOP block (taken by
// da1468x_boot()).
#define BT_IDLE_MS 20U

static bool s_power_save;
static volatile bool s_awake = true;
static volatile uint64_t s_last_activity;
static volatile uint32_t s_tx_busy;
static volatile uint32_t s_sleeps;

// With interrupts locked.
static void prv_wake_locked(void) {
  s_last_activity = pbl_uptime_ticks();
  if (!s_awake) {
    s_awake = true;
    soc_stm32_stop_block();
    da1468x_set_cts(true);
  }
}

static void prv_wake(void) {
  pbl_irq_lock();
  prv_wake_locked();
  pbl_irq_unlock();
}

static void prv_wake_irq_handler(void) {
  prv_wake();
  // The HCI thread waits for an idle timeout again while awake.
  pbl_sem_give(&s_rx_ready);
}

static bool prv_idle_locked(void) {
  return s_awake && s_tx_busy == 0U && !s_rx_paused && s_rx_tail == s_rx_head &&
         s_frame.len == 0U && !da1468x_wake_pending() &&
         (pbl_uptime_ticks() - s_last_activity) >= (BT_IDLE_MS * PBL_TICK_HZ) / 1000U;
}

static void prv_try_sleep(void) {
  if (!s_power_save) {
    return;
  }

  pbl_irq_lock();
  if (!prv_idle_locked()) {
    pbl_irq_unlock();
    return;
  }
  da1468x_set_cts(false);
  pbl_irq_unlock();

  // Let a byte already on the wire land and the UART idle interrupt hand it on.
  pbl_busy_wait_us(50);

  pbl_irq_lock();
  if (prv_idle_locked()) {
    s_awake = false;
    s_sleeps++;
    soc_stm32_stop_release();
  } else {
    da1468x_set_cts(true);
  }
  pbl_irq_unlock();
}

// Reboots after the controller stopped answering, at most this many per boot
#define MAX_CONTROLLER_REBOOTS 5U

// The host times out a command after 2 s. One sent while the controller
// rebooted was dropped, so its timeout says nothing about the new controller.
#define CONTROLLER_REBOOT_GRACE_MS 3000U

static volatile bool s_reboot_requested;
static uint32_t s_reboots;
static uint64_t s_rebooted_at;

// Runs on the HCI thread. Writers see the state change and drop their bytes
// until the controller runs again; the host then resyncs with an HCI Reset.
static void prv_controller_reboot(void) {
  s_reboot_requested = false;
  if (s_controller_state != ControllerStateReady || s_reboots >= MAX_CONTROLLER_REBOOTS) {
    return;
  }
  if (s_reboots > 0U &&
      (pbl_uptime_ticks() - s_rebooted_at) < (CONTROLLER_REBOOT_GRACE_MS * PBL_TICK_HZ) / 1000U) {
    PBL_LOG_WRN("Controller just rebooted: let the host resync");
    return;
  }
  s_reboots++;
  PBL_LOG_WRN("Rebooting the DA1468x controller (%lu)", (unsigned long)s_reboots);

  // A writer may be between bytes: wait for it to finish.
  pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
  s_controller_state = ControllerStatePending;
  pbl_mutex_unlock(&s_tx_mutex);

  uart_set_tx_interrupt_enabled(BT_HCI_USART_TX, false);
  uart_set_rx_interrupt_enabled(BT_HCI_USART, false);
  uart_stop_rx_dma(BT_HCI_USART);

  // Awake holds a STOP block and da1468x_boot() takes its own: hand it over.
  pbl_irq_lock();
  if (s_awake) {
    soc_stm32_stop_release();
  }
  s_awake = true;
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_rx_paused = false;
  s_frame.len = 0U;
  s_fake_privacy_mode_reply = false;
  pbl_irq_unlock();

  // Bounded by the boot attempts
  pbl_task_wdt_set_waiting(true);
  const bool booted = da1468x_boot();
  pbl_task_wdt_set_waiting(false);
  // The host timed out on commands dropped meanwhile: those were this reboot.
  s_reboot_requested = false;

  if (booted) {
    prv_uart_start();
    s_last_activity = pbl_uptime_ticks();
    s_rebooted_at = s_last_activity;
    s_power_save = s_power_save && s_flow_control;
  } else {
    // Off for good: nothing holds the STOP block any more.
    s_power_save = false;
    s_controller_state = ControllerStateFailed;
  }
}
#endif

#ifdef CONFIG_BT_CC2564_SLEEP
// TI's eHCILL (SWRA288): the controller asks to sleep after it has been idle
// (GO_TO_SLEEP_IND); we hold our RTS high, so it keeps what it has, arm a
// wake interrupt on CTS, acknowledge and let STOP in. Either side wakes the
// other: the controller pulses its RTS (our CTS) and sends WAKE_UP_IND once
// we release RTS, or we send WAKE_UP_IND and wait for WAKE_UP_ACK. One STOP
// block is held whenever we are not asleep.
#define HCILL_GO_TO_SLEEP_IND 0x30U
#define HCILL_GO_TO_SLEEP_ACK 0x31U
#define HCILL_WAKE_UP_IND     0x32U
#define HCILL_WAKE_UP_ACK     0x33U
#define HCILL_WAKE_TIMEOUT_MS 100U
#define HCILL_WAKE_ATTEMPTS   5
//! A CTS edge with no WAKE_UP_IND this long after it was not a wake pulse.
#define HCILL_CTRL_WAKE_TIMEOUT_MS 50U

static volatile enum {
  HcillAwake,
  HcillAsleep,
  HcillWaking,     // we sent WAKE_UP_IND
  HcillCtrlWaking, // the controller pulsed CTS: waiting for its WAKE_UP_IND
} s_hcill = HcillAwake;
static PBL_SEM_DEFINE(s_hcill_awake, 0, 1);
static volatile uint32_t s_hcill_sleeps;
static volatile uint32_t s_hcill_ctrl_wakes;
static volatile uint32_t s_hcill_host_wakes;
static volatile uint32_t s_hcill_wake_retries;
static volatile uint32_t s_hcill_false_wakes;
// Times the controller asked to sleep within ms of us sending it data.
#define HCILL_COLLISION_MS 3U
static volatile uint32_t s_hcill_collisions;
static volatile uint64_t s_hcill_collision_ticks;
static volatile uint64_t s_hcill_ctrl_wake_ticks;
// Last eHCILL messages each way and when the last one passed, for stalls.
static volatile uint8_t s_hcill_last_rx;
static volatile uint8_t s_hcill_last_tx;
static volatile uint64_t s_hcill_msg_ticks;

//! With s_tx_mutex held.
static void prv_hcill_send(uint8_t msg) {
  cc2564_send_hcill(msg);
  s_hcill_last_tx = msg;
  s_hcill_msg_ticks = pbl_uptime_ticks();
}

static void prv_hcill_cts_wake_isr(void) {
  if (s_hcill != HcillAsleep) {
    return;
  }
  cc2564_cts_wake_disable();
  soc_stm32_stop_block();
  s_hcill = HcillCtrlWaking;
  s_hcill_ctrl_wake_ticks = pbl_uptime_ticks();
  s_hcill_ctrl_wakes++;
  // Let the controller send its WAKE_UP_IND.
  cc2564_hold_rts(false);
  pbl_sem_give(&s_rx_ready);
}

static void prv_hcill_set_awake(void) {
  s_hcill = HcillAwake;
  pbl_sem_give(&s_hcill_awake);
}

//! In the HCI task, for an eHCILL message where a packet type would be.
static void prv_hcill_rx(uint8_t msg) {
  s_hcill_last_rx = msg;
  s_hcill_msg_ticks = pbl_uptime_ticks();
  switch (msg) {
    case HCILL_GO_TO_SLEEP_IND:
      if (s_hcill != HcillAwake) {
        // Waking up: one queued before our WAKE_UP_IND, to be ignored.
        return;
      }
      pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
      if ((pbl_uptime_ticks() - s_last_acl_tx_ticks) <= (HCILL_COLLISION_MS * PBL_TICK_HZ) / 1000U) {
        s_hcill_collisions++;
        s_hcill_collision_ticks = pbl_uptime_ticks();
      }
      cc2564_hold_rts(true);
      pbl_irq_lock();
      s_hcill = HcillAsleep;
      pbl_irq_unlock();
      cc2564_cts_wake_enable(prv_hcill_cts_wake_isr);
      prv_hcill_send(HCILL_GO_TO_SLEEP_ACK);
      pbl_mutex_unlock(&s_tx_mutex);
      s_hcill_sleeps++;
      // A wake pulse may already have taken the block back.
      soc_stm32_stop_release();
      return;
    case HCILL_WAKE_UP_IND:
      // If both sides woke at once, this is the acknowledgment of ours, but
      // the controller still waits for one of its own (Linux hci_ll does the
      // same): without it, it never sends again.
      pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
      pbl_irq_lock();
      if (s_hcill == HcillAsleep) {
        // Missed the pulse.
        cc2564_cts_wake_disable();
        soc_stm32_stop_block();
        cc2564_hold_rts(false);
      }
      pbl_irq_unlock();
      prv_hcill_send(HCILL_WAKE_UP_ACK);
      prv_hcill_set_awake();
      pbl_mutex_unlock(&s_tx_mutex);
      return;
    case HCILL_WAKE_UP_ACK:
      if (s_hcill == HcillWaking) {
        prv_hcill_set_awake();
      }
      return;
    default:
      return;
  }
}

//! With s_tx_mutex held, awake or waking in @p from: go back to sleep. Arm the
//! wake interrupt before raising RTS: arming drops a pending edge, and with
//! RTS already high the controller would wait forever for an answer to it.
static bool prv_hcill_sleep_again(int from) {
  pbl_irq_lock();
  const bool sleep = (int)s_hcill == from;
  if (sleep) {
    s_hcill = HcillAsleep;
    cc2564_cts_wake_enable(prv_hcill_cts_wake_isr);
    cc2564_hold_rts(true);
    soc_stm32_stop_release();
  }
  pbl_irq_unlock();
  return sleep;
}

//! In the HCI task: a CTS edge that no WAKE_UP_IND followed was not the
//! controller waking us (e.g. its RTS settling as it went to sleep). Go back
//! to sleep.
static void prv_hcill_check_false_wake(void) {
  if (s_hcill != HcillCtrlWaking || (pbl_uptime_ticks() - s_hcill_ctrl_wake_ticks) <
                                        (HCILL_CTRL_WAKE_TIMEOUT_MS * PBL_TICK_HZ) / 1000U) {
    return;
  }
  pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
  if (prv_hcill_sleep_again(HcillCtrlWaking)) {
    s_hcill_false_wakes++;
  }
  pbl_mutex_unlock(&s_tx_mutex);
}

static bool prv_is_hcill(uint8_t c) {
  return c >= HCILL_GO_TO_SLEEP_IND && c <= HCILL_WAKE_UP_ACK;
}

//! Take s_tx_mutex with the controller awake, waking it if needed.
//! @return false if it would not wake; the mutex is then not held.
static bool prv_hcill_lock_awake(void) {
  for (int attempt = 0; attempt < HCILL_WAKE_ATTEMPTS; attempt++) {
    pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
    // Restarting or off: drop the packet, and keep wake messages off the UART.
    if (s_controller_state != ControllerStateReady) {
      pbl_mutex_unlock(&s_tx_mutex);
      return false;
    }
    if (s_hcill == HcillAwake) {
      return true;
    }

    // Whatever the state, send WAKE_UP_IND: if the controller is waking us
    // at the same time, its WAKE_UP_IND then counts as the acknowledgment.
    pbl_irq_lock();
    if (s_hcill == HcillAsleep) {
      cc2564_cts_wake_disable();
      soc_stm32_stop_block();
      s_hcill_host_wakes++;
    } else {
      s_hcill_wake_retries++;
    }
    s_hcill = HcillWaking;
    pbl_irq_unlock();
    (void)pbl_sem_take(&s_hcill_awake, PBL_NO_WAIT);
    cc2564_hold_rts(false);
    prv_hcill_send(HCILL_WAKE_UP_IND);
    // The HCI task needs the mutex to answer the controller.
    pbl_mutex_unlock(&s_tx_mutex);

    (void)pbl_sem_take(&s_hcill_awake, PBL_MSEC(HCILL_WAKE_TIMEOUT_MS));
  }

  // Left waking, the controller's next wake pulse would be ignored and every
  // packet dropped, with the host still holding its links. Go back to sleep
  // and reset the host: it drops the links, so advertising starts again, and
  // its HCI Reset wakes the controller anew.
  pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
  (void)prv_hcill_sleep_again(HcillWaking);
  pbl_mutex_unlock(&s_tx_mutex);

  static uint32_t s_wake_failures;
  s_wake_failures++;
  if (s_wake_failures <= 3U || (s_wake_failures % 256U) == 0U) {
    PBL_LOG_ERR("CC2564 did not wake up (%lu)", (unsigned long)s_wake_failures);
  }
  ble_hs_sched_reset(BLE_HS_ECONTROLLER);
  return false;
}
#endif

#ifdef CONFIG_BT_CONTROLLER_CC2564
static volatile uint64_t s_last_rx_ticks;
static volatile bool s_cc2564_restart_requested;
static uint32_t s_cc2564_restarts;
static volatile uint64_t s_cc2564_restarted_at;

#ifdef CONFIG_BT_CC2564_SLEEP
//! An awake controller holding CTS off this long, with nothing received, has
//! stalled. How often the HCI task looks while awake.
#define CTS_HELD_TIMEOUT_MS 3000U
#define CTS_CHECK_MS        1000U
static void prv_check_cts_held(void);
#endif

//! Drop a packet the parser was part way through.
static void prv_h4_reset(void) {
  if (s_hci_h4sm.state != H4_SM_IDLE) {
    if (s_hci_h4sm.pkt_type == HCI_H4_EVT) {
      if (s_hci_h4sm.buf != NULL) {
        ble_transport_free(s_hci_h4sm.buf);
      }
    } else if (s_hci_h4sm.om != NULL) {
      os_mbuf_free_chain(s_hci_h4sm.om);
    }
  }
  hci_h4_sm_init(&s_hci_h4sm, &s_hci_h4_allocs_from_ll, prv_hci_frame_cb);
}

//! Runs on the HCI thread after a stall. Writers drop their bytes while the
//! controller restarts; the host then drops its links and resyncs.
static void prv_cc2564_restart(void) {
  s_cc2564_restart_requested = false;
  if (s_controller_state != ControllerStatePending) {
    return;
  }
  s_cc2564_restarts++;
  PBL_LOG_ERR("Restarting the CC2564 (%lu)", (unsigned long)s_cc2564_restarts);

  // A writer may be between bytes: wait for it to finish.
  pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
  uart_set_rx_interrupt_enabled(BT_HCI_USART, false);
#ifdef CONFIG_BT_CC2564_SLEEP
  cc2564_cts_wake_disable();
  // Not asleep holds a STOP block and cc2564_boot() takes its own: hand it over.
  pbl_irq_lock();
  const bool held_stop_block = (s_hcill != HcillAsleep);
  s_hcill = HcillAwake;
  pbl_irq_unlock();
  if (held_stop_block) {
    soc_stm32_stop_release();
  }
  (void)pbl_sem_take(&s_hcill_awake, PBL_NO_WAIT);
  cc2564_hold_rts(false);
#endif
  pbl_irq_lock();
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_rx_paused = false;
  s_fake_head = 0U;
  s_fake_tail = 0U;
  pbl_irq_unlock();
  prv_h4_reset();
  pbl_mutex_unlock(&s_tx_mutex);

  if (!cc2564_boot()) {
#ifdef CONFIG_BT_CC2564_SLEEP
    // It holds no STOP block now, for a later restart to hand over.
    s_hcill = HcillAsleep;
#endif
    s_controller_state = ControllerStateFailed;
    return;
  }
  s_cc2564_restarted_at = pbl_uptime_ticks();
  prv_uart_start();
#ifdef CONFIG_BT_CC2564_SLEEP
  if (cc2564_take_sleep_ind()) {
    prv_hcill_rx(HCILL_GO_TO_SLEEP_IND);
  }
#endif
  ble_hs_sched_reset(BLE_HS_ECONTROLLER);
}
#endif

static void prv_hci_task_main(void *unused) {
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  // Loading the controller takes about a second, so it happens here rather
  // than in ble_transport_ll_init(). A failure leaves Bluetooth off instead of
  // crashing, since a crash loop would end in the bootloader starting PRF.
  if (da1468x_boot()) {
    prv_uart_start();
    s_last_activity = pbl_uptime_ticks();
    s_power_save = s_flow_control && da1468x_has_wake();
    if (s_power_save) {
      da1468x_wake_irq_init(prv_wake_irq_handler);
    }
  } else {
    s_controller_state = ControllerStateFailed;
  }

  // Waiting for events from the host to free buffers can deadlock against it:
  // turn a stuck thread into a reset that records where it was.
  PBL_ASSERTN(pbl_task_wdt_add(nullptr, CONFIG_TASK_WDT_TIMEOUT_MS, nullptr, nullptr) >= 0);
#elifdef CONFIG_BT_CONTROLLER_CC2564
  // Loading TI's init script takes a second or two, so it happens here rather
  // than in ble_transport_ll_init(). A failure leaves Bluetooth off instead of
  // crashing, since a crash loop would end in the bootloader starting PRF.
  if (cc2564_boot()) {
    s_cc2564_restarted_at = pbl_uptime_ticks();
    prv_uart_start();
#ifdef CONFIG_BT_CC2564_SLEEP
    if (cc2564_take_sleep_ind()) {
      prv_hcill_rx(HCILL_GO_TO_SLEEP_IND);
    }
#endif
  } else {
    s_controller_state = ControllerStateFailed;
  }
#endif

  while (true) {
#ifdef CONFIG_BT_CONTROLLER_DA1468X
    pbl_task_wdt_set_waiting(true);
    // While awake, wake up to check for idle.
    const bool timed_out =
        pbl_sem_take(&s_rx_ready, (s_power_save && s_awake) ? PBL_MSEC(BT_IDLE_MS) : PBL_FOREVER) !=
        0;
    pbl_task_wdt_set_waiting(false);
    if (s_reboot_requested) {
      prv_controller_reboot();
    }
    if (s_rx_tail != s_rx_head) {
      prv_wake();
    }
#elifdef CONFIG_BT_CC2564_SLEEP
    pbl_timeout_t wait = PBL_FOREVER;
    if (s_hcill == HcillCtrlWaking) {
      wait = PBL_MSEC(HCILL_CTRL_WAKE_TIMEOUT_MS);
    } else if (s_hcill == HcillAwake && s_controller_state == ControllerStateReady) {
      wait = PBL_MSEC(CTS_CHECK_MS);
    }
    (void)pbl_sem_take(&s_rx_ready, wait);
    prv_hcill_check_false_wake();
    prv_check_cts_held();
#else
    pbl_sem_take(&s_rx_ready, PBL_FOREVER);
#endif
#ifdef CONFIG_BT_CONTROLLER_CC2564
    if (s_cc2564_restart_requested) {
      prv_cc2564_restart();
    }
#endif

    while (s_rx_tail != s_rx_head) {
      uint32_t tail = s_rx_tail;
      uint32_t head = s_rx_head;
      uint32_t len = (head > tail) ? (head - tail) : (RX_RING_SIZE - tail);

#ifdef CONFIG_BT_CONTROLLER_DA1468X
      for (uint32_t i = 0; i < len; i++) {
        prv_frame_byte(s_rx_ring[tail + i]);
      }
      int consumed = len;
#elifdef CONFIG_BT_CC2564_SLEEP
      // eHCILL messages come where a packet type would: pick them out.
      int consumed = 0;
      while ((uint32_t)consumed < len) {
        const uint8_t c = s_rx_ring[tail + consumed];
        if (s_hci_h4sm.state == H4_SM_IDLE && prv_is_hcill(c)) {
          consumed++;
          prv_hcill_rx(c);
          continue;
        }
        const int n = hci_h4_sm_rx(&s_hci_h4sm, &s_rx_ring[tail + consumed], 1);
        if (n <= 0) {
          PBL_LOG_ERR("hci_h4_sm_rx returned %d", n);
        }
        consumed++;
      }
#else
      int consumed = hci_h4_sm_rx(&s_hci_h4sm, &s_rx_ring[tail], len);
      if (consumed <= 0) {
        PBL_LOG_ERR("hci_h4_sm_rx returned %d", consumed);
        consumed = len;
      }
#endif
      s_rx_tail = (tail + consumed) % RX_RING_SIZE;
#ifdef CONFIG_BT_CONTROLLER_CC2564
      s_last_rx_ticks = pbl_uptime_ticks();
#endif

      if (s_rx_paused) {
        s_rx_paused = false;
        uart_set_rx_interrupt_enabled(BT_HCI_USART, true);
#ifdef CONFIG_BT_CONTROLLER_DA1468X
        da1468x_set_cts(true);
#endif
      }
    }

#ifdef CONFIG_BT_CONTROLLER_CC2564
    prv_send_fake_replies();
#endif

#ifdef CONFIG_BT_CONTROLLER_DA1468X
    // Only between packets, so the fake reply cannot split a real one.
    if (s_fake_privacy_mode_reply && s_frame.len == 0U) {
      static const uint8_t reply[] = {
        HCI_H4_EVT, BLE_HCI_EVCODE_COMMAND_COMPLETE,    4,
        1,          HCI_OP_LE_SET_PRIVACY_MODE & 0xffU, HCI_OP_LE_SET_PRIVACY_MODE >> 8,
        0
      };
      s_fake_privacy_mode_reply = false;
      for (size_t i = 0; i < sizeof(reply); i++) {
        prv_frame_byte(reply[i]);
      }
    }

    if (timed_out || !s_awake) {
      prv_try_sleep();
    }
#endif
  }
}

#ifdef CONFIG_BT_CONTROLLER_DA1468X
// The DA1468x's DGTL reads each packet in steps (type, header, parameters),
// re-arming the read in between, and its UART has only a 16-byte FIFO. Bytes
// lost there make the DGTL drop everything until the next HCI Reset. When the
// controller image drives RTS (BOARD_BT_HAS_FLOW_CONTROL), each byte waits for
// it. Otherwise send in short bursts with a pause after each, and after each
// packet type byte, which still loses bytes when the controller is busy.
//
// The host task runs at nearly the highest priority, so bytes go out from the
// TX interrupt and waits sleep: busy-waiting starved the UI.
#define TX_BURST_BYTES      8U
#define TX_PAUSE_MS         1U
#define TX_BURST_TIMEOUT_MS 50U

static const uint8_t *s_tx_ptr;
static volatile size_t s_tx_left;
static PBL_SEM_DEFINE(s_tx_done, 0, 1);
// RTS stuck deasserted this long means the line is not what we think: send.
#define TX_FLOW_TIMEOUT_MS 500U
#define TX_FLOW_SPIN_TRIES 10
#define TX_FLOW_SPIN_US    10U

static void prv_tx_irq_handler(UARTDevice *dev) {
  if (s_tx_left == 0U) {
    uart_set_tx_interrupt_enabled(dev, false);
    return;
  }
  if (s_flow_control && !da1468x_rts_ready()) {
    // No EXTI line is free for RTS on silk: stop and let the writer poll.
    uart_set_tx_interrupt_enabled(dev, false);
    pbl_sem_give(&s_tx_done);
    return;
  }
  uart_write_byte(dev, *s_tx_ptr++);
  if (--s_tx_left == 0U) {
    uart_set_tx_interrupt_enabled(dev, false);
    pbl_sem_give(&s_tx_done);
  }
}

static void prv_tx_poll_rest(void) {
  pbl_irq_lock();
  uart_set_tx_interrupt_enabled(BT_HCI_USART_TX, false);
  const uint8_t *ptr = s_tx_ptr;
  size_t left = s_tx_left;
  s_tx_left = 0U;
  pbl_irq_unlock();
  while (left-- > 0U) {
    uart_write_byte(BT_HCI_USART_TX, *ptr++);
  }
  (void)pbl_sem_take(&s_tx_done, PBL_NO_WAIT);
}

// Send from the TX interrupt; the caller sleeps meanwhile.
static void prv_write_irq(const uint8_t *data, size_t len) {
  uint32_t waited_ms = 0U;

  s_tx_ptr = data;
  s_tx_left = len;
  while (s_tx_left > 0U) {
    uart_set_tx_interrupt_enabled(BT_HCI_USART_TX, true);
    if (pbl_sem_take(&s_tx_done, PBL_MSEC(TX_BURST_TIMEOUT_MS)) != 0) {
      // Should not happen; finish by polling rather than lose the bytes.
      prv_tx_poll_rest();
      return;
    }
    if (s_tx_left > 0U) {
      // The controller deasserted RTS. Usually only until its DMA takes the
      // byte in its FIFO, so look again briefly before sleeping.
      s_tx_flow_waits++;
      for (int i = 0; i < TX_FLOW_SPIN_TRIES && !da1468x_rts_ready(); i++) {
        pbl_busy_wait_us(TX_FLOW_SPIN_US);
      }
      if (da1468x_rts_ready()) {
        continue;
      }
      if (waited_ms >= TX_FLOW_TIMEOUT_MS) {
        s_tx_flow_forced++;
        s_tx_stalls++;
        PBL_LOG_WRN("RTS held %lu ms: forcing %u of %u bytes, first %02x", (unsigned long)waited_ms,
                    (unsigned)s_tx_left, (unsigned)len, data[0]);
        prv_tx_poll_rest();
        return;
      }
      pbl_thread_sleep(PBL_MSEC(1));
      waited_ms++;
    }
  }
}
#endif

#ifdef CONFIG_BT_CONTROLLER_CC2564
//! Give up on a controller that holds CTS off this long: it would otherwise
//! hang the writer until the watchdog resets the watch.
#define TX_STALL_TIMEOUT_MS 2000U

//! A byte leaves in ~11 us at 921600 baud, so the transmit register is busy
//! for most of every write. Spin about three byte times before sleeping: a
//! 1 ms sleep per byte held BLE sends, which run on KernelMain, to ~1 KB/s and
//! stalled the UI. Keep it short: the HCI RX thread has KernelMain's priority
//! and cannot drain the controller while KernelMain spins.
#define TX_SPIN_US 30U

//! @return false if the controller did not take the byte in time.
static bool prv_write_byte_bounded(uint8_t byte) {
  const uint32_t spin_start = pbl_cycle_get_32();
  const uint32_t spin_cycles = TX_SPIN_US * (pbl_cycles_per_sec() / 1000000U);
  while (!uart_is_tx_ready(BT_HCI_USART_TX) && (pbl_cycle_get_32() - spin_start) < spin_cycles) {
  }
  // Still busy: the controller holds CTS off, e.g. while it wakes up.
  for (uint32_t waited_ms = 0U; !uart_is_tx_ready(BT_HCI_USART_TX); waited_ms++) {
    if (waited_ms >= TX_STALL_TIMEOUT_MS) {
      return false;
    }
    pbl_thread_sleep(PBL_MSEC(1));
  }
  uart_write_byte(BT_HCI_USART_TX, byte);
  return true;
}

static void prv_tx_stalled(void) {
  if (s_controller_state != ControllerStateReady) {
    // Already restarting, or failed for good.
    return;
  }
  s_controller_state = ControllerStatePending;
  cc2564_report_stall(s_rx_paused, s_evt_waiting);
  const uint64_t now = pbl_uptime_ticks();
#define MS_SINCE(t) ((unsigned long)(((now - (t)) * 1000U) / PBL_TICK_HZ))
#ifdef CONFIG_BT_CC2564_SLEEP
  PBL_LOG_ERR("Stall: hcill %d rx %02x tx %02x %lu ms, rx %lu ms, acl %lu, cmd %04x", (int)s_hcill,
              s_hcill_last_rx, s_hcill_last_tx, MS_SINCE(s_hcill_msg_ticks),
              MS_SINCE(s_last_rx_ticks), (unsigned long)(s_acl_tx - s_acl_completed), s_last_cmd);
#else
  PBL_LOG_ERR("Stall: rx %lu ms, acl %lu, cmd %04x", MS_SINCE(s_last_rx_ticks),
              (unsigned long)(s_acl_tx - s_acl_completed), s_last_cmd);
#endif
#undef MS_SINCE
  s_cc2564_restart_requested = true;
  pbl_sem_give(&s_rx_ready);
}

#ifdef CONFIG_BT_CC2564_SLEEP
static uint64_t s_cts_off_ticks;

//! In the HCI task while awake. An awake controller sends GO_TO_SLEEP_IND
//! before it holds CTS off for long, so CTS off with nothing received is a
//! stall. Catch it here: with packets waiting on the controller the host
//! may not write again for over a minute.
static void prv_check_cts_held(void) {
  if (s_controller_state != ControllerStateReady || s_hcill != HcillAwake || cc2564_cts_clear()) {
    s_cts_off_ticks = 0U;
    return;
  }
  const uint64_t now = pbl_uptime_ticks();
  if (s_cts_off_ticks == 0U) {
    s_cts_off_ticks = now;
    return;
  }
  const uint64_t timeout = (CTS_HELD_TIMEOUT_MS * PBL_TICK_HZ) / 1000U;
  if ((now - s_cts_off_ticks) < timeout || (now - s_last_rx_ticks) < timeout) {
    return;
  }
  s_cts_off_ticks = 0U;
  PBL_LOG_ERR("CTS held off while awake");
  prv_tx_stalled();
}
#endif
#endif

static void prv_write(const uint8_t *data, size_t len) {
  if (s_controller_state != ControllerStateReady) {
    return;
  }

#ifdef CONFIG_BT_CONTROLLER_DA1468X
  // Stay awake for the reply.
  pbl_irq_lock();
  s_tx_busy++;
  prv_wake_locked();
  pbl_irq_unlock();
  if (s_flow_control) {
    prv_write_irq(data, len);
  } else {
    for (size_t i = 0U; i < len; i += TX_BURST_BYTES) {
      prv_write_irq(&data[i], PBL_MIN(len - i, (size_t)TX_BURST_BYTES));
      pbl_thread_sleep(PBL_MSEC(TX_PAUSE_MS));
    }
  }
  pbl_irq_lock();
  s_tx_busy--;
  s_last_activity = pbl_uptime_ticks();
  pbl_irq_unlock();
#elifdef CONFIG_BT_CONTROLLER_CC2564
  for (size_t i = 0U; i < len; i++) {
    if (!prv_write_byte_bounded(data[i])) {
      prv_tx_stalled();
      return;
    }
  }
#else
  for (size_t i = 0U; i < len; i++) {
    uart_write_byte(BT_HCI_USART_TX, data[i]);
  }
#endif
}

static void prv_write_mbuf(uint8_t type, struct os_mbuf *om) {
  if (type == HCI_H4_ACL) {
    s_acl_tx++;
    s_last_acl_tx_ticks = pbl_uptime_ticks();
    prv_note_smp('>', om);
#ifdef CONFIG_BT_CONTROLLER_DA1468X
    if (om->om_len >= 2U) {
      prv_acl_track_sent((om->om_data[0] | (om->om_data[1] << 8)) & 0x0fffU);
    }
#endif
  }
#ifdef CONFIG_BT_CC2564_SLEEP
  if (!prv_hcill_lock_awake()) {
    os_mbuf_free_chain(om);
    return;
  }
#else
  pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
#endif
  prv_write(&type, 1U);
  for (struct os_mbuf *x = om; x != NULL; x = SLIST_NEXT(x, om_next)) {
    prv_write(x->om_data, x->om_len);
  }
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  // Only commands time out in the host. With nothing but data to send, a
  // controller that stopped would hold every writer up and the link open.
  const bool stalled = s_tx_stalls >= TX_STALLS_MAX;
  if (stalled) {
    s_tx_stalls = 0U;
  }
#endif
  pbl_mutex_unlock(&s_tx_mutex);
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  if (stalled && s_controller_state == ControllerStateReady && ble_hs_synced()) {
    PBL_LOG_ERR("Controller stopped taking data: resetting");
    ble_hs_sched_reset(BLE_HS_ETIMEOUT_HCI);
  }
#endif

  os_mbuf_free_chain(om);
}

#ifdef CONFIG_BT_CC2564_SLEEP
// The controller, or the way from it to the host, can stop without an error:
// asleep, each side waits for the other. A link then dies on the phone, which
// gives up on a link layer procedure not answered within 40 s, and the host
// never hears of it. So after a quiet time shorter than that, ask the
// controller something: that wakes it, delivers what it held, and gets it
// restarted if no answer comes. And with no link for long after there was one,
// or a host that cannot sync, restart it in any case.
#define WATCH_QUIET_S    30U
#define WATCH_DOWN_MIN_S 60U
#define WATCH_DOWN_MAX_S 1800U
//! A command sent while the controller restarted was dropped, so its timeout
//! (2 s) says nothing about the new start.
#define RESTART_GRACE_S 3U

static void prv_watch_work_fn(struct pbl_work *work);
static PBL_DELAYED_WORK_DEFINE(s_watch_work, prv_watch_work_fn);

static void prv_request_restart(void) {
  pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
  if (s_controller_state != ControllerStatePending) {
    s_controller_state = ControllerStatePending;
    s_cc2564_restart_requested = true;
    pbl_sem_give(&s_rx_ready);
  }
  pbl_mutex_unlock(&s_tx_mutex);
}

static int prv_watch_conn_cb(uint16_t conn_handle, void *arg) {
  *(uint16_t *)arg = conn_handle;
  return 0;
}

static struct ble_gap_event_listener s_watch_listener;
#ifndef CONFIG_BT_CC2564_LINK_TEST
static uint64_t s_link_since;
#endif
//! When the phone was asked something it has not answered yet, or 0.
static uint64_t s_probe_at;

static uint32_t prv_secs_since(uint64_t ticks) {
  return (uint32_t)((pbl_uptime_ticks() - ticks) / PBL_TICK_HZ);
}

#ifdef CONFIG_BT_CC2564_LINK_TEST
//! Data died up to 855 s after the link came up. Asked every 5 minutes, the
//! phone must have answered well after that.
#define TEST_HELD_S    1500U
#define TEST_NO_LINK_S 300U
#define TEST_PERIOD_S  5U
#define TEST_ASK_S     (cc2564_test_has(CC2564_TEST_PHONE) ? 10U : 300U)
#define OP_WRITE_LE_HOST_SUPPORT 0x0c6dU

extern int ble_hs_hci_cmd_tx(uint16_t opcode, const void *cmd, uint8_t cmd_len, void *rsp,
                             uint8_t rsp_len);

//! The setup held on this link.
static bool s_test_held;
static uint32_t s_map_changes;
static uint64_t s_map_changed_at;

#define TEST_FILE      "/bt_linktest"
#define TEST_FILE_SIZE 1024U
#define TEST_VERSION   2U
#define TEST_STEPS     2U
//! No link died sooner. A dead controller is restarted after a minute, so a
//! phone that comes back later than this had left.
#define TEST_DIES_S    480U
#define TEST_BACK_S    180U
#define TEST_LOST_MAX  5U
#define TEST_NO_LINKS  3U
#define TEST_REPEAT_S  900U
#define TEST_AS_LITE_6 (CC2564_TEST_PHONE | CC2564_TEST_CHIP)

static const struct {
  const char *name;
  uint8_t setup;
} s_test_steps[TEST_STEPS] = {
  // A phone checks an encrypted link it got nothing on for 30 s (LE Ping,
  // Bluetooth 4.1). Something sent in time keeps it from doing so.
  {"send 20 s", CC2564_TEST_SEND_20},
  {"send 45 s", CC2564_TEST_SEND_45},
};
//! Steps by what they should cost the battery, least first.
static const uint8_t s_test_order[TEST_STEPS] = {1U, 0U};

enum {
  TestNotRun,
  TestHeld,
  TestDead,   //!< Data died on a live link
  TestLost,   //!< Links kept ending, each time until a controller restart
  TestNoLink, //!< The phone connects, but not with this setup
  TestLater,  //!< Held, but data died once it was chosen
};

//! Kept in flash, to go on after a reboot.
static struct {
  uint8_t version;
  uint8_t step;
  uint8_t setup;
  uint8_t strikes;
  struct {
    uint8_t how;
    uint8_t lost;
    uint16_t secs;
  } result[TEST_STEPS];
} s_test = {.version = TEST_VERSION, .setup = CC2564_TEST_SEND_20};
static bool s_test_save;
static bool s_test_restart;
//! Waiting for the phone as without the test.
static bool s_test_parked;
//! The phone was there just before.
static bool s_test_unparked;
//! A link ended, with the controller started at this time.
static volatile uint64_t s_test_lost_at = UINT64_MAX;
static volatile uint32_t s_test_lost_age;
static volatile uint64_t s_test_lost_time;

static void prv_test_use(uint8_t setup) {
  s_test.setup = setup;
  s_test.strikes = 0U;
  s_test_parked = false;
  s_test_unparked = false;
  s_test_lost_at = UINT64_MAX;
  g_cc2564_test = setup;
  s_test_save = true;
  s_test_restart = true;
}

static void prv_test_load(void) {
  struct pbl_settings_file file;
  typeof(s_test) stored;

  if (pbl_settings_open(&file, TEST_FILE, TEST_FILE_SIZE) == 0) {
    if (pbl_settings_get(&file, "s", 1U, &stored, sizeof(stored)) == 0 &&
        stored.version == TEST_VERSION && stored.step <= TEST_STEPS) {
      s_test = stored;
    }
    pbl_settings_close(&file);
  }
  g_cc2564_test = s_test.setup;
}

static void prv_test_store(void) {
  struct pbl_settings_file file;
  int ret;

  s_test_save = false;
  ret = pbl_settings_open(&file, TEST_FILE, TEST_FILE_SIZE);
  if (ret == 0) {
    ret = pbl_settings_set(&file, "s", 1U, &s_test, sizeof(s_test));
    pbl_settings_close(&file);
  }
  if (ret != 0) {
    PBL_LOG_ERR("Link test not stored: %d", ret);
  }
}

//! Again and again, as the log keeps only the latest lines.
static void prv_test_log(void) {
  static const char *const s_how[] = {"not run", "HELD",    "data died",
                                      "links lost", "no link", "held, died later"};

  for (size_t i = 0U; i < TEST_STEPS; i++) {
    PBL_LOG_ERR("Result %u %s: %s, %u s, %u lost", (unsigned)i + 1U, s_test_steps[i].name,
                s_how[s_test.result[i].how], s_test.result[i].secs, s_test.result[i].lost);
  }
  PBL_LOG_ERR("Link test: %s %u, setup %02x", (s_test.step < TEST_STEPS) ? "running" : "done",
              s_test.step + 1U, s_test.setup);
}

//! What the controller says it is and can do. It answers the phone's feature
//! request by itself: bit 4 of the LE features is LE Ping.
static struct {
  bool read;
  int rc[5];
  struct ble_hci_ip_rd_local_ver_rp version;
  struct ble_hci_ip_rd_loc_supp_feat_rp lmp;
  struct ble_hci_le_rd_loc_supp_feat_rp le;
  struct ble_hci_le_rd_supp_states_rp states;
  struct ble_hci_ip_rd_loc_supp_cmd_rp commands;
} s_chip;

static void prv_chip_read(void) {
#define CHIP_READ(i, ogf, ocf, field) \
  s_chip.rc[i] = ble_hs_hci_cmd_tx(BLE_HCI_OP(ogf, ocf), nullptr, 0U, &s_chip.field, sizeof(s_chip.field))
  CHIP_READ(0, BLE_HCI_OGF_INFO_PARAMS, BLE_HCI_OCF_IP_RD_LOCAL_VER, version);
  CHIP_READ(1, BLE_HCI_OGF_INFO_PARAMS, BLE_HCI_OCF_IP_RD_LOC_SUPP_FEAT, lmp);
  CHIP_READ(2, BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_RD_LOC_SUPP_FEAT, le);
  CHIP_READ(3, BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_RD_SUPP_STATES, states);
  CHIP_READ(4, BLE_HCI_OGF_INFO_PARAMS, BLE_HCI_OCF_IP_RD_LOC_SUPP_CMD, commands);
#undef CHIP_READ
  s_chip.read = true;
}

static void prv_chip_log(void) {
  uint32_t c[16];

  if (!s_chip.read) {
    return;
  }
  memcpy(c, s_chip.commands.commands, sizeof(c));
  PBL_LOG_ERR("Chip read: %d %d %d %d %d", s_chip.rc[0], s_chip.rc[1], s_chip.rc[2], s_chip.rc[3],
              s_chip.rc[4]);
  PBL_LOG_ERR("Chip: HCI %u rev %04x, LMP %u sub %04x, maker %u", s_chip.version.hci_ver,
              le16toh(s_chip.version.hci_rev), s_chip.version.lmp_ver,
              le16toh(s_chip.version.lmp_subver), le16toh(s_chip.version.manufacturer));
  PBL_LOG_ERR("Chip LE features %08lx %08lx, LE Ping %u", (unsigned long)(s_chip.le.features >> 32),
              (unsigned long)s_chip.le.features, (unsigned)((s_chip.le.features >> 4) & 1U));
  PBL_LOG_ERR("Chip LMP features %08lx %08lx, LE states %08lx %08lx",
              (unsigned long)(s_chip.lmp.features >> 32), (unsigned long)s_chip.lmp.features,
              (unsigned long)(s_chip.states.states >> 32), (unsigned long)s_chip.states.states);
  for (size_t i = 0U; i < 16U; i += 4U) {
    PBL_LOG_ERR("Chip commands from byte %u: %08lx %08lx %08lx %08lx", (unsigned)i * 4U,
                (unsigned long)c[i], (unsigned long)c[i + 1U], (unsigned long)c[i + 2U],
                (unsigned long)c[i + 3U]);
  }
}

//! Stay with the cheapest that held, or with what lite.6 did.
static void prv_test_choose(void) {
  uint8_t setup = TEST_AS_LITE_6;

  for (size_t i = 0U; i < TEST_STEPS; i++) {
    if (s_test.result[s_test_order[i]].how == TestHeld) {
      setup = s_test_steps[s_test_order[i]].setup;
      break;
    }
  }
  prv_test_use(setup);
}

static void prv_test_finish(uint8_t how, uint32_t secs) {
  s_test.result[s_test.step].how = how;
  s_test.result[s_test.step].secs = (uint16_t)PBL_MIN(secs, UINT16_MAX);
  s_test.step++;
  if (s_test.step < TEST_STEPS) {
    prv_test_use(s_test_steps[s_test.step].setup);
  } else {
    prv_test_choose();
  }
  prv_test_log();
}

static void prv_test_failed(uint8_t how, uint32_t age) {
  PBL_LOG_ERR("Link test: %02x failed after %lu s, %lu map changes, last %lu s ago", g_cc2564_test,
              (unsigned long)age, (unsigned long)s_map_changes,
              (unsigned long)prv_secs_since(s_map_changed_at));
  if (s_test.step < TEST_STEPS) {
    prv_test_finish(how, age);
    return;
  }
  for (size_t i = 0U; i < TEST_STEPS; i++) {
    if (s_test_steps[i].setup == s_test.setup) {
      s_test.result[i].how = TestLater;
      s_test.result[i].secs = (uint16_t)PBL_MIN(age, UINT16_MAX);
      prv_test_choose();
      prv_test_log();
      return;
    }
  }
}

static void prv_test_strike(uint8_t how) {
  s_test.strikes++;
  s_test_save = true;
  if (s_test.strikes >= ((how == TestLost) ? TEST_LOST_MAX : TEST_NO_LINKS)) {
    prv_test_finish(how, 0U);
  }
}

//! The phone may be away, or the setup keep it from connecting. To tell, wait
//! for it as without the test: only if it comes then, it was the setup.
static void prv_test_check_no_link(bool linked) {
  static uint64_t s_since;

  if (linked || s_since == 0U || s_test_restart) {
    s_since = pbl_uptime_ticks();
    return;
  }
  if (s_test_parked || s_test.step >= TEST_STEPS || prv_secs_since(s_since) < TEST_NO_LINK_S) {
    return;
  }
  PBL_LOG_ERR("Link test: no link with %02x", g_cc2564_test);
  s_since = pbl_uptime_ticks();
  if (s_test_unparked) {
    s_test_unparked = false;
    const uint8_t step = s_test.step;
    prv_test_strike(TestNoLink);
    if (s_test.step != step) {
      return;
    }
  }
  s_test_parked = true;
  g_cc2564_test = 0U;
  s_test_restart = true;
}

//! Nothing answers a write command, and a service declaration takes none.
static void prv_test_send(uint16_t conn_handle) {
  static const uint8_t zero;
  const uint32_t quiet = prv_secs_since(PBL_MAX(s_last_acl_tx_ticks, s_link_since));

  // Looked at every TEST_PERIOD_S
  if ((cc2564_test_has(CC2564_TEST_SEND_20) && quiet >= 20U - TEST_PERIOD_S) ||
      (cc2564_test_has(CC2564_TEST_SEND_45) && quiet >= 45U - TEST_PERIOD_S)) {
    static int s_last_rc;
    const int rc = ble_gattc_write_no_rsp_flat(conn_handle, 1U, &zero, sizeof(zero));
    if (rc != s_last_rc) {
      PBL_LOG_ERR("Link test: send %d", rc);
    }
    s_last_rc = rc;
  }
}

//! On a link. @return whether to restart the controller.
static bool prv_test_on_link(uint16_t conn_handle) {
  static uint64_t s_link;
  static uint8_t s_map[5];
  uint8_t map[5];

  if (s_link != s_link_since) {
    s_link = s_link_since;
    s_test_held = false;
    s_map_changes = 0U;
    s_map_changed_at = s_link_since;
    if (s_test_parked) {
      s_test_parked = false;
      s_test_unparked = true;
      g_cc2564_test = s_test.setup;
      return true;
    }
    s_test_unparked = false;
    // A phone that was only out of reach needs no controller restart.
    const bool lost = s_test_lost_at != UINT64_MAX && s_test_lost_at != s_cc2564_restarted_at;
    s_test_lost_at = UINT64_MAX;
    if (lost) {
      const uint32_t away = (uint32_t)((s_link_since - s_test_lost_time) / PBL_TICK_HZ);
      PBL_LOG_ERR("Link test: %02x lost after %lu s, back after %lu s", g_cc2564_test,
                  (unsigned long)s_test_lost_age, (unsigned long)away);
      if (s_test_lost_age >= TEST_DIES_S && away <= TEST_BACK_S) {
        prv_test_failed(TestLost, s_test_lost_age);
        return s_test_restart;
      }
      if (s_test.step < TEST_STEPS) {
        const uint8_t step = s_test.step;
        s_test.result[step].lost++;
        prv_test_strike(TestLost);
        if (s_test.step != step) {
          return true;
        }
      }
    }
  }
  const uint32_t age = prv_secs_since(s_link_since);

  prv_test_send(conn_handle);

  // The phone changes the channel map with link layer requests.
  if (cc2564_test_has(CC2564_TEST_CHIP) && ble_hs_hci_read_chan_map(conn_handle, map) == 0 &&
      memcmp(map, s_map, sizeof(map)) != 0) {
    memcpy(s_map, map, sizeof(map));
    s_map_changes++;
    s_map_changed_at = pbl_uptime_ticks();
    PBL_LOG_ERR("Map %lu at %lu s: %02x%02x%02x%02x%02x", (unsigned long)s_map_changes,
                (unsigned long)age, map[4], map[3], map[2], map[1], map[0]);
  }

  // Only with data from the phone since its last question
  if (!s_test_held && age >= TEST_HELD_S && s_probe_at == 0U &&
      prv_secs_since(s_last_acl_ticks) <= TEST_ASK_S + TEST_PERIOD_S) {
    s_test_held = true;
    PBL_LOG_ERR("Link test: %02x held for 25 minutes", g_cc2564_test);
    if (s_test.step < TEST_STEPS) {
      prv_test_finish(TestHeld, age);
    }
  }
  return false;
}
#endif

static int prv_watch_gap_event(struct ble_gap_event *event, void *arg) {
  if (event->type == BLE_GAP_EVENT_CONNECT && event->connect.status == 0) {
    s_link_since = pbl_uptime_ticks();
    s_last_acl_ticks = s_link_since;
    s_probe_at = 0U;
#ifdef CONFIG_BT_CC2564_LINK_TEST
    PBL_LOG_ERR("Link up, setup %02x", g_cc2564_test);
    pbl_delayed_work_reschedule(&pbl_sys_workq, &s_watch_work, PBL_NO_WAIT);
#endif
#ifdef CONFIG_BT_CC2564_LINK_TEST
  } else if (event->type == BLE_GAP_EVENT_CONN_UPDATE) {
    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(event->conn_update.conn_handle, &desc) == 0) {
      PBL_LOG_ERR("Link: itvl %u lat %u", desc.conn_itvl, desc.conn_latency);
    }
#endif
  } else if (event->type == BLE_GAP_EVENT_DISCONNECT) {
    PBL_LOG_ERR("Link ended: 0x%04x after %lu s, chip up %lu s, no data %lu s, itvl %u lat %u",
                (unsigned)event->disconnect.reason, (unsigned long)prv_secs_since(s_link_since),
                (unsigned long)prv_secs_since(s_cc2564_restarted_at),
                (unsigned long)prv_secs_since(s_last_acl_ticks), event->disconnect.conn.conn_itvl,
                event->disconnect.conn.conn_latency);
#ifdef CONFIG_BT_CC2564_LINK_TEST
    // A minute: links that never worked tell nothing. A phone that leaves
    // looks the same, see the time without data.
    if (event->disconnect.reason >= BLE_HS_ERR_HCI_BASE &&
        event->disconnect.reason != BLE_HS_HCI_ERR(BLE_ERR_REM_USER_CONN_TERM) &&
        prv_secs_since(s_link_since) >= 60U) {
      s_test_lost_age = prv_secs_since(s_link_since);
      s_test_lost_time = pbl_uptime_ticks();
      s_test_lost_at = s_cc2564_restarted_at;
    }
#endif
  }
  return 0;
}

// Data can stop both ways on a link that stays up, with the controller still
// answering commands. So on a quiet link, ask the phone too: any answer to a
// read will do, also an error. Without one, log where the packets are and
// restart the controller. A phone that never answers is not asked again, as
// the host ends the link when a read times out (30 s).
#define PROBE_LOG_S     10U
#define PROBE_DEAD_S    20U
#define PROBE_MAX_FAILS 2U
#define COUNTERS_LOG_S  300U

extern uint16_t ble_hs_hci_avail_pkts;

static bool s_probe_logged;
static bool s_probe_worked;
static uint8_t s_probe_fails;

static void prv_log_counters(void) {
  PBL_LOG_ERR("ACL sent %lu (%lu s ago) done %lu (%lu s) got %lu (%lu s)", (unsigned long)s_acl_tx,
              (unsigned long)prv_secs_since(s_last_acl_tx_ticks), (unsigned long)s_acl_completed,
              (unsigned long)prv_secs_since(s_last_acl_done_ticks), (unsigned long)s_acl_rx,
              (unsigned long)prv_secs_since(s_last_acl_ticks));
  PBL_LOG_ERR("Link %lu s: credits %u mbufs %d hcill %d collisions %lu (%lu s) rx err %lu",
              (unsigned long)prv_secs_since(s_link_since), ble_hs_hci_avail_pkts,
              os_msys_num_free(), (int)s_hcill, (unsigned long)s_hcill_collisions,
              (unsigned long)prv_secs_since(s_hcill_collision_ticks), (unsigned long)s_rx_errors);
}

//! @return whether data on the link is dead.
static bool prv_probe_check(uint16_t conn_handle) {
  static uint64_t s_counters_at;

  if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
    s_probe_at = 0U;
    s_counters_at = 0U;
    return false;
  }
  if (s_counters_at == 0U || prv_secs_since(s_counters_at) >= COUNTERS_LOG_S) {
    s_counters_at = pbl_uptime_ticks();
    prv_log_counters();
  }
  if (s_probe_at == 0U) {
    return false;
  }
  if (s_last_acl_ticks > s_probe_at) {
    s_probe_at = 0U;
#ifdef CONFIG_BT_CC2564_LINK_TEST
    if (s_probe_logged) {
      PBL_LOG_ERR("The phone answered after all");
    }
#endif
    s_probe_worked = true;
    s_probe_fails = 0U;
    return false;
  }

  const uint32_t age = prv_secs_since(s_probe_at);
  if (age >= PROBE_LOG_S && !s_probe_logged) {
    s_probe_logged = true;
    PBL_LOG_ERR("No answer from the phone for %lu s", (unsigned long)age);
    prv_log_counters();
  }
  if (age < PROBE_DEAD_S) {
    return false;
  }
  s_probe_at = 0U;
  if (!s_probe_worked) {
    s_probe_fails++;
    return false;
  }
  PBL_LOG_ERR("Data dead on a live link: restarting");
  prv_log_counters();
  return true;
}

static void prv_probe_phone(uint16_t conn_handle) {
  if (s_probe_at != 0U || s_probe_fails >= PROBE_MAX_FAILS) {
    return;
  }
  const uint64_t now = pbl_uptime_ticks();
  if (ble_gattc_read(conn_handle, 1U, nullptr, nullptr) == 0) {
    s_probe_logged = false;
    s_probe_at = now;
  }
}

static void prv_watch_ask(uint16_t conn_handle) {
  static uint32_t s_held;
  static bool s_rssi_works;
  const uint32_t evts = s_num_evts;
  const uint32_t acl = s_acl_rx;
  const int hcill = s_hcill;
  const int cts = cc2564_cts_clear();
  uint32_t random;
  int8_t rssi;
  int rc;

  if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
    rc = ble_hs_hci_rand(&random, sizeof(random));
  } else {
    rc = ble_gap_conn_rssi(conn_handle, &rssi);
    s_rssi_works |= (rc == 0);
  }

  // One event is the answer; what came before it had been waiting.
  const uint32_t answered = s_num_evts - evts;
  const uint32_t held_evts = (answered > 0U) ? answered - 1U : 0U;
  const uint32_t held_acl = s_acl_rx - acl;
  if (rc != BLE_HS_ETIMEOUT_HCI && (held_evts != 0U || held_acl != 0U) &&
      (++s_held <= 10U || (s_held % 64U) == 0U)) {
    PBL_LOG_ERR("CC2564 held %lu events, %lu ACL (%lu): hcill %d cts %d, false %lu, rx err %lu",
                (unsigned long)held_evts, (unsigned long)held_acl, (unsigned long)s_held, hcill,
                cts, (unsigned long)s_hcill_false_wakes, (unsigned long)s_rx_errors);
  }

  // The link is gone in the controller but its end never reached the host.
  struct ble_gap_conn_desc desc;
  if (rc == BLE_HS_HCI_ERR(BLE_ERR_UNK_CONN_ID) && s_rssi_works &&
      ble_gap_conn_find(conn_handle, &desc) == 0) {
    PBL_LOG_ERR("CC2564 lost link %u", conn_handle);
    prv_request_restart();
  }
}

static void prv_watch_work_fn(struct pbl_work *work) {
  static uint64_t s_down_since;
  static uint32_t s_down_limit_s = WATCH_DOWN_MIN_S;
  static bool s_was_connected;
  const uint64_t quiet_ticks = (uint64_t)WATCH_QUIET_S * PBL_TICK_HZ;
  uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;

  // Refused once registered
  (void)ble_gap_event_listener_register(&s_watch_listener, prv_watch_gap_event, nullptr);

  ble_gap_conn_foreach_handle(prv_watch_conn_cb, &conn_handle);
#ifdef CONFIG_BT_CC2564_LINK_TEST
  // Also when the host cannot sync
  if (ble_hs_is_enabled()) {
    prv_test_check_no_link(conn_handle != BLE_HS_CONN_HANDLE_NONE);
  }
  static uint64_t s_logged_at;
  if (s_logged_at == 0U || prv_secs_since(s_logged_at) >= TEST_REPEAT_S) {
    s_logged_at = pbl_uptime_ticks();
    prv_test_log();
    prv_chip_log();
  }
  if (s_test_save) {
    prv_test_store();
  }
  if (s_test_restart) {
    s_test_restart = false;
    if (s_controller_state == ControllerStateReady) {
      prv_request_restart();
    }
  }
#endif
  if (s_controller_state == ControllerStateReady && ble_hs_synced()) {
#ifdef CONFIG_BT_CC2564_LINK_TEST
    if (!s_chip.read) {
      prv_chip_read();
      prv_chip_log();
    }
    static uint64_t s_le_host_set_for = UINT64_MAX;
    if (cc2564_test_has(CC2564_TEST_START) && s_le_host_set_for != s_cc2564_restarted_at) {
      s_le_host_set_for = s_cc2564_restarted_at;
      static const uint8_t le_host[] = {1, 0};
      const int rc = ble_hs_hci_cmd_tx(OP_WRITE_LE_HOST_SUPPORT, le_host, sizeof(le_host), nullptr, 0U);
      PBL_LOG_ERR("CC2564 test %02x: LE host %d", g_cc2564_test, rc);
    }
    if (conn_handle != BLE_HS_CONN_HANDLE_NONE && prv_test_on_link(conn_handle)) {
      s_test_restart = true;
    }
#endif
    // Leave the controller of a quiet link alone, except as lite.6 did.
    if ((pbl_uptime_ticks() - s_last_rx_ticks) >= quiet_ticks &&
        (conn_handle == BLE_HS_CONN_HANDLE_NONE || cc2564_test_has(CC2564_TEST_CHIP))) {
      prv_watch_ask(conn_handle);
    }
    if (prv_probe_check(conn_handle)) {
#ifdef CONFIG_BT_CC2564_LINK_TEST
      prv_test_failed(TestDead, prv_secs_since(s_link_since));
      if (s_test_save) {
        prv_test_store();
      }
      s_test_restart = false;
#endif
      prv_request_restart();
    } else if (conn_handle != BLE_HS_CONN_HANDLE_NONE &&
               prv_secs_since(s_last_acl_ticks) >= TEST_ASK_S) {
      prv_probe_phone(conn_handle);
    }
  }

  const uint64_t now = pbl_uptime_ticks();
  const bool synced = ble_hs_synced();
  if (!ble_hs_is_enabled() || (synced && conn_handle != BLE_HS_CONN_HANDLE_NONE)) {
    s_was_connected = ble_hs_is_enabled();
    s_down_since = 0U;
    s_down_limit_s = WATCH_DOWN_MIN_S;
  } else if (synced && !s_was_connected) {
    s_down_since = 0U;
  } else if (s_down_since == 0U) {
    s_down_since = now;
  } else if ((now - s_down_since) >= (uint64_t)s_down_limit_s * PBL_TICK_HZ) {
    PBL_LOG_ERR("No link for %lu s: synced %d state %d hcill %d adv %d cmd %04x reply %04x",
                (unsigned long)s_down_limit_s, synced, (int)s_controller_state, (int)s_hcill,
                ble_gap_adv_active(), s_last_cmd, s_last_reply_cmd);
    s_down_since = now;
    s_down_limit_s = PBL_MIN(s_down_limit_s * 5U, WATCH_DOWN_MAX_S);
    prv_request_restart();
  }

  // Due once it has been quiet for long enough, not a whole period later.
#ifdef CONFIG_BT_CC2564_LINK_TEST
  if (conn_handle != BLE_HS_CONN_HANDLE_NONE) {
    pbl_delayed_work_reschedule(&pbl_sys_workq, &s_watch_work, PBL_TICKS(TEST_PERIOD_S * PBL_TICK_HZ));
    return;
  }
#endif
  if (s_probe_at != 0U) {
    pbl_delayed_work_reschedule(&pbl_sys_workq, &s_watch_work,
                                PBL_TICKS(PROBE_LOG_S * PBL_TICK_HZ));
    return;
  }
  const uint64_t last =
      (conn_handle == BLE_HS_CONN_HANDLE_NONE) ? s_last_rx_ticks : s_last_acl_ticks;
  const uint64_t quiet = now - PBL_MIN(now, last);
  pbl_delayed_work_reschedule(
      &pbl_sys_workq, &s_watch_work,
      PBL_TICKS((quiet < quiet_ticks) ? quiet_ticks - quiet + 1U : quiet_ticks));
}
#endif

void ble_transport_ll_init(void) {
  hci_h4_sm_init(&s_hci_h4sm, &s_hci_h4_allocs_from_ll, prv_hci_frame_cb);
  ble_transport_register_put_acl_from_ll_cb(prv_acl_put_signal);
#ifdef CONFIG_BT_CC2564_LINK_TEST
  prv_test_load(); // before the controller starts
#endif

  struct pbl_thread_attr attr = {
    .name = "NimbleHCI",
    .entry = prv_hci_task_main,
    .prio = CONFIG_NIMBLE_HCI_THREAD_PRIO,
    .privileged = true,
    .stack = s_hci_task_stack,
    .stack_size = sizeof(s_hci_task_stack),
  };

#if !defined(CONFIG_BT_CONTROLLER_DA1468X) && !defined(CONFIG_BT_CONTROLLER_CC2564)
  prv_uart_start();
#endif

  PBL_ASSERTN(pbl_thread_create(&s_hci_thread, &attr) == 0);
  pebble_task_register(PebbleTask_BTHCI, &s_hci_thread);
#ifdef CONFIG_BT_CC2564_SLEEP
  pbl_delayed_work_reschedule(&pbl_sys_workq, &s_watch_work, PBL_MSEC(1000U));
#endif
}

bool pbl_bt_hci_uart_wait_ready(uint32_t timeout_ms) {
  const uint32_t step_ms = 50U;

  for (uint32_t waited = 0U; s_controller_state == ControllerStatePending; waited += step_ms) {
    if (waited >= timeout_ms) {
      return false;
    }
    pbl_task_wdt_feed_self();
    pbl_thread_sleep(PBL_MSEC(step_ms));
  }

  return s_controller_state == ControllerStateReady;
}

void pbl_bt_hci_uart_snapshot(void) {
  // Keep the first reset since boot: later ones follow from it.
  if (s_reset_snapshot[0] != '\0') {
    return;
  }
  snprintf(s_reset_snapshot, sizeof(s_reset_snapshot), "%04x>%04x/%u a%lu n%lu",
           (unsigned)s_last_cmd, (unsigned)s_last_reply_cmd, (unsigned)s_last_reply_len,
           (unsigned long)s_acl_tx, (unsigned long)s_acl_completed);
}

uint32_t pbl_bt_hci_uart_acl_clamped(void) {
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  return s_acl_clamped;
#else
  return 0U;
#endif
}

void pbl_bt_hci_uart_copy_rx_stats(char *buf, size_t len) {
#ifdef CONFIG_BT_CC2564_SLEEP
  static const char states[] = {'A', 'S', 'W', 'C'};
  snprintf(buf, len, "%c z%lu c%lu h%lu r%lu f%lu", states[s_hcill], (unsigned long)s_hcill_sleeps,
           (unsigned long)s_hcill_ctrl_wakes, (unsigned long)s_hcill_host_wakes,
           (unsigned long)s_hcill_wake_retries, (unsigned long)s_hcill_false_wakes);
#elifdef CONFIG_BT_CONTROLLER_DA1468X
  snprintf(buf, len, "R%lu %c%lu!%lu z%lu r%lu o%lu d%lu u%04x@%04x g%lu/%04x",
           (unsigned long)s_reboots, s_flow_control ? 'F' : 'p', (unsigned long)s_tx_flow_waits,
           (unsigned long)s_tx_flow_forced, (unsigned long)s_sleeps, (unsigned long)s_rx_pauses,
           (unsigned long)s_rx_overruns, (unsigned long)s_rx_dropped_bytes,
           (unsigned)s_unknown_msg_id, (unsigned)s_unknown_task_id, (unsigned long)s_dgtl_skipped,
           (unsigned)s_last_gtl_msg_id);
#else
  buf[0] = '\0';
#endif
}

uint16_t pbl_bt_hci_uart_le_acl_len_reported(void) {
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  return s_le_acl_len_reported;
#else
  return 0U;
#endif
}

void pbl_bt_hci_uart_controller_unresponsive(void) {
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  s_reboot_requested = true;
  pbl_sem_give(&s_rx_ready);
#elifdef CONFIG_BT_CC2564_SLEEP
  if (s_controller_state != ControllerStateReady ||
      (s_cc2564_restarts > 0U && (pbl_uptime_ticks() - s_cc2564_restarted_at) <
                                     (uint64_t)RESTART_GRACE_S * PBL_TICK_HZ)) {
    return;
  }
  PBL_LOG_ERR("CC2564 no answer: cmd %04x reply %04x hcill %d cts %d h4 %d rx err %lu", s_last_cmd,
              s_last_reply_cmd, (int)s_hcill, cc2564_cts_clear(), s_hci_h4sm.state,
              (unsigned long)s_rx_errors);
  prv_request_restart();
#endif
}

const char *pbl_bt_hci_uart_reset_snapshot(void) {
  return s_reset_snapshot;
}

void pbl_bt_hci_uart_copy_status(char *buf, size_t len) {
  snprintf(buf, len, "%04x:%02x !%04x:%02x", (unsigned)s_last_reply_cmd,
           (unsigned)s_last_reply_status, (unsigned)s_last_fail_cmd, (unsigned)s_last_fail_status);
}

#ifdef CONFIG_BT_CC2564_LINK_TEST
//! Commands the stock firmware does not send: answer them here.
static bool prv_test_answer_here(struct ble_hci_cmd *cmd, bool fresh) {
  static const uint8_t all_events[] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x3f};

  if (s_last_cmd == BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_RD_REM_FEAT)) {
    return true;
  }
  if (!cc2564_test_has(CC2564_TEST_START)) {
    return false;
  }
  switch (s_last_cmd) {
    case HCI_OP_RESET:
      if (fresh) {
        s_rnd_in_use_valid = false;
      }
      return fresh;
    case BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND, BLE_HCI_OCF_CB_SET_EVENT_MASK):
      if (cmd->length == sizeof(all_events)) {
        memcpy(cmd->data, all_events, sizeof(all_events));
      }
      return false;
    case BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_SET_EVENT_MASK):
    case BLE_HCI_OP(BLE_HCI_OGF_LE, BLE_HCI_OCF_LE_WR_SUGG_DEF_DATA_LEN):
      return true;
    default:
      return false;
  }
}
#endif

int ble_transport_to_ll_cmd_impl(void *buf) {
  struct ble_hci_cmd *cmd = buf;
  uint8_t type = HCI_H4_CMD;

  s_last_cmd = le16toh(cmd->opcode);
#ifdef CONFIG_BT_CONTROLLER_CC2564
  s_last_cmd_ticks = pbl_uptime_ticks();
#endif
#ifdef CONFIG_BT_CONTROLLER_DA1468X
  if (s_last_cmd == BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND, BLE_HCI_OCF_CB_RESET)) {
    prv_acl_track_reset();
  }
  if (s_last_cmd == HCI_OP_LE_SET_PRIVACY_MODE) {
    ble_transport_free(buf);
    s_fake_privacy_mode_reply = true;
    pbl_sem_give(&s_rx_ready);
    return 0;
  }
#endif

#ifdef CONFIG_BT_CONTROLLER_CC2564
  if (prv_is_ll_privacy_cmd(s_last_cmd) && prv_queue_fake_reply(s_last_cmd)) {
    ble_transport_free(buf);
    return 0;
  }
#ifdef CONFIG_BT_CC2564_LINK_TEST
  const bool fresh = s_cc2564_fresh;
  s_cc2564_fresh = false;
  if (prv_test_answer_here(cmd, fresh) && prv_queue_fake_reply(s_last_cmd)) {
    ble_transport_free(buf);
    return 0;
  }
#endif
#endif

#ifdef CONFIG_BT_CC2564_SLEEP
  if (!prv_hcill_lock_awake()) {
    ble_transport_free(buf);
    return 0;
  }
#else
  pbl_mutex_lock(&s_tx_mutex, PBL_FOREVER);
#endif
#ifdef HCI_UART_PINNED_RPA
  if (s_last_cmd == HCI_OP_LE_SET_RANDOM_ADDR && cmd->length == sizeof(s_local_rpa)) {
    if (s_local_rpa_set) {
      memcpy(cmd->data, s_local_rpa, sizeof(s_local_rpa));
    }
    memcpy(s_rnd_sent, cmd->data, sizeof(s_rnd_sent));
  } else if (s_last_cmd == HCI_OP_RESET) {
    s_rnd_in_use_valid = false;
  }
#endif
  prv_write(&type, 1U);
  prv_write(buf, sizeof(*cmd) + cmd->length);
  pbl_mutex_unlock(&s_tx_mutex);

  ble_transport_free(buf);

  return 0;
}

int ble_transport_to_ll_acl_impl(struct os_mbuf *om) {
  prv_write_mbuf(HCI_H4_ACL, om);
  return 0;
}

int ble_transport_to_ll_iso_impl(struct os_mbuf *om) {
  prv_write_mbuf(HCI_H4_ISO, om);
  return 0;
}
