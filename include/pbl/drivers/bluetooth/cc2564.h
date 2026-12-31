/* SPDX-FileCopyrightText: 2026 Brian Silvestri */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdbool.h>

#include <pbl/drivers/exti.h>

/**
 * @defgroup drivers_bluetooth_cc2564 CC2564
 * @ingroup drivers_bluetooth
 * @brief TI CC2564B HCI controller (snowy).
 * @{
 */

/**
 * @brief Power the controller up and load TI's init script.
 *
 * Leaves the board's BT_HCI_UART at the HCI baud rate with its receive
 * interrupt off, for the H4 transport to take over.
 *
 * @return false if the controller did not start; it is then left off.
 */
bool cc2564_boot(void);

/**
 * @brief Record that the controller stopped taking data (the transport then
 * restarts it), with the transport's state at the time.
 */
void cc2564_report_stall(bool rx_paused, bool evt_waiting);

/**
 * @brief Hold the controller in shutdown, as before a reset, so it starts
 * from power-on reset next boot. Safe from any context.
 */
void cc2564_shutdown(void);

/**
 * @brief Whether the controller sent HCILL_GO_TO_SLEEP_IND during boot,
 * clearing the flag. The transport must then answer it.
 */
bool cc2564_take_sleep_ind(void);

/**
 * @brief Hold our RTS high so the controller cannot send (eHCILL sleep), or
 * hand it back to the UART's flow control.
 */
void cc2564_hold_rts(bool hold);

/** @brief Call @p cb on the controller's wake pulse on our CTS. */
void cc2564_cts_wake_enable(ExtiHandlerCallback cb);

/**
 * @brief Send a one-byte eHCILL message, even if the sleeping controller
 * holds our CTS deasserted. With the transport's TX lock held.
 */
void cc2564_send_hcill(uint8_t msg);

/** @brief Stop watching CTS for the wake pulse. */
void cc2564_cts_wake_disable(void);

/** @brief Whether the controller lets us send (holds our CTS asserted). */
bool cc2564_cts_clear(void);

#ifdef CONFIG_BT_CC2564_LINK_TEST
/** What the link test changes. The first four change one
 * thing each and leave a quiet link alone. */
enum cc2564_test {
  CC2564_TEST_LATENCY_0 = 1 << 0, /**< Slow interval, but no peripheral latency */
  CC2564_TEST_CLOCK = 1 << 1,     /**< Without the script's second fast clock command */
  CC2564_TEST_SLEEP = 1 << 2,     /**< The stock firmware's sleep timing */
  CC2564_TEST_START = 1 << 3,     /**< The stock firmware's other commands on starting */
  CC2564_TEST_PHONE = 1 << 4,     /**< Ask the phone every 10 s */
  CC2564_TEST_CHIP = 1 << 5,      /**< Read the channel map every 5 s */
  CC2564_TEST_SEND_20 = 1 << 6,   /**< Send the phone something every 20 s */
  CC2564_TEST_SEND_45 = 1 << 7,   /**< The same every 45 s */
};
/** The switches in use. */
extern volatile uint8_t g_cc2564_test;

static inline bool cc2564_test_has(enum cc2564_test test) {
  return (g_cc2564_test & test) != 0;
}
#endif

/** @brief How far the last boot got, for diagnostics. */
const char *cc2564_status(void);

/** @brief HCI version, manufacturer and LMP subversion the chip reported. */
const char *cc2564_chip_id(void);

/** @} */
