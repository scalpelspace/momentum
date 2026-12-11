/*******************************************************************************
 * @file can.c
 * @brief General driver abstracting STM32 HAL: CAN.
 *******************************************************************************
 */

/** Includes. *****************************************************************/

#include "can.h"
#include "configuration.h"
#include "uid_hash48.h"
#include <stdint.h>
#include <string.h>

/** Definitions. **************************************************************/

// Node IDs occupy 5 bits with the top of the range reserved for broadcast, so
// anything at or above it would collide. 0 (unassigned) passes here and is
// narrowed by the allocation mode check below.
#if DEFAULT_CAN_NODE_ID >= CAN_ID_NODE_ID_BROADCAST
#error "DEFAULT_CAN_NODE_ID must be in the range [0, 30]."
#endif

// A node that refuses reassignment advertises the Node ID it holds so the
// allocator can reserve it. Node ID 0 (unassigned) carries no such claim, and
// can_id_allocatee_start() rejects the combination outright.
#if !defined(ALLOW_CAN_NODE_ID_ALLOCATION) &&                                  \
    DEFAULT_CAN_NODE_ID == CAN_ID_NODE_ID_UNASSIGNED
#error                                                                         \
    "DEFAULT_CAN_NODE_ID must be [1, 30] without ALLOW_CAN_NODE_ID_ALLOCATION"
#endif

/** Private variables. ********************************************************/

// Transmit variables.
static CAN_TxHeaderTypeDef tx_header;
static uint32_t tx_mailbox;

/** Public variables. *********************************************************/

// Mutable runtime copy.
can_message_t mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_COUNT];
can_node_id_t can_node_id = DEFAULT_CAN_NODE_ID;

/** Private functions. ********************************************************/

/**
 * @brief Process CAN bus messages based on the configured message structs.
 *
 * This function iterates over the statically allocated CAN bus messages and
 * checks whether the incoming message's ID and DLC match the configuration.
 * If a match is found and a receiver handler exists, that handler is invoked.
 *
 * @param header Pointer to the CAN RX header.
 * @param data Pointer to the raw data of the CAN message.
 */
static void process_can_message(const CAN_RxHeaderTypeDef *header,
                                const uint8_t *data) {
  if (header->IDE == CAN_ID_EXT) { // Return on extended CAN IDs.
    // can_fault(); // TODO: IMPLEMENT.
    return;
  }
  if (header->RTR == CAN_RTR_REMOTE) { // Return on remote frames.
    // can_fault(); // TODO: IMPLEMENT.
    return;
  }

  // CAN ID allocatee callbacks. Run in both allocation modes: a node holding a
  // fixed Node ID still answers DISCOVER so the allocator reserves that ID
  // rather than handing it to another node. The assignment callback is a no-op
  // for CAN_ALLOC_MODE_NOT_REASSIGNABLE (rejected inside the allocatee).
  // TODO: Overhead here, reduce via control flag or extended state variable?
  const can_header_t simple_header = {
      .standard_id = header->StdId,
      .extended_id = 0u,
      .ide = 0u,
      .dlc = header->DLC,
      .rtr = 0u,
  };
  can_rx_can_id_allocatee_discovery(&simple_header, data);
  can_rx_can_id_allocatee_assignment(&simple_header, data);

  // Execute DBC specified callbacks.
  for (int i = 0; i < MOMENTUM_CAN_DBC_IDX_COUNT; i++) {
    // Check if the message ID matches.
    if ((header->StdId & mod_dbc_messages[i].id_mask) ==
        mod_dbc_messages[i].message_id) {

      // Check if the message DLC matches, or if no check required (dlc == 0).
      if (mod_dbc_messages[i].dlc == 0 ||
          header->DLC == mod_dbc_messages[i].dlc) {

        // Call the rx_handler if it exists.
        // TODO: Use of function pointers as CAN Rx and Tx handlers need to be
        //  fully evaluated.
        if (mod_dbc_messages[i].rx_handler) {
          mod_dbc_messages[i].rx_handler(&simple_header, data);
        }
      } else {
        // Handle ID/DLC mismatch fault.
        // can_fault(); // TODO: IMPLEMENT.
        continue;
      }
    }
  }
}

/**
 * @brief Adopt a Node ID, patching every DBC message ID to match.
 *
 * Shared by both assignment paths: the pre-compile time ID applied in
 * can_db_init() and the runtime ID delivered by the allocatee.
 *
 * @param node_id Node ID to adopt, must be in range [0, 30].
 */
static void can_apply_node_id(const can_node_id_t node_id) {
  can_node_id = node_id; // Update CAN node ID.

  // Patch all DBC message IDs with the node_id.
  for (int i = 0; i < MOMENTUM_CAN_DBC_IDX_COUNT; i++) {
    can_message_id_t msg_id;
    can_id_unpack(mod_dbc_messages[i].message_id, &msg_id, NULL);
    can_id_pack(msg_id, node_id, (can_id_t *)&mod_dbc_messages[i].message_id);
  }
}

/** User implementations into STM32 HAL (overwrite weak HAL functions). *******/

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8] = {0};

  // Receive the CAN message.
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
    // Process the received message.
    process_can_message(&rx_header, rx_data);
  }
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan) {
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8] = {0};

  // Receive the CAN message.
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rx_header, rx_data) == HAL_OK) {
    // Process the received message.
    process_can_message(&rx_header, rx_data);
  }
}

/** Public functions. *********************************************************/

void can_init(void) {
  // Configure CAN bus filters.
  CAN_FilterTypeDef can_filter_config;
  can_filter_config.FilterActivation = CAN_FILTER_ENABLE; // Enable the filter.
  can_filter_config.FilterBank = 0; // Assign filter to bank 0.
  can_filter_config.FilterFIFOAssignment = CAN_FILTER_FIFO0; // Use FIFO0.
  // Set filter to accept all IDs.
  can_filter_config.FilterIdHigh = 0x0000;
  can_filter_config.FilterIdLow = 0x0000;
  // Set mask to 0 so that no bits are filtered, allow all messages.
  can_filter_config.FilterMaskIdHigh = 0x0000;
  can_filter_config.FilterMaskIdLow = 0x0000;
  // Use mask mode (compare message ID with mask).
  can_filter_config.FilterMode = CAN_FILTERMODE_IDMASK;
  // Use 32-bit filter scale.
  can_filter_config.FilterScale = CAN_FILTERSCALE_32BIT;
  // Filter bank config for single CAN setup.
  can_filter_config.SlaveStartFilterBank = 14;

  // Apply filter settings to CAN.
  HAL_CAN_ConfigFilter(&HCAN, &can_filter_config);

  // Start CAN.
  HAL_CAN_Start(&HCAN);

  // Enable interrupts.
  HAL_CAN_ActivateNotification(&HCAN, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void can_db_init(void) {
  // Create the mutable copy of the DBC into RAM.
  memcpy(mod_dbc_messages, dbc_messages,
         MOMENTUM_CAN_DBC_IDX_COUNT * sizeof(dbc_messages[0]));

  can_handlers_register();

  // Apply the pre-compile time Node ID. The DBC is authored against the
  // unassigned ID, so this is only needed when configured otherwise. Allocation
  // (when allowed) re-patches the DBC on assignment via allocatee_complete().
#if DEFAULT_CAN_NODE_ID != CAN_ID_NODE_ID_UNASSIGNED
  can_apply_node_id((can_node_id_t)DEFAULT_CAN_NODE_ID);
#endif
}

HAL_StatusTypeDef can_send_message_raw32(CAN_HandleTypeDef *h_can_x,
                                         const can_message_t *msg,
                                         const uint32_t signal_values[]) {
  uint8_t data[8] = {0};

  // Enforce CAN classic.
  if (msg->dlc > 8) {
    return HAL_ERROR;
  }

  // Derive mux value from the selector's slot, if the message is muxed.
  uint32_t mux_value = 0;
  for (int i = 0; i < msg->signal_count; ++i) {
    if (msg->signals[i].mux_role == CAN_MUX_SELECTOR) {
      mux_value = signal_values[i];
      break;
    }
  }

  for (int i = 0; i < msg->signal_count; ++i) {
    if (!can_signal_is_active(&msg->signals[i], mux_value)) {
      continue; // Skip dependents of other mux values.
    }
    pack_signal_raw32(&msg->signals[i], data, signal_values[i]);
  }

  // Prepare and submit the CAN transmit header atomically. tx_header and
  // tx_mailbox are shared statics, so interrupts are disabled here to prevent
  // a race between ISR and main-loop senders.
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  tx_header.StdId = msg->message_id;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = msg->dlc;

  const HAL_StatusTypeDef status =
      HAL_CAN_AddTxMessage(h_can_x, &tx_header, data, &tx_mailbox);
  __set_PRIMASK(primask);

  return status;
}

bool can_tx_direct(const can_message_t *msg, const uint8_t data[8]) {
  // Enforce CAN classic.
  if (msg->dlc > 8) {
    return false;
  }

  // Prepare and submit the CAN transmit header atomically. See
  // can_send_message_raw32() for why this must not be interrupted.
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  tx_header.StdId = msg->message_id;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = msg->dlc;

  const HAL_StatusTypeDef status =
      HAL_CAN_AddTxMessage(&HCAN, &tx_header, data, &tx_mailbox);
  __set_PRIMASK(primask);

  if (status == HAL_OK) {
    return true;
  }
  return false;
}

void auto_can_id_allocatee_start(void) {
  const allocatee_config_t l_config = {
      can_tx_direct,
      get_uid_hash48_parts,
      allocatee_complete,
#ifdef ALLOW_CAN_NODE_ID_ALLOCATION
      CAN_ALLOC_MODE_REASSIGNABLE,
#else
      CAN_ALLOC_MODE_NOT_REASSIGNABLE,
#endif
      // Seed with the Node ID currently held (not DEFAULT_CAN_NODE_ID) so a
      // restart after an assignment keeps advertising the assigned ID.
      can_node_id,
  };
  can_id_allocatee_start(l_config);
}

void allocatee_complete(const can_node_id_t node_id) {
  if (node_id == CAN_ID_NODE_ID_UNASSIGNED ||
      node_id == CAN_ID_NODE_ID_BROADCAST) {
    return;
  }

  // The allocatee returns to awaiting discovery on its own and keeps the Node
  // ID it was assigned, so it must not be restarted here.
  can_apply_node_id(node_id);
}
