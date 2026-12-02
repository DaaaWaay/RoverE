#pragma once


#ifndef ENABLE_BLE
#define ENABLE_BLE
#endif

#ifndef ENABLE_GATT_SERVER
#define ENABLE_GATT_SERVER
#endif

#ifndef ENABLE_LE_PERIPHERAL
#define ENABLE_LE_PERIPHERAL
#endif

#ifndef ENABLE_SM_MINIMAL
#define ENABLE_SM_MINIMAL
#endif

#ifndef ENABLE_PRINTF_HEXDUMP
#define ENABLE_PRINTF_HEXDUMP
#endif

#ifndef MAX_ATT_DB_SIZE
#define MAX_ATT_DB_SIZE                     512
#endif

#ifndef MAX_NR_HCI_CONNECTIONS
#define MAX_NR_HCI_CONNECTIONS              1
#endif
#ifndef MAX_NR_BLE_CONNECTIONS
#define MAX_NR_BLE_CONNECTIONS              1
#endif
#ifndef MAX_NR_GATT_CLIENTS
#define MAX_NR_GATT_CLIENTS                 1
#endif

// LE Device DB
#ifndef MAX_NR_LE_DEVICE_DB_ENTRIES
#define MAX_NR_LE_DEVICE_DB_ENTRIES         4
#endif
#ifndef NVM_NUM_DEVICE_DB_ENTRIES
#define NVM_NUM_DEVICE_DB_ENTRIES           4
#endif

// L2CAP
#ifndef MAX_NR_L2CAP_CHANNELS
#define MAX_NR_L2CAP_CHANNELS               4
#endif
#ifndef MAX_NR_L2CAP_SERVICES
#define MAX_NR_L2CAP_SERVICES               2
#endif

#ifndef ENABLE_LOG_INFO
#define ENABLE_LOG_INFO
#endif
#ifndef ENABLE_LOG_ERROR
#define ENABLE_LOG_ERROR
#endif

#ifndef MAX_NR_BTSTACK_LINK_KEY_DB_MEMORY_ENTRIES
#define MAX_NR_BTSTACK_LINK_KEY_DB_MEMORY_ENTRIES  2
#endif

// HCI ACL buffer
#ifndef HCI_ACL_PAYLOAD_SIZE
#define HCI_ACL_PAYLOAD_SIZE                255
#endif
