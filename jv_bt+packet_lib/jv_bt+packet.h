/**
 * @file jv_bt_packet.h
 * @brief BLE Packet Creation Library Header
 * @details Translated for MSP430FR5969
 */

#ifndef JV_BT_PACKET_H_
#define JV_BT_PACKET_H_

#include <stdint.h>
#include <stddef.h>

/*===========================================================================*/
/* BLE Packet Size Defines                                                    */
/*===========================================================================*/

#define HEADER_SIZE                     2
#define ADVERTISING_ADDRESS_SIZE        6
#define MAX_ADVERTISING_DATA_SIZE       31
#define MAX_PDU_SIZE                    (HEADER_SIZE + ADVERTISING_ADDRESS_SIZE + MAX_ADVERTISING_DATA_SIZE)
#define ACCESS_ADDRESS_SIZE             4
#define CRC_SIZE                        3
#define WHITENING_SIZE                  50

/* Preamble sizes */
#define CODED_PREAMBLE_SIZE             10
#define UNCODED_PREAMBLE_SIZE_1MBPS     1
#define UNCODED_PREAMBLE_SIZE_2MBPS     2

/* Maximum packet size */
#define MAX_PACKET_SIZE                 (CODED_PREAMBLE_SIZE + ACCESS_ADDRESS_SIZE + \
                                         MAX_PDU_SIZE + CRC_SIZE)

/*===========================================================================*/
/* Type Definitions                                                           */
/*===========================================================================*/

/**
 * @brief PDU types for BLE advertising
 */
typedef enum {
    ADV_IND         = 0b0000,
    ADV_DIRECT_IND  = 0b0001,
    ADV_NONCONN_IND = 0b0010,
    SCAN_REQ        = 0b0011,
    SCAN_RSP        = 0b0100,
    CONNECT_IND     = 0b0101,
    ADV_SCAN_IND    = 0b0110,
    ADV_EXT_IND     = 0b0111,
    AUX_CONNECT_RSP = 0b1000
} pdu_type_t;

/**
 * @brief BLE packet encoding types
 */
typedef enum {
    UNCODED_1MBPS,
    UNCODED_2MBPS,
    CODED_S2,
    CODED_S8
} jv_packet_encoding_t;

/**
 * @brief BLE PDU structure
 */
typedef struct {
    uint8_t pdu[MAX_PDU_SIZE];
    uint8_t pdu_len;
} jv_ble_pdu;

/**
 * @brief BLE packet structure
 */
typedef struct {
    uint8_t whitened_packet[MAX_PACKET_SIZE];
    uint8_t whitening_lookup_table[WHITENING_SIZE];
    uint8_t packet_len;
    jv_packet_encoding_t encoding;
} jv_ble_packet;

/*===========================================================================*/
/* Function Prototypes                                                        */
/*===========================================================================*/

/**
 * @brief Create a legacy advertising PDU
 * 
 * @param pdu Pointer to PDU structure to fill
 * @param AdvA Advertising address (6 bytes)
 * @param AdvA_len Length of advertising address (must be 6)
 * @param AdvData Advertising data
 * @param AdvData_len Length of advertising data (max 31)
 * @return 0 on success, -1 on error
 */
int create_legacy_advertising_pdu(jv_ble_pdu *pdu, 
                                   uint8_t *AdvA, uint8_t AdvA_len,
                                   uint8_t *AdvData, uint8_t AdvData_len);

/**
 * @brief Initialize a BLE packet with whitening and CRC
 * 
 * @param packet Pointer to packet structure
 * @param ch BLE channel (0-39)
 * @param pdu Pointer to PDU to include
 * @param encoding Packet encoding type
 * @return 0 on success, -1 on error
 */
int init_packet(jv_ble_packet *packet, uint8_t ch, 
                jv_ble_pdu *pdu, jv_packet_encoding_t encoding);

/**
 * @brief Update an advertising packet with new PDU
 * 
 * @param packet Pointer to packet structure
 * @param pdu Pointer to new PDU
 */
void update_advertising_packet(jv_ble_packet *packet, jv_ble_pdu *pdu);

/**
 * @brief Encode a packet for coded PHY
 * 
 * @param dst Destination buffer
 * @param packet Source packet
 * @return Size of encoded packet
 */
size_t encode_packet(uint8_t *dst, jv_ble_packet *packet);

#endif /* JV_BT_PACKET_H_ */