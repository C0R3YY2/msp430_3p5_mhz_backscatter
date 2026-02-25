/**
 * @file jv_bt_bsc.h
 * @brief BLE Backscatter Encoding Library Header
 * @details Translated for MSP430FR5969
 */

#ifndef JV_BT_BSC_H_
#define JV_BT_BSC_H_

#include <stdint.h>
#include <stddef.h>

/*===========================================================================*/
/* Function Prototypes                                                        */
/*===========================================================================*/

/**
 * @brief Upscale BLE packet data for 1 Mbps backscatter transmission
 * 
 * This function expands each BLE bit into 8 SPI bits for an 8 MHz SPI clock.
 * At 8 MHz SPI with 8 samples per BLE bit, we get 1 µs per BLE bit = 1 Mbps.
 * 
 * Encoding patterns:
 * - BLE bit 0: 0xAA (alternating for FSK '0')
 * - BLE bit 1: 0xD2 (different pattern for FSK '1')
 * 
 * @param dst Destination buffer (must be 8x packet_len bytes)
 * @param packet Source BLE packet data
 * @param packet_len Length of source packet in bytes
 * @return Number of bytes written to dst
 */
uint32_t jv_bsc_upscale_1Mbps(uint32_t *dst, uint8_t *packet, size_t packet_len);

/**
 * @brief Upscale BLE packet data for 2 Mbps backscatter transmission
 * 
 * @param dst Destination buffer
 * @param packet Source BLE packet data
 * @param packet_len Length of source packet in bytes
 * @return Number of bytes written to dst
 * 
 * @note Not fully implemented in original code - included for API completeness
 */
uint32_t jv_bsc_upscale_2Mbps(uint32_t *dst, uint8_t *packet, size_t packet_len);

#endif /* JV_BT_BSC_H_ */