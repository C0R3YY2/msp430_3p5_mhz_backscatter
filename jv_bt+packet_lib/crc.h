/**
 * @file crc.h
 * @brief BLE CRC-24 Calculation Header
 * @details Translated for MSP430FR5969
 * 
 * BLE uses CRC-24 with:
 * - Polynomial: 0x00065b
 * - Initial value: 0x555555
 * - No reflection
 */

#ifndef CRC_H_
#define CRC_H_

#include <stdint.h>
#include <stddef.h>

/*===========================================================================*/
/* Type Definitions                                                           */
/*===========================================================================*/

/**
 * @brief CRC value type (24-bit stored in 32-bit)
 */
typedef uint32_t crc_t;

/*===========================================================================*/
/* Macro Functions                                                            */
/*===========================================================================*/

/**
 * @brief Initialize CRC calculation
 * @return Initial CRC value (0x555555 for BLE)
 */
#define crc_init() (0x555555)

/*===========================================================================*/
/* Function Prototypes                                                        */
/*===========================================================================*/

/**
 * @brief Update CRC with new data
 * 
 * @param crc Current CRC value
 * @param data Pointer to data bytes
 * @param data_len Number of bytes to process
 * @return Updated CRC value (24-bit)
 */
crc_t crc_update(crc_t crc, const uint8_t *data, size_t data_len);

#endif /* CRC_H_ */