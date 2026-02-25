/**
 * @file jv_bt_bsc.c
 * @brief BLE Backscatter Encoding Library
 * @details Translated for MSP430FR5969
 * 
 * Original: Copyright (c) 2022 Jeeva Wireless
 * 
 * This module handles the upscaling of BLE packet data into SPI bit patterns
 * suitable for backscatter transmission. The SPI output modulates a switch
 * that controls the radar cross-section (RCS) of the backscatter antenna.
 */

#include "jv_bt+bsc.h"

/*===========================================================================*/
/* Encoding Pattern Definitions                                               */
/*===========================================================================*/

/**
 * FSK Backscatter Encoding for 1 Mbps BLE
 * 
 * At 8 MHz SPI clock with 8 bits per BLE symbol:
 * - Each BLE bit takes 1 µs (8 SPI bits × 125 ns per SPI bit = 1 µs)
 * - This gives exactly 1 Mbps BLE data rate
 * 
 * The patterns create different subcarrier frequencies to represent '0' and '1':
 * - 0xAA = 10101010 -> 4 MHz subcarrier (pattern for BLE '0')
 * - 0xD2 = 11010010 -> Different frequency/phase (pattern for BLE '1')
 * 
 * These patterns, when applied to an RF switch controlling antenna impedance,
 * create frequency-shifted backscatter that encodes the BLE data.
 */
static const uint8_t upscale_pattern_1Mbps[2] = {
    0xAA,   /* BLE bit 0 -> SPI pattern 10101010 */
    0xD2    /* BLE bit 1 -> SPI pattern 11010010 */
};

/*===========================================================================*/
/* API Functions                                                              */
/*===========================================================================*/

/**
 * @brief Upscale BLE packet for 1 Mbps backscatter transmission
 * 
 * This function processes each byte of the BLE packet and expands each bit
 * into an 8-bit SPI pattern. The result is 8× the original packet length.
 * 
 * Implementation notes for MSP430:
 * - Uses byte-by-byte processing (more efficient on 16-bit MSP430)
 * - Processes MSB first to match BLE over-the-air bit ordering
 * - Output is written as uint8_t for efficient DMA transfer
 * 
 * @param dst Destination buffer (cast from uint32_t* for API compatibility)
 * @param packet Source BLE packet data
 * @param packet_len Number of bytes in source packet
 * @return Number of bytes written to output buffer
 */
uint32_t jv_bsc_upscale_1Mbps(uint32_t *dst, uint8_t *packet, size_t packet_len)
{
    /* Treat output as byte buffer for efficient processing */
    uint8_t *out = (uint8_t *)dst;
    uint8_t *p = packet;
    uint8_t *end = packet + packet_len;
    
    while (p < end)
    {
        uint8_t byte = *p++;
        
        /* Expand bits b7..b0 into 8 output bytes (MSB first) */
        out[0] = upscale_pattern_1Mbps[(byte >> 7) & 0x01];
        out[1] = upscale_pattern_1Mbps[(byte >> 6) & 0x01];
        out[2] = upscale_pattern_1Mbps[(byte >> 5) & 0x01];
        out[3] = upscale_pattern_1Mbps[(byte >> 4) & 0x01];
        out[4] = upscale_pattern_1Mbps[(byte >> 3) & 0x01];
        out[5] = upscale_pattern_1Mbps[(byte >> 2) & 0x01];
        out[6] = upscale_pattern_1Mbps[(byte >> 1) & 0x01];
        out[7] = upscale_pattern_1Mbps[(byte >> 0) & 0x01];
        
        out += 8;
    }
    
    /* Return total output bytes: 8 bytes per input byte */
    return (uint32_t)(packet_len * 8u);
}

/**
 * @brief Upscale BLE packet for 2 Mbps backscatter transmission
 * 
 * For 2 Mbps BLE, each symbol is 0.5 µs. With 8 MHz SPI, we can only
 * fit 4 SPI bits per BLE symbol, requiring different encoding.
 * 
 * @note This function is provided for API completeness but the
 *       2 Mbps encoding was commented out in the original code.
 *       Implementation would require 16 MHz SPI for full 8 samples/symbol.
 */
uint32_t jv_bsc_upscale_2Mbps(uint32_t *dst, uint8_t *packet, size_t packet_len)
{
    /* 2 Mbps encoding not fully implemented in original */
    /* Would need 4 bits per BLE bit at 8 MHz SPI, or 8 bits at 16 MHz SPI */
    
    /* Placeholder: just copy data (incorrect, but prevents crash) */
    uint8_t *out = (uint8_t *)dst;
    size_t i;
    
    for (i = 0; i < packet_len; i++)
    {
        out[i] = packet[i];
    }
    
    return (uint32_t)packet_len;
}