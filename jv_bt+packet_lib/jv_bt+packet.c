/**
 * @file jv_bt_packet.c
 * @brief BLE Packet Creation Library
 * @details Translated for MSP430FR5969
 * 
 * Original: Copyright (c) 2022 Jeeva Wireless
 */

#include <string.h>
#include "jv_bt+packet.h"
#include "crc.h"

/*===========================================================================*/
/* Bit Manipulation Defines                                                   */
/*===========================================================================*/

#define BIT0_VAL 0x01
#define BIT1_VAL 0x02
#define BIT2_VAL 0x04
#define BIT3_VAL 0x08
#define BIT4_VAL 0x10
#define BIT5_VAL 0x20
#define BIT6_VAL 0x40
#define BIT7_VAL 0x80

/*===========================================================================*/
/* Static Data                                                                */
/*===========================================================================*/

/**
 * @brief Lookup table for bit reversal (nibble-based)
 */
static const uint8_t lookup[16] = {
    0x0, 0x8, 0x4, 0xc, 0x2, 0xa, 0x6, 0xe,
    0x1, 0x9, 0x5, 0xd, 0x3, 0xb, 0x7, 0xf
};

/*===========================================================================*/
/* Static Helper Functions                                                    */
/*===========================================================================*/

/**
 * @brief Reverse bits in a byte
 * @param n Input byte
 * @return Bit-reversed byte
 */
static uint8_t reverse(uint8_t n)
{
    return (lookup[n & 0x0F] << 4) | lookup[n >> 4];
}

/**
 * @brief Generate whitening lookup table for a given channel
 * @param whitening_lookup Output lookup table
 * @param ch BLE channel number
 * @param len Length of lookup table to generate
 */
static void generate_whitening_lookup(uint8_t *whitening_lookup, uint8_t ch, uint8_t len)
{
    uint8_t LFSR = (reverse(ch) >> 1) | BIT0_VAL;
    uint8_t feedback, sum, data_out;
    uint8_t i, j;
    
    for (i = 0; i < len; i++)
    {
        data_out = 0;
        for (j = 0; j < 8; j++)
        {
            feedback = (LFSR & BIT6_VAL) >> 6;
            sum = feedback ^ ((LFSR & BIT3_VAL) >> 3);
            LFSR = feedback | ((LFSR << 1) & 0x6e) | (sum << 4);
            data_out |= feedback << (7 - j);
        }
        whitening_lookup[i] = data_out;
    }
}

/**
 * @brief Apply whitening to data buffer
 * @param data_in Data to whiten (modified in place)
 * @param whitening_lookup Whitening lookup table
 * @param len Length of data
 */
static void whiten(uint8_t *data_in, uint8_t *whitening_lookup, uint8_t len)
{
    uint8_t i;
    for (i = 0; i < len; i++)
    {
        data_in[i] ^= whitening_lookup[i];
    }
}

/*===========================================================================*/
/* FEC Encoding (for Coded PHY)                                               */
/*===========================================================================*/

typedef enum {
    FEC_BLOCK_1,
    FEC_BLOCK_2
} fec_block_t;

static const uint8_t FEC_ENCODE_S2_LOOKUP[] = {0b00, 0b10, 0b01, 0b11};
static const uint8_t FEC_ENCODE_S8_LOOKUP[] = {0x33, 0xc3, 0x3c, 0xcc};

/**
 * @brief FEC encoding for coded PHY
 */
static uint8_t *fec_encode(uint8_t *dst, uint8_t *src, size_t len, 
                           jv_packet_encoding_t S, fec_block_t block, uint8_t CI)
{
    size_t i;
    uint8_t j, encoder1, encoder2, encoder3, byte, bit, a;
    uint16_t temp;
    
    encoder1 = 0;
    encoder2 = 0;
    encoder3 = 0;

    for (i = 0; i < len; i++)
    {
        byte = src[i];
        for (j = 0; j < 8; j++)
        {
            bit = (byte & (0b10000000 >> j)) >> (7 - j);
            a = (bit ^ encoder1 ^ encoder2 ^ encoder3) | ((bit ^ encoder2 ^ encoder3) << 1);
            encoder3 = encoder2;
            encoder2 = encoder1;
            encoder1 = bit;
            
            if (S == CODED_S2)
                temp = (temp << 2) | FEC_ENCODE_S2_LOOKUP[a];
            else
                *(dst++) = FEC_ENCODE_S8_LOOKUP[a];
        }

        if (S == CODED_S2)
        {
            *(dst++) = (uint8_t)((temp & 0xff00) >> 8);
            *(dst++) = (uint8_t)temp;
        }
    }

    /* Encode CI, TERM1, and TERM2 */
    if (block == FEC_BLOCK_1)
    {
        byte = 0x00 | (CI << 3);
        for (j = 0; j < 5; j++)
        {
            bit = (byte & (0b00010000 >> j)) >> (4 - j);
            a = (bit ^ encoder1 ^ encoder2 ^ encoder3) | ((bit ^ encoder2 ^ encoder3) << 1);
            encoder3 = encoder2;
            encoder2 = encoder1;
            encoder1 = bit;
            *(dst++) = FEC_ENCODE_S8_LOOKUP[a];
        }
    }
    else if (block == FEC_BLOCK_2)
    {
        byte = 0x00;
        if (S == CODED_S8)
        {
            for (j = 0; j < 3; j++)
            {
                bit = (byte & (0b00010000 >> j)) >> (2 - j);
                a = (bit ^ encoder1 ^ encoder2 ^ encoder3) | ((bit ^ encoder2 ^ encoder3) << 1);
                encoder3 = encoder2;
                encoder2 = encoder1;
                encoder1 = bit;
                *(dst++) = FEC_ENCODE_S8_LOOKUP[a];
            }
        }
        else if (S == CODED_S2)
        {
            for (j = 0; j < 4; j++)
            {
                bit = (byte & (0b00010000 >> j)) >> (3 - j);
                a = (bit ^ encoder1 ^ encoder2 ^ encoder3) | ((bit ^ encoder2 ^ encoder3) << 1);
                encoder3 = encoder2;
                encoder2 = encoder1;
                encoder1 = bit;
                temp = (temp << 2) | FEC_ENCODE_S2_LOOKUP[a];
            }
            *(dst++) = (uint8_t)temp;
        }
    }

    return dst;
}

/*===========================================================================*/
/* Public API Functions                                                       */
/*===========================================================================*/

int create_legacy_advertising_pdu(jv_ble_pdu *pdu, 
                                   uint8_t *AdvA, uint8_t AdvA_len,
                                   uint8_t *AdvData, uint8_t AdvData_len)
{
    uint8_t i;
    
    /* Validate parameters */
    if (AdvA_len != ADVERTISING_ADDRESS_SIZE || AdvData_len > MAX_ADVERTISING_DATA_SIZE)
    {
        return -1;
    }
    
    pdu_type_t pdu_type = ADV_NONCONN_IND;
    
    i = 0;
    
    /* Header: PDU type (bit-reversed) */
    pdu->pdu[i++] = (reverse((uint8_t)pdu_type) >> 4) << 4;
    
    /* Header: Length (bit-reversed) */
    pdu->pdu[i++] = reverse((uint8_t)(AdvA_len + AdvData_len));
    
    /* Advertising Address (bit-reversed, byte-reversed) */
    for (i = 0; i < AdvA_len; i++)
    {
        pdu->pdu[i + 2] = reverse(AdvA[AdvA_len - i - 1]);
    }
    
    /* Advertising Data (bit-reversed, byte-reversed) */
    for (i = 0; i < AdvData_len; i++)
    {
        pdu->pdu[AdvA_len + 2 + i] = reverse(AdvData[AdvData_len - i - 1]);
    }
    
    pdu->pdu_len = HEADER_SIZE + AdvA_len + AdvData_len;
    
    return 0;
}

int init_packet(jv_ble_packet *packet, uint8_t ch, 
                jv_ble_pdu *pdu, jv_packet_encoding_t encoding)
{
    size_t i;
    
    /* Validate parameters */
    if (ch > 39 || pdu->pdu_len < ADVERTISING_ADDRESS_SIZE || pdu->pdu_len > MAX_PDU_SIZE)
    {
        return -1;
    }
    
    i = 0;
    packet->encoding = encoding;
    
    /* Add preamble based on encoding type */
    switch (encoding)
    {
        case CODED_S2:
        case CODED_S8:
            /* Preamble: 10 repetitions of 0x3c */
            while (i < 10)
                packet->whitened_packet[i++] = 0x3c;
            break;
            
        case UNCODED_1MBPS:
            /* Preamble: 0xaa (bit-reversed) */
            packet->whitened_packet[i++] = reverse(0xaa);
            break;
            
        case UNCODED_2MBPS:
            /* Preamble: 0xaaaa (bit-reversed) */
            packet->whitened_packet[i++] = reverse(0xaa);
            packet->whitened_packet[i++] = reverse(0xaa);
            break;
            
        default:
            break;
    }
    
    /* Access Address: 0x8e89bed6 (bit-reversed) */
    packet->whitened_packet[i++] = reverse(0xd6);
    packet->whitened_packet[i++] = reverse(0xbe);
    packet->whitened_packet[i++] = reverse(0x89);
    packet->whitened_packet[i++] = reverse(0x8e);
    
    /* Generate whitening lookup table */
    generate_whitening_lookup(packet->whitening_lookup_table, ch, WHITENING_SIZE);
    
    /* Complete packet and apply whitening */
    update_advertising_packet(packet, pdu);
    
    return 0;
}

void update_advertising_packet(jv_ble_packet *packet, jv_ble_pdu *pdu)
{
    uint8_t whitening_start = ACCESS_ADDRESS_SIZE;
    uint8_t i;
    crc_t crc;
    
    /* Calculate whitening start position based on encoding */
    switch (packet->encoding)
    {
        case CODED_S2:
        case CODED_S8:
            whitening_start += CODED_PREAMBLE_SIZE;
            break;
        case UNCODED_1MBPS:
            whitening_start += UNCODED_PREAMBLE_SIZE_1MBPS;
            break;
        case UNCODED_2MBPS:
            whitening_start += UNCODED_PREAMBLE_SIZE_2MBPS;
            break;
        default:
            break;
    }
    
    i = whitening_start;
    
    /* Copy PDU */
    memcpy(&(packet->whitened_packet[i]), pdu->pdu, pdu->pdu_len);
    i += pdu->pdu_len;
    
    /* Calculate and append CRC */
    crc = crc_init();
    crc = crc_update(crc, pdu->pdu, pdu->pdu_len);
    
    packet->whitened_packet[i++] = crc >> 16;
    packet->whitened_packet[i++] = crc >> 8;
    packet->whitened_packet[i++] = crc;
    
    packet->packet_len = i;
    
    /* Apply whitening */
    whiten(&(packet->whitened_packet[whitening_start]), 
           packet->whitening_lookup_table, 
           (packet->packet_len - whitening_start));
}

size_t encode_packet(uint8_t *dst, jv_ble_packet *packet)
{
    uint8_t *packet_start = dst;
    uint8_t CI = (packet->encoding == CODED_S8) ? 0x00 : 0x02;
    size_t block_1_size = ACCESS_ADDRESS_SIZE;
    size_t block_2_size = packet->packet_len - (CODED_PREAMBLE_SIZE + ACCESS_ADDRESS_SIZE);
    uint8_t *block_1_start = packet->whitened_packet + CODED_PREAMBLE_SIZE;
    uint8_t *block_2_start = packet->whitened_packet + CODED_PREAMBLE_SIZE + ACCESS_ADDRESS_SIZE;
    
    memcpy(dst, packet->whitened_packet, CODED_PREAMBLE_SIZE);
    dst += CODED_PREAMBLE_SIZE;
    
    dst = fec_encode(dst, block_1_start, block_1_size, CODED_S8, FEC_BLOCK_1, CI);
    dst = fec_encode(dst, block_2_start, block_2_size, packet->encoding, FEC_BLOCK_2, 0x00);
    
    return (size_t)(dst - packet_start);
}