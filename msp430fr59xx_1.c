/******************************************************************************
 * MSP430FR5969 BLE Backscatter Transmitter (16 MHz HFXT Crystal)
 * 
 * Generates a BLE 1 Mbps advertising packet and continuously transmits it
 * via SPI using DMA. The SPI output drives an RF switch for backscatter.
 * 
 * Clock: 16 MHz external HFXT crystal on PJ.6 / PJ.7
 *        MCLK = SMCLK = 16 MHz from HFXT
 *        SPI SCLK = 8 MHz (SMCLK / 2)
 * 
 * Pins (EUSCI_B0):
 *   P1.6 - UCB0SIMO (MOSI) - FSK modulation output to RF switch
 *   P1.7 - UCB0SOMI (MISO) - Not used
 *   P2.2 - UCB0CLK  (SCLK) - 8 MHz clock
 * 
 * BLE Config:
 *   - 1 Mbps uncoded advertising on channel 37
 *   - 8 MHz SPI clock, 8 samples per BLE bit
 *****************************************************************************/

#include <msp430.h>
#include <stdint.h>
#include <string.h>

/*===========================================================================*/
/*                              CONSTANTS                                    */
/*===========================================================================*/

#define ADVERTISING_ADDRESS_SIZE    6
#define MAX_ADVERTISING_DATA_SIZE   31
#define HEADER_SIZE                 2
#define ACCESS_ADDRESS_SIZE         4
#define CRC_SIZE                    3
#define UNCODED_PREAMBLE_SIZE       1
#define WHITENING_SIZE              64
#define MAX_PACKET_SIZE             64
#define MAX_UPSCALED_SIZE           512

#define BIT0_MASK 0x01
#define BIT3_MASK 0x08
#define BIT6_MASK 0x40

/*===========================================================================*/
/*                              DATA TYPES                                   */
/*===========================================================================*/

typedef uint32_t crc_t;

typedef struct {
    uint8_t pdu[MAX_ADVERTISING_DATA_SIZE + ADVERTISING_ADDRESS_SIZE + HEADER_SIZE];
    uint8_t pdu_len;
} jv_ble_pdu;

typedef struct {
    uint8_t whitened_packet[MAX_PACKET_SIZE];
    uint8_t whitening_lookup_table[WHITENING_SIZE];
    uint8_t packet_len;
} jv_ble_packet;

/*===========================================================================*/
/*                           GLOBAL BUFFERS                                  */
/*===========================================================================*/

static jv_ble_pdu pdu;
static jv_ble_packet packet;

static uint8_t upscaled_buffer[MAX_UPSCALED_SIZE];
static uint16_t upscaled_len;

static const uint8_t adv_address[6] = {0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc};
static const uint8_t adv_data[30] = {
    0xb5, 0xef, 0xbe, 0x01, 0x00, 0x0f, 0x6d, 0x16, 
    0xbb, 0xa9, 0xa2, 0x7c, 0xa6, 0x80, 0x42, 0x60, 
    0x59, 0x20, 0x01, 0x6c, 0x41, 0x15, 0x02, 0x00, 
    0x4c, 0xff, 0x1a, 0x04, 0x01, 0x02
};

/*===========================================================================*/
/*                           CRC FUNCTIONS                                   */
/*===========================================================================*/

static const crc_t crc_table[16] = {
    0x000000, 0x00065b, 0x000cb6, 0x000aed, 
    0x00196c, 0x001f37, 0x0015da, 0x001381,
    0x0032d8, 0x003483, 0x003e6e, 0x003835, 
    0x002bb4, 0x002def, 0x002702, 0x002159
};

static crc_t crc_update(crc_t crc, const uint8_t *data, size_t data_len)
{
    uint32_t tbl_idx;
    while (data_len--)
    {
        tbl_idx = (crc >> 20) ^ (*data >> 4);
        crc = crc_table[tbl_idx & 0x0f] ^ (crc << 4);
        tbl_idx = (crc >> 20) ^ (*data);
        crc = crc_table[tbl_idx & 0x0f] ^ (crc << 4);
        data++;
    }
    return crc & 0xffffff;
}

#define crc_init() ((crc_t)0x555555)

/*===========================================================================*/
/*                         BIT MANIPULATION                                  */
/*===========================================================================*/

static const uint8_t reverse_lookup[16] = {
    0x0, 0x8, 0x4, 0xc, 0x2, 0xa, 0x6, 0xe,
    0x1, 0x9, 0x5, 0xd, 0x3, 0xb, 0x7, 0xf
};

static uint8_t reverse(uint8_t n)
{
    return (reverse_lookup[n & 0x0f] << 4) | reverse_lookup[n >> 4];
}

/*===========================================================================*/
/*                         WHITENING FUNCTIONS                               */
/*===========================================================================*/

static void generate_whitening_lookup(uint8_t *whitening_lookup, uint8_t ch, uint8_t len)
{
    uint8_t LFSR = (reverse(ch) >> 1) | BIT0_MASK;
    uint8_t feedback, sum, data_out;
    uint8_t i, j;
    
    for (i = 0; i < len; i++)
    {
        data_out = 0;
        for (j = 0; j < 8; j++)
        {
            feedback = (LFSR & BIT6_MASK) >> 6;
            sum = feedback ^ ((LFSR & BIT3_MASK) >> 3);
            LFSR = feedback | ((LFSR << 1) & 0x6e) | (sum << 4);
            data_out |= feedback << (7 - j);
        }
        whitening_lookup[i] = data_out;
    }
}

static void whiten(uint8_t *data_in, uint8_t *whitening_lookup, uint8_t len)
{
    uint8_t i;
    for (i = 0; i < len; i++)
    {
        data_in[i] ^= whitening_lookup[i];
    }
}

/*===========================================================================*/
/*                      PDU CREATION FUNCTIONS                               */
/*===========================================================================*/

static int create_legacy_advertising_pdu(jv_ble_pdu *pdu, 
                                         const uint8_t *AdvA, uint8_t AdvA_len,
                                         const uint8_t *AdvData, uint8_t AdvData_len)
{
    uint8_t i;
    
    if (AdvA_len != ADVERTISING_ADDRESS_SIZE || AdvData_len > MAX_ADVERTISING_DATA_SIZE)
        return -1;

    pdu->pdu[0] = (reverse(0x02) >> 4) << 4;
    pdu->pdu[1] = reverse((uint8_t)(AdvA_len + AdvData_len));

    for (i = 0; i < AdvA_len; i++)
    {
        pdu->pdu[i + HEADER_SIZE] = reverse(AdvA[AdvA_len - i - 1]);
    }

    for (i = 0; i < AdvData_len; i++)
    {
        pdu->pdu[AdvA_len + HEADER_SIZE + i] = reverse(AdvData[AdvData_len - i - 1]);
    }

    pdu->pdu_len = HEADER_SIZE + AdvA_len + AdvData_len;
    return 0;
}

/*===========================================================================*/
/*                      PACKET CREATION FUNCTIONS                            */
/*===========================================================================*/

static void update_advertising_packet(jv_ble_packet *packet, jv_ble_pdu *pdu)
{
    uint8_t whitening_start = ACCESS_ADDRESS_SIZE + UNCODED_PREAMBLE_SIZE;
    uint8_t i = whitening_start;
    crc_t crc;

    memcpy(&(packet->whitened_packet[i]), pdu->pdu, pdu->pdu_len);
    i += pdu->pdu_len;

    crc = crc_init();
    crc = crc_update(crc, pdu->pdu, pdu->pdu_len);
    packet->whitened_packet[i++] = crc >> 16;
    packet->whitened_packet[i++] = crc >> 8;
    packet->whitened_packet[i++] = crc;

    packet->packet_len = i;

    whiten(&(packet->whitened_packet[whitening_start]), 
           packet->whitening_lookup_table, 
           packet->packet_len - whitening_start);
}

static int init_packet(jv_ble_packet *packet, uint8_t ch, jv_ble_pdu *pdu)
{
    uint8_t i = 0;

    if (ch > 39 || pdu->pdu_len < ADVERTISING_ADDRESS_SIZE)
        return -1;

    packet->whitened_packet[i++] = reverse(0xaa);

    packet->whitened_packet[i++] = reverse(0xd6);
    packet->whitened_packet[i++] = reverse(0xbe);
    packet->whitened_packet[i++] = reverse(0x89);
    packet->whitened_packet[i++] = reverse(0x8e);

    generate_whitening_lookup(packet->whitening_lookup_table, ch, WHITENING_SIZE);

    update_advertising_packet(packet, pdu);

    return 0;
}

/*===========================================================================*/
/*                      UPSCALING FOR BACKSCATTER                            */
/*===========================================================================*/

static const uint8_t upscale_pattern[2] = {
    0xAA,   // bit 0 -> 10101010
    0xD2    // bit 1 -> 11010010
};

static uint16_t jv_bsc_upscale_1Mbps(uint8_t *dst, uint8_t *src, uint16_t src_len)
{
    uint8_t *end = src + src_len;
    uint8_t byte;
    
    while (src < end)
    {
        byte = *src++;
        
        dst[0] = upscale_pattern[(byte >> 7) & 0x01];
        dst[1] = upscale_pattern[(byte >> 6) & 0x01];
        dst[2] = upscale_pattern[(byte >> 5) & 0x01];
        dst[3] = upscale_pattern[(byte >> 4) & 0x01];
        dst[4] = upscale_pattern[(byte >> 3) & 0x01];
        dst[5] = upscale_pattern[(byte >> 2) & 0x01];
        dst[6] = upscale_pattern[(byte >> 1) & 0x01];
        dst[7] = upscale_pattern[(byte >> 0) & 0x01];
        
        dst += 8;
    }
    
    return src_len * 8;
}

/*===========================================================================*/
/*                         HARDWARE INIT                                     */
/*===========================================================================*/

static void initClocks(void)
{
    /* HFXT pins: PJ.6 = HFXIN, PJ.7 = HFXOUT */
    PJSEL0 |=  (BIT6 | BIT7);
    PJSEL1 &= ~(BIT6 | BIT7);

    /* Release I/O from high-impedance mode */
    PM5CTL0 &= ~LOCKLPM5;

    /* FRAM: 1 wait-state required for MCLK > 8 MHz */
    FRCTL0 = FRCTLPW | NWAITS_1;

    /* Unlock clock-system registers */
    CSCTL0_H = 0xA5;

    /* HFXT: max drive, crystal mode, freq range > 8-16 MHz, on */
    CSCTL4 &= ~((3u << 14) | (1u << 11) | (3u << 9) | (1u << 8));
    CSCTL4 |=  ((3u << 14) | (2u << 9));

    /* ACLK = VLO, SMCLK = HFXT (16 MHz), MCLK = HFXT (16 MHz) */
    CSCTL2 = (1u << 8) | (5u << 4) | (5u << 0);

    /* All dividers /1 */
    CSCTL3 = 0;

    /* Wait for HFXT to stabilise */
    {
        unsigned long timeout = 500000UL;
        do {
            CSCTL5 &= ~(1u << 1);      /* clear HFXTOFFG  */
            CSCTL5 &= ~(1u << 0);      /* clear LFXTOFFG  */
            SFRIFG1 &= ~OFIFG;         /* clear global fault flag */
        } while ((CSCTL5 & (1u << 1)) && --timeout);
    }

    /* Lock clock-system registers */
    CSCTL0_H = 0;
}

static void initSPI(void)
{
    /* P1.6 = UCB0SIMO, P1.7 = UCB0SOMI */
    P1SEL0 &= ~(BIT6 | BIT7);
    P1SEL1 |= (BIT6 | BIT7);

    /* P2.2 = UCB0CLK */
    P2SEL0 &= ~BIT2;
    P2SEL1 |= BIT2;

    /* Configure EUSCI_B0 for SPI Master */
    UCB0CTLW0 = UCSWRST;
    UCB0CTLW0 |= UCMST | UCSYNC | UCMSB | UCCKPH | UCSSEL__SMCLK;

    /* 16 MHz SMCLK / 2 = 8 MHz SPI clock */
    UCB0BRW = 2;

    UCB0CTLW0 &= ~UCSWRST;
}

static void initDMA(uint8_t *buffer, uint16_t len)
{
    /* DMA trigger: UCB0TXIFG */
    DMACTL0 = DMA0TSEL__UCB0TXIFG0;

    /* Source: upscaled buffer */
    DMA0SA = (unsigned long)buffer;

    /* Destination: SPI TX buffer */
    DMA0DA = (unsigned long)&UCB0TXBUF;

    /* Transfer size */
    DMA0SZ = len;

    /* Repeated single transfer, increment source, byte mode, level trigger */
    DMA0CTL = DMADT_4 | DMASRCINCR_3 | DMADSTINCR_0 |
              DMASRCBYTE | DMADSTBYTE | DMALEVEL | DMAEN;
}

/*===========================================================================*/
/*                              MAIN                                         */
/*===========================================================================*/

int main(void)
{
    WDTCTL = WDTPW | WDTHOLD;

    /* Initialize clocks: MCLK = SMCLK = 16 MHz HFXT */
    initClocks();

    /* Initialize SPI: 8 MHz SCLK */
    initSPI();

    /* Build BLE advertising packet */
    create_legacy_advertising_pdu(&pdu, 
                                  adv_address, sizeof(adv_address),
                                  adv_data, sizeof(adv_data));

    /* Initialize packet with channel 37 whitening */
    init_packet(&packet, 37, &pdu);

    /* Upscale for backscatter (8 SPI bits per BLE bit) */
    upscaled_len = jv_bsc_upscale_1Mbps(upscaled_buffer, 
                                         packet.whitened_packet, 
                                         packet.packet_len);

    /* Start DMA continuous transmission */
    initDMA(upscaled_buffer, upscaled_len);

    /* CPU sleeps - DMA handles everything */
    __bis_SR_register(LPM0_bits | GIE);

    while(1);
}