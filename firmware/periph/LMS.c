/*
 * lms7002m.c
 *
 *  Created on: May 7, 2024
 *      Author: lab
 */

#include "LMS.h"
#include <stddef.h>

void lms_spi_write(uint16_t addr, uint16_t val, uint32_t cs)
{
    uint16_t cmd;
    uint16_t dat;

    cmd = (1 << 15) | (addr & 0x7fff);
    dat = val & 0xffff;
    while ((spimaster_status_read() & 0x1) == 0)
        ;
    spimaster_cs_write(cs);
    spimaster_mosi_write(cmd << 16 | dat);
    spimaster_control_write(32 * SPI_LENGTH | SPI_START);
    while ((spimaster_status_read() & 0x1) == 0)
        ;
}

#ifndef CSR_SPIMASTER_CS_MODE_OFFSET
#define CSR_SPIMASTER_CS_MODE_OFFSET 16
#endif

#define LMS_SPI_BURST_TIMEOUT 1000000

static int8_t lms_spi_wait_done(void)
{
    uint32_t timeout = LMS_SPI_BURST_TIMEOUT;
    while ((spimaster_status_read() & SPI_DONE) == 0) {
        if (--timeout == 0)
            return 1;
    }
    return 0;
}

// Access 'count' LMS registers within a single SEN (CS) low period.
// CS is held low with the SPIMaster manual CS mode, and one 32-bit address+data frame is sent per register.
// Write (out == NULL): 'in' holds 4 bytes per register: addr[15:8], addr[7:0], val[15:8], val[7:0]
//   (LMS64C CMD_LMS7002_WR data field layout).
// Read (out != NULL): 'in' holds 2 bytes per register: addr[15:8], addr[7:0] (LMS64C CMD_LMS7002_RD
//   request layout); 'out' receives 4 bytes per register: addr[15:8], addr[7:0], val[15:8], val[7:0]
//   (CMD_LMS7002_RD reply layout), with the write bit cleared in the returned address.
//   'in' and 'out' must not overlap.
// Returns 0 on success, 1 on timeout.
static int8_t lms_spi_burst(const uint8_t *in, uint8_t count, uint8_t *out, uint32_t cs)
{
    uint32_t frame;
    int8_t ret = 0;

    if (count == 0)
        return 0;

    if (lms_spi_wait_done())
        return 1;

    // Assert CS manually so it stays low between frames
    spimaster_cs_write((1 << CSR_SPIMASTER_CS_MODE_OFFSET) | cs);

    while (count--) {
        frame = (((uint32_t)in[0] << 24) | ((uint32_t)in[1] << 16)) & 0x7fff0000;
        if (out == NULL) {
            frame |= (1UL << 31) | ((uint32_t)in[2] << 8) | in[3];
            in += 4;
        } else {
            in += 2;
        }
        spimaster_mosi_write(frame);
        spimaster_control_write(32 * SPI_LENGTH | SPI_START);
        if (lms_spi_wait_done()) {
            ret = 1;
            break;
        }
        if (out != NULL) {
            frame |= spimaster_miso_read() & 0xffff;
            out[0] = frame >> 24;
            out[1] = frame >> 16;
            out[2] = frame >> 8;
            out[3] = frame;
            out += 4;
        }
    }

    // Release CS (back to automatic CS mode)
    spimaster_cs_write(cs);
    return ret;
}

// Write 'count' LMS registers within a single SEN (CS) low period (see lms_spi_burst).
int8_t lms_spi_write_burst(const uint8_t *data, uint8_t count, uint32_t cs)
{
    return lms_spi_burst(data, count, NULL, cs);
}

// Read 'count' LMS registers within a single SEN (CS) low period (see lms_spi_burst).
int8_t lms_spi_read_burst(const uint8_t *addr, uint8_t count, uint8_t *out, uint32_t cs)
{
    return lms_spi_burst(addr, count, out, cs);
}

uint16_t lms_spi_read(uint16_t addr, uint32_t cs)
{
    uint16_t recv_val;
    uint16_t cmd;

    cmd = (0 << 15) | (addr & 0x7fff);
    while ((spimaster_status_read() & 0x1) == 0)
        ;
    spimaster_cs_write(cs);
    spimaster_mosi_write(cmd << 16);
    spimaster_control_write(32 * SPI_LENGTH | SPI_START);
    while ((spimaster_status_read() & 0x1) == 0)
        ;
    recv_val = spimaster_miso_read() & 0xffff;
    return recv_val;
}