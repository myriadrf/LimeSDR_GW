#include <stdint.h>
#include <stdio.h>

#include <generated/csr.h>
#include <generated/soc.h>

#include "regremap.h"

// To read and re-map old LMS64C protocol style SPI registers to Litex CSRs for LimeSDR-Mini-V2
bool readCSR(uint8_t *address, uint8_t *regdata_array)
{
    uint16_t value = 0;
    uint16_t addr  = ((uint16_t)address[0] << 8) | address[1];

    switch (addr) {
    case 0x00:
        value = limetop_fpgacfg_board_id_read();
        break;
    case 0x01:
        value = limetop_fpgacfg_major_rev_read();
        break;
    case 0x02:
        value = limetop_fpgacfg_compile_rev_read();
        break;
    case 0x03:
        value = mini_get_bom_ver();
        break;
    case 0x04:
        // value = limetop_fpgacfg_phase_reg_sel_read();
        break;
    case 0x05:
        // value = limetop_fpgacfg_drct_clk_en_read();
        break;
    case 0x06:
        // value = limetop_fpgacfg_load_phase_read();
        break;
    case 0x07:
        value = limetop_fpgacfg_ch_en_read();
        break;
    case 0x08:
        value = limetop_fpgacfg_reg08_read();
        break;
    case 0x09:
        value = limetop_fpgacfg_reg09_read();
        break;
    case 0x0a:
        value = limetop_fpgacfg_reg10_read();
        break;
    case 0x0c:
        value = limetop_fpgacfg_wfm_ch_en_read();
        break;
    case 0x0d:
        value = limetop_fpgacfg_reg13_read();
        break;
    case 0x0e:
        value = limetop_fpgacfg_wfm_smpl_width_read();
        break;
    case 0x0f:
        value = limetop_fpgacfg_sync_size_read();
        break;
    case 0x10:
        value = limetop_fpgacfg_txant_pre_read();
        break;
    case 0x11:
        value = limetop_fpgacfg_txant_post_read();
        break;
    case 0x12:
        // value = limetop_fpgacfg_spi_ss_read();
        break;
    case 0x13:
        value = limetop_lms7002_top_lms1_read();
        break;
    case 0x17:
        value = main_gpio_read();
        break;
    case 0x1a:
        value = general_periph_fpga_led_ctrl_read();
        break;
    case 0x1c:
        value = general_periph_FX3_LED_CTRL_read();
        break;
    case 0x1d:
        value = limetop_fpgacfg_clk_ena_read();
        break;
    case 0x1e:
        value = limetop_fpgacfg_sync_pulse_period_read();
        break;

#ifdef WITH_LMS7002
    case 0x21:
        value = csr_read_simple(clk_ctrl_addrs.pllcfg_done);
        value |= csr_read_simple(clk_ctrl_addrs.pllcfg_busy) << 1;
        value |= csr_read_simple(clk_ctrl_addrs.phcfg_done) << 2;
        value |= csr_read_simple(clk_ctrl_addrs.phcfg_err) << 3;
        value |= csr_read_simple(clk_ctrl_addrs.pllcfg_error) << 7;
        break;
#endif
    case 0x22:
        value = csr_read_simple(clk_ctrl_addrs.pll_lock);
        break;
#ifdef WITH_LMS7002
    case 0x23:
        value = 0;
        value |= (csr_read_simple(clk_ctrl_addrs.pllcfg_start) & 0x1);
        value |= (csr_read_simple(clk_ctrl_addrs.phcfg_start) & 0x1)  << 1;
        value |= (csr_read_simple(clk_ctrl_addrs.pllrst_start) & 0x1) << 2;
        value |= (csr_read_simple(clk_ctrl_addrs.pll_ind) & 0x1F)     << 3;
        value |= (csr_read_simple(clk_ctrl_addrs.cnt_ind) & 0x1F)     << 8;
        value |= (csr_read_simple(clk_ctrl_addrs.phcfg_updn) & 0x1)   << 13;
        value |= (csr_read_simple(clk_ctrl_addrs.phcfg_mode) & 0x1)   << 14;
        break;
#endif
    case 0x25:
        value = 0b110110000;
        break;
    case 0x3E:
        value = csr_read_simple(clk_ctrl_addrs.phcfg_samples);
        break;
    case 0x3F:
        value = csr_read_simple(clk_ctrl_addrs.phcfg_step);
        break;

    case 0x65:
        value = tst_top_test_cmplt_read();
        break;
    case 0x67:
        value = tst_top_test_rez_read();
        break;
    case 0x69:
        value = tst_top_fx3_clk_cnt_read();
        break;
    case 0x6a:
    case 0x6b:
    case 0x6c:
    case 0x6d:
    case 0x6f:
    case 0x70:
    case 0x71:
        value = 0;
        break;
    case 0x72:
        value = tst_top_lmk_clk_cnt0_read();
        break;
    case 0x73:
        value = tst_top_lmk_clk_cnt1_read();
        break;
    case 0x74:
        value = tst_top_adf_cnt_read();
        break;

    case 0xc0:
        value = general_periph_board_gpio_OVRD_read();
        break;
    case 0xc2:
        value = general_periph_board_gpio_RD_read();
        break;
    case 0xc4:
        value = general_periph_board_gpio_DIR_read();
        break;
    case 0xc6:
        value = general_periph_board_gpio_VAL_read();
        break;
    case 0xc8:
        value = general_periph_periph_input_RD_0_read();
        break;
    case 0xc9:
        value = general_periph_periph_input_RD_1_read();
        break;
    case 0xcc:
        value = general_periph_periph_output_OVRD_0_read();
        break;
    case 0xcd:
        value = general_periph_periph_output_VAL_0_read();
        break;
    case 0xce:
        value = general_periph_periph_output_OVRD_1_read();
        break;
    case 0xcf:
        value = general_periph_periph_output_VAL_1_read();
        break;

    case 0x200:
        value = limetop_rxtx_top_tx_path_pct_buff_cnt_read();
        break;
    case 0x201:
        value = limetop_rxtx_top_tx_path_payload_buff_cnt_read();
        break;
    case 0x203:
        value = limetop_fpgacfg_local_lpbk_status_read() & 0xFFFF;
        break;
#ifdef CSR_LIMETOP_LMS7002_TOP_LMS7002_CLK_DELAY_TAP_TX_STATUS_ADDR
    // PLLCFG_EXT: phase readback layout (read only). No PLL here: the interface delays are DELAYF
    // taps tracked by the gateware (LimeDFB lms7002_clk DelayfTapTracker). TX = FCLK1 delay,
    // RX = RX data input delays; +2 (period) reads 0.
    case 0x240: // status
    case 0x241: // tap
    case 0x243: // window min
    case 0x244: // window max
    case 0x248:
    case 0x249:
    case 0x24B:
    case 0x24C: {
        // CSRs: status, tap, win_min, win_max of TX, then of RX, one 32-bit word apart.
        _Static_assert(CSR_LIMETOP_LMS7002_TOP_LMS7002_CLK_DELAY_TAP_TX_WIN_MIN_ADDR ==
                           CSR_LIMETOP_LMS7002_TOP_LMS7002_CLK_DELAY_TAP_TX_STATUS_ADDR + 2 * 4,
                       "delay tap CSR layout");
        _Static_assert(CSR_LIMETOP_LMS7002_TOP_LMS7002_CLK_DELAY_TAP_RX_STATUS_ADDR ==
                           CSR_LIMETOP_LMS7002_TOP_LMS7002_CLK_DELAY_TAP_TX_STATUS_ADDR + 4 * 4,
                       "delay tap CSR layout");
        _Static_assert(CSR_LIMETOP_LMS7002_TOP_LMS7002_CLK_DELAY_TAP_RX_WIN_MAX_ADDR ==
                           CSR_LIMETOP_LMS7002_TOP_LMS7002_CLK_DELAY_TAP_TX_STATUS_ADDR + 7 * 4,
                       "delay tap CSR layout");
        uint32_t off  = addr - 0x240; // 0..4: TX, 8..12: RX
        uint32_t word = off & 7;      // 0, 1, 3 or 4
        value         = csr_read_simple(CSR_LIMETOP_LMS7002_TOP_LMS7002_CLK_DELAY_TAP_TX_STATUS_ADDR + (off >> 3) * 16 +
                                (word - (word > 2)) * 4);
        break;
    }
    case 0x242:
    case 0x24A:
        // Period: not applicable to a delay line.
        break;
#endif

    case 0x24:
    case 0x28:
    case 0xD1:
    case 0x280:
    case 0x7FE1:
    case 0x7FE2:
    case 0x7FE3:
    case 0x7FE4:
    case 0x7FE5:
        // Reserved: return zero for compatibility with SSDR/XTRX.
        break;

    default:
        printf("FRE: %04x\n", addr);
        return false;
    }

    regdata_array[0] = (uint8_t)(value & 0xFF);        // Byte 0 (LSB)
    regdata_array[1] = (uint8_t)((value >> 8) & 0xFF); // Byte 1
    return true;
}

// To write and re-map old LMS64C protocol style SPI registers to Litex CSRs for LimeSDR-Mini-V2
bool writeCSR(uint8_t *address, uint8_t *wrdata_array)
{
    uint16_t value = (((uint16_t)wrdata_array[0] << 8) | ((uint16_t)wrdata_array[1]));
    uint16_t addr  = ((uint16_t)address[0] << 8) | address[1];

    switch (addr) {
    case 0x04:
        // limetop_fpgacfg_phase_reg_sel_write(value);
        break;
    case 0x05:
        // limetop_fpgacfg_drct_clk_en_write(value);
        break;
    case 0x06:
        // limetop_fpgacfg_load_phase_write(value);
        break;
    case 0x07:
        limetop_fpgacfg_ch_en_write(value);
        break;
    case 0x08:
        limetop_fpgacfg_reg08_write(value);
        break;
    case 0x09:
        limetop_fpgacfg_reg09_write(value);
        break;
    case 0x0a:
        limetop_fpgacfg_reg10_write(value);
        break;
    case 0x0c:
        limetop_fpgacfg_wfm_ch_en_write(value);
        break;
    case 0x0d:
        limetop_fpgacfg_reg13_write(value);
        break;
    case 0x0e:
        limetop_fpgacfg_wfm_smpl_width_write(value);
        break;
    case 0x0f:
        limetop_fpgacfg_sync_size_write(value);
        break;
    case 0x10:
        limetop_fpgacfg_txant_pre_write(value);
        break;
    case 0x11:
        limetop_fpgacfg_txant_post_write(value);
        break;
    case 0x12:
        // limetop_fpgacfg_spi_ss_write(value);
        break;
#ifdef WITH_LMS7002
    case 0x13:
        limetop_lms7002_top_lms1_write(value);
        break;
#endif
    case 0x17:
        main_gpio_write(value);
        break;
    case 0x1a:
        general_periph_fpga_led_ctrl_write(value);
        break;
    case 0x1c:
        general_periph_FX3_LED_CTRL_write(value);
        break;
    case 0x1d:
        limetop_fpgacfg_clk_ena_write(value);
        break;
    case 0x1e:
        limetop_fpgacfg_sync_pulse_period_write(value);
        break;

#ifdef WITH_LMS7002
    case 0x23:
        csr_write_simple((value >> 3) & 0x1F, clk_ctrl_addrs.pll_ind);
        csr_write_simple((value >> 8) & 0x1F, clk_ctrl_addrs.cnt_ind);
        csr_write_simple((value >> 13) & 0x1, clk_ctrl_addrs.phcfg_updn);
        csr_write_simple((value >> 14) & 0x1, clk_ctrl_addrs.phcfg_mode);
        csr_write_simple(value & 0x1, clk_ctrl_addrs.pllcfg_start);
        csr_write_simple((value >> 1) & 0x1, clk_ctrl_addrs.phcfg_start);
        csr_write_simple((value >> 2) & 0x1, clk_ctrl_addrs.pllrst_start);
        break;
#endif
    case 0x24:
    case 0x25:
    case 0x26:
    case 0x27:
    case 0x28:
    case 0x2a:
    case 0x2b:
    case 0x2e:
    case 0x2f:
    case 0x30:
    case 0x31:
    case 0x32:
        break;
    case 0x3E:
        csr_write_simple(value, clk_ctrl_addrs.phcfg_samples);
        break;
    case 0x3f:
        csr_write_simple(value, clk_ctrl_addrs.phcfg_step);
        break;

    case 0x61:
        tst_top_test_en_write(value);
        break;
    case 0x63:
        tst_top_test_frc_err_write(value);
        break;
    case 0x7d:
        tst_top_tx_tst_i_write(value);
        break;
    case 0x7e:
        tst_top_tx_tst_q_write(value);
        break;

    case 0xc0:
        general_periph_board_gpio_OVRD_write(value);
        break;
    case 0xc4:
        general_periph_board_gpio_DIR_write(value);
        break;
    case 0xc6:
        general_periph_board_gpio_VAL_write(value);
        break;
    case 0xcc:
        general_periph_periph_output_OVRD_0_write(value);
        break;
    case 0xcd:
        general_periph_periph_output_VAL_0_write(value);
        break;
    case 0xce:
        general_periph_periph_output_OVRD_1_write(value);
        break;
    case 0xcf:
        general_periph_periph_output_VAL_1_write(value);
    {
        uint8_t var = limetop_fpgacfg_bom_hw_ver_read();
        if (var > 5) {
            var = limetop_lms7002_top_lms1_read();
            // Reset bit 0
            var &= ~1;
            var |= (value & 1);
        }
    }
        break;

    case 0x200:
        limetop_rxtx_top_tx_path_pct_buff_cnt_write(value);
        break;
    case 0x201:
        limetop_rxtx_top_tx_path_payload_buff_cnt_write(value);
        break;
    case 0x203:
        limetop_fpgacfg_local_lpbk_write(value);
        break;

    case 0xD1:
    case 0xFF:
    case 0x280:
    case 0x7FE1:
    case 0x7FE2:
    case 0x7FE3:
    case 0x7FE4:
    case 0x7FE5:
    case 0x7FFF:
        // Reserved: accept writes without changing hardware.
        break;

    default:
        printf("FWE: %04x\n", addr);
        return false;
    }
    return true;
}

uint16_t mini_get_bom_ver(void) {
    uint16_t raw_reg = limetop_fpgacfg_bom_hw_ver_read();
    // Extract raw pad values based on Migen layout
    uint8_t raw_hw_pad  = raw_reg & 0x0F;          // Bits [3:0]
    uint8_t raw_bom_pad = (raw_reg >> 4) & 0x07;   // Bits [6:4]

    uint8_t hw_ver;
    uint8_t bom_ver;

    // Apply hardware revision logic
    if (raw_hw_pad == 0) {
        // Legacy workaround logic
        bom_ver = raw_bom_pad & 0x03;
        hw_ver  = (raw_bom_pad & 0x04) ? 2 : 1;
    } else {
        // Modern logic
        hw_ver  = raw_hw_pad;
        bom_ver = raw_bom_pad;
    }

    // Repack into Migen Cat(hw_ver, bom_ver, 0) format
    return (uint16_t)((hw_ver & 0x0F) | ((bom_ver & 0x07) << 4));
}
