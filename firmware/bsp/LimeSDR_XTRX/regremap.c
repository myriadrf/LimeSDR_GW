#include <stdio.h>

#include <generated/csr.h>

#include "regremap.h"

// To read and re-map old LMS64C protocol style SPI registers to Litex CSRs
bool readCSR(uint8_t *address, uint8_t *regdata_array)
{
    uint16_t value = 0;
    uint32_t tmp;
    uint16_t addr = ((uint16_t)address[0] << 8) | address[1];

    switch (addr) {
    case 0x0:
        value = limetop_fpgacfg_board_id_read();
        break;
    case 0x1:
        value = limetop_fpgacfg_major_rev_read();
        break;
    case 0x2:
        value = limetop_fpgacfg_compile_rev_read();
        break;
    case 0x3:
        // Register returns hw and bom versions of 3 bit length, software expects 4 bit length
        // have to move data around.
        value = limetop_fpgacfg_bom_hw_ver_read();

        break;
    case 0x5:
        value = limetop_lms7002_top_lms7002_clk_CLK_CTRL_DRCT_TXCLK_EN_read() & 0x1;
        value = value | ((limetop_lms7002_top_lms7002_clk_CLK_CTRL_DRCT_RXCLK_EN_read() & 0x1) << 1);
        break;
    case 0x7:
        value = limetop_fpgacfg_ch_en_read();
        break;
    case 0x8:
        value = limetop_fpgacfg_reg08_read() & (0x3 | (1 << 7) | (1 << 8) | (1 << 9));
        break;
    case 0x9:
        value = limetop_fpgacfg_reg09_read();
        break;
    case 0xA:
        tmp   = limetop_fpgacfg_reg10_read();
        value = tmp & 0x03; //(tmp >> 1) & 0x01;
        value |= rfsw_control_rfsw_rx_read() << 2;
        value |= rfsw_control_rfsw_tx_read() << 4;
        value |= rfsw_control_tdd_manual_val_read() << 5;
        value |= rfsw_control_tdd_auto_en_read() << 6;
        value |= rfsw_control_tdd_invert_read() << 7;
        value |= (tmp & 0x200);
        value |= rfsw_control_rfsw_auto_en_read() << 11;
        break;
    case 0xD:
        // Reserved: waveform playback control.
        break;
    case 0xE:
        //Reserved
        break;
    case 0xF:
        value = limetop_fpgacfg_txant_pre_read();
        break;
    case 0x10:
        value = limetop_fpgacfg_txant_post_read();
        break;
    case 0x13:
        value = limetop_lms7002_top_lms1_read();
        break;
    case 0x18:
        value = limetop_fpgacfg_reg18_read();
        break;
    case 0x19:
        value = limetop_rxtx_top_rx_path_pkt_size_read();
        break;
    case 0x20:
        value = csr_read_simple(clk_ctrl_addrs.c1_phase);
        break;
    case 0x21:
        value = csr_read_simple(clk_ctrl_addrs.pllcfg_done);
        value |= csr_read_simple(clk_ctrl_addrs.pllcfg_busy) << 1;
        value |= csr_read_simple(clk_ctrl_addrs.phcfg_done) << 2;
        value |= csr_read_simple(clk_ctrl_addrs.phcfg_err) << 3;
        value |= csr_read_simple(clk_ctrl_addrs.pllcfg_error) << 7;
        break;
    case 0x23:
        value = csr_read_simple(clk_ctrl_addrs.pllcfg_start);
        value |= csr_read_simple(clk_ctrl_addrs.phcfg_start) << 1;
        value |= csr_read_simple(clk_ctrl_addrs.pllrst_start) << 2;
        value |= csr_read_simple(clk_ctrl_addrs.pll_ind) << 3;
        value |= csr_read_simple(clk_ctrl_addrs.phcfg_mode) << 14;
        break;
    case 0x24:
        //Reserved
        break;
    case 0x25:
        //Reserved
        break;
    case 0x26:
        value = csr_read_simple(clk_ctrl_addrs.vco_div_byp);
        value |= csr_read_simple(clk_ctrl_addrs.vco_mult_byp) << 2;
        break;
    case 0x27:
        value = csr_read_simple(clk_ctrl_addrs.c0_div_byp);
        value |= csr_read_simple(clk_ctrl_addrs.c1_div_byp) << 2;
        break;
    case 0x28:
        // Reserved
        break;
    case 0x2A:
        value = csr_read_simple(clk_ctrl_addrs.vco_div_cnt);
        break;
    case 0x2B:
        value = csr_read_simple(clk_ctrl_addrs.vco_mult_cnt);
        break;
    case 0x2E:
        value = csr_read_simple(clk_ctrl_addrs.c0_div_cnt);
        break;
    case 0x2F:
        value = csr_read_simple(clk_ctrl_addrs.c1_div_cnt);
        break;
    case 0x3E:
        value = csr_read_simple(clk_ctrl_addrs.phcfg_samples);
        break;
    case 0xC0:
        value = periphcfg_BOARD_GPIO_OVRD_read();
        break;
    case 0xC4:
        value = periphcfg_BOARD_GPIO_DIR_read();
        break;
    case 0xC6:
        value = periphcfg_BOARD_GPIO_VAL_read();
        break;
    case 0xCA:
        value = periphcfg_PERIPH_INPUT_SEL_0_read();
        break;
    case 0xD1:
    	//Reserved
        break;
    case 0xD2:
        value = periphcfg_PERIPH_EN_read();
        break;
    case 0xD3:
        value = periphcfg_PERIPH_SEL_read();
        break;
    case 0x61:
        value = sys_clock_test_test_en_read();
        value |= lms_clock_test_test_en_read() << 2;
        break;
    case 0x65:
        value = sys_clock_test_test_complete_read();
        value |= lms_clock_test_test_complete_read() << 2;
        break;
    case 0x69:
        value = sys_clock_test_test_cnt_read();
        break;
    case 0x72:
        value = lms_clock_test_test_cnt_read() & 0xFFFF;
        break;
    case 0x73:
        value = lms_clock_test_test_cnt_read() >> 16;
        break;
#if defined(ZDAPARSER_PRESENT) || defined(RMCPARSER_PRESENT)
    case 0x101:
        value = gnsstop_gnss_utc_sss0_read();
        break;
    case 0x102:
        value = gnsstop_gnss_utc_mm_ss1_read();
        break;
    case 0x103:
        value = gnsstop_gnss_utc_hh_read();
        break;
#endif
#ifdef RMCPARSER_PRESENT
    case 0x104:
        value = gnsstop_gnss_status_read() & 0x1;
        break;
    case 0x105:
        value = gnsstop_gnss_lat_read() & 0xFFFF;
        break;
    case 0x106:
        value = gnsstop_gnss_lat_read() >> 16;
        break;
    case 0x107:
        value = (gnsstop_gnss_status_read() >> 1) & 0x1;
        break;
    case 0x108:
        value = gnsstop_gnss_long_read() & 0xFFFF;
        break;
    case 0x109:
        value = gnsstop_gnss_long_read() >> 16;
        break;
    case 0x10A:
        value = gnsstop_gnss_long_ext_read();
        break;
    case 0x10B:
        value = (gnsstop_gnss_status_read() >> 2) & 0x1;
        break;
    case 0x10C:
        value = gnsstop_gnss_speed_read() & 0xFFFF;
        break;
    case 0x10D:
        value = gnsstop_gnss_speed_read() >> 16;
        break;
    case 0x10E:
        value = gnsstop_gnss_course_read() & 0xFFFF;
        break;
    case 0x10F:
        value = gnsstop_gnss_course_read() >> 16;
        break;
#endif
#if defined(ZDAPARSER_PRESENT) || defined(RMCPARSER_PRESENT)
    case 0x110:
        value = gnsstop_gnss_date_mm_yy_read();
        break;
    case 0x111:
        value = gnsstop_gnss_date_dd_read();
        break;
#endif
#ifdef GSAPARSER_PRESENT
    case 0x114:
        value = gnsstop_gnss_fix_read();
        break;
#endif
    case 0x200:
        value = limetop_rxtx_top_tx_path_pct_buff_cnt_read();
        break;
    case 0x201:
        value = limetop_rxtx_top_tx_path_payload_buff_cnt_read();
        break;
    case 0x203:
        value = limetop_fpgacfg_local_lpbk_status_read() & 0xFFFF;
        break;
    // PLLCFG_EXT: PLL phase readback (read only), kept by the firmware (Xil_clk_drp.h)
    case 0x240:
        value = pll_phase_rb[PLL_PHASE_RB_TX].status;
        break;
    case 0x241:
        value = pll_phase_rb[PLL_PHASE_RB_TX].phase;
        break;
    case 0x242:
        value = pll_phase_rb[PLL_PHASE_RB_TX].period;
        break;
    case 0x243:
        value = pll_phase_rb[PLL_PHASE_RB_TX].win_min;
        break;
    case 0x244:
        value = pll_phase_rb[PLL_PHASE_RB_TX].win_max;
        break;
    case 0x248:
        value = pll_phase_rb[PLL_PHASE_RB_RX].status;
        break;
    case 0x249:
        value = pll_phase_rb[PLL_PHASE_RB_RX].phase;
        break;
    case 0x24A:
        value = pll_phase_rb[PLL_PHASE_RB_RX].period;
        break;
    case 0x24B:
        value = pll_phase_rb[PLL_PHASE_RB_RX].win_min;
        break;
    case 0x24C:
        value = pll_phase_rb[PLL_PHASE_RB_RX].win_max;
        break;
    case 0x280:
#ifdef TIMESOURCE_PRESENT
        value = limetop_rxtx_top_rx_path_timestamp_mixer_timestamp_settings_read() & 0xFFFF;
#else
        // Reserved: timestamp mode selection.
#endif
        break;
    case 0x281:
        value = limetop_stream_start_controller_rx_delay_mode_read() & 0xFFFF;
        break;
    case 0x282:
        value = limetop_stream_start_controller_tx_delay_mode_read() & 0xFFFF;
        break;
#ifdef TIMESOURCE_PRESENT
        // current time
    case 0x283:
        value = gnsstop_time_min_sec_read() & 0xFFFF;
        break;
    case 0x284:
        value = gnsstop_time_mon_day_hrs_read() & 0xFFFF;
        break;
    case 0x285:
        value = gnsstop_time_yrs_read() & 0xFFFF;
        break;
        // rx start time
    case 0x286:
        value = limetop_rx_time_min_sec_read() & 0xFFFF;
        break;
    case 0x287:
        value = limetop_rx_time_mon_day_hrs_read() & 0xFFFF;
        break;
    case 0x288:
        value = limetop_rx_time_yrs_read() & 0xFFFF;
        break;
        // tx start time
    case 0x289:
        value = limetop_tx_time_min_sec_read() & 0xFFFF;
        break;
    case 0x28A:
        value = limetop_tx_time_mon_day_hrs_read() & 0xFFFF;
        break;
    case 0x28B:
        value = limetop_tx_time_yrs_read() & 0xFFFF;
        break;

#endif

    case 0x7FE1:
    case 0x7FE2:
    case 0x7FE3:
    case 0x7FE4:
    case 0x7FE5:
        // Reserved: TX packet counter control and values.
        break;

    default:
        return false;
    }

    regdata_array[0] = (uint8_t)(value & 0xFF);        // Byte 0 (LSB)
    regdata_array[1] = (uint8_t)((value >> 8) & 0xFF); // Byte 1
    // Litex CSRs are 4byte words, LMS64C spi regs are 2byte - others unused.
    // regdata_array[2] = (uint8_t)((value >> 16) & 0xFF);  // Byte 2
    // regdata_array[3] = (uint8_t)((value >> 24) & 0xFF);  // Byte 3 (MSB)`
    return true;
}

// To write and re-map old LMS64C protocol style SPI registers to Litex CSRs
bool writeCSR(uint8_t *address, uint8_t *wrdata_array)
{
    uint16_t value          = (0x0000FFFF & (((uint32_t)wrdata_array[0] << 8) | ((uint32_t)wrdata_array[1])));
    uint8_t *value_byte_ptr = (uint8_t *)&value;
    uint16_t addr           = ((uint16_t)address[0] << 8) | address[1];
    uint32_t reg;

    switch (addr) {
    case 0x05:
        limetop_lms7002_top_lms7002_clk_CLK_CTRL_DRCT_TXCLK_EN_write((value & 0x1) >> 0);
        limetop_lms7002_top_lms7002_clk_CLK_CTRL_DRCT_RXCLK_EN_write((value & 0x2) >> 1);
        break;
    case 0x7:
        limetop_fpgacfg_ch_en_write(value);
        break;
    case 0x8:
        reg = limetop_fpgacfg_reg08_read();
        reg &= ~((1 << CSR_LIMETOP_FPGACFG_REG08_SYNCH_DIS_OFFSET) |
                 (1 << CSR_LIMETOP_FPGACFG_REG08_MIMO_INT_EN_OFFSET) |
                 (1 << CSR_LIMETOP_FPGACFG_REG08_TRXIQ_PULSE_OFFSET) | (0x3));
        reg |= (value & 0x03);  // smpl_width
        reg |= (value & 0x80);  // trxiq_pulse
        reg |= (value & 0x100); // mimo_int_en
        reg |= (value & 0x200); // sync_dis
        limetop_fpgacfg_reg08_write(reg);
        break;
    case 0x9:
        limetop_fpgacfg_reg09_write(value);
        break;
    case 0xA:
        reg = (value & 0x003) << 0; // rx_en + tx_en
        // reg |= (value & 0x002) << 1; // tx_en
        reg |= (value & 0x200) << 0; // test_ptrn_en
        limetop_fpgacfg_reg10_write(reg);
        // limetop_lms7002_tx_en_write(value);
        // limetop_lms7002_rx_en_write(value);
        rfsw_control_rfsw_rx_write((value & 0xC) >> 2);
        rfsw_control_rfsw_tx_write((value & 0x10) >> 4);
        rfsw_control_tdd_manual_val_write((value & 0x20) >> 5);
        rfsw_control_tdd_auto_en_write((value & 0x40) >> 6);
        rfsw_control_tdd_invert_write((value & 0x80) >> 7);
        // limetop_lms7002_test_ptrn_en_write((value & 0x200) >> 9);
        rfsw_control_rfsw_auto_en_write((value & 0x800) >> 11);
        break;
    case 0xD:
        // Reserved: waveform playback control.
        break;
    case 0xE:
        //Reserved
        break;
    case 0xF:
        limetop_fpgacfg_txant_pre_write(value);
        break;
    case 0x10:
        limetop_fpgacfg_txant_post_write(value);
        break;
    case 0x13:
        limetop_lms7002_top_lms1_write(value);
        break;
    case 0x18:
        limetop_fpgacfg_reg18_write(value);
        break;
    case 0x19:
        limetop_rxtx_top_rx_path_pkt_size_write(value);
        break;
    case 0x20:
        csr_write_simple(value & 0x1FF, clk_ctrl_addrs.c1_phase);
        break;
    case 0x23:
        csr_write_simple((value & 1), clk_ctrl_addrs.pllcfg_start);
        csr_write_simple((value & 2) >> 1, clk_ctrl_addrs.phcfg_start);
        csr_write_simple((value & 4) >> 2, clk_ctrl_addrs.pllrst_start);
        csr_write_simple((value & 8) >> 3, clk_ctrl_addrs.pll_ind);
        csr_write_simple((value & 0x4000) >> 14, clk_ctrl_addrs.phcfg_mode);
        break;
    case 0x24:
        //Reserved
        break;
    case 0x25:
        //Reserved
        break;
    case 0x26:
        csr_write_simple((value & 1), clk_ctrl_addrs.vco_div_byp);
        csr_write_simple((value & 4) >> 2, clk_ctrl_addrs.vco_mult_byp);
        break;
    case 0x27:
        csr_write_simple((value & 1), clk_ctrl_addrs.c0_div_byp);
        csr_write_simple((value & 4) >> 2, clk_ctrl_addrs.c1_div_byp);
        break;
    case 0x28:
        // Reserved
        break;
    case 0x2A:
        // Check if either of the bytes are over 32. This is to prevent divider values larger than 64
        value_byte_ptr[0] = (value_byte_ptr[0] > 32) ? 32 : value_byte_ptr[0];
        value_byte_ptr[1] = (value_byte_ptr[1] > 32) ? 32 : value_byte_ptr[1];
        csr_write_simple(value, clk_ctrl_addrs.vco_div_cnt);
        break;
    case 0x2B:
        // Check if either of the bytes are over 32. This is to prevent divider values larger than 64
        value_byte_ptr[0] = (value_byte_ptr[0] > 32) ? 32 : value_byte_ptr[0];
        value_byte_ptr[1] = (value_byte_ptr[1] > 32) ? 32 : value_byte_ptr[1];
        csr_write_simple(value, clk_ctrl_addrs.vco_mult_cnt);
        break;
    case 0x2E:
        // Check if either of the bytes are over 32. This is to prevent divider values larger than 64
        value_byte_ptr[0] = (value_byte_ptr[0] > 32) ? 32 : value_byte_ptr[0];
        value_byte_ptr[1] = (value_byte_ptr[1] > 32) ? 32 : value_byte_ptr[1];
        csr_write_simple(value, clk_ctrl_addrs.c0_div_cnt);
        break;
    case 0x2F:
        // Check if either of the bytes are over 32. This is to prevent divider values larger than 64
        value_byte_ptr[0] = (value_byte_ptr[0] > 32) ? 32 : value_byte_ptr[0];
        value_byte_ptr[1] = (value_byte_ptr[1] > 32) ? 32 : value_byte_ptr[1];
        csr_write_simple(value, clk_ctrl_addrs.c1_div_cnt);
        break;
    case 0x3E:
        csr_write_simple(value, clk_ctrl_addrs.phcfg_samples);
        break;
    case 0xC0:
        periphcfg_BOARD_GPIO_OVRD_write(value);
        break;
    case 0xC4:
        periphcfg_BOARD_GPIO_DIR_write(value);
        break;
    case 0xC6:
        periphcfg_BOARD_GPIO_VAL_write(value);
        break;
    case 0xCA:
        periphcfg_PERIPH_INPUT_SEL_0_write(value);
        break;
    case 0xD1:
        // Reserved
        break;
    case 0xD2:
        periphcfg_PERIPH_EN_write(value);
        break;
    case 0xD3:
        periphcfg_PERIPH_SEL_write(value);
        break;
    case 0x61:
        sys_clock_test_test_en_write(value & 0x1);
        lms_clock_test_test_en_write((value & 0x4) >> 2);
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
    case 0x280:
#ifdef TIMESOURCE_PRESENT
    	limetop_rxtx_top_rx_path_timestamp_mixer_timestamp_settings_write(value);
#else
        // Reserved: timestamp mode selection.
#endif
        break;
    case 0x281:
        limetop_stream_start_controller_rx_delay_mode_write(value);
        break;
    case 0x282:
        limetop_stream_start_controller_tx_delay_mode_write(value);
        break;
    case 0x7FE1:
    case 0x7FE2:
    case 0x7FE3:
    case 0x7FE4:
    case 0x7FE5:
        // Reserved: TX packet counter control and values.
        break;
    case 0x7FFF:
        //Reserved
        break;
    case 0xFF:
        // Reserved: accept writes without changing hardware.
        break;

    default:
        return false;
    }
    return true;
}
