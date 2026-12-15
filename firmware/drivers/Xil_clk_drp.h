//
// Created by ts on 8/7/24.
//
#include "stdint.h"
#include "pll_ctrl.h"
// #include <system.h>
#include <generated/csr.h>

#ifndef ED_LIMESDR_XTRX_LITEX_GW_XIL_CLK_DRP_H
#    define ED_LIMESDR_XTRX_LITEX_GW_XIL_CLK_DRP_H

// Defined in pll_ctrl.h
// #    define add_value(base, suffix) base##suffix

#    define GENERATE_MMCM_DRP_ADDRS(base)                                                                              \
        {                                                                                                              \
            add_value(base, _CSR_RESET_ADDR), add_value(base, _DRP_LOCKED_ADDR), add_value(base, _DRP_READ_ADDR),      \
                add_value(base, _DRP_WRITE_ADDR), add_value(base, _DRP_ADR_ADDR), add_value(base, _DRP_DAT_W_ADDR),    \
                add_value(base, _DRP_DAT_R_ADDR), add_value(base, _LATCHED_DRDY_ADDR),                                 \
                add_value(base, _LATCHED_DRDY_RESET_ADDR)                                                              \
        }

typedef struct
{
    unsigned long reset;
    unsigned long locked;
    unsigned long read;
    unsigned long write;
    unsigned long adr;
    unsigned long dat_w;
    unsigned long dat_r;
    unsigned long drdy;
    unsigned long drdy_reset;
} PLL_ADDRS;

#    define GENERATE_SMPL_CMP_ADDRS(base)                                                                              \
        {                                                                                                              \
            add_value(base, _CMP_START_ADDR), add_value(base, _CMP_DONE_ADDR),      \
                add_value(base, _CMP_ERROR_ADDR)                                                                       \
        }

typedef struct
{
    unsigned long cmp_start;
    unsigned long cmp_done;
    unsigned long cmp_error;
} SMPL_CMP_ADDRS;

typedef struct
{
    uint8_t DIVCLK_DIVIDE;
    uint8_t CLKFBOUT_MULT;
    //    uint32_t CLKFBOUT_FRAC; --NOT IMPLEMENTED
    uint16_t CLKFBOUT_PHASE;

    uint8_t CLKOUT0_DIVIDE;
    //    uint32_t CLKOUT0_FRAC; --NOT IMPLEMENTED
    int16_t CLKOUT0_PHASE;
    //    uint32_t CLKOUT0_DUTY; --NOT IMPLEMENTED

    uint8_t CLKOUT1_DIVIDE;
    uint16_t CLKOUT1_PHASE;
    //    uint32_t CLKOUT1_DUTY; --NOT IMPLEMENTED

    uint8_t CLKOUT2_DIVIDE;
    uint16_t CLKOUT2_PHASE;
    //    uint32_t CLKOUT2_DUTY; --NOT IMPLEMENTED

    uint8_t CLKOUT3_DIVIDE;
    uint16_t CLKOUT3_PHASE;
    //    uint32_t CLKOUT3_DUTY; --NOT IMPLEMENTED

    uint8_t CLKOUT4_DIVIDE;
    uint16_t CLKOUT4_PHASE;
    //    uint32_t CLKOUT4_DUTY; --NOT IMPLEMENTED

    uint8_t CLKOUT5_DIVIDE;
    uint16_t CLKOUT5_PHASE;
    //    uint32_t CLKOUT5_DUTY; --NOT IMPLEMENTED

    uint8_t CLKOUT6_DIVIDE;
    uint16_t CLKOUT6_PHASE;
    //    uint32_t CLKOUT6_DUTY; --NOT IMPLEMENTED
} tXPLL_CFG;

#    define ClkReg1_CLKOUT5  0x06
#    define ClkReg2_CLKOUT5  0x07
#    define ClkReg1_CLKOUT0  0x08
#    define ClkReg2_CLKOUT0  0x09
#    define ClkReg1_CLKOUT1  0x0A
#    define ClkReg2_CLKOUT1  0x0B
#    define ClkReg1_CLKOUT2  0x0C
#    define ClkReg2_CLKOUT2  0x0D
#    define ClkReg1_CLKOUT3  0x0E
#    define ClkReg2_CLKOUT3  0x0F
#    define ClkReg1_CLKOUT4  0x10
#    define ClkReg2_CLKOUT4  0x11
#    define ClkReg1_CLKOUT6  0x12
#    define ClkReg2_CLKOUT6  0x13
#    define ClkReg1_CLKFBOUT 0x14
#    define ClkReg2_CLKFBOUT 0x15
#    define DivReg_DIVCLK    0x16
#    define LockReg1         0x18

#    define LockReg2            0x19
#    define LockReg3            0x1A
#    define PowerReg_UltraScale 0x27
#    define PowerReg_7Series    0x28
#    define FiltReg1            0x4E
#    define FiltReg2            0x4F

typedef enum
{
    AUTO_PH_MMCM_CFG_SUCCESS,
    AUTO_PH_MMCM_CFG_FAILURE,
    AUTO_PH_MMCM_CFG_TIMEOUT
} AutoPH_MMCM_CFG_Status;

// Widest passing window found by AutoPH_MMCM_CFG, in phase steps (1/8 VCO period).
// max can exceed the C1 period when the window wraps through phase 0.
typedef struct
{
    uint8_t valid;
    uint16_t min;
    uint16_t max;
} AutoPH_Window;

uint16_t Read_MMCM_DRP(PLL_ADDRS *addresses, uint16_t Addr);

void Write_MMCM_DRP(PLL_ADDRS *addresses, uint16_t Addr, uint16_t Val);

void SetPhase_DRP(
    PLL_ADDRS *addresses, uint8_t phase_mux, uint8_t delay_time, uint16_t clkreg1_adr, uint16_t clkreg2_adr);

void Reset_Drdy_latch(uint16_t reset_addr);

void SetMMCM_CLKREG(PLL_ADDRS *addresses, uint8_t DIVIDE, uint32_t PHASE, uint16_t clkreg1_adr, uint16_t clkreg2_adr);

void Update_MMCM_CFG(PLL_ADDRS *pll_addresses, CLK_CTRL_ADDRS *ctrl_addresses);

// centre_offset_decideg: shift from the centre of the widest passing window, in tenths of a
// degree of the searched clock; clamped to a quarter of the window width.
// window (may be NULL): set to the widest passing window when one is found.
int AutoPH_MMCM_CFG(PLL_ADDRS *pll_addresses,
                    CLK_CTRL_ADDRS *ctrl_addresses,
                    SMPL_CMP_ADDRS *smpl_cmp_addrs,
                    int16_t centre_offset_decideg,
                    AutoPH_Window *window);

// Current phase of an MMCM output, read from its DRP clock registers, in phase steps
// (1/8 VCO period) from 0 to *period - 1. *period = 8 x output divider.
uint16_t Get_MMCM_CLKOUT_Phase(PLL_ADDRS *addresses, uint16_t clkreg1_adr, uint16_t clkreg2_adr, uint16_t *period);

// PLL phase readback, LMS64C PLLCFG_EXT registers 0x0240..0x0244 (TX) and 0x0248..0x024C (RX).
#    define PLL_PHASE_RB_NUM_PLLS 2
#    define PLL_PHASE_RB_TX       0 // pll_ind of the TX PLL
#    define PLL_PHASE_RB_RX       1 // pll_ind of the RX PLL

// Status flags, bits [7:0] of status register (+0)
#    define PLL_PHASE_RB_PHASE_VALID    (1u << 0)
#    define PLL_PHASE_RB_AUTO_MODE      (1u << 1)
#    define PLL_PHASE_RB_RESULT_FAILED  (1u << 2)
#    define PLL_PHASE_RB_RESULT_TIMEOUT (2u << 2)
#    define PLL_PHASE_RB_WINDOW_VALID   (1u << 4)

typedef struct
{
    uint16_t status;  // +0: [0] phase_valid, [1] auto_mode, [3:2] result, [4] window_valid, [15:8] update_count
    uint16_t phase;   // +1: C1 phase in PLL phase steps (1/8 VCO period), 0 .. period - 1
    uint16_t period;  // +2: phase steps per C1 output period (8 x C1 divider)
    uint16_t win_min; // +3: first passing point of the widest passing window, in phase steps
    uint16_t win_max; // +4: last passing point; exceeds period - 1 when the window wraps through 0
} pll_phase_rb_t;

extern pll_phase_rb_t pll_phase_rb[PLL_PHASE_RB_NUM_PLLS];

// Store a new record for pll_ind (out-of-range pll_ind is ignored). flags: PLL_PHASE_RB_* above;
// update_count is incremented here. Pass 0 for values the flags mark as not valid.
void pll_phase_rb_set(
    uint8_t pll_ind, uint8_t flags, uint16_t phase, uint16_t period, uint16_t win_min, uint16_t win_max);

#endif // ED_LIMESDR_XTRX_LITEX_GW_XIL_CLK_DRP_H
