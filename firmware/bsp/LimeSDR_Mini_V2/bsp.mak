BSP_OBJS = bsp.o regremap.o
BSP_COMMON_OBJS = console_func.o lime_litex_helpers.o
DRIVERS_OBJS = litei2c.o spiflash.o
PERIPH_OBJS = DACx311.o LMS.o LM75.o

# Put each function/object in its own section so --gc-sections drops unused code (CPU ROM is 0x4800)
DEPFLAGS += -ffunction-sections
DEPFLAGS += -fdata-sections
