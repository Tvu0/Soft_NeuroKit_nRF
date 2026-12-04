#ifndef ADS1299_H
#define ADS1299_H

#include <stdint.h>
#include <stddef.h>

/* ==================================================
 * Soft NeuroKit Custom PCB
 * Texas Instruments ADS1299-4PAGR
 * ================================================== */

/* ADS1299-4 hardware configuration */
#define ADS_NUM_CHANNELS       4U
#define ADS_STATUS_BYTES       3U
#define ADS_BYTES_PER_CHANNEL  3U

#define ADS_FRAME_BYTES \
    (ADS_STATUS_BYTES + \
     ADS_NUM_CHANNELS * ADS_BYTES_PER_CHANNEL)

/* Device identification */
#define ADS_DEVICE_ID_MASK      0x1F
#define ADS_DEVICE_ID_EXPECTED  0x1C

/* Channel byte offsets within the SPI data frame */
#define ADS_CH1_OFFSET  3U
#define ADS_CH2_OFFSET  6U
#define ADS_CH3_OFFSET  9U
#define ADS_CH4_OFFSET  12U

/* ==================================================
 * ADS1299 SPI Commands
 * ================================================== */

#define ADS_CMD_WAKEUP   0x02
#define ADS_CMD_STANDBY  0x04
#define ADS_CMD_RESET    0x06
#define ADS_CMD_START    0x08
#define ADS_CMD_STOP     0x0A
#define ADS_CMD_RDATAC   0x10
#define ADS_CMD_SDATAC   0x11
#define ADS_CMD_RDATA    0x12
#define ADS_CMD_RREG     0x20
#define ADS_CMD_WREG     0x40

/* ==================================================
 * ADS1299 Register Addresses
 * ================================================== */

#define ADS_REG_ID         0x00
#define ADS_REG_CONFIG1    0x01
#define ADS_REG_CONFIG2    0x02
#define ADS_REG_CONFIG3    0x03
#define ADS_REG_LOFF       0x04

/* Available channels on ADS1299-4 */
#define ADS_REG_CH1SET     0x05
#define ADS_REG_CH2SET     0x06
#define ADS_REG_CH3SET     0x07
#define ADS_REG_CH4SET     0x08

/* Legacy definitions retained for source compatibility.
 * Do not configure these channels on the ADS1299-4.
 */
#define ADS_REG_CH5SET     0x09
#define ADS_REG_CH6SET     0x0A
#define ADS_REG_CH7SET     0x0B
#define ADS_REG_CH8SET     0x0C

/* Bias and lead-off detection */
#define ADS_REG_BIAS_SENSP 0x0D
#define ADS_REG_BIAS_SENSN 0x0E
#define ADS_REG_LOFF_SENSP 0x0F
#define ADS_REG_LOFF_SENSN 0x10
#define ADS_REG_LOFF_FLIP  0x11
#define ADS_REG_LOFF_STATP 0x12
#define ADS_REG_LOFF_STATN 0x13

/* GPIO and miscellaneous configuration */
#define ADS_REG_GPIO       0x14
#define ADS_REG_MISC1      0x15
#define ADS_REG_MISC2      0x16
#define ADS_REG_CONFIG4    0x17

/* ==================================================
 * Custom PCB GPIO Configuration
 * ================================================== */

/* All ADS1299 GPIO pins are physically tied to GND.
 * They must remain configured as inputs.
 */
#define ADS_GPIO_ALL_INPUTS      0x0F
#define ADS_GPIO_DIRECTION_MASK  0x0F

/* ==================================================
 * ADS1299 Driver Interface
 * ================================================== */

int ads1299_init(void);

int ads1299_send_command(uint8_t cmd);

int ads1299_read_reg(uint8_t reg, uint8_t *value);

int ads1299_write_reg(uint8_t reg, uint8_t value);

int ads1299_read_id(uint8_t *id);

int ads1299_get_drdy_raw(void);

int ads1299_start_conversions(void);

int ads1299_stop_conversions(void);

int ads1299_read_data_frame(uint8_t *data, size_t len);

/* ==================================================
 * DRDY Interrupt Interface
 * Implemented in ads1299.c
 * ================================================== */

int ads1299_wait_drdy_event(
    int timeout_ms,
    uint32_t *edge_cycles
);

uint32_t ads1299_drdy_edge_count(void);

uint32_t ads1299_drdy_overflow_count(void);

#endif /* ADS1299_H */