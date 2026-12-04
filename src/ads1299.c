#include "ads1299.h"

#include <errno.h>
#include <stddef.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>

#define SPI1_NODE DT_NODELABEL(spi1)
#define USER_NODE DT_PATH(zephyr_user) 

static const struct device *spi_dev = DEVICE_DT_GET(SPI1_NODE);

static const struct gpio_dt_spec pwdn_gpio =
    GPIO_DT_SPEC_GET(USER_NODE, pwdn_gpios);

static const struct gpio_dt_spec reset_gpio =
    GPIO_DT_SPEC_GET(USER_NODE, reset_gpios);

static const struct gpio_dt_spec drdy_gpio =
    GPIO_DT_SPEC_GET(USER_NODE, drdy_gpios);

/* One outstanding DRDY event maximum: no artificial backlog. */
K_SEM_DEFINE(drdy_sem, 0, 1);
static struct gpio_callback drdy_cb;
static volatile uint32_t drdy_cycle_stamp;
static volatile uint32_t drdy_edge_count;
static volatile uint32_t drdy_coalesced;

static void drdy_falling_callback(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
    ARG_UNUSED(port);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);
    uint32_t stamp = k_cycle_get_32();
    drdy_edge_count++;
    /* A pending event means processing has not caught up. */
    if (k_sem_count_get(&drdy_sem) != 0) {
        drdy_coalesced++;
    }
    drdy_cycle_stamp = stamp;
    k_sem_give(&drdy_sem);
}

int ads1299_wait_drdy_event(int timeout_ms, uint32_t *edge_cycles)
{
    int err = k_sem_take(&drdy_sem, K_MSEC(timeout_ms));
    if (err != 0) return err;
    if (edge_cycles) *edge_cycles = drdy_cycle_stamp;
    return 0;
}

uint32_t ads1299_drdy_edge_count(void) { return drdy_edge_count; }
uint32_t ads1299_drdy_overflow_count(void) { return drdy_coalesced; }


static const struct gpio_dt_spec start_gpio =
    GPIO_DT_SPEC_GET(USER_NODE, start_gpios);

static const struct gpio_dt_spec cs_gpio =
    GPIO_DT_SPEC_GET_BY_IDX(SPI1_NODE, cs_gpios, 0);

/* ADS1299-4: SPI mode 1, conservative bring-up clock. */
static const struct spi_config spi_cfg = {
    .frequency = 125000,
    .operation = SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_MODE_CPHA,
    .slave = 0,
};

/*
 * Raw GPIO control is used intentionally.
 *
 * RESETB is active-low:
 *   assert reset  = 0
 *   release reset = 1
 *
 * START is active-high:
 *   stop conversions/start low = 0
 *   start conversions          = 1
 *
 * CS is active-low:
 *   select ADS   = 0
 *   deselect ADS = 1
 */
static int ads_reset_assert(void)
{
    return gpio_pin_set_raw(reset_gpio.port, reset_gpio.pin, 0);
}

static int ads_reset_release(void)
{
    return gpio_pin_set_raw(reset_gpio.port, reset_gpio.pin, 1);
}

static int ads_start_low(void)
{
    return gpio_pin_set_raw(start_gpio.port, start_gpio.pin, 0);
}

static int ads_start_high(void)
{
    return gpio_pin_set_raw(start_gpio.port, start_gpio.pin, 1);
}

static int ads_cs_low(void)
{
    return gpio_pin_set_raw(cs_gpio.port, cs_gpio.pin, 0);
}

static int ads_cs_high(void)
{
    return gpio_pin_set_raw(cs_gpio.port, cs_gpio.pin, 1);
}

static void ads1299_print_pin_states(const char *label)
{
    printk("%s\n", label);

    printk("RESET raw=%d\n",
           gpio_pin_get_raw(reset_gpio.port, reset_gpio.pin));

    printk("PWDN  raw=%d\n",
           gpio_pin_get_raw(pwdn_gpio.port, pwdn_gpio.pin));

    printk("START raw=%d\n",
           gpio_pin_get_raw(start_gpio.port, start_gpio.pin));

    printk("CS    raw=%d\n",
           gpio_pin_get_raw(cs_gpio.port, cs_gpio.pin));

    printk("DRDY  raw=%d\n",
           gpio_pin_get_raw(drdy_gpio.port, drdy_gpio.pin));
}

static int ads_spi_transceive(uint8_t *tx, uint8_t *rx, size_t len)
{
    int err;

    struct spi_buf tx_buf = {
        .buf = tx,
        .len = len,
    };

    struct spi_buf rx_buf = {
        .buf = rx,
        .len = len,
    };

    struct spi_buf_set tx_set = {
        .buffers = &tx_buf,
        .count = 1,
    };

    struct spi_buf_set rx_set = {
        .buffers = &rx_buf,
        .count = 1,
    };

    err = ads_cs_low();
    if (err) {
        printk("CS low failed: %d\n", err);
        return err;
    }

    k_busy_wait(10);

    err = spi_transceive(spi_dev, &spi_cfg, &tx_set, &rx_set);

    k_busy_wait(10);

    int cs_err = ads_cs_high();
    if (!err) err = cs_err;

    if (err) {
        printk("spi_transceive failed: %d\n", err);
    }

    return err;
}

int ads1299_send_command(uint8_t cmd)
{
    uint8_t tx[1] = { cmd };
    uint8_t rx[1] = { 0 };
    int err;

    err = ads_spi_transceive(tx, rx, sizeof(tx));
    if (err) {
        printk("Command 0x%02X failed: %d\n", cmd, err);
        return err;
    }

    k_msleep(2);
    return 0;
}

int ads1299_read_reg(uint8_t reg, uint8_t *value)
{
    int err;

    if (value == NULL) {
        return -EINVAL;
    }

    /*
     * RREG command:
     *   byte 0 = 0x20 | register address
     *   byte 1 = number of registers minus 1
     *   byte 2 = dummy byte to clock out register value
     */
    uint8_t tx[3] = {
        (uint8_t)(ADS_CMD_RREG | (reg & 0x1F)),
        0x00,
        0x00
    };

    uint8_t rx[3] = { 0 };

    err = ads_spi_transceive(tx, rx, sizeof(tx));
    if (err) {
        printk("RREG 0x%02X failed: %d\n", reg, err);
        return err;
    }

    *value = rx[2];

    printk("RREG reg=0x%02X value=0x%02X\n", reg, *value);

    return 0;
}

int ads1299_write_reg(uint8_t reg, uint8_t value)
{
    int err;

    /*
     * WREG command:
     *   byte 0 = 0x40 | register address
     *   byte 1 = number of registers minus 1
     *   byte 2 = value to write
     */
    uint8_t tx[3] = {
        (uint8_t)(ADS_CMD_WREG | (reg & 0x1F)),
        0x00,
        value
    };

    uint8_t rx[3] = { 0 };

    err = ads_spi_transceive(tx, rx, sizeof(tx));
    if (err) {
        printk("WREG 0x%02X failed: %d\n", reg, err);
        return err;
    }

    printk("WREG reg=0x%02X value=0x%02X\n", reg, value);

    k_msleep(2);
    return 0;
}

int ads1299_read_id(uint8_t *id)
{
    return ads1299_read_reg(ADS_REG_ID, id);
}

int ads1299_get_drdy_raw(void)
{
    return gpio_pin_get_raw(drdy_gpio.port, drdy_gpio.pin);
}

int ads1299_start_conversions(void)
{
    int err;

    /* Prepare RDATAC while physical START is LOW. */
    err = gpio_pin_interrupt_configure_dt(&drdy_gpio, GPIO_INT_DISABLE);
    if (err) return err;

    err = ads_start_low();
    if (err) return err;
    k_msleep(5);

    k_sem_reset(&drdy_sem);
    drdy_edge_count = 0;
    drdy_coalesced = 0;
    drdy_cycle_stamp = 0;

    /* START pin will trigger conversions; do not also send START command. */
    err = ads1299_send_command(ADS_CMD_RDATAC);
    if (err) return err;
    k_msleep(2);

    err = gpio_pin_interrupt_configure(drdy_gpio.port, drdy_gpio.pin,
                                       GPIO_INT_EDGE_FALLING);
    if (err) {
        printk("DRDY IRQ enable failed: %d\n", err);
        return err;
    }

    k_sem_reset(&drdy_sem);
    err = ads_start_high();
    if (err) {
        (void)gpio_pin_interrupt_configure_dt(&drdy_gpio, GPIO_INT_DISABLE);
        printk("START high failed: %d\n", err);
        return err;
    }
    printk("ADS1299 conversions started\n");
    return 0;
}

int ads1299_stop_conversions(void)
{
    int err;

    (void)gpio_pin_interrupt_configure_dt(&drdy_gpio, GPIO_INT_DISABLE);
    k_sem_reset(&drdy_sem);

    err = ads_start_low();
    if (err) return err;
    k_msleep(2);

    err = ads1299_send_command(ADS_CMD_SDATAC);
    if (err) return err;

    printk("ADS1299 conversions stopped\n");
    return 0;
}

int ads1299_read_data_frame(uint8_t *data, size_t len)
{
    if (data == NULL || len != ADS_FRAME_BYTES) {
        return -EINVAL;
    }

    /* ADS1299-4: 3 status bytes + 4 channels * 3 bytes. */
    uint8_t tx[ADS_FRAME_BYTES] = { 0 };
    return ads_spi_transceive(tx, data, len);
}

int ads1299_init(void)
{
    int err;

    if (!device_is_ready(spi_dev)) {
        printk("SPI device not ready\n");
        return -ENODEV;
    }

    if (!gpio_is_ready_dt(&reset_gpio) ||
        !gpio_is_ready_dt(&drdy_gpio) ||
        !gpio_is_ready_dt(&start_gpio) ||
        !gpio_is_ready_dt(&cs_gpio) ||
        !gpio_is_ready_dt(&pwdn_gpio)) {
        printk("One or more GPIO devices not ready\n");
        return -ENODEV;
    }

    /* Raw initial levels. Keep input buffers enabled for diagnostics. */
    err = gpio_pin_configure(cs_gpio.port, cs_gpio.pin,
                             GPIO_OUTPUT_HIGH | GPIO_INPUT);
    if (err) return err;
    err = gpio_pin_configure(start_gpio.port, start_gpio.pin,
                             GPIO_OUTPUT_LOW | GPIO_INPUT);
    if (err) return err;
    err = gpio_pin_configure(reset_gpio.port, reset_gpio.pin,
                             GPIO_OUTPUT_LOW | GPIO_INPUT);
    if (err) return err;
    err = gpio_pin_configure(pwdn_gpio.port, pwdn_gpio.pin,
                             GPIO_OUTPUT_LOW | GPIO_INPUT);
    if (err) return err;
    err = gpio_pin_configure_dt(&drdy_gpio, GPIO_INPUT);
    if (err) return err;

    gpio_init_callback(&drdy_cb, drdy_falling_callback, BIT(drdy_gpio.pin));
    err = gpio_add_callback(drdy_gpio.port, &drdy_cb);
    if (err) return err;
    err = gpio_pin_interrupt_configure_dt(&drdy_gpio, GPIO_INT_DISABLE);
    if (err) return err;

    /* Assumes analog and digital supplies are already valid. */
    k_msleep(200);
    err = gpio_pin_set_raw(pwdn_gpio.port, pwdn_gpio.pin, 1);
    if (err) return err;
    err = ads_reset_release();
    if (err) return err;
    k_msleep(200);

    err = ads_reset_assert();
    if (err) return err;
    k_msleep(10);
    err = ads_reset_release();
    if (err) return err;
    k_msleep(100);

    err = ads1299_send_command(ADS_CMD_RESET);
    if (err) return err;
    k_msleep(20);
    err = ads1299_send_command(ADS_CMD_SDATAC);
    if (err) return err;
    k_msleep(20);

    uint8_t id = 0;
    err = ads1299_read_id(&id);
    if (err) return err;
    if ((id & ADS_DEVICE_ID_MASK) != ADS_DEVICE_ID_EXPECTED) {
        printk("Unexpected ADS1299-4 ID: 0x%02X\n", id);
        return -EIO;
    }
    printk("ADS1299-4 ID verified: 0x%02X\n", id);

    /* GPIO1-4 are grounded on this PCB: never drive them. */
    err = ads1299_write_reg(ADS_REG_GPIO, ADS_GPIO_ALL_INPUTS);
    if (err) return err;
    uint8_t gpio_reg = 0;
    err = ads1299_read_reg(ADS_REG_GPIO, &gpio_reg);
    if (err) return err;
    if ((gpio_reg & ADS_GPIO_DIRECTION_MASK) != ADS_GPIO_ALL_INPUTS) {
        printk("ADS1299 GPIO direction verification failed\n");
        return -EIO;
    }

    ads1299_print_pin_states("ADS1299-4 init complete:");
    return 0;
}
