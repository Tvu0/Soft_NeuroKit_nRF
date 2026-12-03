"""Run from the project root: python apply_ads1299_drdy_interrupt.py
Updates src/ads1299.c and src/ads1299.h; creates .bak backups.
Use the companion main_drdy_interrupt.c as src/main.c.
"""
from pathlib import Path
src = Path('src')
c = src / 'ads1299.c'
h = src / 'ads1299.h'
if not c.is_file() or not h.is_file():
    raise SystemExit('Run from project root with src/ads1299.c and src/ads1299.h present.')
s = c.read_text()
t = h.read_text()
if 'ads1299_wait_drdy_event' in s:
    raise SystemExit('Driver already has interrupt additions; no changes made.')

def replace_once(s, old, new):
    if s.count(old) != 1:
        raise SystemExit(f'Expected exactly one occurrence of: {old[:90]!r}; found {s.count(old)}. No files changed.')
    return s.replace(old,new,1)

s=replace_once(s, 'static const struct gpio_dt_spec drdy_gpio =\n    GPIO_DT_SPEC_GET(USER_NODE, drdy_gpios);', '''static const struct gpio_dt_spec drdy_gpio =
    GPIO_DT_SPEC_GET(USER_NODE, drdy_gpios);

/* One outstanding DRDY event maximum: no artificial backlog. */
K_SEM_DEFINE(drdy_sem, 0, 1);
static struct gpio_callback drdy_cb;
static volatile uint32_t drdy_cycle_stamp;
static volatile uint32_t drdy_edge_count;
static volatile uint32_t drdy_coalesced;

static void drdy_falling_callback(const struct device *port,
                                  struct gpio_callback *cb,
                                  gpio_port_pins_t pins)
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
''')
s=replace_once(s,'''    k_msleep(2);

    err = ads1299_send_command(ADS_CMD_START);''','''    k_msleep(2);

    drdy_edge_count = 0;
    drdy_coalesced = 0;
    k_sem_reset(&drdy_sem);
    err = gpio_pin_interrupt_configure_dt(&drdy_gpio, GPIO_INT_EDGE_TO_ACTIVE);
    if (err) {
        printk("DRDY IRQ enable failed: %d\\n", err);
        return err;
    }

    err = ads1299_send_command(ADS_CMD_START);''')
s=replace_once(s,'''    printk("ADS1299 conversions started\\n");
    return 0;''','''    /* Drop any events raised by START/RDATAC setup. */
    k_sem_reset(&drdy_sem);
    printk("ADS1299 conversions started\\n");
    return 0;''')
s=replace_once(s,'''int ads1299_stop_conversions(void)
{
    int err;

    err = ads1299_send_command(ADS_CMD_SDATAC);''','''int ads1299_stop_conversions(void)
{
    int err;

    (void)gpio_pin_interrupt_configure_dt(&drdy_gpio, GPIO_INT_DISABLE);
    k_sem_reset(&drdy_sem);
    err = ads1299_send_command(ADS_CMD_SDATAC);''')
s=replace_once(s,'''    if (err) {
        printk("DRDY configure failed: %d\\n", err);
        return err;
    }

    /*
     * Safe idle state:''','''    if (err) {
        printk("DRDY configure failed: %d\\n", err);
        return err;
    }

    /* Devicetree must mark drdy-gpios as GPIO_ACTIVE_LOW.
     * GPIO_INT_EDGE_TO_ACTIVE then means physical falling edge.
     */
    gpio_init_callback(&drdy_cb, drdy_falling_callback, BIT(drdy_gpio.pin));
    err = gpio_add_callback(drdy_gpio.port, &drdy_cb);
    if (err) return err;
    err = gpio_pin_interrupt_configure_dt(&drdy_gpio, GPIO_INT_DISABLE);
    if (err) return err;

    /*
     * Safe idle state:''')
t=replace_once(t,'''int ads1299_get_drdy_raw(void);''','''int ads1299_get_drdy_raw(void);
/* DRDY GPIO interrupt acquisition */
int ads1299_wait_drdy_event(int timeout_ms, uint32_t *edge_cycles);
uint32_t ads1299_drdy_edge_count(void);
uint32_t ads1299_drdy_overflow_count(void);''')
# Write backups only once all anchors validated.
c.with_suffix('.c.bak').write_bytes(c.read_bytes())
h.with_suffix('.h.bak').write_bytes(h.read_bytes())
c.write_text(s)
h.write_text(t)
print('Updated src/ads1299.c and src/ads1299.h. Backups: .c.bak and .h.bak')
print('IMPORTANT: drdy-gpios in zephyr,user devicetree must be GPIO_ACTIVE_LOW.')
