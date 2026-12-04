/*
 * Soft NeuroKit — custom PCB ADS1299-4 dual-channel BENCH acquisition
 *
 * CH3 and CH4: PGA gain 24; selectable internal test / shared SRB1 bench input.
 * 250 SPS, 0.1 Hz high-pass + 50 Hz low-pass, threaded SPI, BLE.
 *
 * BENCH / SIMULATED INPUTS ONLY. The TI ADS1299EEG-FE EVM is not
 * approved for direct connection to a person. A human-connected
 * device needs separately validated isolation, electrode protection,
 * bias drive, and electrical-safety design.
 *
 * For the custom PCB, confirm the hardware reference
 * routing and valid input common-mode before connecting any source.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>

#include <stdint.h>
#include <stddef.h>
#include <errno.h>
#include <stdbool.h>

#include "ads1299.h"
#include "ble.h"

#include <zephyr/drivers/gpio.h>

/* 1: internal test, 0: external bench input, 2: internal short. */
#define ADS_INPUT_MODE 0
#if ADS_INPUT_MODE < 0 || ADS_INPUT_MODE > 2
#error Invalid ADS_INPUT_MODE
#endif

static const struct gpio_dt_spec battery_enable =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), battery_enable_gpios);

#define ADS_SAMPLE_RATE_HZ          250U
#define ADS_VREF_VOLTS              4.5
#define ADS_GAIN                    24.0
#define ADS_FULL_SCALE              8388607.0

#define PRINT_EVERY_N_SAMPLES       25U
#define TIMING_REPORT_SAMPLES       250U
#define DRDY_TIMEOUT_MS             20

/* ADS1299 setup for a dual-channel, shared-reference bench test. */
#define ADS_CFG1_250_SPS            0x96
#define ADS_CFG2_NORMAL             0xC0
#define ADS_CFG2_INTERNAL_TEST      0xD0
#define ADS_CH_GAIN24_TEST          0x65
#define ADS_CH_GAIN24_SHORT         0x61

#if ADS_INPUT_MODE == 1
#define ADS_ACTIVE_CONFIG2 ADS_CFG2_INTERNAL_TEST
#define ADS_ACTIVE_CHSET ADS_CH_GAIN24_TEST
#define ADS_ACTIVE_MISC1 0x00
#define ADS_MODE_NAME "internal test"
#elif ADS_INPUT_MODE == 2
#define ADS_ACTIVE_CONFIG2 ADS_CFG2_NORMAL
#define ADS_ACTIVE_CHSET ADS_CH_GAIN24_SHORT
#define ADS_ACTIVE_MISC1 0x00
#define ADS_MODE_NAME "internal short"
#else
#define ADS_ACTIVE_CONFIG2 ADS_CFG2_NORMAL
#define ADS_ACTIVE_CHSET ADS_CH_GAIN24_NORMAL
#define ADS_ACTIVE_MISC1 ADS_MISC1_SRB1_ENABLE
#define ADS_MODE_NAME "external SRB1 bench input"
#endif
#define ADS_CFG3_REF_BUFFER_ON      0xE0  /* Bias amplifier OFF */
#define ADS_CH_GAIN24_NORMAL        0x60
#define ADS_CH_POWERDOWN_SHORTED    0x81
#define ADS_MISC1_SRB1_ENABLE      0x20
#define ADS_BIAS_SENS_DISABLED      0x00

/*
 * Butterworth EEG filter at 250 samples/second (Fs = 250 Hz).
 * Two cascaded 2nd-order IIR sections:
 *   - 0.1 Hz Butterworth high-pass: attenuates DC and very slow drift.
 *   - 50 Hz Butterworth low-pass: attenuates higher-frequency noise.
 * The cascade is fourth order overall, but is not the same as a directly
 * designed fourth-order Butterworth band-pass filter.
 *
 * Coefficients are precomputed for Fs=250 Hz with bilinear transformation.
 * Each section uses: y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2]
 *                          - a1*y[n-1] - a2*y[n-2].
 * Changing the sampling rate or cutoff frequencies requires new coefficients.
 * The filters operate on converted microvolts; BLE sends filtered integer microvolt values.
 * Filtering and local RMS measurements run before BLE queueing.
 */
typedef struct {
    double x1, x2;
    double y1, y2;
} eeg_biquad_t;

typedef struct {
    eeg_biquad_t highpass;
    eeg_biquad_t lowpass;
    bool initialized;
    double baseline_uv;
} eeg_filter_t;

static eeg_filter_t ch3_filter;
static eeg_filter_t ch4_filter;

/* Second-order Butterworth high-pass, 0.1 Hz, Fs = 250 Hz. */
static const double hp_b0 =  0.998224425025;
static const double hp_b1 = -1.996448850050;
static const double hp_b2 =  0.998224425025;
static const double hp_a1 = -1.996445697381;
static const double hp_a2 =  0.996452002719;

/* Second-order Butterworth low-pass, 50 Hz, Fs = 250 Hz. */
static const double lp_b0 =  0.206572083826;
static const double lp_b1 =  0.413144167652;
static const double lp_b2 =  0.206572083826;
static const double lp_a1 = -0.369527377351;
static const double lp_a2 =  0.195815712656;

static void eeg_filter_reset(eeg_filter_t *filter)
{
    *filter = (eeg_filter_t){0};
}

static double adc_raw_to_uv(int32_t raw)
{
    return ((double)raw * (double)ADS_VREF_VOLTS * 1000000.0) /
           ((double)ADS_GAIN * (double)ADS_FULL_SCALE);
}

static double biquad_step(eeg_biquad_t *s, double x,
                          double b0, double b1, double b2,
                          double a1, double a2)
{
    double y = b0*x + b1*s->x1 + b2*s->x2
                  - a1*s->y1 - a2*s->y2;
    s->x2 = s->x1;
    s->x1 = x;
    s->y2 = s->y1;
    s->y1 = y;
    return y;
}

static double eeg_filter_step(eeg_filter_t *filter, double input_uv)
{
    if (!filter->initialized) {
        /* Subtract startup baseline before the high-pass section to avoid
         * a multi-volt transient from large input DC offsets. */
        filter->baseline_uv = input_uv;
        filter->initialized = true;
    }
    double centered = input_uv - filter->baseline_uv;
    double hp = biquad_step(&filter->highpass, centered,
                            hp_b0, hp_b1, hp_b2, hp_a1, hp_a2);
    return biquad_step(&filter->lowpass, hp,
                        lp_b0, lp_b1, lp_b2, lp_a1, lp_a2);
}

static int32_t round_uv_to_int(double value)
{
    return (int32_t)(value >= 0.0 ? value + 0.5 : value - 0.5);
}

static int32_t sign_extend_24(uint8_t b0, uint8_t b1, uint8_t b2)
{
    int32_t value = ((int32_t)b0 << 16) |
                    ((int32_t)b1 << 8)  |
                    ((int32_t)b2);

    if (value & 0x800000) {
        value |= (int32_t)0xFF000000;
    }
    return value;
}

/* DRDY events come from the GPIO ISR registered by ads1299.c.
 * Timestamp is captured in the ISR, not after thread wake-up.
 */
/* Timing statistics are only diagnostics; rejected frames do not count. */
static uint32_t previous_edge_cycles;
static bool have_previous_edge;
static uint64_t timing_sum_us;
static uint32_t timing_min_us, timing_max_us, timing_intervals;
static uint32_t timing_suspected_gaps;

static void timing_reset(void)
{
    previous_edge_cycles = 0;
    have_previous_edge = false;
    timing_sum_us = 0;
    timing_min_us = UINT32_MAX;
    timing_max_us = 0;
    timing_intervals = 0;
    timing_suspected_gaps = 0;
}

static void timing_record(uint32_t edge_cycles)
{
    if (have_previous_edge) {
        /* Unsigned subtraction handles 32-bit cycle-counter wraparound. */
        uint32_t elapsed_cycles = edge_cycles - previous_edge_cycles;
        uint32_t us = k_cyc_to_us_floor32(elapsed_cycles);
        timing_sum_us += us;
        if (us < timing_min_us) timing_min_us = us;
        if (us > timing_max_us) timing_max_us = us;
        timing_intervals++;
        if (us > 6000U) timing_suspected_gaps++;
    }
    previous_edge_cycles = edge_cycles;
    have_previous_edge = true;
}

static void timing_report(void)
{
    if (timing_intervals == 0) return;
    printk("DRDY timing: avg=%u us min=%u us max=%u us, intervals=%u, >6ms gaps=%u (target 4000 us)\n",
           (unsigned int)(timing_sum_us / timing_intervals),
           (unsigned int)timing_min_us,
           (unsigned int)timing_max_us,
           (unsigned int)timing_intervals,
           (unsigned int)timing_suspected_gaps);
    timing_sum_us = 0;
    timing_min_us = UINT32_MAX;
    timing_max_us = 0;
    timing_intervals = 0;
    timing_suspected_gaps = 0;
}

/*
 * Configure both channels for gain 24 in the selected bench mode.
 * The bias amplifier and lead-off current sources remain disabled.
 * Register settings do not provide electrode safety or analog biasing.
 */
static int configure_ads1299_ch34(void)
{
    int err;
    uint8_t check;

    const struct {
        uint8_t reg;
        uint8_t value;
        const char *name;
    } settings[] = {
        { ADS_REG_CONFIG3,    ADS_CFG3_REF_BUFFER_ON,   "CONFIG3" },
        { ADS_REG_CONFIG1,    ADS_CFG1_250_SPS,        "CONFIG1" },
        { ADS_REG_CONFIG2,    ADS_ACTIVE_CONFIG2,         "CONFIG2" },
        { ADS_REG_CH1SET,     ADS_CH_POWERDOWN_SHORTED,"CH1SET" },
        { ADS_REG_CH2SET,     ADS_CH_POWERDOWN_SHORTED,"CH2SET" },
        { ADS_REG_CH3SET,     ADS_ACTIVE_CHSET,    "CH3SET" },
        { ADS_REG_CH4SET,     ADS_ACTIVE_CHSET,    "CH4SET" },
        { ADS_REG_LOFF,       0x00,                    "LOFF" },
        { ADS_REG_LOFF_SENSP, 0x00,                    "LOFF_SENSP" },
        { ADS_REG_LOFF_SENSN, 0x00,                    "LOFF_SENSN" },
        { ADS_REG_LOFF_FLIP,  0x00,                    "LOFF_FLIP" },
        { ADS_REG_GPIO,       ADS_GPIO_ALL_INPUTS,    "GPIO" },
        { ADS_REG_MISC1,      ADS_ACTIVE_MISC1,  "MISC1" },
        { ADS_REG_BIAS_SENSP, ADS_BIAS_SENS_DISABLED,  "BIAS_SENSP" },
        { ADS_REG_BIAS_SENSN, ADS_BIAS_SENS_DISABLED,  "BIAS_SENSN" },
    };

    err = ads1299_send_command(ADS_CMD_SDATAC);
    if (err) return err;
    k_msleep(5);

    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        const uint8_t reg = settings[i].reg;
        err = ads1299_write_reg(reg, settings[i].value);
        if (err) {
            printk("ADS1299 write %s (0x%02X) failed: %d\n",
                   settings[i].name, (unsigned int)reg, err);
            return err;
        }
        if (reg == ADS_REG_CONFIG3) {
            k_msleep(20); /* Internal reference settling. */
        }
    }

    /* Verify the critical operating registers. */
    const uint8_t critical[] = {
        ADS_REG_CONFIG1, ADS_REG_CONFIG2, ADS_REG_CONFIG3,
        ADS_REG_CH1SET, ADS_REG_CH2SET, ADS_REG_CH3SET, ADS_REG_CH4SET,
        ADS_REG_GPIO, ADS_REG_MISC1,
        ADS_REG_BIAS_SENSP, ADS_REG_BIAS_SENSN
    };
    for (size_t i = 0; i < sizeof(critical) / sizeof(critical[0]); ++i) {
        uint8_t reg = critical[i];
        for (size_t j = 0; j < sizeof(settings) / sizeof(settings[0]); ++j) {
            if (settings[j].reg != reg) continue;
            err = ads1299_read_reg(reg, &check);
            if (err) return err;
            uint8_t mask = (reg == ADS_REG_GPIO) ? ADS_GPIO_DIRECTION_MASK : 0xFF;
            if ((check & mask) != (settings[j].value & mask)) {
                printk("%s mismatch: read=0x%02X expected=0x%02X\n",
                       settings[j].name, (unsigned int)check,
                       (unsigned int)settings[j].value);
                return -EIO;
            }
            printk("RREG reg=0x%02X value=0x%02X\n",
                   (unsigned int)reg, (unsigned int)check);
            break;
        }
    }
    printk("ADS1299-4: CH3/CH4 gain 24, %s, bias amp OFF\n", ADS_MODE_NAME);
    return 0;
}


/*
 * Acquisition architecture:
 *   GPIO ISR -> DRDY semaphore -> high-priority SPI thread
 *   -> Butterworth + RMS window -> Zephyr message queue -> BLE consumer.
 *
 * The ISR does not read SPI. The acquisition thread does not perform BLE
 * notifications or printk on individual samples.
 */
typedef struct {
    int32_t ch3_raw;
    int32_t ch4_raw;
    int32_t ch3_filtered_uv;
    int32_t ch4_filtered_uv;
    uint32_t edge_cycles;
    uint32_t sequence;
} eeg_sample_t;

#define EEG_QUEUE_LENGTH 256
K_MSGQ_DEFINE(eeg_queue, sizeof(eeg_sample_t), EEG_QUEUE_LENGTH, 4);
K_SEM_DEFINE(acquisition_start_sem, 0, 1);
K_SEM_DEFINE(acquisition_stopped_sem, 0, 1);

static atomic_t acquisition_enabled;
static atomic_t acquisition_attempts;
static atomic_t acquisition_valid;
static atomic_t acquisition_invalid;
static atomic_t acquisition_other_errors;
static atomic_t acquisition_queue_drops;

/* 0.1 Hz takes 10 s/cycle. Ignore the first 20 s of filter startup,
 * then compute DC-removed RMS in nonoverlapping 20-second windows.
 * Measurements are made on EVERY valid SPI frame, even if BLE drops data.
 * The diagnostic values are rounded microvolts, with integer-only prints.
 */
#define RMS_WARMUP_SAMPLES  (20U * ADS_SAMPLE_RATE_HZ)
#define RMS_WINDOW_SAMPLES  (20U * ADS_SAMPLE_RATE_HZ)
typedef struct {
    double mean;
    double m2;
} rms_acc_t;
static rms_acc_t rms_ch3_raw, rms_ch3_filtered;
static rms_acc_t rms_ch4_raw, rms_ch4_filtered;
static uint32_t rms_sample_count;
static uint32_t rms_total_count;
static atomic_t rms_report_number;
static atomic_t rms_ch3_raw_uv, rms_ch3_filtered_uv;
static atomic_t rms_ch4_raw_uv, rms_ch4_filtered_uv;

static void rms_push(rms_acc_t *a, double x, uint32_t n)
{
    double delta = x - a->mean;
    a->mean += delta / (double)n;
    a->m2 += delta * (x - a->mean);
}

/* Avoid a math-library link dependency on the embedded target. */
static double rms_sqrt(double x)
{
    if (x <= 0.0) return 0.0;
    double y = x > 1.0 ? x : 1.0;
    for (int i = 0; i < 32; ++i) y = 0.5 * (y + x / y);
    return y;
}

static int32_t rms_value_uv(const rms_acc_t *a, uint32_t n)
{
    return round_uv_to_int(rms_sqrt(a->m2 / (double)n));
}

static void rms_update(double ch3_raw, double ch3_f,
                       double ch4_raw, double ch4_f)
{
    rms_total_count++;
    if (rms_total_count <= RMS_WARMUP_SAMPLES) return;
    uint32_t n = ++rms_sample_count;
    rms_push(&rms_ch3_raw, ch3_raw, n);
    rms_push(&rms_ch3_filtered, ch3_f, n);
    rms_push(&rms_ch4_raw, ch4_raw, n);
    rms_push(&rms_ch4_filtered, ch4_f, n);
    if (n == RMS_WINDOW_SAMPLES) {
        atomic_set(&rms_ch3_raw_uv, rms_value_uv(&rms_ch3_raw, n));
        atomic_set(&rms_ch3_filtered_uv, rms_value_uv(&rms_ch3_filtered, n));
        atomic_set(&rms_ch4_raw_uv, rms_value_uv(&rms_ch4_raw, n));
        atomic_set(&rms_ch4_filtered_uv, rms_value_uv(&rms_ch4_filtered, n));
        atomic_inc(&rms_report_number); /* Publish snapshot last. */
        rms_ch3_raw = (rms_acc_t){0};
        rms_ch3_filtered = (rms_acc_t){0};
        rms_ch4_raw = (rms_acc_t){0};
        rms_ch4_filtered = (rms_acc_t){0};
        rms_sample_count = 0;
    }
}

static void rms_reset(void)
{
    rms_ch3_raw = (rms_acc_t){0};
    rms_ch3_filtered = (rms_acc_t){0};
    rms_ch4_raw = (rms_acc_t){0};
    rms_ch4_filtered = (rms_acc_t){0};
    rms_sample_count = 0;
    rms_total_count = 0;
    atomic_set(&rms_report_number, 0);
}


static int read_ch34_sample(int32_t *ch3, int32_t *ch4,
                            uint32_t *edge_cycles)
{
    uint8_t rx[ADS_FRAME_BYTES];
    int err = ads1299_wait_drdy_event(DRDY_TIMEOUT_MS, edge_cycles);
    if (err) return err;

    err = ads1299_read_data_frame(rx, sizeof(rx));
    if (err) return err;
    if ((rx[0] & 0xF0U) != 0xC0U) return -EIO;

    *ch3 = sign_extend_24(rx[ADS_CH3_OFFSET], rx[ADS_CH3_OFFSET + 1], rx[ADS_CH3_OFFSET + 2]);
    *ch4 = sign_extend_24(rx[ADS_CH4_OFFSET], rx[ADS_CH4_OFFSET + 1], rx[ADS_CH4_OFFSET + 2]);
    return 0;
}

static void acquisition_thread(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    while (1) {
        k_sem_take(&acquisition_start_sem, K_FOREVER);
        uint32_t sequence = 0;

        while (atomic_get(&acquisition_enabled) != 0) {
            eeg_sample_t sample = {0};
            int err = read_ch34_sample(&sample.ch3_raw,
                                       &sample.ch4_raw,
                                       &sample.edge_cycles);
            /* STOP may have arrived during the bounded DRDY wait. */
            if (atomic_get(&acquisition_enabled) == 0) break;

            atomic_inc(&acquisition_attempts);
            if (err == -EIO) {
                atomic_inc(&acquisition_invalid);
                continue;
            }
            if (err != 0) {
                atomic_inc(&acquisition_other_errors);
                continue;
            }
            atomic_inc(&acquisition_valid);
            timing_record(sample.edge_cycles);
            sample.sequence = sequence++;
            double raw3 = adc_raw_to_uv(sample.ch3_raw);
            double raw4 = adc_raw_to_uv(sample.ch4_raw);
            double filtered3 = eeg_filter_step(&ch3_filter, raw3);
            double filtered4 = eeg_filter_step(&ch4_filter, raw4);
            sample.ch3_filtered_uv = round_uv_to_int(filtered3);
            sample.ch4_filtered_uv = round_uv_to_int(filtered4);
            rms_update(raw3, filtered3, raw4, filtered4);
            if (k_msgq_put(&eeg_queue, &sample, K_NO_WAIT) != 0) {
                /* Never block ADC acquisition behind slow BLE. */
                atomic_inc(&acquisition_queue_drops);
            }
        }
        k_sem_give(&acquisition_stopped_sem);
    }
}

/* Preemptive priority 2. Main loop is explicitly lowered to priority 5. */
K_THREAD_DEFINE(acquisition_tid, 2048, acquisition_thread,
                NULL, NULL, NULL, 2, 0, 0);

static void report_acquisition_stats(void)
{
    printk("ACQ stats: attempts=%u valid=%u invalid=%u other=%u queue_drop=%u "
           "ISR_edges=%u coalesced=%u queued=%u\n",
           (unsigned int)atomic_get(&acquisition_attempts),
           (unsigned int)atomic_get(&acquisition_valid),
           (unsigned int)atomic_get(&acquisition_invalid),
           (unsigned int)atomic_get(&acquisition_other_errors),
           (unsigned int)atomic_get(&acquisition_queue_drops),
           (unsigned int)ads1299_drdy_edge_count(),
           (unsigned int)ads1299_drdy_overflow_count(),
           (unsigned int)k_msgq_num_used_get(&eeg_queue));
}

static void clear_acquisition_stats(void)
{
    atomic_set(&acquisition_attempts, 0);
    atomic_set(&acquisition_valid, 0);
    atomic_set(&acquisition_invalid, 0);
    atomic_set(&acquisition_other_errors, 0);
    atomic_set(&acquisition_queue_drops, 0);
}

static int start_ads_streaming(void)
{
    int err;
    printk("Starting ADS1299 CH3/CH4 gain-24 bench acquisition...\n");
    eeg_filter_reset(&ch3_filter);
    eeg_filter_reset(&ch4_filter);
    rms_reset();
    timing_reset();
    k_msgq_purge(&eeg_queue);
    clear_acquisition_stats();

    err = configure_ads1299_ch34();
    if (err) return err;

    err = ads1299_start_conversions();
    if (err) return err;

    /* Discard 5 valid startup frames before the worker is armed. */
    int good = 0;
    for (int attempts = 0; attempts < 20 && good < 5; attempts++) {
        int32_t c3 = 0, c4 = 0;
        if (read_ch34_sample(&c3, &c4, NULL) == 0) good++;
    }
    if (good < 5) {
        printk("Startup failed: %d/5 valid frames\n", good);
        ads1299_stop_conversions();
        return -EIO;
    }

    atomic_set(&acquisition_enabled, 1);
    k_sem_reset(&acquisition_stopped_sem);
    k_sem_give(&acquisition_start_sem);
    printk("ADS streaming started (SPI acquisition thread priority 2)\n");
    return 0;
}

static void stop_ads_streaming(void)
{
    printk("Stopping ADS1299 streaming...\n");
    atomic_set(&acquisition_enabled, 0);
    /* Worker waits at most 20 ms on DRDY; never race a SPI transfer. */
    k_sem_take(&acquisition_stopped_sem, K_FOREVER);
    ads1299_stop_conversions();
    timing_report();
    report_acquisition_stats();
    k_msgq_purge(&eeg_queue);
    printk("ADS streaming stopped\n");
}

int main(void)
{
    int err;
    bool streaming = false;
    bool adc_ready = false;
    uint32_t processed_samples = 0;
    uint32_t last_rms_report = 0;
    uint8_t id = 0, config1 = 0, config2 = 0, config3 = 0;

    printk("Soft NeuroKit CUSTOM PCB: ADS1299-4, 250 SPS, frame=%u bytes\n",
           (unsigned int)ADS_FRAME_BYTES);
    printk("Bench mode: %s\n", ADS_MODE_NAME);

    /* Keep the battery divider disabled during EEG bring-up. */
    if (!gpio_is_ready_dt(&battery_enable)) {
        printk("Battery enable GPIO not ready\n");
        return 0;
    }
    err = gpio_pin_configure_dt(&battery_enable, GPIO_OUTPUT_INACTIVE);
    if (err) {
        printk("Battery enable GPIO configuration failed: %d\n", err);
        return 0;
    }

    /* BLE remains available even if the ADC fails initialization. */
    printk("DEBUG: Entering ble_init()\n");
    err = ble_init();
    printk("DEBUG: ble_init() returned %d\n", err);
    if (err) {
        printk("ble_init failed: %d\n", err);
        return 0;
    }
    printk("BLE initialized\n");

    printk("DEBUG: Entering ads1299_init()\n");
    err = ads1299_init();
    printk("DEBUG: ads1299_init() returned %d\n", err);
    if (!err) err = ads1299_read_id(&id);
    if (!err && (id & ADS_DEVICE_ID_MASK) != ADS_DEVICE_ID_EXPECTED)
        err = -EIO;
    if (!err) err = ads1299_read_reg(ADS_REG_CONFIG1, &config1);
    if (!err) err = ads1299_read_reg(ADS_REG_CONFIG2, &config2);
    if (!err) err = ads1299_read_reg(ADS_REG_CONFIG3, &config3);
    if (!err) {
        printk("ADS baseline: ID=0x%02X CFG1=0x%02X CFG2=0x%02X CFG3=0x%02X\n",
               id, config1, config2, config3);
        err = configure_ads1299_ch34();
    }
    adc_ready = (err == 0);
    if (!adc_ready) {
        printk("ADC bring-up failed: %d; streaming disabled until reset\n", err);
    } else {
        printk("ADS1299-4 register verification PASS\n");
    }

    /* Give acquisition priority 2 precedence over this BLE consumer. */
    k_thread_priority_set(k_current_get(), 5);
    printk("Enable BLE notifications to START; disable to STOP.\n");

    while (1) {
        if (ble_stop_requested()) {
            ble_clear_stop_request();
            if (streaming) {
                stop_ads_streaming();
                streaming = false;
            }
        }

        if (ble_start_requested()) {
            ble_clear_start_request();
            if (adc_ready && !streaming && ble_is_connected() && ble_notifications_enabled()) {
                err = start_ads_streaming();
                if (!err) {
                    streaming = true;
                    processed_samples = 0;
                    last_rms_report = 0;
                }
            }
        }

        if (!streaming) {
            k_msleep(20);
            continue;
        }

        if (!ble_is_connected() || !ble_notifications_enabled()) {
            stop_ads_streaming();
            streaming = false;
            continue;
        }

        eeg_sample_t sample;
        if (k_msgq_get(&eeg_queue, &sample, K_MSEC(10)) != 0) {
            continue;
        }

        /* SPI timing and filtering are measured/computed in acquisition thread. */
        if ((processed_samples % PRINT_EVERY_N_SAMPLES) == 0U) {
            printk("ADS sample=%u CH3 raw=%d filtered_uV=%d | "
                   "CH4 raw=%d filtered_uV=%d\n",
                   (unsigned int)processed_samples,
                   (int)sample.ch3_raw,
                   (int)sample.ch3_filtered_uv,
                   (int)sample.ch4_raw,
                   (int)sample.ch4_filtered_uv);
        }
        processed_samples++;
        uint32_t report_id = (uint32_t)atomic_get(&rms_report_number);
        if (report_id != last_rms_report) {
            last_rms_report = report_id;
            printk("RMS 20s window %u (AC, post-warmup): "
                   "CH3 raw=%d filtered=%d uVrms | "
                   "CH4 raw=%d filtered=%d uVrms\n",
                   (unsigned int)report_id,
                   (int)atomic_get(&rms_ch3_raw_uv),
                   (int)atomic_get(&rms_ch3_filtered_uv),
                   (int)atomic_get(&rms_ch4_raw_uv),
                   (int)atomic_get(&rms_ch4_filtered_uv));
        }
        if ((processed_samples % TIMING_REPORT_SAMPLES) == 0U) {
            timing_report();
            report_acquisition_stats();
        }

        /* Preserve existing BLE payload: two signed int32 filtered microvolt values. */
        err = ble_send_ch34(sample.ch3_filtered_uv, sample.ch4_filtered_uv);
        if (err && err != -EAGAIN && err != -ENOMEM && err != -EACCES && err != -ENOTCONN) {
            /* Avoid repetitive notification failure printing. */
            if ((processed_samples % 250U) == 0U) {
                printk("BLE notify error: %d\n", err);
            }
        }
    }
    return 0;
}
