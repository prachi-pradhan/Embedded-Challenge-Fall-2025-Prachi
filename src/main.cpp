#include "mbed.h"
#include "arm_math.h"
#include <chrono>

// BLE
#include "ble/BLE.h"
#include "ble/gap/AdvertisingDataBuilder.h"
#include "ble/gatt/GattCharacteristic.h"
#include "ble/gatt/GattService.h"
#include "events/EventQueue.h"
#include "rtos/Thread.h"

using namespace std::chrono;
using namespace ble;
using namespace events;

/* ================= Console ================= */
static BufferedSerial serial_port(USBTX, USBRX, 115200);
FileHandle *mbed::mbed_override_console(int) { return &serial_port; }

/* ================= Hardware ================= */
static I2C i2c(PB_11, PB_10);
static DigitalOut led_tremor(LED1);
static DigitalOut led_dyskinesia(LED2);

/* ================= LSM6DSL ================= */
static constexpr int LSM6DSL_ADDR = (0x6A << 1);
static constexpr uint8_t REG_WHO_AM_I  = 0x0F;
static constexpr uint8_t REG_CTRL1_XL  = 0x10;
static constexpr uint8_t REG_CTRL2_G   = 0x11;
static constexpr uint8_t REG_OUTX_L_XL = 0x28;
static constexpr uint8_t REG_OUTX_L_G  = 0x22;

/* ================= Sampling / FFT ================= */
// FIX: required sampling rate = 52 Hz
static constexpr int SAMPLE_RATE_HZ   = 52;
static constexpr int WINDOW_SECONDS   = 3;
static constexpr int WINDOW_SAMPLES   = SAMPLE_RATE_HZ * WINDOW_SECONDS; // 156 samples (3 sec)
static constexpr int FFT_LEN          = 512; // keep same to avoid changing rest of your code
static constexpr int FIFO_SIZE        = 600;

static constexpr float RESOLUTION = (float)SAMPLE_RATE_HZ / (float)FFT_LEN;

/* ================= Thresholds (tune if needed) ================= */
static constexpr float PEAK_MAG_THRESHOLD      = 1.0f;
static constexpr float WALK_PEAK_THRESHOLD     = 0.6f;
static constexpr float FREEZE_AVG_THRESHOLD    = 0.04f;
static constexpr int   FREEZE_HOLD_SECONDS     = 2;

/* ================= BLE UUIDs ================= */
static const UUID SERVICE_UUID("A0E1B2C3-D4E5-F6A7-B8C9-D0E1F2A3B4C5");
static const UUID TREMOR_UUID ("A1E2B3C4-D5E6-F7A8-B9C0-D1E2F3A4B5C6");
static const UUID DYS_UUID    ("A2E3B4C5-D6E7-F8A9-B0C1-D2E3F4A5B6C7");
static const UUID FREEZE_UUID ("A3E4B5C6-D7E8-F9AA-B1C2-D3E4F5A6B7C8");

/* ================= BLE globals ================= */
static BLE &ble_interface = BLE::Instance();
static EventQueue ble_queue;
static volatile bool ble_connected = false;

static uint8_t tremor_val = 0;
static uint8_t dys_val    = 0;
static uint8_t freeze_val = 0;

static ReadOnlyGattCharacteristic<uint8_t> tremor_char(
    TREMOR_UUID, &tremor_val, GattCharacteristic::BLE_GATT_CHAR_PROPERTIES_NOTIFY
);
static ReadOnlyGattCharacteristic<uint8_t> dys_char(
    DYS_UUID, &dys_val, GattCharacteristic::BLE_GATT_CHAR_PROPERTIES_NOTIFY
);
static ReadOnlyGattCharacteristic<uint8_t> freeze_char(
    FREEZE_UUID, &freeze_val, GattCharacteristic::BLE_GATT_CHAR_PROPERTIES_NOTIFY
);

static GattCharacteristic *chars[] = { &tremor_char, &dys_char, &freeze_char };
static GattService service(SERVICE_UUID, chars, 3);

/* ================= DSP buffers ================= */
static float motion_fifo[FIFO_SIZE];
static int fifo_w = 0;

static float fft_in[FFT_LEN];
static float fft_out[FFT_LEN];
static float mag[FFT_LEN / 2];

static arm_rfft_fast_instance_f32 rfft;

/* ================= Timing ================= */
static Ticker sampler;
static Timer one_sec_timer;
static volatile bool sample_flag = false;

/* ================= Utility ================= */
static inline int16_t u8_to_i16(uint8_t lo, uint8_t hi) {
    return (int16_t)((hi << 8) | lo);
}

static bool i2c_read_reg(uint8_t reg, uint8_t *buf, int len) {
    char r = (char)reg;
    if (i2c.write(LSM6DSL_ADDR, &r, 1, true) != 0) return false;
    return (i2c.read(LSM6DSL_ADDR, (char *)buf, len) == 0);
}

static void sample_isr() { sample_flag = true; }

/* ================= Sensor init/read ================= */
static bool init_imu() {
    uint8_t who = 0;
    if (!i2c_read_reg(REG_WHO_AM_I, &who, 1)) {
        printf("ERROR: I2C read WHO_AM_I failed\n");
        return false;
    }
    printf("WHO_AM_I = 0x%02X\n", who);

    // FIX: Set accel/gyro ODR to 52 Hz (LSM6DSL: ODR=0b0011 -> 0x30)
    char ctrl1_xl[2] = { (char)REG_CTRL1_XL, 0x30 };
    char ctrl2_g[2]  = { (char)REG_CTRL2_G,  0x30 };
    if (i2c.write(LSM6DSL_ADDR, ctrl1_xl, 2) != 0) return false;
    if (i2c.write(LSM6DSL_ADDR, ctrl2_g,  2) != 0) return false;

    return true;
}

// returns one scalar "motion magnitude" using dynamic accel (gravity removed) + small gyro
static float read_motion_scalar() {
    uint8_t a[6] = {0}, g[6] = {0};

    bool okA = i2c_read_reg(REG_OUTX_L_XL, a, 6);
    bool okG = i2c_read_reg(REG_OUTX_L_G,  g, 6);
    if (!okA || !okG) {
        return 0.0f;
    }

    float ax = (float)u8_to_i16(a[0], a[1]) / 16384.0f;
    float ay = (float)u8_to_i16(a[2], a[3]) / 16384.0f;
    float az = (float)u8_to_i16(a[4], a[5]) / 16384.0f;

    float gx = (float)u8_to_i16(g[0], g[1]) * 0.00875f;
    float gy = (float)u8_to_i16(g[2], g[3]) * 0.00875f;
    float gz = (float)u8_to_i16(g[4], g[5]) * 0.00875f;

    static float gLPx = 0.0f, gLPy = 0.0f, gLPz = 0.0f;
    const float alpha = 0.99f;

    gLPx = alpha * gLPx + (1.0f - alpha) * ax;
    gLPy = alpha * gLPy + (1.0f - alpha) * ay;
    gLPz = alpha * gLPz + (1.0f - alpha) * az;

    float dx = ax - gLPx;
    float dy = ay - gLPy;
    float dz = az - gLPz;

    float a_dyn = sqrtf(dx * dx + dy * dy + dz * dz);
    float g_mag = sqrtf(gx * gx + gy * gy + gz * gz);

    return a_dyn + 0.001f * g_mag;
}

static void fifo_push(float x) {
    motion_fifo[fifo_w] = x;
    fifo_w = (fifo_w + 1) % FIFO_SIZE;
}

/* ================= BLE notify ================= */
static void notify_ble() {
    if (!ble_connected) return;
    ble_interface.gattServer().write(tremor_char.getValueHandle(), &tremor_val, 1);
    ble_interface.gattServer().write(dys_char.getValueHandle(), &dys_val, 1);
    ble_interface.gattServer().write(freeze_char.getValueHandle(), &freeze_val, 1);
}

struct GapHandler : public Gap::EventHandler {
    void onConnectionComplete(const ConnectionCompleteEvent &e) override {
        if (e.getStatus() == BLE_ERROR_NONE) {
            ble_connected = true;
            printf("BLE connected\n");
        }
    }
    void onDisconnectionComplete(const DisconnectionCompleteEvent &) override {
        ble_connected = false;
        printf("BLE disconnected -> restart advertising\n");
        ble_interface.gap().startAdvertising(LEGACY_ADVERTISING_HANDLE);
    }
} gap_handler;

static void on_ble_init(BLE::InitializationCompleteCallbackContext *ctx) {
    if (ctx->error != BLE_ERROR_NONE) {
        printf("BLE init failed: %d\n", ctx->error);
        return;
    }

    ble_interface.gap().setEventHandler(&gap_handler);
    ble_interface.gattServer().addService(service);

    uint8_t adv_buf[LEGACY_ADVERTISING_MAX_SIZE];
    AdvertisingDataBuilder adv(adv_buf);
    adv.setFlags();
    adv.setName("MovementBLE");

    ble_interface.gap().setAdvertisingParameters(
        LEGACY_ADVERTISING_HANDLE,
        AdvertisingParameters(advertising_type_t::CONNECTABLE_UNDIRECTED, adv_interval_t(160))
    );
    ble_interface.gap().setAdvertisingPayload(LEGACY_ADVERTISING_HANDLE, adv.getAdvertisingData());
    ble_interface.gap().startAdvertising(LEGACY_ADVERTISING_HANDLE);

    printf("BLE advertising started: MovementBLE\n");
}

static void schedule_ble(BLE::OnEventsToProcessCallbackContext *) {
    ble_queue.call(callback(&ble_interface, &BLE::processEvents));
}

/* ================= Peak finding (1–10 Hz) ================= */
static void find_peak_1_to_10(float &peak_mag, float &peak_hz) {
    const float min_hz = 1.0f;
    const float max_hz = 10.0f;

    uint32_t i0 = (uint32_t)ceilf(min_hz / RESOLUTION);
    uint32_t i1 = (uint32_t)ceilf(max_hz / RESOLUTION);
    if (i1 > (FFT_LEN / 2)) i1 = (FFT_LEN / 2);

    uint32_t rel_idx = 0;
    arm_max_f32(&mag[i0], i1 - i0, &peak_mag, &rel_idx);
    uint32_t idx = i0 + rel_idx;

    peak_hz = (float)idx * RESOLUTION;
}

/* ================= Main ================= */
int main() {
    printf("RTES Motion Project (freeze fix: gravity removed)\n");
    printf("Fs=%d Hz, window=%d samples (%ds), FFT=%d, bin=%.3f Hz\n",
           SAMPLE_RATE_HZ, WINDOW_SAMPLES, WINDOW_SECONDS, FFT_LEN, RESOLUTION);

    led_tremor = 0;
    led_dyskinesia = 0;

    if (arm_rfft_fast_init_f32(&rfft, FFT_LEN) != ARM_MATH_SUCCESS) {
        printf("ERROR: arm_rfft_fast_init failed\n");
        return 1;
    }

    if (!init_imu()) {
        printf("ERROR: IMU init failed\n");
        return 1;
    }

    // BLE init
    ble_interface.onEventsToProcess(schedule_ble);
    ble_interface.init(on_ble_init);
    Thread ble_thread;
    ble_thread.start(callback(&ble_queue, &EventQueue::dispatch_forever));

    // init fifo
    for (int i = 0; i < FIFO_SIZE; i++) motion_fifo[i] = 0.0f;

    // sampling ticker @ 52 Hz
    sampler.attach(callback(sample_isr), microseconds(1000000 / SAMPLE_RATE_HZ));
    one_sec_timer.start();

    bool walking_recent = false;
    Timer walking_timer;
    walking_timer.start();
    int low_motion_seconds = 0;

    float motion_sum = 0.0f;
    int motion_count = 0;

    while (true) {
        if (sample_flag) {
            sample_flag = false;
            float m = read_motion_scalar();
            fifo_push(m);

            motion_sum += m;
            motion_count++;
        }

        if (one_sec_timer.elapsed_time() >= 1s) {
            one_sec_timer.reset();

            int start = (fifo_w - WINDOW_SAMPLES + FIFO_SIZE) % FIFO_SIZE;

            float mean = 0.0f;
            for (int i = 0; i < WINDOW_SAMPLES; i++) {
                mean += motion_fifo[(start + i) % FIFO_SIZE];
            }
            mean /= (float)WINDOW_SAMPLES;

            for (int i = 0; i < WINDOW_SAMPLES; i++) {
                float x = motion_fifo[(start + i) % FIFO_SIZE] - mean;
                float w = 0.5f * (1.0f - cosf(2.0f * PI * (float)i / (float)(WINDOW_SAMPLES - 1)));
                fft_in[i] = x * w;
            }
            for (int i = WINDOW_SAMPLES; i < FFT_LEN; i++) fft_in[i] = 0.0f;

            arm_rfft_fast_f32(&rfft, fft_in, fft_out, 0);
            arm_cmplx_mag_f32(fft_out, mag, FFT_LEN / 2);

            float peak_mag = 0.0f, peak_hz = 0.0f;
            find_peak_1_to_10(peak_mag, peak_hz);

            float avg_motion = (motion_count > 0) ? (motion_sum / (float)motion_count) : 0.0f;
            motion_sum = 0.0f;
            motion_count = 0;

            tremor_val = (peak_hz >= 3.0f && peak_hz <= 5.0f && peak_mag > PEAK_MAG_THRESHOLD) ? 1 : 0;
            dys_val    = (peak_hz >  5.0f && peak_hz <= 7.0f && peak_mag > PEAK_MAG_THRESHOLD) ? 1 : 0;

            bool looks_like_walk = (peak_hz >= 1.0f && peak_hz <= 3.0f && peak_mag > WALK_PEAK_THRESHOLD);
            if (looks_like_walk) {
                walking_recent = true;
                walking_timer.reset();
                low_motion_seconds = 0;
            }

            if (walking_recent && walking_timer.elapsed_time() <= 5s) {
                if (avg_motion < FREEZE_AVG_THRESHOLD) {
                    low_motion_seconds++;
                } else {
                    low_motion_seconds = 0;
                }
            } else {
                walking_recent = false;
                low_motion_seconds = 0;
            }

            freeze_val = (low_motion_seconds >= FREEZE_HOLD_SECONDS) ? 1 : 0;

            led_tremor = tremor_val ? 1 : 0;
            led_dyskinesia = dys_val ? 1 : 0;

            notify_ble();

            printf("Peak %.2f @ %.2f Hz | avg=%.4f | walk=%d low=%d | T=%u D=%u F=%u\n",
                   peak_mag, peak_hz, avg_motion,
                   looks_like_walk ? 1 : 0, low_motion_seconds,
                   tremor_val, dys_val, freeze_val);
        }

        ThisThread::sleep_for(2ms);
    }
}
