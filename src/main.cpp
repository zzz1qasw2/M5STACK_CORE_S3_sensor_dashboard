/*
 * 🦞 Sensor Dashboard — M5Stack CoreS3
 *
 * 4-page touch-driven sensor dashboard:
 *   Page 0: Light & Proximity  (LTR-553 via M5CoreS3.Ltr553)
 *   Page 1: Attitude           (BMI270 accel → roll/pitch + 2D level)
 *   Page 2: IMU Raw            (BMI270 accel/gyro, BMM150 mag)
 *   Page 3: System Info        (WiFi IP, RSSI, NTP time, chip)
 *
 * Touch: use M5Unified flick gesture (wasFlicked + deltaX).
 *
 * Author: 小陌 🦞
 * Date:   2026-06-07
 */

#include <Arduino.h>
#include <M5Unified.h>
#include <M5CoreS3.h>
#include <WiFi.h>
#include <time.h>

// ===== Configuration =====
static constexpr const char* WIFI_SSID     = "ZZZ";
static constexpr const char* WIFI_PASSWORD = "***";

// POSIX TZ for Asia/Shanghai = UTC+8. Format: STD<OFFSET>
static constexpr const char* NTP_TZ = "CST-8";
static constexpr const char* NTP_SERVER1 = "ntp.aliyun.com";
static constexpr const char* NTP_SERVER2 = "time.windows.com";

// ===== Page state =====
enum PageId : uint8_t { PAGE_LIGHT = 0, PAGE_ATTITUDE, PAGE_IMU, PAGE_COMPASS, PAGE_COUNT };
static constexpr const char* PAGE_TITLES[] = {
    "Light & Proximity",
    "Attitude",
    "IMU Raw",
    "Compass",
};

struct SensorData {
    // LTR-553 (valid bits: ALS 16-bit, PS 11-bit)
    uint16_t als = 0;       // CH1-equivalent ambient light, gain-dependent
    uint16_t ps  = 0;       // proximity 0..2047
    bool     ltrOk = false;

    // BMI270 + BMM150 (via Sensor Hub)
    float ax = 0, ay = 0, az = 0;  // g
    float gx = 0, gy = 0, gz = 0;  // deg/s
    float mx = 0, my = 0, mz = 0;  // µT (post-LPF, post-cal)
    float mxR = 0, myR = 0, mzR = 0;  // µT (raw from BMM150, pre-LPF, pre-cal)
    float roll = 0, pitch = 0;     // deg (horizon-style)
    float heading    = 0;          // deg, 0..360, tilt-compensated
    float headingErr = 0;          // deg, last |tilt| when computed
    bool  imuOk = false, magOk = false;

    // Zero-point offsets (set by long-press calibrate on Attitude page,
    // or by boot auto-cal, or by DEFAULT_ZERO_* below for "screen facing
    // the user, vertical" pose).
    // Default: assume device is held vertically with screen facing user
    // (gravity along +Y axis in the sensor's frame). This makes roll=0
    // out of the box, so the user can immediately use it as a horizon.
    float ax0 = 0, ay0 = 1.0f, az0 = 0;   // see autoCal update path below

    // System
    String  ip;
    int32_t rssi    = 0;
    bool    wifiOk  = false;
    bool    ntpOk   = false;
};

// ===== Compass calibration state =====
// 1) Per-axis low-pass filter (EMA) on the raw magnetometer reading.
// 2) Hard-iron offset + soft-iron scale (computed from 8-figure dance).
// 3) Heading offset (user taps "this is North" to zero the heading).
// All three are applied in order in sensors_update().
struct MagLPF      { float x = 0, y = 0, z = 0; bool init = false; };
struct MagHardIron { float cx = 0, cy = 0, cz = 0; float rx = 1, ry = 1, rz = 1; bool valid = false; };
static MagLPF      g_magLpf;
static MagHardIron g_magCal;
static float       g_headingOff  = 0;     // deg, set by long-press on compass

// 8-figure dance calibration state
struct Figure8Cal {
    bool   active      = false;
    uint32_t startMs   = 0;
    uint32_t sampleN   = 0;
    float   minX = 1e9f, minY = 1e9f, minZ = 1e9f;
    float   maxX =-1e9f, maxY =-1e9f, maxZ =-1e9f;
};
static Figure8Cal g_fig8;

// Compass UI state
static bool       g_compassTapReady   = true;   // arming flag
static uint32_t   g_compassTapStartMs = 0;
static constexpr uint32_t COMPASS_TAP_MS = 1000;  // 1s hold
static constexpr uint32_t COMPASS_FIG8_MS = 8000; // 8s dance window

// Begin the 8-figure dance
static void magCal_start() {
    g_fig8.active    = true;
    g_fig8.startMs   = millis();
    g_fig8.sampleN   = 0;
    g_fig8.minX = 1e9f; g_fig8.minY = 1e9f; g_fig8.minZ = 1e9f;
    g_fig8.maxX =-1e9f; g_fig8.maxY =-1e9f; g_fig8.maxZ =-1e9f;
    Serial.println("[MagCal] Figure-8 dance STARTED");
}

// Finalize the 8-figure dance: compute hard-iron center + soft-iron radii
static void magCal_finish() {
    if (g_fig8.sampleN < 100) {
        Serial.println("[MagCal] Too few samples, aborted");
        g_fig8.active = false;
        return;
    }
    g_magCal.cx = (g_fig8.maxX + g_fig8.minX) * 0.5f;
    g_magCal.cy = (g_fig8.maxY + g_fig8.minY) * 0.5f;
    g_magCal.cz = (g_fig8.maxZ + g_fig8.minZ) * 0.5f;
    g_magCal.rx = (g_fig8.maxX - g_fig8.minX) * 0.5f;
    g_magCal.ry = (g_fig8.maxY - g_fig8.minY) * 0.5f;
    g_magCal.rz = (g_fig8.maxZ - g_fig8.minZ) * 0.5f;
    // Guard against zero radius (e.g. user held still)
    if (g_magCal.rx < 1e-3f) g_magCal.rx = 1.0f;
    if (g_magCal.ry < 1e-3f) g_magCal.ry = 1.0f;
    if (g_magCal.rz < 1e-3f) g_magCal.rz = 1.0f;
    g_magCal.valid = true;
    g_fig8.active  = false;
    Serial.printf("[MagCal] DONE  c=(%.1f,%.1f,%.1f) r=(%.1f,%.1f,%.1f) N=%u\n",
                  g_magCal.cx, g_magCal.cy, g_magCal.cz,
                  g_magCal.rx, g_magCal.ry, g_magCal.rz,
                  g_fig8.sampleN);
}

static SensorData g_data;
static PageId     g_page     = PAGE_LIGHT;
static uint32_t   g_lastDraw = 0;
static uint32_t   g_bootMs   = 0;

static constexpr uint32_t FRAME_MS    =  33;   // ~30 FPS redraw — kills flicker
static constexpr uint32_t SENSOR_MS   =  50;   // 20 Hz sensor read
static uint32_t g_lastSensor = 0;

// Auto-calibrate state
// During the first AUTOCAL_WINDOW_MS after boot, we watch the accel magnitude.
// If the device is stationary (low variance) for AUTOCAL_QUIET_MS, we capture
// the current accel as the new zero point automatically.
static bool       g_autocalActive   = true;
static uint32_t   g_autocalStartMs  = 0;
static uint32_t   g_autocalLastVar  = 0;
static float      g_autocalSumX     = 0;
static float      g_autocalSumY     = 0;
static float      g_autocalSumZ     = 0;
static float      g_autocalSampN    = 0;
static constexpr uint32_t AUTOCAL_WINDOW_MS = 5000;   // boot → window (5s)
static constexpr uint32_t AUTOCAL_QUIET_MS  =  300;   // need this much stillness
static constexpr float    AUTOCAL_VAR_THR   =  0.02f; // (g^2) accel variance threshold
                                                   // relaxed: hand-held can have ~0.05g noise

// Long-press calibration state
static bool     g_calibPressed     = false;
static uint32_t g_calibStartMs     = 0;
static bool     g_calibTriggered   = false;   // set once per hold to avoid repeat-fires
static constexpr uint32_t CALIB_HOLD_MS = 1000;

// ===== Forward decls =====
static void ui_init();
static void ui_loop();
static void drawHeader();
static void drawStatusBar();
static void drawPageLight();
static void drawPageAttitude();
static void drawPageImu();
static void drawPageCompass();
static void drawPageSystem();
static void drawNavDots();
static void handleTouch();
static void sensors_update();
static void wifi_connect();
static void ntp_sync();
static void ltr_init();

// Off-screen drawing buffer — eliminates mid-screen flicker by composing each
// frame in PSRAM and pushing the whole thing in a single SPI transaction.
static LGFX_Sprite frame(&M5.Display);

// ===== Setup =====
void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n[Boot] Sensor Dashboard for CoreS3");

    auto cfg = M5.config();
    cfg.internal_imu = true;   // BMI270
    cfg.external_imu = false;
    cfg.led_brightness = 64;
    M5.begin(cfg);

    // Configure REAL display + show splash first (sprite not ready yet)
    M5.Display.setRotation(1);    // landscape: 320x240
    M5.Display.setTextSize(2);
    M5.Display.setTextColor(TFT_CYAN);
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setCursor(40, 100);
    M5.Display.println("Sensor Dashboard");
    M5.Display.setTextColor(TFT_WHITE);
    M5.Display.setCursor(70, 140);
    M5.Display.setTextSize(1);
    M5.Display.println("V1.0  by StephenX");

    // Allocate 320x240 RGB565 sprite in PSRAM (~150KB) for flicker-free UI
    frame.setPsram(true);
    Serial.println("[Boot] step 4: setPsram done");
    if (!frame.createSprite(320, 240)) {
        Serial.println("[Sprite] create failed — falling back to direct draw");
    } else {
        Serial.println("[Sprite] OK (PSRAM)");
        // NOTE: do NOT call frame.setRotation() — real display already
        // set to landscape (rotation=1) above. Setting sprite rotation too
        // would rotate the buffer twice on pushSprite.
    }
    Serial.println("[Boot] step 5: sprite init done");

    g_bootMs = millis();

    // LTR-553 init via official M5CoreS3 driver
    ltr_init();
    Serial.printf("[LTR-553] %s\n", g_data.ltrOk ? "OK" : "FAIL");

    // IMU ready?
    g_data.imuOk = M5.Imu.isEnabled();
    Serial.printf("[IMU] enabled=%d\n", g_data.imuOk);

    // WiFi + NTP
    wifi_connect();
    ntp_sync();

    ui_init();

    Serial.println("[Boot] Ready. Flick left/right to switch pages.");
    Serial.println("[Boot] Auto-calibrate window: 3s. Hold the device in your desired zero pose.");
}

// ===== Loop =====

// ===== Loop =====
void loop() {
    M5.update();

    if (millis() - g_lastSensor >= SENSOR_MS) {
        sensors_update();
        g_lastSensor = millis();
    }
    if (millis() - g_lastDraw >= FRAME_MS) {
        // Finish 8-figure dance if its window has elapsed
        if (g_fig8.active && (millis() - g_fig8.startMs) >= COMPASS_FIG8_MS) {
            magCal_finish();
        }
        ui_loop();
        g_lastDraw = millis();
    }

    handleTouch();
    delay(5);
}

// ===== Sensor update =====
static void sensors_update() {
    // LTR-553 — read once per loop tick
    if (g_data.ltrOk) {
        // PS returns 0..2047 (11-bit); ALS returns 0..65535 (16-bit, gain-dependent)
        g_data.ps  = CoreS3.Ltr553.getPsValue();
        g_data.als = CoreS3.Ltr553.getAlsValue();
    }

    // IMU
    if (g_data.imuOk) {
        g_data.imuOk = M5.Imu.getAccel(&g_data.ax, &g_data.ay, &g_data.az);
        M5.Imu.getGyro (&g_data.gx, &g_data.gy, &g_data.gz);
        g_data.magOk = M5.Imu.getMag(&g_data.mxR, &g_data.myR, &g_data.mzR);

        // --- Magnetometer pipeline --------------------------------------
        // 1) LPF on raw (EMA, alpha=0.15): kill the 5..15 Hz noise.
        // 2) Hard-iron + soft-iron correction (after 8-figure dance).
        // 3) Heading offset (user's "this is North" tap on Compass page).
        // 4) Tilt compensation using accel to project to horizontal plane.
        constexpr float LPF_ALPHA = 0.15f;
        if (!g_magLpf.init) {
            g_magLpf.x = g_data.mxR;
            g_magLpf.y = g_data.myR;
            g_magLpf.z = g_data.mzR;
            g_magLpf.init = true;
        } else {
            g_magLpf.x += LPF_ALPHA * (g_data.mxR - g_magLpf.x);
            g_magLpf.y += LPF_ALPHA * (g_data.myR - g_magLpf.y);
            g_magLpf.z += LPF_ALPHA * (g_data.mzR - g_magLpf.z);
        }
        // Apply hard-iron offset + soft-iron scale
        float mxC = (g_magLpf.x - g_magCal.cx) / g_magCal.rx;
        float myC = (g_magLpf.y - g_magCal.cy) / g_magCal.ry;
        float mzC = (g_magLpf.z - g_magCal.cz) / g_magCal.rz;
        g_data.mx = mxC; g_data.my = myC; g_data.mz = mzC;

        // 8-figure dance sample collection (raw, pre-cal, post-LPF)
        if (g_fig8.active) {
            float x = g_magLpf.x, y = g_magLpf.y, z = g_magLpf.z;
            if (x < g_fig8.minX) g_fig8.minX = x;
            if (y < g_fig8.minY) g_fig8.minY = y;
            if (z < g_fig8.minZ) g_fig8.minZ = z;
            if (x > g_fig8.maxX) g_fig8.maxX = x;
            if (y > g_fig8.maxY) g_fig8.maxY = y;
            if (z > g_fig8.maxZ) g_fig8.maxZ = z;
            g_fig8.sampleN++;
        }

        // Subtract zero-point: g_offset is the accel at the user-defined
        // "horizon" pose, g_current is the live reading.
        float gxv = g_data.ax - g_data.ax0;
        float gyv = g_data.ay - g_data.ay0;
        float gzv = g_data.az - g_data.az0;

        // Project onto the plane perpendicular to g_offset, measure angle
        // in that plane. This is the true Tait-Bryan roll/pitch derived
        // from gravity, valid for all poses and continuous everywhere.
        // Reference: asin(g . a_perp / (|g||a_perp|)) is the angle between
        // g and the plane, but we want the angle g makes WITHIN its plane.
        // Simpler form: compute angle between g_offset and g_current, then
        // decompose into roll/pitch via atan2 of horizontal components.

        // Total tilt from zero
        float dot = (g_data.ax * g_data.ax0
                   + g_data.ay * g_data.ay0
                   + g_data.az * g_data.az0);
        if (dot >  1.0f) dot =  1.0f;
        if (dot < -1.0f) dot = -1.0f;
        float tilt = acosf(dot) * 57.2957795f;

        // Horizontal direction of tilt (the axis in the g_offset plane
        // around which we tilted). This is the cross product, then
        // re-projected into the device frame.
        // cross = g_offset × g_current (in g units since both ~ unit)
        float cxv = g_data.ay0 * g_data.az - g_data.az0 * g_data.ay;
        float cyv = g_data.az0 * g_data.ax - g_data.ax0 * g_data.az;
        float czv = g_data.ax0 * g_data.ay - g_data.ay0 * g_data.ax;
        // Roll  = angle in device YZ plane (tilt up/down from zero)
        // Pitch = angle in device XZ plane (tilt left/right from zero)
        // Use atan2(perp component, parallel component) so the result is
        // smooth across all poses.
        // The "parallel" component is g_offset · g_current (signed).
        // The "perp"   component is |g_offset × g_current| projected onto
        // the device axis of interest.
        // The general cross-product / dot-product formulation works for any
        // zero pose, but in the common case of "screen facing user, vertical"
        // the zero gravity vector is g0 = (0, +1, 0) — and az is near zero
        // there, which is exactly where atan2 is discontinuous. So use the
        // dot-product form (angle in the relevant device plane).
        //
        //  roll  = atan2(az, ay)   // tilt in YZ plane (top of screen up/down)
        //  pitch = atan2(-ax, ay)  // tilt in XY plane (side of screen up/down)
        // Both denominators are = ay (gravity magnitude along device +Y)
        // which is ~+1 g in the zero pose, far from the atan2 boundary.
        // Sanity clamp on ay in case the device is rotated to (ay = 0).
        float ayClamped = g_data.ay;
        if (ayClamped >  0.9999f) ayClamped =  0.9999f;
        if (ayClamped < -0.9999f) ayClamped = -0.9999f;

        g_data.roll  = atan2f(g_data.az,  ayClamped) * 57.2957795f;
        g_data.pitch = atan2f(-g_data.ax, ayClamped) * 57.2957795f;

        // When the device is rotated 90° away from the zero pose, ay → 0
        // and atan2(0, 0) is implementation-defined (returns ~ -90° on
        // ESP32 newlib). Detect and zero both out so the UI doesn't show
        // misleading large numbers.
        if (fabsf(ayClamped) < 0.02f) {
            g_data.roll  = 0;
            g_data.pitch = 0;
        }
        (void)tilt; (void)cxv; (void)cyv; (void)czv;  // suppress unused

        // Tilt-compensated compass heading (independent of the horizon
        // zero-point above). We use the device-frame accel directly to
        // get the actual tilt, so this works in any orientation.
        // Reference: Freescale AN4248, STMicroelectronics AN3192.
        //   pitch = atan2(-ax, sqrt(ay^2 + az^2))
        //   roll  = atan2( ay,  az)
        //   mx_h  = mx*cos(p) + my*sin(r)*sin(p) + mz*cos(r)*sin(p)
        //   my_h  = my*cos(r) - mz*sin(r)
        //   heading = atan2(-my_h, mx_h)   in [0, 360)
        {
            float aMag = sqrtf(g_data.ax*g_data.ax
                             + g_data.ay*g_data.ay
                             + g_data.az*g_data.az);
            if (aMag < 1e-3f) aMag = 1e-3f;
            float axn = g_data.ax / aMag;
            float ayn = g_data.ay / aMag;
            float azn = g_data.az / aMag;

            // accel-derived pitch (X) and roll (Y) in radians
            float pRad = asinf(axn);   // [-90°, +90°]
            float rRad = asinf(ayn);   // [-90°, +90°]
            float cp = cosf(pRad), sp = sinf(pRad);
            float cr = cosf(rRad), sr = sinf(rRad);

            float mxh = g_data.mx * cp
                      + g_data.my * sp * sr
                      + g_data.mz * sp * cr;
            float myh = g_data.my * cr
                      - g_data.mz * sr;

            float head = atan2f(-myh, mxh) * 57.2957795f;
            if (head < 0) head += 360.0f;
            // Apply user-set "this is North" offset
            head -= g_headingOff;
            // Wrap to [0, 360)
            head = fmodf(head, 360.0f);
            if (head < 0) head += 360.0f;
            g_data.heading    = head;
            // crude "tilt error" estimate = sqrt(roll² + pitch²) in deg,
            // useful as a warning in the UI.
            g_data.headingErr = sqrtf(g_data.roll * g_data.roll
                                    + g_data.pitch * g_data.pitch);
        }
    }

    if (g_data.wifiOk) g_data.rssi = WiFi.RSSI();

    // Auto-calibrate during boot window
    if (g_autocalActive && g_data.imuOk) {
        uint32_t now = millis();
        uint32_t bootAge = now - g_bootMs;

        if (bootAge > AUTOCAL_WINDOW_MS) {
            g_autocalActive = false;
            Serial.println("[AutoCal] window closed");
        } else {
            // Accumulate mean of accel; compute simple variance-ish metric
            // using deviation from running mean.
            g_autocalSampN += 1.0f;
            float mx = g_autocalSumX / g_autocalSampN;
            float my = g_autocalSumY / g_autocalSampN;
            float mz = g_autocalSumZ / g_autocalSampN;
            float devX = g_data.ax - mx;
            float devY = g_data.ay - my;
            float devZ = g_data.az - mz;
            float var = devX*devX + devY*devY + devZ*devZ;

            g_autocalSumX += g_data.ax;
            g_autocalSumY += g_data.ay;
            g_autocalSumZ += g_data.az;

            if (var < AUTOCAL_VAR_THR) {
                if (g_autocalLastVar == 0) g_autocalLastVar = now;
                else if (now - g_autocalLastVar >= AUTOCAL_QUIET_MS) {
                    // COMMIT: take running mean as new zero point
                    g_data.ax0 = g_autocalSumX / g_autocalSampN;
                    g_data.ay0 = g_autocalSumY / g_autocalSampN;
                    g_data.az0 = g_autocalSumZ / g_autocalSampN;
                    g_autocalActive = false;
                    Serial.printf("[AutoCal] ZERO SET ax0=%.3f ay0=%.3f az0=%.3f\n",
                                  g_data.ax0, g_data.ay0, g_data.az0);
                }
            } else {
                g_autocalLastVar = 0;
            }
        }
    }
}

// ===== LTR-553 init via official driver =====
static void ltr_init() {
    Ltr5xx_Init_Basic_Para para = LTR5XX_BASE_PARA_CONFIG_DEFAULT;
    // Tweak defaults for dashboard use
    para.als_gain            = LTR5XX_ALS_GAIN_1X;        // default, good indoor
    para.als_measurement_rate= LTR5XX_ALS_MEASUREMENT_RATE_200MS;
    para.ps_measurement_rate = LTR5XX_PS_MEASUREMENT_RATE_100MS;

    if (CoreS3.Ltr553.begin(&para)) {
        CoreS3.Ltr553.setPsMode (LTR5XX_PS_ACTIVE_MODE);
        CoreS3.Ltr553.setAlsMode(LTR5XX_ALS_ACTIVE_MODE);
        g_data.ltrOk = true;
    } else {
        g_data.ltrOk = false;
    }
}

// ===== WiFi =====
static void wifi_connect() {
    Serial.printf("[WiFi] Connecting to %s ", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    uint8_t tries = 0;
    while (WiFi.status() != WL_CONNECTED && tries++ < 30) {
        delay(500);
        Serial.print(".");
    }
    if (WiFi.status() == WL_CONNECTED) {
        g_data.wifiOk = true;
        g_data.ip     = WiFi.localIP().toString();
        Serial.printf("\n[WiFi] IP %s, RSSI %d\n", g_data.ip.c_str(), WiFi.RSSI());
    } else {
        Serial.println("\n[WiFi] FAIL — continuing offline");
    }
}

// ===== NTP =====
static void ntp_sync() {
    if (!g_data.wifiOk) return;
    configTzTime(NTP_TZ, NTP_SERVER1, NTP_SERVER2);
    struct tm timeinfo;
    for (int i = 0; i < 10; i++) {
        if (getLocalTime(&timeinfo, 1000)) {
            g_data.ntpOk = true;
            Serial.printf("[NTP] synced: %04d-%02d-%02d %02d:%02d:%02d\n",
                          timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
                          timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
            return;
        }
    }
    Serial.println("[NTP] sync failed");
}

// ===== UI =====
static void ui_init() {
    frame.fillScreen(TFT_BLACK);
    drawHeader();
    drawNavDots();
}

static void ui_loop() {
    // Draw into the sprite first, then push once to the display. This avoids
    // the "erase then redraw" mid-screen flicker users see with direct draws.
    if (frame.getBuffer() == nullptr) {
        // Fallback: sprite unavailable — just draw direct (with mid-screen flash)
        frame.fillScreen(TFT_BLACK);
        drawHeader();
        drawStatusBar();
        switch (g_page) {
            case PAGE_LIGHT:    drawPageLight();    break;
            case PAGE_ATTITUDE: drawPageAttitude(); break;
            case PAGE_IMU:      drawPageImu();      break;
            case PAGE_COMPASS:  drawPageCompass();  break;
            default: break;
        }
        drawNavDots();
        return;
    }

    // Sprite path — draw into M5.Display, then push
    frame.fillScreen(TFT_BLACK);
    drawHeader();
    drawStatusBar();
    switch (g_page) {
        case PAGE_LIGHT:    drawPageLight();    break;
        case PAGE_ATTITUDE: drawPageAttitude(); break;
        case PAGE_IMU:      drawPageImu();      break;
        case PAGE_COMPASS:  drawPageCompass();  break;
        default: break;
    }
    drawNavDots();
    frame.pushSprite(0, 0);
}

static void drawHeader() {
    frame.fillRect(0, 0, 320, 24, 0x001F);
    frame.setTextSize(2);
    frame.setTextColor(TFT_WHITE);
    frame.setCursor(8, 4);
    frame.printf("%d/%d %s", g_page + 1, (int)PAGE_COUNT, PAGE_TITLES[g_page]);
    frame.fillCircle(304, 12, 5, g_data.wifiOk ? TFT_GREEN : TFT_RED);
}

static void drawStatusBar() {
    frame.fillRect(0, 224, 320, 16, 0x18E3);
    frame.setTextSize(1);
    frame.setTextColor(TFT_WHITE);
    frame.setCursor(4, 226);
    uint32_t up = (millis() - g_bootMs) / 1000;
    frame.printf("up %02u:%02u  heap %uKB  fps~%u",
                      up / 60, up % 60,
                      (uint32_t)(ESP.getFreeHeap() / 1024),
                      (uint32_t)(1000 / FRAME_MS));
}

static void drawNavDots() {
    for (uint8_t i = 0; i < PAGE_COUNT; i++) {
        uint16_t c = (i == g_page) ? TFT_CYAN : 0x4208;
        frame.fillCircle(308, 60 + i * 40, 4, c);
    }
}

static void drawPageLight() {
    frame.setTextSize(2);
    frame.setTextColor(g_data.ltrOk ? TFT_WHITE : TFT_RED);
    frame.setCursor(8, 40);
    frame.printf("LTR-553: %s", g_data.ltrOk ? "OK" : "OFFLINE");

    // Proximity (big)
    frame.setTextSize(3);
    frame.setTextColor(TFT_CYAN);
    frame.setCursor(8, 68);
    frame.printf("PS %4u", g_data.ps);

    // Log-scale bars: see small changes at low values without saturating at high
    // values. log1pf(x) / log1pf(MAX) maps [0, MAX] to [0, 1] monotonically.
    // PS=0 → 0 px, PS=200 → ~130 px, PS=500 → ~190 px, PS=2047 → 304 px.
    int pBarW = (int)(log1pf((float)g_data.ps) * 304.0f / log1pf(2047.0f));
    frame.fillRect(8, 110, 304, 12, 0x2945);
    frame.fillRect(8, 110, pBarW, 12, TFT_CYAN);

    // Ambient Light (big)
    frame.setTextSize(3);
    frame.setTextColor(TFT_YELLOW);
    frame.setCursor(8, 140);
    frame.printf("ALS %5u", g_data.als);

    // Bar mapped to first 65535 counts, with low/high gain ranges
    int aBarW = (int)(log1pf((float)g_data.als) * 304.0f / log1pf(65535.0f));
    frame.fillRect(8, 182, 304, 12, 0x2945);
    frame.fillRect(8, 182, aBarW, 12, TFT_YELLOW);

    frame.setTextSize(1);
    frame.setCursor(8, 204);
    frame.setTextColor(0x7BEF);
    frame.printf("PS 0-2047  ALS 0-65535  bars=log");
}

static void drawPageAttitude() {
    frame.setTextSize(1);
    frame.setCursor(8, 40);
    frame.setTextColor(TFT_WHITE);
    frame.printf("Roll  %+6.1f\xC2\xB0", g_data.roll);

    frame.setCursor(8, 56);
    frame.printf("Pitch %+6.1f\xC2\xB0", g_data.pitch);

    // --- Center the attitude ball in the content area ---
    // Header (0..24) + status bar (224..240), so usable y = 24..224.
    // Top text (roll/pitch small) ends near y=64, so ball fits below.
    int cx = 160, cy = 130;
    int r  = 50;
    const uint16_t COLOR_SKY    = 0x001F;   // RGB565 blue
    const uint16_t COLOR_GROUND = 0xBD60;   // RGB565 dark goldenrod / earth
    const uint16_t COLOR_CENTER = 0xFFE0;   // bright yellow aircraft symbol

    // --- Filled halves: sky on the +y side, ground on -y side of the
    // device-frame horizon line.  We fill two triangles inside the
    // circle: one bounded by the horizon chord, one bounded by the
    // circle arc.  Trick: split the circle along the horizon chord,
    // then fill the two halves using horizontal scanlines.
    float rad = g_data.pitch * 0.0174533f;
    int   dx  = (int)(r * cosf(rad));
    int   dy  = (int)(r * sinf(rad));
    int   py  = (int)constrain(g_data.roll * 1.5f, -40.0f, 40.0f);

    // Horizon chord endpoints (still the same as before, but now we
    // use them to clip the half-circle fills).
    int hx1 = cx - dx, hy1 = cy - dy + py;
    int hx2 = cx + dx, hy2 = cy + dy + py;

    // For each scanline y in [cy-r, cy+r], compute the chord
    // intersection(s) and the circle intersection(s).  Fill the
    // region from the chord to the circle (the half above the chord
    // = sky; below = ground).  Simpler approach: fill the entire
    // circle, then re-fill the ground half with ground color, then
    // re-fill the sky half with sky color — but that wastes cycles.
    //
    // Optimal: compute, for each y, the x-range covered by each half
    // and fillRect that range.
    int yTop    = cy - r;
    int yBottom = cy + r;
    for (int y = yTop; y <= yBottom; y++) {
        // horizontal distance from center to the circle at this y
        int dyC = y - cy;
        if (dyC * dyC > r * r) continue;        // outside circle
        int dxC = (int)sqrtf((float)(r * r - dyC * dyC) + 0.5f);
        int xLeft  = cx - dxC;
        int xRight = cx + dxC;

        // y-coord of the horizon chord at this x? Linear interp
        // between (hx1, hy1) and (hx2, hy2).
        // If hx1 == hx2 (vertical chord), special-case.
        uint16_t fillCol;
        if (hx2 == hx1) {
            // vertical chord → decide side by x
            fillCol = (xLeft < hx1) ? COLOR_GROUND : COLOR_SKY;
        } else {
            // chord y at x = xLeft (or xRight, same result): if chord
            // y is above this scanline (smaller y), the chord is in
            // the sky half; below → ground.
            int chordY = hy1 + (int)(((long)(y - hy1) * (hx2 - hx1)) / (xRight - xLeft + 1));
            (void)chordY;  // not used directly; we use the sign of (y - chordMidY) below
            // easier: at the chord midpoint (cx, cy+py), if y is
            // less than chordMidY, this scanline is above the chord.
            int chordMidY = cy + py;
            if (y < chordMidY) fillCol = COLOR_SKY;
            else if (y > chordMidY) fillCol = COLOR_GROUND;
            else fillCol = (dy >= 0) ? COLOR_SKY : COLOR_GROUND;  // exactly on chord: pick by chord tilt
        }
        frame.drawFastHLine(xLeft, y, xRight - xLeft + 1, fillCol);
    }

    // --- Circle outline on top of the fills ---
    frame.drawCircle(cx, cy, r, TFT_WHITE);

    // --- Horizon line (slightly thicker, on top of fill) ---
    // Use drawLine; a single 1-px line is enough at this scale.
    frame.drawLine(hx1, hy1, hx2, hy2, TFT_WHITE);

    // --- Pitch tick marks (stay attached to the device's local
    // "up", so they translate with the horizon) ---
    for (int p = -30; p <= 30; p += 10) {
        int ty = cy + (int)(p * 1.5f) - (int)(g_data.roll * 1.5f);
        if (ty < cy - r + 2 || ty > cy + r - 2) continue;  // outside ball
        int len = (p == 0) ? 22 : 12;
        uint16_t col = (p > 0) ? COLOR_GROUND : COLOR_SKY;
        // tint the tick to be visible: white over ground, white over sky
        col = TFT_WHITE;
        frame.drawLine(cx - len, ty, cx + len, ty, col);
    }

    // --- Yellow aircraft symbol in the center (ADI style: horizontal
    // bar with short vertical ticks at each end, plus a small dot
    // representing the "fuselage" above) ---
    int yMid = cy + py;
    // horizontal bar
    frame.drawLine(cx - 18, yMid, cx + 18, yMid, COLOR_CENTER);
    frame.drawLine(cx - 18, yMid - 1, cx + 18, yMid - 1, COLOR_CENTER);
    // small vertical tick at each end
    frame.drawLine(cx - 18, yMid - 4, cx - 18, yMid + 4, COLOR_CENTER);
    frame.drawLine(cx + 18, yMid - 4, cx + 18, yMid + 4, COLOR_CENTER);
    // small dot at top representing the "nose" of the aircraft
    frame.fillCircle(cx, yMid - 7, 2, COLOR_CENTER);

    frame.setTextSize(1);
    frame.setTextColor(0x7BEF);
    frame.setCursor(8, 200);
    frame.printf("aXYZ=(%+.2f,%+.2f,%+.2f)g  gXYZ=(%+.0f,%+.0f,%+.0f)",
                      g_data.ax, g_data.ay, g_data.az,
                      g_data.gx, g_data.gy, g_data.gz);

    // Calibration hint + live progress bar while held
    frame.setCursor(8, 212);
    if (g_calibPressed && !g_calibTriggered) {
        uint32_t held = millis() - g_calibStartMs;
        uint16_t c = TFT_YELLOW;
        frame.setTextColor(c);
        frame.printf("[hold 1s to set zero] %u%%", (uint32_t)(held * 100 / CALIB_HOLD_MS));
    } else if (g_calibTriggered) {
        frame.setTextColor(TFT_GREEN);
        frame.printf("ZERO SET  ax0=%+.2f ay0=%+.2f az0=%+.2f",
                          g_data.ax0, g_data.ay0, g_data.az0);
    } else {
        frame.setTextColor(0x7BEF);
        frame.printf("hold center 1s to recalibrate zero");
    }
}

static void drawPageImu() {
    frame.setTextSize(2);

    frame.setCursor(8, 36);
    frame.setTextColor(TFT_CYAN);
    frame.printf("Accel g");
    frame.setTextColor(TFT_WHITE);
    frame.setCursor(8, 56);
    frame.printf("X %+1.3f", g_data.ax);
    frame.setCursor(8, 74);
    frame.printf("Y %+1.3f", g_data.ay);
    frame.setCursor(8, 92);
    frame.printf("Z %+1.3f", g_data.az);

    frame.setCursor(168, 36);
    frame.setTextColor(TFT_YELLOW);
    frame.printf("Gyro dps");
    frame.setTextColor(TFT_WHITE);
    frame.setCursor(168, 56);
    frame.printf("X %+5.0f", g_data.gx);
    frame.setCursor(168, 74);
    frame.printf("Y %+5.0f", g_data.gy);
    frame.setCursor(168, 92);
    frame.printf("Z %+5.0f", g_data.gz);

    frame.setCursor(8, 122);
    frame.setTextColor(TFT_MAGENTA);
    frame.printf("Mag uT  %s", g_data.magOk ? "" : "(offline)");
    frame.setTextColor(TFT_WHITE);
    frame.setCursor(8, 142);
    frame.printf("X %+5.1f", g_data.mx);
    frame.setCursor(8, 160);
    frame.printf("Y %+5.1f", g_data.my);
    frame.setCursor(8, 178);
    frame.printf("Z %+5.1f", g_data.mz);

    frame.setTextSize(1);
    frame.setCursor(168, 142);
    frame.setTextColor(0x7BEF);
    frame.printf("BMI270 + BMM150");
    frame.setCursor(168, 158);
    frame.printf("via Sensor Hub");
    frame.setCursor(168, 200);
    frame.printf("imu: %s", g_data.imuOk ? "ok" : "FAIL");
}

// ===== Compass page =====
// Tilt-compensated electronic compass. Heading 0..360° from raw
// magnetometer (µT) + accelerometer-derived tilt.
static void drawPageCompass() {
    int cx = 160, cy = 130;       // compass face center
    int r  = 70;                  // outer radius

    // --- big heading number (top) ---
    frame.setTextSize(3);
    frame.setTextColor(g_data.magOk ? TFT_WHITE : TFT_DARKGREY);
    frame.setCursor(8, 36);
    float h = g_data.heading;
    if (h < 0)   h += 360.0f;
    if (h >= 360) h -= 360.0f;
    const char* cardinal = "N";
    if (h >=  22.5f && h <  67.5f) cardinal = "NE";
    else if (h >=  67.5f && h < 112.5f) cardinal = "E";
    else if (h >= 112.5f && h < 157.5f) cardinal = "SE";
    else if (h >= 157.5f && h < 202.5f) cardinal = "S";
    else if (h >= 202.5f && h < 247.5f) cardinal = "SW";
    else if (h >= 247.5f && h < 292.5f) cardinal = "W";
    else if (h >= 292.5f && h < 337.5f) cardinal = "NW";
    frame.printf("%3.0f° %s", h, cardinal);

    // --- compass face ring ---
    frame.drawCircle(cx, cy, r,     TFT_DARKGREY);
    frame.drawCircle(cx, cy, r - 6, 0x2945);

    // 12 tick marks
    for (int deg = 0; deg < 360; deg += 30) {
        float rad = (deg - 90) * 0.0174533f;   // 0° at top
        bool isMajor = (deg % 90 == 0);
        int tickLen = isMajor ? 10 : 5;
        int x1 = cx + (int)((r - 2) * cosf(rad));
        int y1 = cy + (int)((r - 2) * sinf(rad));
        int x2 = cx + (int)((r - 2 - tickLen) * cosf(rad));
        int y2 = cy + (int)((r - 2 - tickLen) * sinf(rad));
        uint16_t col = isMajor ? TFT_WHITE : 0x7BEF;
        frame.drawLine(x1, y1, x2, y2, col);
    }

    // N / E / S / W letters
    frame.setTextSize(2);
    frame.setTextColor(TFT_RED);
    frame.setCursor(cx - 6, cy - r - 2);
    frame.print("N");
    frame.setTextColor(TFT_WHITE);
    frame.setCursor(cx + r - 6, cy - 8);
    frame.print("E");
    frame.setCursor(cx - 5, cy + r - 14);
    frame.print("S");
    frame.setCursor(cx - r - 2, cy - 8);
    frame.print("W");

    // Center dot
    frame.fillCircle(cx, cy, 2, TFT_WHITE);

    // --- red pointer (points to current heading) ---
    // The pointer represents "where magnetic north is relative to the
    // device", so we rotate by -heading. (If heading=0, N points up.)
    float ptrRad = (90.0f - h) * 0.0174533f;
    int tipX = cx + (int)((r - 12) * cosf(ptrRad));
    int tipY = cy - (int)((r - 12) * sinf(ptrRad));
    frame.drawLine(cx, cy, tipX, tipY, TFT_RED);
    // arrowhead
    for (int s = -1; s <= 1; s += 2) {
        float ah = ptrRad + s * 0.5f;
        int ax = tipX - (int)(8 * cosf(ah));
        int ay = tipY + (int)(8 * sinf(ah));
        frame.drawLine(tipX, tipY, ax, ay, TFT_RED);
    }
    // opposite tick (where south is)
    float southRad = (270.0f - h) * 0.0174533f;
    int sx = cx + (int)((r - 12) * cosf(southRad));
    int sy = cy - (int)((r - 12) * sinf(southRad));
    frame.fillCircle(sx, sy, 2, TFT_DARKGREY);

    // --- axis & magnitude (bottom) ---
    frame.setTextSize(1);
    frame.setTextColor(0xC618);  // light gray
    frame.setCursor(8, 224);
    float bMag = sqrtf(g_data.mx*g_data.mx
                     + g_data.my*g_data.my
                     + g_data.mz*g_data.mz);
    frame.printf("X%+5.1f Y%+5.1f Z%+5.1f  |B|%.0fµT  tilt%.0f°",
                 g_data.mx, g_data.my, g_data.mz, bMag, g_data.headingErr);

    // --- Calibration status / prompts ---
    if (g_fig8.active) {
        // 8-figure dance in progress: show progress bar + countdown
        uint32_t elapsed = millis() - g_fig8.startMs;
        uint32_t remain  = (COMPASS_FIG8_MS > elapsed) ? (COMPASS_FIG8_MS - elapsed) : 0;
        frame.setTextColor(TFT_CYAN);
        frame.setCursor(8, 200);
        frame.print("DRAW 8 in air");
        frame.fillRect(8, 208, (int)(304UL * elapsed / COMPASS_FIG8_MS), 4, TFT_CYAN);
        frame.setCursor(220, 200);
        frame.printf("%us", remain / 1000);
    } else if (!g_magCal.valid) {
        // Not calibrated yet: tell user how to start
        frame.setTextColor(0x7BEF);
        frame.setCursor(8, 200);
        frame.print("tap center: 8-figure dance (8s)");
    } else {
        // Calibrated: show that + tell them how to mark current heading
        frame.setTextColor(TFT_DARKGREEN);
        frame.setCursor(8, 200);
        frame.print("cal OK  hold center: this=N");
    }

    // tilt warning if device is too tilted for accurate heading
    if (g_data.headingErr > 15.0f) {
        frame.setTextColor(TFT_YELLOW);
        frame.setCursor(8, 224);
        frame.print("⚠ keep level for accuracy");
    }
}

// ===== Touch — use M5Unified flick state machine =====
//
// Flick left/right  → page switch
// Tap edge          → page switch
// Long-press center → on Attitude page, recalibrate zero-point
//
static void handleTouch() {
    auto touch = M5.Touch.getDetail();

    // Flick wins over everything
    if (touch.wasFlicked()) {
        if (touch.deltaX() < 0) {
            g_page = (PageId)((g_page + 1) % PAGE_COUNT);
        } else if (touch.deltaX() > 0) {
            g_page = (PageId)((g_page + PAGE_COUNT - 1) % PAGE_COUNT);
        }
        // Flick releases the long-press tracker
        g_calibPressed   = false;
        g_calibTriggered = false;
        return;
    }

    if (touch.wasClicked()) {
        // Edge tap → nav
        if (touch.x < 40) {
            g_page = (PageId)((g_page + PAGE_COUNT - 1) % PAGE_COUNT);
        } else if (touch.x > 280) {
            g_page = (PageId)((g_page + 1) % PAGE_COUNT);
        } else if (g_page == PAGE_COMPASS
                   && touch.x >= 80 && touch.x <= 240
                   && touch.y >= 60 && touch.y <= 200) {
            // Single tap in the compass center → start 8-figure dance.
            if (!g_fig8.active) magCal_start();
        }
        g_calibPressed   = false;
        g_calibTriggered = false;
        return;
    }

    // Long-press calibration: on Attitude or Compass page, center area
    if (g_page != PAGE_ATTITUDE && g_page != PAGE_COMPASS) {
        g_calibPressed   = false;
        g_calibTriggered = false;
        return;
    }

    if (touch.isPressed()) {
        // Center area: 80..240 in x, 60..200 in y (avoid edges that navigate)
        if (touch.x >= 80 && touch.x <= 240 && touch.y >= 60 && touch.y <= 200) {
            if (!g_calibPressed) {
                g_calibPressed   = true;
                g_calibStartMs   = millis();
                g_calibTriggered = false;
            } else if (!g_calibTriggered && (millis() - g_calibStartMs >= CALIB_HOLD_MS)) {
                // FIRE: capture current pose as new reference
                if (g_page == PAGE_ATTITUDE) {
                    g_data.ax0 = g_data.ax;
                    g_data.ay0 = g_data.ay;
                    g_data.az0 = g_data.az;
                    Serial.printf("[CAL] zero set: ax0=%.3f ay0=%.3f az0=%.3f\n",
                                  g_data.ax0, g_data.ay0, g_data.az0);
                } else {
                    // PAGE_COMPASS: treat current heading as North.
                    // (8-figure dance is a separate tap; see g_compassTapReady.)
                    g_headingOff = g_data.heading;
                    Serial.printf("[CAL] heading offset set to %.1f°\n", g_headingOff);
                }
                g_calibTriggered = true;
            }
        } else {
            // Pressed outside center — not for us
            g_calibPressed   = false;
            g_calibTriggered = false;
        }
    } else {
        // Released
        g_calibPressed   = false;
        g_calibTriggered = false;
    }
}
