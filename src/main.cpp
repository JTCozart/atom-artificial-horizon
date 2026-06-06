/*
 * Artificial Horizon for M5Stack AtomS3R
 *
 * Uses the onboard IMU (MPU6886 or BMI270) with a complementary filter
 * to drive a real-time attitude indicator on the 128×128 display.
 *
 * Controls:
 *   BtnA (front button) — reset/calibrate pitch & roll to zero
 *
 * Axis notes: if pitch/roll are inverted or swapped on your unit, flip the
 * signs in pitchFromAccel() / rollFromAccel() and the gyro integration lines.
 */

#include <M5Unified.h>
#include <math.h>

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

static constexpr int   W           = 128;
static constexpr int   H           = 128;
static constexpr int   CX          = W / 2;
static constexpr int   CY          = H / 2;

static constexpr float DEG2RAD     = M_PI / 180.0f;
static constexpr float RAD2DEG     = 180.0f / M_PI;
static constexpr float COMP_ALPHA  = 0.96f;   // gyro weight in complementary filter (0–1)
static constexpr float PX_PER_DEG  = 1.5f;    // horizon pixels per degree of pitch

static constexpr int   ARC_R       = 54;       // roll arc radius from display center

// RGB565 colours (pre-computed from 24-bit values)
static constexpr uint16_t C_SKY    = 0x1C9F;  // dodger blue  #1E90FF
static constexpr uint16_t C_GND    = 0x8A22;  // saddle brown #8B4513

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------

static M5Canvas canvas(&M5.Display);
static float pitch  = 0.0f;
static float roll   = 0.0f;
static uint32_t lastUs = 0;

// ---------------------------------------------------------------------------
// IMU helpers
// ---------------------------------------------------------------------------

// Pitch up  → positive (nose-up convention)
static float pitchFromAccel(float ax, float ay, float az) {
    return atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
}

// Roll right → positive (right-wing-down convention)
static float rollFromAccel(float ax, float ay, float az) {
    return atan2f(ay, az) * RAD2DEG;
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------

/*
 * Horizon line equation (screen coords, y-down):
 *   hy(x) = CY + pitchPx - (x - CX) * tan(roll)
 *
 * At roll=0, pitch=0: straight horizontal at centre.
 * Roll right (+): right side of horizon rises (more ground on right).
 * Pitch up  (+): horizon shifts down (more sky visible).
 */
static void drawBackground() {
    canvas.fillScreen(C_SKY);

    const float tanR     = tanf(roll * DEG2RAD);
    const float pitchPx  = pitch * PX_PER_DEG;

    for (int x = 0; x < W; x++) {
        int hy = (int)(CY + pitchPx - (x - CX) * tanR);
        if (hy >= H) continue;          // entire column is sky
        int from = (hy < 0) ? 0 : hy;  // clamp for large pitches
        canvas.fillRect(x, from, 1, H - from, C_GND);
    }
}

static void drawHorizonLine() {
    const float tanR     = tanf(roll * DEG2RAD);
    const float pitchPx  = pitch * PX_PER_DEG;

    int y0 = (int)(CY + pitchPx - (   0 - CX) * tanR);
    int y1 = (int)(CY + pitchPx - (W - 1 - CX) * tanR);

    canvas.drawLine(0, y0,   W - 1, y1,   TFT_WHITE);
    canvas.drawLine(0, y0+1, W - 1, y1+1, TFT_WHITE);
}

/*
 * Pitch reference lines every 10° drawn in the rotated horizon frame.
 * Sky direction in screen coords: (-sinR, -cosR).
 * Horizon direction in screen coords: (cosR, -sinR).
 */
static void drawPitchMarks() {
    const float rollRad = roll * DEG2RAD;
    const float sinR    = sinf(rollRad);
    const float cosR    = cosf(rollRad);
    const float pitchPx = pitch * PX_PER_DEG;

    static const int marks[] = { -30, -20, -10, 10, 20, 30 };

    for (int pm : marks) {
        // Centre of this pitch mark in screen coords
        float mcx = CX - pm * PX_PER_DEG * sinR;
        float mcy = CY + pitchPx - pm * PX_PER_DEG * cosR;

        if (mcy < -10 || mcy > H + 10) continue;  // off-screen

        int halfLen = (abs(pm) == 30) ? 18 : (abs(pm) == 20) ? 12 : 8;

        // Endpoints parallel to horizon
        int x0 = (int)(mcx - halfLen * cosR);
        int y0 = (int)(mcy + halfLen * sinR);
        int x1 = (int)(mcx + halfLen * cosR);
        int y1 = (int)(mcy - halfLen * sinR);

        canvas.drawLine(x0, y0, x1, y1, TFT_WHITE);

        // Degree label at right end of mark
        if (abs(pm) == 10 || abs(pm) == 30) {
            canvas.setTextSize(1);
            canvas.setTextColor(TFT_WHITE);
            canvas.setCursor(x1 + 2, y1 - 3);
            canvas.printf("%d", pm);
        }
    }
}

/*
 * Roll arc: fixed tick marks on the display face at the top.
 * Triangle pointer rotates with the current roll angle.
 */
static void drawRollArc() {
    // Fixed tick marks (degrees from top, clockwise positive)
    static const int ticks[] = { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 };

    for (int t : ticks) {
        bool  major = (t % 30 == 0);
        int   len   = major ? 7 : 4;
        float st    = sinf(t * DEG2RAD);
        float ct    = cosf(t * DEG2RAD);

        int xOut = (int)(CX + ARC_R * st);
        int yOut = (int)(CY - ARC_R * ct);
        int xIn  = (int)(CX + (ARC_R - len) * st);
        int yIn  = (int)(CY - (ARC_R - len) * ct);

        canvas.drawLine(xIn, yIn, xOut, yOut, TFT_WHITE);
    }

    // Roll pointer triangle (points inward from arc)
    const float sinR = sinf(roll * DEG2RAD);
    const float cosR = cosf(roll * DEG2RAD);

    // Tip of triangle (inner, toward centre)
    int tipX = (int)(CX + (ARC_R - 9) * sinR);
    int tipY = (int)(CY - (ARC_R - 9) * cosR);

    // Base corners (perpendicular direction = (cosR, sinR))
    int b0x = (int)(CX + ARC_R * sinR - 4 * cosR);
    int b0y = (int)(CY - ARC_R * cosR - 4 * sinR);
    int b1x = (int)(CX + ARC_R * sinR + 4 * cosR);
    int b1y = (int)(CY - ARC_R * cosR + 4 * sinR);

    canvas.fillTriangle(b0x, b0y, b1x, b1y, tipX, tipY, TFT_YELLOW);
}

// Fixed aircraft reference symbol (does not rotate)
static void drawAircraftSymbol() {
    // Left wing
    canvas.drawLine(CX - 25, CY,   CX - 7, CY,   TFT_YELLOW);
    canvas.drawLine(CX - 25, CY+1, CX - 7, CY+1, TFT_YELLOW);
    // Right wing
    canvas.drawLine(CX + 7,  CY,   CX + 25, CY,   TFT_YELLOW);
    canvas.drawLine(CX + 7,  CY+1, CX + 25, CY+1, TFT_YELLOW);
    // Centre dot
    canvas.fillCircle(CX, CY, 3, TFT_YELLOW);
    // Short fuselage stub upward
    canvas.drawLine(CX, CY - 7, CX, CY - 3, TFT_YELLOW);
}

static void drawText() {
    canvas.setTextSize(1);
    canvas.setTextColor(TFT_WHITE, TFT_BLACK);

    canvas.setCursor(2, H - 16);
    canvas.printf("P%+.0f", pitch);

    canvas.setCursor(W - 36, H - 16);
    canvas.printf("R%+.0f", roll);
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------

void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);

    M5.Display.setRotation(2);       // flip if display is upside-down on your unit
    M5.Display.setBrightness(200);

    canvas.createSprite(W, H);
    canvas.setTextFont(0);           // smallest built-in font

    M5.Imu.init();

    // Seed filter from accelerometer so it starts level
    float ax, ay, az;
    if (M5.Imu.getAccel(&ax, &ay, &az)) {
        pitch = pitchFromAccel(ax, ay, az);
        roll  = rollFromAccel(ax, ay, az);
    }

    lastUs = micros();
}

void loop() {
    M5.update();

    // --- Timing ---
    uint32_t now = micros();
    float dt = (now - lastUs) * 1e-6f;
    lastUs  = now;
    if (dt > 0.1f) dt = 0.01f;  // guard against first-frame spike

    // --- IMU ---
    float ax, ay, az, gx, gy, gz;
    bool ok = M5.Imu.getAccel(&ax, &ay, &az) &&
              M5.Imu.getGyro(&gx, &gy, &gz);

    if (ok) {
        float pAcc = pitchFromAccel(ax, ay, az);
        float rAcc = rollFromAccel(ax, ay, az);

        // Gyro gives deg/s; integrate then blend with accel
        pitch = COMP_ALPHA * (pitch + gy * dt) + (1.0f - COMP_ALPHA) * pAcc;
        roll  = COMP_ALPHA * (roll  + gx * dt) + (1.0f - COMP_ALPHA) * rAcc;
    }

    // --- Button: reset to level ---
    if (M5.BtnA.wasPressed()) {
        pitch = 0.0f;
        roll  = 0.0f;
    }

    // --- Render ---
    drawBackground();
    drawPitchMarks();
    drawHorizonLine();
    drawRollArc();
    drawAircraftSymbol();
    drawText();
    canvas.pushSprite(0, 0);
}
