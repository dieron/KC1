// Kayak Controller v1 for Arduino Uno (ATmega328P, 16 MHz)
// - Reads 4 RC channels via pin change interrupts (CH1 yaw, CH2 throttle, CH3 Normal button, CH4 Air button)
// - Maps 1000–2000 us to -1000..+1000
// - Modes: Normal (direct mix) and Air (latched setpoints with incremental adjust)
// - Outputs two ESC signals at 50 Hz using Servo (Timer1)
// - Starts Disarmed; requires sticks centered and mode button press to arm
// - 20 ms loop cadence with millis()

#include <Arduino.h>
#include <Servo.h>
// Compass / IMU
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include "ConfigStore.h"

// (SoftwareSerial removed due to ISR vector conflicts with PCINT-based RC capture)

// ==== Firmware identity (4-part version: MAJOR.MINOR.PATCH.HOTFIX) ====
// Versioning policy:
//  - MAJOR (breaking architectural changes) updated manually.
//  - MINOR ("big" feature sets / mode additions) increments for significant additions.
//  - PATCH (small feature / enhancement / non-breaking additions) increments frequently.
//  - HOTFIX (urgent post-release fix) increments only for targeted fixes; otherwise 0.
// These can be overridden via build flags (e.g. PlatformIO build_flags).
#ifndef KC1_VER_MAJOR
#define KC1_VER_MAJOR 0
#endif
#ifndef KC1_VER_MINOR
#define KC1_VER_MINOR 5
#endif
#ifndef KC1_VER_PATCH
#define KC1_VER_PATCH 2
#endif
#ifndef KC1_VER_HOTFIX
#define KC1_VER_HOTFIX 0
#endif

// Stringify helpers
#define KC1_STR_HELPER(x) #x
#define KC1_STR(x) KC1_STR_HELPER(x)

#ifndef KC1_API_VERSION
#define KC1_API_VERSION KC1_STR(KC1_VER_MAJOR) "." KC1_STR(KC1_VER_MINOR) "." KC1_STR(KC1_VER_PATCH) "." KC1_STR(KC1_VER_HOTFIX)
#endif

// Optionally define at build: -DKC1_GIT_HASH=\"abcdef1\"
#ifndef KC1_GIT_HASH
#define KC1_GIT_HASH "unknown"
#endif
#ifndef KC1_BUILD_DATE
#define KC1_BUILD_DATE __DATE__
#endif
#ifndef KC1_BUILD_TIME
#define KC1_BUILD_TIME __TIME__
#endif

// ========= Output configuration (dynamic via ConfigStore) =========
static inline bool reverseLeft() { return ConfigStore::reverseLeft() != 0; }
static inline bool reverseRight() { return ConfigStore::reverseRight() != 0; }
static inline uint16_t motorExpoL() { return (uint16_t)ConfigStore::motorExpoL(); }
static inline uint16_t motorExpoR() { return (uint16_t)ConfigStore::motorExpoR(); }
static inline uint16_t cfgMotorStartUsL() { return ConfigStore::motorStartUsL(); }
static inline uint16_t cfgMotorStartUsR() { return ConfigStore::motorStartUsR(); }
static inline float cfgMotorScaleL() { return ConfigStore::motorScaleL(); }
static inline float cfgMotorScaleR() { return ConfigStore::motorScaleR(); }
static inline uint16_t cfgMotorStartRegion() { return ConfigStore::motorStartRegion(); }

// ========= Heading hold (BNO055) ========= (always compiled; runtime enable via ConfigStore)

// ========= Failsafe tuning ========= (runtime via ConfigStore)

// ========= Pin assignments =========
// RC input pins (PORTD PCINT2 group: D4..D7)
static const uint8_t CH1_YAW_PIN = 4; // PD4 / PCINT20
static const uint8_t CH2_THR_PIN = 5; // PD5 / PCINT21
static const uint8_t CH3_NRM_PIN = 6; // PD6 / PCINT22
static const uint8_t CH4_AIR_PIN = 7; // PD7 / PCINT23
// Additional RC input on PORTB (PCINT0 group): D8 for Heading Hold
static const uint8_t CH5_HOLD_PIN = 8; // PB0 / PCINT0

// ESC outputs (Timer1 capable pins for Servo lib)
static const uint8_t ESC_L_PIN = 9;	 // PB1 / OC1A
static const uint8_t ESC_R_PIN = 10; // PB2 / OC1B

// ========= RC capture (ISR) =========
// Volatile data shared with ISR
volatile uint16_t g_pulseWidthUs[5] = {1500, 1500, 1000, 1000, 1000};
volatile uint32_t g_riseTimeUs[5] = {0, 0, 0, 0, 0};
volatile uint32_t g_prevRiseUs[5] = {0, 0, 0, 0, 0};
volatile uint32_t g_lastFrameUs[5] = {0, 0, 0, 0, 0}; // last time we observed a plausible PWM frame period
volatile uint8_t g_lastPortD = 0;
volatile uint8_t g_lastPortB = 0;
volatile uint32_t g_lastUpdateUs[5] = {0, 0, 0, 0, 0};

// Bit masks for D4..D7
static const uint8_t MASK_CH1 = _BV(PD4);
static const uint8_t MASK_CH2 = _BV(PD5);
static const uint8_t MASK_CH3 = _BV(PD6);
static const uint8_t MASK_CH4 = _BV(PD7);
static const uint8_t MASK_CH5 = _BV(PB0);

static inline void pcint2Enable()
{
	// Enable Pin Change Interrupts for PORTD (PCIE2)
	PCICR |= _BV(PCIE2);
	// Enable PCINT for PD4..PD7 (PCINT20..23)
	PCMSK2 |= _BV(PCINT20) | _BV(PCINT21) | _BV(PCINT22) | _BV(PCINT23);
}

static inline void pcint0Enable()
{
	// Enable Pin Change Interrupts for PORTB (PCIE0)
	PCICR |= _BV(PCIE0);
	// Enable PCINT for PB0 (PCINT0)
	PCMSK0 |= _BV(PCINT0);
}

ISR(PCINT2_vect)
{
	uint8_t nowD = PIND; // read PORTD snapshot
	uint8_t changed = nowD ^ g_lastPortD;
	g_lastPortD = nowD;

	uint32_t nowUs = micros();

	// Channel helper lambda
	auto handleEdge = [&](uint8_t mask, uint8_t idx)
	{
		if (!(changed & mask))
			return;
		if (nowD & mask)
		{
			// Rising edge
			g_riseTimeUs[idx] = nowUs;
			// Detect plausible frame period (~50 Hz => ~20 ms). Use generous 8-40 ms window
			uint32_t prev = g_prevRiseUs[idx];
			if (prev != 0)
			{
				uint32_t period = nowUs - prev;
				if (period >= 8000UL && period <= 40000UL)
				{
					g_lastFrameUs[idx] = nowUs;
				}
			}
			g_prevRiseUs[idx] = nowUs;
		}
		else
		{
			// Falling edge
			uint32_t start = g_riseTimeUs[idx];
			if (start != 0)
			{
				uint32_t w = nowUs - start;
				if (w >= 800 && w <= 2500)
				{
					g_pulseWidthUs[idx] = (uint16_t)w;
					g_lastUpdateUs[idx] = nowUs;
				}
			}
		}
	};

	handleEdge(MASK_CH1, 0);
	handleEdge(MASK_CH2, 1);
	handleEdge(MASK_CH3, 2);
	handleEdge(MASK_CH4, 3);
}

ISR(PCINT0_vect)
{
	uint8_t nowB = PINB; // read PORTB snapshot
	uint8_t changed = nowB ^ g_lastPortB;
	g_lastPortB = nowB;

	uint32_t nowUs = micros();

	if (changed & MASK_CH5)
	{
		uint8_t idx = 4; // CH5 index
		if (nowB & MASK_CH5)
		{
			g_riseTimeUs[idx] = nowUs;
			uint32_t prev = g_prevRiseUs[idx];
			if (prev != 0)
			{
				uint32_t period = nowUs - prev;
				if (period >= 8000UL && period <= 40000UL)
				{
					g_lastFrameUs[idx] = nowUs;
				}
			}
			g_prevRiseUs[idx] = nowUs;
		}
		else
		{
			uint32_t start = g_riseTimeUs[idx];
			if (start != 0)
			{
				uint32_t w = nowUs - start;
				if (w >= 800 && w <= 2500)
				{
					g_pulseWidthUs[idx] = (uint16_t)w;
					g_lastUpdateUs[idx] = nowUs;
				}
			}
		}
	}
}

// Safe copy of RC pulse width in microseconds
static inline uint16_t getPulseWidthUs(uint8_t chIdx)
{
	uint16_t v;
	noInterrupts();
	v = g_pulseWidthUs[chIdx];
	interrupts();
	return v;
}

// Time since last RC update for a channel (microseconds)
static inline uint32_t getSinceUpdateUs(uint8_t chIdx)
{
	noInterrupts();
	uint32_t last = g_lastUpdateUs[chIdx];
	interrupts();
	if (last == 0)
		return UINT32_MAX;
	uint32_t now = micros();
	return now - last;
}

// ========= Mapping & utilities =========
static inline int16_t mapUsToSigned1000(uint16_t us)
{
	// Clamp first to 1000..2000
	if (us < 1000)
		us = 1000;
	else if (us > 2000)
		us = 2000;
	// Center at 1500 -> 0; 1000 -> -1000; 2000 -> +1000
	int16_t signedVal = (int16_t)us - 1500; // -500..+500
	return (int16_t)(signedVal * 2);		// -1000..+1000
}

static inline uint16_t mapSigned1000ToUs(int16_t v)
{
	if (v < -1000)
		v = -1000;
	else if (v > 1000)
		v = 1000;
	return (uint16_t)(1500 + (v / 2)); // -1000 -> 1000us, +1000 -> 2000us
}

static inline int16_t applyDeadband(int16_t v, int16_t db)
{
	if (v > -db && v < db)
		return 0;
	return v;
}

// Apply exponential curve while preserving endpoints and sign.
// expo: 0..1000, where 0 = linear, 1000 blends fully to cubic (center softer, ends stronger)
static inline int16_t applyExpoSigned1000(int16_t v, uint16_t expo)
{
	if (expo == 0)
		return v;
	if (v == 0)
		return 0;
	int32_t x = v;						 // -1000..1000
	int32_t x3 = (x * x * x) / 1000000L; // divide by 1000^2 to keep scale
	// y = x*(1 - e) + x^3 * e, with e in [0..1] scaled by 1000
	int32_t y = (x * (int32_t)(1000 - expo) + x3 * (int32_t)expo) / 1000;
	if (y > 1000)
		y = 1000;
	else if (y < -1000)
		y = -1000;
	return (int16_t)y;
}

// ========= Mode & mixing =========
enum Mode : uint8_t
{
	MODE_DISARMED = 0,
	MODE_NORMAL = 1,
	MODE_AIR = 2,
	MODE_HEADING = 3,
	MODE_EXT = 4
};

struct RcInputs
{
	uint16_t usYaw;		// CH1
	uint16_t usThr;		// CH2
	uint16_t usBtnNorm; // CH3
	uint16_t usBtnAir;	// CH4
	uint16_t usBtnHold; // CH5 (heading hold)
	int16_t yaw;		// -1000..1000
	int16_t thr;		// -1000..1000
	bool btnNormal;		// >1500us
	bool btnAir;		// >1500us
	bool btnHold;		// >1500us
	bool valid;			// all channels fresh
};

// Global state
static Mode g_mode = MODE_DISARMED;
static bool g_armed = false;
static int16_t g_airYawSet = 0;			 // -1000..1000 (latched)
static int16_t g_airThrSet = 0;			 // -1000..1000 (latched)
static bool g_skipAirUpdateOnce = false; // when true, skip one Air update to enforce neutral immediately
static bool g_airManualOverride = false; // when true, Air mode uses direct joystick instead of latched setpoints
static bool g_holdFailsafe = false;		 // constant-signal heuristic: hold motors neutral without disarming
// Heading mode specific state
static int16_t g_headingModeSpeed = 0; // 0..1000 forward-only speed command while in MODE_HEADING

// EXT mode state (API-controlled motors)
static int16_t g_extMotorL = 0;				  // -1000..1000 (scaled from -1.0..1.0)
static int16_t g_extMotorR = 0;				  // -1000..1000 (scaled from -1.0..1.0)
static uint32_t g_lastExtCmdMs = 0;			  // Last EXT command timestamp for watchdog
static const uint16_t EXT_WATCHDOG_MS = 5000; // Timeout before motors go to 0

// External GPS heading state (API-provided heading from phone GPS)
static float g_extHeadingDeg = 0.0f;	// External heading value (0-360)
static uint32_t g_lastExtHeadingMs = 0; // Timestamp of last external heading update
static bool g_extHeadingActive = false; // True when actively receiving external heading
static bool g_extNewSample = false;		// Set when a new external heading arrives, consumed by fusion/PID

// Heading source reported in telemetry
enum HeadingSrc : uint8_t
{
	HSRC_FUSION = 0, // gyro integration corrected toward GPS course
	HSRC_GYRO = 1,	 // gyro integration only (GPS stale or heading_mode=1)
	HSRC_GPS = 2,	 // raw external GPS heading (heading_mode=2 or BNO055 dead)
	HSRC_NONE = 3	 // no usable heading source
};

// Heading-hold state (always compiled)
// BNO055 and heading-hold state
static Adafruit_BNO055 g_bno = Adafruit_BNO055(55, 0x28);
static bool g_bnoOk = false;
static bool g_bnoInitAttempted = false; // BNO init is deferred out of setup() to the first armed loop
static uint8_t g_bnoAddr = 0x28;		// detected I2C address (0x28 or 0x29)
static uint8_t g_lastI2cErr = 0;		// last gyro-read I2C error (0 ok, 1-5 endTransmission code, 9 short read)
static uint8_t g_bnoGyroCalib = 0;		// 0-3: gyroscope calibration level
static uint32_t g_lastBnoReadMs = 0;	// track last successful read
static uint16_t g_bnoReadFailures = 0;	// consecutive read failures
static bool g_headingHoldActive = false;
static float g_headingTargetDeg = 0.0f; // 0..360
// Standing trim (command units): the steady yaw correction that keeps the boat
// on course against a constant disturbance (trolling drag, wind, uneven thrust).
// Learned from the corrections actually applied, held while on course.
static float g_headTrim = 0.0f;
static uint32_t g_headLastMs = 0;

// Heading estimation state (updated once per loop by updateHeading())
static float g_gyroHeadingDeg = 0.0f;	   // Our integrated gyro heading
static uint32_t g_lastGyroIntegrateMs = 0; // Last time we integrated gyro
static bool g_fusionAligned = false;	   // Gyro heading snapped to GPS course once
static uint8_t g_headingSrc = HSRC_NONE;   // Current heading source
static float g_curHeadingDeg = 0.0f;	   // Cached heading for this loop
static bool g_curHeadingValid = false;	   // Cached heading validity
static float g_lastGyroRateZ = 0.0f;	   // deg/s, for derivative-on-measurement
static bool g_gyroRateValid = false;

// PID term capture for telemetry
static float g_pidP = 0.0f, g_pidI = 0.0f, g_pidD = 0.0f, g_pidOut = 0.0f;

// Telemetry auto-stream (TELEM STREAM <ms>; 0 = off, RAM-only, off at boot)
static uint16_t g_streamIntervalMs = 0;
static uint32_t g_lastStreamMs = 0;

// Telemetry: last commanded motor values (signed command domain and microseconds)
static int16_t g_lastCmdL = 0;
static int16_t g_lastCmdR = 0;
static uint16_t g_lastUsL = 1500;
static uint16_t g_lastUsR = 1500;

// disarm moved early to avoid any forward-decl issues

static float normalizeAngleDeg(float a)
{
	while (a >= 360.0f)
		a -= 360.0f;
	while (a < 0.0f)
		a += 360.0f;
	return a;
}

static float shortestDiffDeg(float target, float current)
{
	float diff = normalizeAngleDeg(target) - normalizeAngleDeg(current);
	if (diff > 180.0f)
		diff -= 360.0f;
	if (diff < -180.0f)
		diff += 360.0f;
	return diff;
}

static bool bnoBeginAuto()
{
	if (g_bno.begin())
	{
		g_bnoAddr = 0x28;
		return true;
	}
	Adafruit_BNO055 alt(55, 0x29);
	if (alt.begin())
	{
		g_bno = alt;
		g_bnoAddr = 0x29;
		return true;
	}
	return false;
}

// BNO055 always runs IMUPLUS (gyro+accel fusion, magnetometer unused).
// The magnetometer is too disturbed by motor current to be trusted; absolute
// reference comes from external GPS course instead (FUSION mode).
static void bnoConfigure()
{
	g_bno.setMode(OPERATION_MODE_IMUPLUS);
	delay(25); // Mode switch settling time
	g_bno.setExtCrystalUse(true);
	delay(10);
	g_lastGyroIntegrateMs = millis();
}

static void checkBnoCalibration()
{
	if (!g_bnoOk)
		return;
	uint8_t sys, gyro, accel, mag;
	g_bno.getCalibration(&sys, &gyro, &accel, &mag);
	g_bnoGyroCalib = gyro; // Only the gyro matters in IMUPLUS-based heading
}

// Deferred BNO055 bring-up. Called from the main loop the first time heading is
// actually needed (armed + feature enabled), never from setup(), so a sensor that
// locks the I2C bus can never stall boot or the serial link while disarmed.
// One attempt only: a sensor that later dies is never automatically re-initialized
// (Adafruit begin() contains an unbounded wait that can hang the firmware on a
// wedged chip) - the firmware degrades to the GPS heading source instead.
// HEAD RESET explicitly re-arms this attempt.
static void initBnoIfNeeded()
{
	if (g_bnoInitAttempted)
		return;
	g_bnoInitAttempted = true;
	g_bnoOk = bnoBeginAuto();
	if (g_bnoOk)
	{
		bnoConfigure();
		checkBnoCalibration();
		g_lastGyroIntegrateMs = millis();
	}
}

// Read raw gyro Z rate for our own integration (degrees/second).
// Reads the BNO055 GYR_DATA_Z registers directly over Wire instead of going
// through the Adafruit getVector() chain: this runs every 20 ms loop while
// armed, and the shallow call depth matters on the Uno's small stack.
static bool readGyroRateZ(float &rateOut)
{
	if (!g_bnoOk)
		return false;
	Wire.beginTransmission(g_bnoAddr);
	Wire.write(0x18); // GYR_DATA_Z_LSB (page 0)
	uint8_t err = Wire.endTransmission(false);
	if (err != 0)
	{
		g_lastI2cErr = err; // 2/3 = NACK, 5 = bus timeout (clock stretch too long)
		return false;
	}
	if (Wire.requestFrom(g_bnoAddr, (uint8_t)2) != 2)
	{
		g_lastI2cErr = 9; // short read
		return false;
	}
	g_lastI2cErr = 0;
	int16_t raw = (int16_t)(Wire.read() | (Wire.read() << 8));
	rateOut = raw / 16.0f; // 16 LSB per deg/s (dps units)
	return true;
}

// Update the heading estimate. Called once per 20 ms loop so gyro integration
// stays continuous in every mode (heading stays usable when hold is engaged later).
// Sources by heading_mode: 0 = FUSION (gyro corrected toward external GPS course),
// 1 = GYRO (integration only, drifts 1-2 deg/min), 2 = GPS (raw external heading).
// The magnetometer is never used.
// imuAllowed=false (disarmed) restricts to the GPS-only path: no BNO055 I2C
// traffic at all, but the external GPS heading still feeds telemetry so the
// app's compass dial works on the bench.
static void updateHeading(bool imuAllowed)
{
	uint32_t now = millis();
	uint8_t headMode = ConfigStore::headingMode();
	bool gpsFresh = g_extHeadingActive && (now - g_lastExtHeadingMs < ConfigStore::hdgExtTimeoutMs());
	if (g_extHeadingActive && !gpsFresh)
	{
		g_extHeadingActive = false;
		Serial.println(F("WARN gps_lost"));
	}

	g_gyroRateValid = false;

	// Raw-GPS source: explicit mode 2, BNO055 dead/absent, or IMU not allowed (disarmed)
	if (headMode == 2 || !g_bnoOk || !imuAllowed)
	{
		if (gpsFresh)
		{
			g_headingSrc = HSRC_GPS;
			g_curHeadingDeg = g_extHeadingDeg;
			g_curHeadingValid = true;
		}
		else
		{
			g_headingSrc = HSRC_NONE;
			g_curHeadingValid = false;
		}
		return;
	}

	// Gyro-based path (modes 0 and 1)
	static uint32_t lastCalCheck = 0;
	if (now - lastCalCheck > 5000)
	{
		checkBnoCalibration();
		lastCalCheck = now;
	}

	float gyroRateZ = 0.0f;
	if (!readGyroRateZ(gyroRateZ))
	{
		g_bnoReadFailures++;
		if (g_bnoReadFailures > 100) // ~2 s of continuous failures at the 20 ms loop
		{
			// Sensor is gone: mark it dead and degrade to the GPS source. Never
			// auto-reinit here - Adafruit begin() can hang forever on a wedged
			// chip. HEAD RESET re-arms the deferred init explicitly.
			g_bnoOk = false;
			Serial.println(F("WARN bno_dead"));
		}
		// Gyro read failed this cycle; fall back to raw GPS if available
		if (gpsFresh)
		{
			g_headingSrc = HSRC_GPS;
			g_curHeadingDeg = g_extHeadingDeg;
			g_curHeadingValid = true;
		}
		else
		{
			g_headingSrc = HSRC_NONE;
			g_curHeadingValid = false;
		}
		return;
	}
	g_lastGyroRateZ = gyroRateZ;
	g_gyroRateValid = true;

	uint32_t dtMs = now - g_lastGyroIntegrateMs;
	if (dtMs > 500)
		dtMs = 20; // Clamp if too long (first call or stall)
	g_lastGyroIntegrateMs = now;
	g_gyroHeadingDeg = normalizeAngleDeg(g_gyroHeadingDeg + gyroRateZ * (dtMs / 1000.0f));

	if (headMode == 0 && gpsFresh)
	{
		if (!g_fusionAligned)
		{
			// First GPS fix: snap gyro heading onto the GPS course. Shift the hold
			// target by the same delta so heading error (and motors) don't jump.
			float delta = shortestDiffDeg(g_extHeadingDeg, g_gyroHeadingDeg);
			g_gyroHeadingDeg = normalizeAngleDeg(g_gyroHeadingDeg + delta);
			if (g_headingHoldActive)
				g_headingTargetDeg = normalizeAngleDeg(g_headingTargetDeg + delta);
			g_fusionAligned = true;
		}
		else if (g_extNewSample)
		{
			// A GPS course is a track over the last few metres, so it is a valid
			// heading reference only while the boat runs straight. After a
			// correction it must run on for a while before GPS can see the new
			// course, so require several consecutive samples with almost no gyro
			// heading change before blending. Lake data 2026-12-20: blending a
			// stale course during a turn dragged the estimate back.
			static float gyroAtGps = 0.0f;
			static uint8_t straightSamples = 0;
			if (fabsf(shortestDiffDeg(g_gyroHeadingDeg, gyroAtGps)) < 3.0f)
			{
				if (straightSamples < 250)
					straightSamples++;
			}
			else
			{
				straightSamples = 0;
			}
			if (straightSamples >= 5)
				g_gyroHeadingDeg = normalizeAngleDeg(
					g_gyroHeadingDeg + shortestDiffDeg(g_extHeadingDeg, g_gyroHeadingDeg) * ConfigStore::hdgGpsBlend());
			gyroAtGps = g_gyroHeadingDeg;
		}
		g_extNewSample = false;
		g_headingSrc = HSRC_FUSION;
	}
	else
	{
		g_headingSrc = HSRC_GYRO;
	}

	g_bnoReadFailures = 0;
	g_lastBnoReadMs = now;
	g_curHeadingDeg = g_gyroHeadingDeg;
	g_curHeadingValid = true;
}

// Latest heading computed by updateHeading() this loop.
static bool readHeadingDeg(float &headingOut)
{
	if (!g_curHeadingValid)
		return false;
	headingOut = g_curHeadingDeg;
	return true;
}

static inline float cfgHeadKp() { return ConfigStore::headKp(); }
static inline float cfgHeadKi() { return ConfigStore::headKi(); }
static inline float cfgHeadKd() { return ConfigStore::headKd(); }
static inline float cfgHeadCmdMax() { return ConfigStore::headCmdMax(); }
static inline float cfgHeadingDeadband() { return ConfigStore::headingDeadbandDeg(); }
static inline uint16_t cfgSpeedZeroThresh() { return (uint16_t)ConfigStore::speedZeroThresh(); }
static inline float cfgSpeedHighFrac() { return ConfigStore::speedHighFrac(); }
static inline int16_t cfgSpinCmdMin() { return ConfigStore::spinCmdMin(); }
static inline int16_t cfgSpinCmdMax() { return ConfigStore::spinCmdMax(); }

// Derivative state for the raw-GPS (no gyro) case: heading is a ~1 Hz staircase,
// so d is computed only when a new sample arrives and low-pass filtered.
static float g_dFilt = 0.0f;
static float g_dPrevSampleErr = 0.0f;
static uint32_t g_dPrevSampleMs = 0;

// P and D terms of the heading controller, in command units. The standing trim
// (the former integral term) is handled by the caller.
static float headingPdStep(float errDeg)
{
	// Derivative on measurement: the gyro rate is smooth at 50 Hz and immune to
	// target steps and to the stepwise external GPS heading. d(err)/dt = -d(heading)/dt.
	float d;
	if (g_gyroRateValid)
	{
		d = -g_lastGyroRateZ;
	}
	else
	{
		if (g_extNewSample)
		{
			uint32_t nowMs = millis();
			if (g_dPrevSampleMs != 0)
			{
				float dts = (nowMs - g_dPrevSampleMs) / 1000.0f;
				if (dts > 0.05f)
				{
					float dErr = errDeg - g_dPrevSampleErr;
					if (dErr > 180.0f)
						dErr -= 360.0f;
					else if (dErr < -180.0f)
						dErr += 360.0f;
					float dRaw = dErr / dts;
					g_dFilt += 0.3f * (dRaw - g_dFilt);
				}
			}
			g_dPrevSampleErr = errDeg;
			g_dPrevSampleMs = nowMs;
			g_extNewSample = false;
		}
		d = g_dFilt;
	}
	g_pidP = cfgHeadKp() * errDeg;
	g_pidD = cfgHeadKd() * d;
	return g_pidP + g_pidD;
}

// Last outputs applied while holding; reused to freeze the motors (boat keeps
// going roughly straight) when every heading source is lost mid-hold.
static int16_t g_frozenL = 0, g_frozenR = 0;
static bool g_holdSourceLost = false;

static void applyHeadingHoldIfNeeded(int16_t &cmdL, int16_t &cmdR)
{
	if (!g_headingHoldActive)
		return;
	float heading;
	if (!readHeadingDeg(heading))
	{
		// No heading source at all: freeze last applied outputs and wait for one to return
		if (!g_holdSourceLost)
		{
			g_holdSourceLost = true;
			Serial.println(F("WARN hdg_lost"));
		}
		cmdL = g_frozenL;
		cmdR = g_frozenR;
		return;
	}
	if (g_holdSourceLost)
	{
		g_holdSourceLost = false;
		g_headLastMs = 0; // avoid a dt spike across the gap
		Serial.println(F("INFO hdg_ok"));
	}
	float err = shortestDiffDeg(g_headingTargetDeg, heading);
	float aerr = fabsf(err);

	uint32_t nowMs = millis();
	float dt = (g_headLastMs == 0) ? 0.02f : (nowMs - g_headLastMs) / 1000.0f;
	g_headLastMs = nowMs;

	// Evaluate current output magnitude before deciding actions
	int16_t avgMag = (abs(cmdL) + abs(cmdR)) / 2;
	float frac = avgMag / 1000.0f;

	bool moving = avgMag > (int16_t)cfgSpeedZeroThresh();
	float cmdMax = cfgHeadCmdMax();
	float db = cfgHeadingDeadband();
	// Hysteresis: a correction starts when the error leaves the deadband and runs
	// until the boat is back within half of it, so it ends near the middle of the
	// band instead of parking (and chattering) at its edge.
	static bool correcting = false;
	if (aerr > db)
		correcting = true;
	else if (aerr < db * 0.5f)
		correcting = false;
	// corr = the active correction on top of the standing trim.
	float corr = headingPdStep(err); // also keeps the derivative state current
	if (!correcting)
	{
		// On course: P and D go quiet, only the standing trim keeps acting.
		corr = 0.0f;
	}
	else
	{
		// Decisive corrections: outside the deadband a weak nudge just prolongs
		// the error, so enforce a minimum authority; the gyro D-term brakes the
		// turn. Not on raw GPS heading, which lags (and can be held by the
		// receiver at low speed) - a forced push there overshoots badly.
		float minCorr = (g_headingSrc == HSRC_GPS) ? 0.0f : (float)ConfigStore::hdgMinCorr();
		if (fabsf(corr) < minCorr)
			corr = ((corr != 0.0f ? corr : err) > 0.0f) ? minCorr : -minCorr;

		// Learn the standing trim from the corrections actually needed: when they
		// keep coming from the same side (trolling, wind), their running sum is
		// the missing steady offset. head_ki is the learning rate in 1/s. Learn
		// only while actually outside the deadband (so the step shrinks as the
		// trim gets close and it converges instead of hunting), under way, and
		// holding rather than making a big turn or spinning in place.
		if (moving && aerr > db && aerr < 20.0f)
		{
			g_headTrim += corr * cfgHeadKi() * (dt > 0.2f ? 0.2f : dt);
			if (g_headTrim > cmdMax)
				g_headTrim = cmdMax;
			else if (g_headTrim < -cmdMax)
				g_headTrim = -cmdMax;
		}
	}
	float yawF = corr + g_headTrim;
	if (yawF > cmdMax)
		yawF = cmdMax;
	else if (yawF < -cmdMax)
		yawF = -cmdMax;
	g_pidI = g_headTrim;
	g_pidOut = yawF;
	int16_t yawCmd = (int16_t)yawF;

	if (!moving)
	{
		// Stationary: spin in place toward the target, only while off course
		// (the trim is meaningless without way on).
		if (corr != 0.0f)
		{
			int16_t spinMag = abs((int16_t)corr);
			if (spinMag < cfgSpinCmdMin())
				spinMag = cfgSpinCmdMin();
			if (spinMag > cfgSpinCmdMax())
				spinMag = cfgSpinCmdMax();
			if (corr > 0.0f)
			{
				cmdL = spinMag;
				cmdR = -spinMag;
			}
			else
			{
				cmdL = -spinMag;
				cmdR = spinMag;
			}
		}
	}
	else if (frac >= cfgSpeedHighFrac())
	{
		int16_t reduce = abs(yawCmd);
		if (reduce > 800)
			reduce = 800;
		if (yawCmd > 0)
		{
			cmdR -= reduce;
		}
		else
		{
			cmdL -= reduce;
		}
	}
	else
	{
		cmdL += yawCmd;
		cmdR -= yawCmd;
	}

	if (cmdL > 1000)
		cmdL = 1000;
	else if (cmdL < -1000)
		cmdL = -1000;
	if (cmdR > 1000)
		cmdR = 1000;
	else if (cmdR < -1000)
		cmdR = -1000;
	g_frozenL = cmdL;
	g_frozenR = cmdR;
}
// End heading-hold section

// Tuning
// Replaced fixed constants with ConfigStore-backed inline accessors
static inline int16_t cfgDeadCenter() { return ConfigStore::deadCenter(); }
static inline uint16_t cfgStaleTimeoutMs() { return ConfigStore::staleTimeoutMs(); }
static inline int16_t cfgAirGainPerCycle() { return ConfigStore::airGainPerCycle(); }

// ESC control
Servo escL, escR;

static RcInputs readRc()
{
	RcInputs r{};
	r.usYaw = getPulseWidthUs(0);
	r.usThr = getPulseWidthUs(1);
	r.usBtnNorm = getPulseWidthUs(2);
	r.usBtnAir = getPulseWidthUs(3);
	r.usBtnHold = getPulseWidthUs(4);

	r.yaw = applyDeadband(mapUsToSigned1000(r.usYaw), cfgDeadCenter());
	r.thr = applyDeadband(mapUsToSigned1000(r.usThr), cfgDeadCenter());
	r.btnNormal = r.usBtnNorm > 1500;
	r.btnAir = r.usBtnAir > 1500;
	r.btnHold = r.usBtnHold > 1500;

	// Validity: require yaw/throttle pulses to be fresh; ignore buttons for validity
	bool fresh = true;
	if (getSinceUpdateUs(0) > (uint32_t)cfgStaleTimeoutMs() * 1000UL)
		fresh = false; // yaw
	if (getSinceUpdateUs(1) > (uint32_t)cfgStaleTimeoutMs() * 1000UL)
		fresh = false; // thr

	// Stuck-signal heuristic (runtime enabled via failsafeStuckThr config flag)
	{
		static uint16_t lastThrUs = 0, lastYawUs = 0;
		static uint16_t thrStable = 0, yawStable = 0;
		if (lastThrUs == 0)
			lastThrUs = r.usThr;
		if (lastYawUs == 0)
			lastYawUs = r.usYaw;
		uint16_t stuckDelta = (uint16_t)ConfigStore::stuckDeltaUs();
		uint16_t stuckCycles = (uint16_t)ConfigStore::stuckCycles();
		if ((uint16_t)abs((int)r.usThr - (int)lastThrUs) <= stuckDelta)
		{
			if (thrStable < 0xFFFF)
				thrStable++;
		}
		else
		{
			thrStable = 0;
		}
		if ((uint16_t)abs((int)r.usYaw - (int)lastYawUs) <= stuckDelta)
		{
			if (yawStable < 0xFFFF)
				yawStable++;
		}
		else
		{
			yawStable = 0;
		}
		lastThrUs = r.usThr;
		lastYawUs = r.usYaw;
		if (ConfigStore::failsafeStuckThr() && thrStable >= stuckCycles && yawStable >= stuckCycles)
			g_holdFailsafe = true;
		else
			g_holdFailsafe = false;
	}
	r.valid = fresh;
	return r;
}

static void mixDifferential(int16_t thr, int16_t yaw, int16_t &outL, int16_t &outR)
{
	// Simple differential thrust
	long left = (long)thr + (long)yaw;
	long right = (long)thr - (long)yaw;
	if (left > 1000)
		left = 1000;
	else if (left < -1000)
		left = -1000;
	if (right > 1000)
		right = 1000;
	else if (right < -1000)
		right = -1000;
	outL = (int16_t)left;
	outR = (int16_t)right;
}

static void updateAirSetpoints(int16_t inputThr, int16_t inputYaw)
{
	// Incremental adjustment proportional to stick deflection
	int16_t gain = cfgAirGainPerCycle();
	int32_t stepThr = ((int32_t)inputThr * gain) / 1000;
	int32_t stepYaw = ((int32_t)inputYaw * gain) / 1000;

	int32_t newThr = (int32_t)g_airThrSet + stepThr;
	int32_t newYaw = (int32_t)g_airYawSet + stepYaw;

	if (newThr > 1000)
		newThr = 1000;
	else if (newThr < -1000)
		newThr = -1000;
	if (newYaw > 1000)
		newYaw = 1000;
	else if (newYaw < -1000)
		newYaw = -1000;

	g_airThrSet = (int16_t)newThr;
	g_airYawSet = (int16_t)newYaw;
}

static void writeEscOutputsUs(uint16_t usL, uint16_t usR)
{
	escL.writeMicroseconds(usL);
	escR.writeMicroseconds(usR);
}

// ========= Setup & loop =========
// ---- Serial command parser (minimal skeleton) ----
// Line buffer (small to save RAM). Commands terminated by \n or \r.
static char g_lineBuf[64];
static uint8_t g_lineLen = 0;

// Case-insensitive compare (ASCII); returns 0 if equal.
static int icmp(const char *a, const char *b)
{
	while (*a && *b)
	{
		char ca = *a;
		char cb = *b;
		if (ca >= 'A' && ca <= 'Z')
			ca += 32;
		if (cb >= 'A' && cb <= 'Z')
			cb += 32;
		if (ca != cb)
			return (int)(uint8_t)ca - (int)(uint8_t)cb;
		++a;
		++b;
	}
	return (int)(uint8_t)*a - (int)(uint8_t)*b;
}

// Skip leading spaces; return pointer to first token; also null-terminate after token.
static char *nextToken(char *&cursor)
{
	if (!cursor)
		return nullptr;
	while (*cursor == ' ' || *cursor == '\t')
		++cursor;
	if (*cursor == 0)
		return nullptr;
	char *start = cursor;
	while (*cursor && *cursor != ' ' && *cursor != '\t')
		++cursor;
	if (*cursor)
	{
		*cursor = 0;
		++cursor;
	}
	return start;
}

static void replyOk() { Serial.println(F("OK")); }
static void replyErr(const __FlashStringHelper *msg)
{
	Serial.print(F("ERR: "));
	Serial.println(msg);
}

static void printModeName()
{
	switch (g_mode)
	{
	case MODE_DISARMED:
		Serial.print(F("DIS"));
		break;
	case MODE_NORMAL:
		Serial.print(F("NRM"));
		break;
	case MODE_AIR:
		Serial.print(F("AIR"));
		break;
	case MODE_HEADING:
		Serial.print(F("HDG"));
		break;
	case MODE_EXT:
		Serial.print(F("EXT"));
		break;
	default:
		Serial.print(F("?"));
		break;
	}
}

static void noteExtHeading(float deg)
{
	if (!g_extHeadingActive)
		Serial.println(F("INFO gps_ok"));
	g_extHeadingDeg = normalizeAngleDeg(deg);
	g_lastExtHeadingMs = millis();
	g_extHeadingActive = true;
	g_extNewSample = true;
}

static void disableExtHeading()
{
	g_extHeadingActive = false;
	g_extNewSample = false;
}

// Shared body of HDGEXT <deg> and HEAD EXT <deg>. Negative value disables.
static void cmdExtHeading(char *val)
{
	if (!val)
	{
		replyErr(F("need deg"));
		return;
	}
	char *endp = nullptr;
	double deg = strtod(val, &endp);
	if (endp == val || (*endp != 0))
	{
		replyErr(F("bad number"));
		return;
	}
	if (deg < 0.0)
		disableExtHeading();
	else
		noteExtHeading((float)deg);
	replyOk();
}

static void cmdHelp()
{
	Serial.println(F("Commands:"));
	Serial.println(F("  HELP - list commands"));
	Serial.println(F("  VERSION - firmware/api version & git hash"));
	Serial.println(F("  CFG LIST - list all config params"));
	Serial.println(F("  CFG GET <name> - read one param"));
	Serial.println(F("  CFG META <name|ALL|JSON> - parameter schema/constraints"));
	Serial.println(F("  CFG SET <name> <val> - set param (auto-save)"));
	Serial.println(F("  CFG RESET - restore factory defaults"));
	Serial.println(F("  CFG SAVE - force EEPROM save"));
	Serial.println(F("  TELEM STATUS - system status"));
	Serial.println(F("  TELEM RC - raw + mapped RC inputs"));
	Serial.println(F("  TELEM MOTORS - last motor commands"));
	Serial.println(F("  TELEM HEADING - current/target/error"));
	Serial.println(F("  TELEM ALL - combined snapshot"));
	Serial.println(F("  TELEM STREAM <ms> - auto HDG line every <ms> (0=off)"));
	Serial.println(F("  HEAD ON - enable heading hold (capture current)"));
	Serial.println(F("  HEAD OFF - disable heading hold"));
	Serial.println(F("  HEAD SET <deg> - set target to value"));
	Serial.println(F("  HEAD TARGET - report current target"));
	Serial.println(F("  HEAD RESET - force gyro sensor reset"));
	Serial.println(F("  HEAD SRC - report heading source"));
	Serial.println(F("  HDGEXT <deg> - external GPS heading (<0 disables)"));
	Serial.println(F("  HEAD INT - switch back to internal heading"));
	Serial.println(F("  EXT <L> <R> - API motor control (-1..1)"));
	Serial.println(F("  RESET - disarm and neutral outputs"));
}

static void cmdCfgList()
{
	ConfigStore::list(Serial); // prints in format name=value (one per line)
}

static void cmdCfgGet(char *name)
{
	if (!name)
	{
		replyErr(F("missing name"));
		return;
	}
	float v;
	if (ConfigStore::get(name, v))
	{
		Serial.print(F("CFG "));
		Serial.print(name);
		Serial.print(F("="));
		Serial.println(v, 4);
		return;
	}
	replyErr(F("no such param"));
}

static void cmdCfgSet(char *name, char *valTok)
{
	if (!name || !valTok)
	{
		replyErr(F("usage SET <name> <val>"));
		return;
	}
	// Confirm parameter exists first
	float cur;
	if (!ConfigStore::get(name, cur))
	{
		replyErr(F("no such param"));
		return;
	}
	char *endp = nullptr;
	double nv = strtod(valTok, &endp);
	if (endp == valTok || (*endp != 0))
	{
		replyErr(F("bad number"));
		return;
	}
	// set() reports whether the value CHANGED; the parameter's existence was
	// already validated above. Writing a value that is already stored is a
	// successful no-op, not an error - reporting it as one made the app's
	// bank-apply raise spurious "Set Failed" alerts. Echo the value actually
	// stored, i.e. after clamping and step quantization.
	(void)ConfigStore::set(name, (float)nv);
	float stored = (float)nv;
	(void)ConfigStore::get(name, stored);
	Serial.print(F("OK "));
	Serial.print(name);
	Serial.print(F("="));
	Serial.println(stored, 4);
}

static void cmdCfgReset()
{
	ConfigStore::resetDefaults();
	replyOk();
}

static void cmdCfgSave()
{
	if (ConfigStore::save())
		replyOk();
	else
		replyErr(F("save failed"));
}

static void disarm()
{
	g_armed = false;
	g_mode = MODE_DISARMED;
	g_airYawSet = 0;
	g_airThrSet = 0;
	g_airManualOverride = false;
	writeEscOutputsUs(1500, 1500);
	g_headingHoldActive = false;
	g_headingModeSpeed = 0;
	g_lastCmdL = 0;
	g_lastCmdR = 0;
	g_lastUsL = 1500;
	g_lastUsR = 1500;
}

static void processLine(char *line)
{
	char *cursor = line;
	char *tok = nextToken(cursor);
	if (!tok)
		return;
	if (icmp(tok, "HELP") == 0)
	{
		cmdHelp();
		return;
	}
	if (icmp(tok, "VERSION") == 0)
	{
		Serial.print(F("VERSION api="));
		Serial.print(F(KC1_API_VERSION));
		Serial.print(F(" git="));
		Serial.print(F(KC1_GIT_HASH));
		Serial.print(F(" build="));
		Serial.print(F(KC1_BUILD_DATE));
		Serial.print(F("T"));
		Serial.print(F(KC1_BUILD_TIME));
		Serial.println();
		return;
	}
	if (icmp(tok, "CFG") == 0)
	{
		char *sub = nextToken(cursor);
		if (!sub)
		{
			replyErr(F("CFG missing sub"));
			return;
		}
		if (icmp(sub, "META") == 0)
		{
			char *pname = nextToken(cursor);
			if (!pname)
			{
				replyErr(F("usage META <name|ALL>"));
				return;
			}
			if (icmp(pname, "JSON") == 0)
			{
				ConfigStore::metaJson(Serial);
				return;
			}
			if (icmp(pname, "ALL") == 0)
			{
				ConfigStore::metaAll(Serial);
				return;
			}
			if (!ConfigStore::metaOne(Serial, pname))
				replyErr(F("no such param"));
			return;
		}
		if (icmp(sub, "LIST") == 0)
		{
			cmdCfgList();
			return;
		}
		if (icmp(sub, "GET") == 0)
		{
			char *pname = nextToken(cursor);
			cmdCfgGet(pname);
			return;
		}
		if (icmp(sub, "SET") == 0)
		{
			char *pname = nextToken(cursor);
			char *pval = nextToken(cursor);
			cmdCfgSet(pname, pval);
			return;
		}
		if (icmp(sub, "RESET") == 0)
		{
			cmdCfgReset();
			return;
		}
		if (icmp(sub, "SAVE") == 0)
		{
			cmdCfgSave();
			return;
		}
		replyErr(F("bad CFG sub"));
		return;
	}
	if (icmp(tok, "TELEM") == 0)
	{
		char *sub = nextToken(cursor);
		if (!sub)
		{
			replyErr(F("TELEM missing sub"));
			return;
		}
		if (icmp(sub, "STATUS") == 0)
		{
			// Emit one line with key=value pairs
			Serial.print(F("STATUS mode="));
			printModeName();
			Serial.print(F(" armed="));
			Serial.print(g_armed ? 1 : 0);
			Serial.print(F(" bno="));
			Serial.print(g_bnoOk ? 1 : 0);
			Serial.print(F(" fsHold="));
			Serial.print(g_holdFailsafe ? 1 : 0);
			Serial.print(F(" cmdL="));
			Serial.print(g_lastCmdL);
			Serial.print(F(" cmdR="));
			Serial.print(g_lastCmdR);
			Serial.print(F(" usL="));
			Serial.print(g_lastUsL);
			Serial.print(F(" usR="));
			Serial.print(g_lastUsR);
			Serial.println();
			return;
		}
		if (icmp(sub, "RC") == 0)
		{
			// Snapshot RC values (raw pulses + mapped)
			RcInputs rc = readRc();
			Serial.print(F("RC yawUs="));
			Serial.print(rc.usYaw);
			Serial.print(F(" thrUs="));
			Serial.print(rc.usThr);
			Serial.print(F(" nUs="));
			Serial.print(rc.usBtnNorm);
			Serial.print(F(" aUs="));
			Serial.print(rc.usBtnAir);
			Serial.print(F(" hUs="));
			Serial.print(rc.usBtnHold);
			Serial.print(F(" yaw="));
			Serial.print(rc.yaw);
			Serial.print(F(" thr="));
			Serial.print(rc.thr);
			Serial.print(F(" valid="));
			Serial.print(rc.valid ? 1 : 0);
			Serial.println();
			return;
		}
		if (icmp(sub, "MOTORS") == 0)
		{
			Serial.print(F("MOTORS cmdL="));
			Serial.print(g_lastCmdL);
			Serial.print(F(" cmdR="));
			Serial.print(g_lastCmdR);
			Serial.print(F(" usL="));
			Serial.print(g_lastUsL);
			Serial.print(F(" usR="));
			Serial.print(g_lastUsR);
			Serial.println();
			return;
		}
		if (icmp(sub, "HEADING") == 0)
		{
			Serial.print(F("HEADING src="));
			Serial.print(g_headingSrc);
			Serial.print(F(" bno="));
			Serial.print(g_bnoOk ? 1 : 0);
			Serial.print(F(" gyro="));
			Serial.print(g_bnoGyroCalib);
			Serial.print(F(" ext="));
			Serial.print(g_extHeadingActive ? 1 : 0);
			Serial.print(F(" age="));
			Serial.print(g_lastExtHeadingMs ? (long)(millis() - g_lastExtHeadingMs) : -1L);
			Serial.print(F(" fails="));
			Serial.print(g_bnoReadFailures);
			Serial.print(F(" i2cerr="));
			Serial.print(g_lastI2cErr);
			float curH;
			bool haveH = readHeadingDeg(curH);
			if (haveH)
			{
				Serial.print(F(" cur="));
				Serial.print(curH, 2);
			}
			Serial.print(F(" hold="));
			Serial.print(g_headingHoldActive ? 1 : 0);
			if (g_headingHoldActive && haveH)
			{
				float err = shortestDiffDeg(g_headingTargetDeg, curH);
				Serial.print(F(" tgt="));
				Serial.print(g_headingTargetDeg, 2);
				Serial.print(F(" err="));
				Serial.print(err, 2);
				Serial.print(F(" p="));
				Serial.print((int)g_pidP);
				Serial.print(F(" i="));
				Serial.print((int)g_pidI);
				Serial.print(F(" d="));
				Serial.print((int)g_pidD);
				Serial.print(F(" y="));
				Serial.print((int)g_pidOut);
			}
			Serial.println();
			return;
		}
		if (icmp(sub, "ALL") == 0)
		{
			RcInputs rc = readRc();
			Serial.print(F("ALL mode="));
			printModeName();
			Serial.print(F(" armed="));
			Serial.print(g_armed ? 1 : 0);
			Serial.print(F(" hold="));
			Serial.print(g_headingHoldActive ? 1 : 0);
			Serial.print(F(" bno="));
			Serial.print(g_bnoOk ? 1 : 0);
			Serial.print(F(" fsHold="));
			Serial.print(g_holdFailsafe ? 1 : 0);
			Serial.print(F(" yawUs="));
			Serial.print(rc.usYaw);
			Serial.print(F(" thrUs="));
			Serial.print(rc.usThr);
			Serial.print(F(" nUs="));
			Serial.print(rc.usBtnNorm);
			Serial.print(F(" aUs="));
			Serial.print(rc.usBtnAir);
			Serial.print(F(" hUs="));
			Serial.print(rc.usBtnHold);
			Serial.print(F(" yaw="));
			Serial.print(rc.yaw);
			Serial.print(F(" thr="));
			Serial.print(rc.thr);
			Serial.print(F(" cmdL="));
			Serial.print(g_lastCmdL);
			Serial.print(F(" cmdR="));
			Serial.print(g_lastCmdR);
			Serial.print(F(" usL="));
			Serial.print(g_lastUsL);
			Serial.print(F(" usR="));
			Serial.print(g_lastUsR);
			float curH;
			if (readHeadingDeg(curH))
			{
				Serial.print(F(" curH="));
				Serial.print(curH, 1);
				if (g_headingHoldActive)
				{
					float err = shortestDiffDeg(g_headingTargetDeg, curH);
					Serial.print(F(" tgtH="));
					Serial.print(g_headingTargetDeg, 1);
					Serial.print(F(" errH="));
					Serial.print(err, 1);
				}
			}
			Serial.println();
			return;
		}
		if (icmp(sub, "STREAM") == 0)
		{
			char *val = nextToken(cursor);
			if (!val)
			{
				replyErr(F("need ms"));
				return;
			}
			long ms = atol(val);
			if (ms <= 0)
			{
				g_streamIntervalMs = 0;
			}
			else
			{
				if (ms < 100)
					ms = 100;
				if (ms > 2000)
					ms = 2000;
				g_streamIntervalMs = (uint16_t)ms;
				g_lastStreamMs = millis();
			}
			replyOk();
			return;
		}
		replyErr(F("bad TELEM sub"));
		return;
	}
	if (icmp(tok, "HEAD") == 0)
	{
		char *sub = nextToken(cursor);
		if (!sub)
		{
			replyErr(F("HEAD missing sub"));
			return;
		}
		if (icmp(sub, "ON") == 0)
		{
			if (!ConfigStore::headingHoldEnabled())
			{
				replyErr(F("feature disabled"));
				return;
			}
			if (!g_armed)
			{
				replyErr(F("not armed"));
				return;
			}
			// Capture existing forward speed when entering heading mode.
			// If coming from AIR, use its latched forward setpoint (positive portion only).
			// If from NORMAL, approximate from last motor commands.
			if (g_mode != MODE_HEADING)
			{
				int16_t baseSpeed = 0;
				if (g_mode == MODE_AIR)
				{
					baseSpeed = g_airThrSet; // already -1000..1000
				}
				else if (g_mode == MODE_NORMAL)
				{
					baseSpeed = (int16_t)((g_lastCmdL + g_lastCmdR) / 2);
				}
				if (baseSpeed < 0)
					baseSpeed = 0;
				if (baseSpeed > 1000)
					baseSpeed = 1000;
				g_headingModeSpeed = baseSpeed;
			}
			float h;
			if (readHeadingDeg(h))
			{
				g_headingTargetDeg = h;
				g_headingHoldActive = true;
				g_headTrim = 0.0f; // each engage re-learns the standing trim
				g_headLastMs = millis();
				g_mode = MODE_HEADING;
				Serial.print(F("HEAD MODE ON tgt="));
				Serial.println(g_headingTargetDeg, 2);
			}
			else
			{
				replyErr(F("no heading"));
			}
			return;
		}
		if (icmp(sub, "OFF") == 0)
		{
			if (g_mode == MODE_HEADING)
			{
				g_headingHoldActive = false;
				g_mode = MODE_NORMAL;	// default return
				g_headingModeSpeed = 0; // zero speed when leaving via command
				replyOk();
			}
			else
			{
				replyErr(F("not in heading"));
			}
			return;
		}
		if (icmp(sub, "SET") == 0)
		{
			char *val = nextToken(cursor);
			if (!val)
			{
				replyErr(F("need deg"));
				return;
			}
			char *endp = nullptr;
			double deg = strtod(val, &endp);
			if (endp == val || (*endp != 0))
			{
				replyErr(F("bad number"));
				return;
			}
			while (deg >= 360.0)
				deg -= 360.0;
			while (deg < 0.0)
				deg += 360.0;
			g_headingTargetDeg = (float)deg;
			// The standing trim is kept: a new target does not change what is
			// dragging the boat off course.
			Serial.print(F("HEAD TARGET="));
			Serial.println(g_headingTargetDeg, 2);
			return;
		}
		if (icmp(sub, "TARGET") == 0)
		{
			Serial.print(F("HEAD TARGET="));
			Serial.println(g_headingTargetDeg, 2);
			return;
		}
		if (icmp(sub, "RESET") == 0)
		{
			// Re-arm the deferred BNO055 init: the sensor is re-detected and
			// configured on the next armed loop (never inline here, and never
			// automatically - see initBnoIfNeeded).
			g_bnoOk = false;
			g_bnoInitAttempted = false;
			g_bnoReadFailures = 0;
			replyOk();
			return;
		}
		if (icmp(sub, "EXT") == 0)
		{
			// HEAD EXT <deg> - provide external GPS heading from phone (negative disables)
			cmdExtHeading(nextToken(cursor));
			return;
		}
		if (icmp(sub, "INT") == 0)
		{
			// HEAD INT - force switch back to internal heading
			disableExtHeading();
			replyOk();
			return;
		}
		if (icmp(sub, "SRC") == 0)
		{
			Serial.print(F("HEADING SRC="));
			Serial.println(g_extHeadingActive ? F("EXTERNAL") : F("INTERNAL"));
			return;
		}
		replyErr(F("bad HEAD sub"));
		return;
	}
	if (icmp(tok, "HDGEXT") == 0)
	{
		// HDGEXT <deg> - external GPS heading from phone (negative disables)
		cmdExtHeading(nextToken(cursor));
		return;
	}
	if (icmp(tok, "EXT") == 0)
	{
		// EXT <left> <right> - set motor values directly (-1.0 to 1.0)
		char *leftTok = nextToken(cursor);
		char *rightTok = nextToken(cursor);
		if (!leftTok || !rightTok)
		{
			replyErr(F("usage EXT <L> <R>"));
			return;
		}
		char *endp = nullptr;
		float leftF = strtod(leftTok, &endp);
		if (endp == leftTok || *endp != 0)
		{
			replyErr(F("bad left"));
			return;
		}
		endp = nullptr;
		float rightF = strtod(rightTok, &endp);
		if (endp == rightTok || *endp != 0)
		{
			replyErr(F("bad right"));
			return;
		}
		// Clamp to -1.0 .. 1.0
		if (leftF < -1.0f)
			leftF = -1.0f;
		if (leftF > 1.0f)
			leftF = 1.0f;
		if (rightF < -1.0f)
			rightF = -1.0f;
		if (rightF > 1.0f)
			rightF = 1.0f;
		// Convert to -1000..1000 command domain
		g_extMotorL = (int16_t)(leftF * 1000.0f);
		g_extMotorR = (int16_t)(rightF * 1000.0f);
		g_lastExtCmdMs = millis();
		// Auto-enter EXT mode if not already
		if (g_mode != MODE_EXT)
		{
			g_mode = MODE_EXT;
			g_armed = true;
		}
		replyOk();
		return;
	}
	if (icmp(tok, "RESET") == 0)
	{
		// Forward declaration for disarm added above if necessary
		disarm();
		replyOk();
		return;
	}
	replyErr(F("unknown"));
}

// Compact periodic heading/PID line for tuning-session logging (TELEM STREAM <ms>).
// ~70 bytes; the phone app records these into its telemetry log.
static void maybeStreamTelem()
{
	if (g_streamIntervalMs == 0)
		return;
	uint32_t now = millis();
	if (now - g_lastStreamMs < g_streamIntervalMs)
		return;
	g_lastStreamMs = now;
	Serial.print(F("HDG s="));
	Serial.print(g_headingSrc);
	Serial.print(F(" h="));
	if (g_curHeadingValid)
		Serial.print(g_curHeadingDeg, 1);
	else
		Serial.print(-1);
	Serial.print(F(" t="));
	Serial.print(g_headingTargetDeg, 1);
	Serial.print(F(" e="));
	Serial.print(g_curHeadingValid ? shortestDiffDeg(g_headingTargetDeg, g_curHeadingDeg) : 0.0f, 1);
	Serial.print(F(" p="));
	Serial.print((int)g_pidP);
	Serial.print(F(" i="));
	Serial.print((int)g_pidI);
	Serial.print(F(" d="));
	Serial.print((int)g_pidD);
	Serial.print(F(" y="));
	Serial.print((int)g_pidOut);
	Serial.print(F(" L="));
	Serial.print(g_lastCmdL);
	Serial.print(F(" R="));
	Serial.println(g_lastCmdR);
}

// Handle command input from USB Serial only
static void handleSerial()
{
	while (Serial.available())
	{
		int c = Serial.read();
		if (c == '\r' || c == '\n')
		{
			g_lineBuf[g_lineLen] = 0;
			if (g_lineLen > 0)
			{
				processLine(g_lineBuf);
			}
			Serial.print(F("> "));
			g_lineLen = 0;
			continue;
		}
		if (c < 32 || c > 126)
			continue; // skip non-printable
		if (g_lineLen < (sizeof(g_lineBuf) - 1))
		{
			g_lineBuf[g_lineLen++] = (char)c;
		}
	}
}

void setup()
{
	// Serial.begin(115200);
	// Serial.begin(57600);
	Serial.begin(9600);
	delay(100);
	Serial.print(F("KC1 - Kayak Controller (Uno) API v"));
	Serial.println(F(KC1_API_VERSION));
	Serial.print(F("> "));
	// Initialize persistent configuration (loads or creates defaults)
	ConfigStore::begin();
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
	Serial.println(F("Config params:"));
	ConfigStore::list(Serial);
#endif

	pinMode(CH1_YAW_PIN, INPUT);
	pinMode(CH2_THR_PIN, INPUT);
	pinMode(CH3_NRM_PIN, INPUT);
	pinMode(CH4_AIR_PIN, INPUT);
	pinMode(CH5_HOLD_PIN, INPUT);

	// Initialize ISR state
	g_lastPortD = PIND;
	g_lastPortB = PINB;
	pcint2Enable();
	pcint0Enable();

	// Attach ESCs at 50Hz (Servo uses Timer1)
	escL.attach(ESC_L_PIN, 1000, 2000);
	escR.attach(ESC_R_PIN, 1000, 2000);
	writeEscOutputsUs(1500, 1500); // disarmed neutral

	// Configure the I2C peripheral, but do NOT talk to the BNO055 here. A sensor
	// that locks the I2C bus (e.g. phantom-powered when running on USB with the
	// battery off) must never be able to hang setup() before the main loop and
	// serial link come up. The BNO is brought up lazily on the first armed loop
	// (initBnoIfNeeded), so the controller always boots and stays responsive while
	// disarmed - which is when it is connected for tuning.
	Wire.begin();
	Wire.setClock(400000); // Use 400kHz I2C for better reliability
	// Bus timeout so a wedged device can never hang the firmware. 25ms, not less:
	// the BNO055 clock-stretches heavily (a known quirk), and a tighter timeout
	// aborts legitimate reads, making a healthy sensor look dead.
	Wire.setWireTimeout(25000, true);
}

static void maybeArmOrSwitchMode(const RcInputs &rc)
{
	// Toggle-based event detection on CH3/CH4/CH5 (>500us change counts as a click)
	static bool init = false;
	static uint16_t lastNormUs = 0, lastAirUs = 0, lastHoldUs = 0;
	const uint16_t TOGGLE_DELTA_US = 500; // strictly >500 requested

	if (!init)
	{
		lastNormUs = rc.usBtnNorm;
		lastAirUs = rc.usBtnAir;
		lastHoldUs = rc.usBtnHold;
		init = true;
		return;
	}

	int normDiff = (int)rc.usBtnNorm - (int)lastNormUs;
	int airDiff = (int)rc.usBtnAir - (int)lastAirUs;
	int holdDiff = (int)rc.usBtnHold - (int)lastHoldUs;
	bool normToggled = (normDiff > (int)TOGGLE_DELTA_US) || (normDiff < -(int)TOGGLE_DELTA_US);
	bool airToggled = (airDiff > (int)TOGGLE_DELTA_US) || (airDiff < -(int)TOGGLE_DELTA_US);
	bool holdToggled = (holdDiff > (int)TOGGLE_DELTA_US) || (holdDiff < -(int)TOGGLE_DELTA_US);

	// Update last seen values for next call
	lastNormUs = rc.usBtnNorm;
	lastAirUs = rc.usBtnAir;
	lastHoldUs = rc.usBtnHold;

	// If multiple toggles in the same cycle, ignore to avoid conflicting actions
	if ((normToggled && airToggled) || (normToggled && holdToggled) || (airToggled && holdToggled))
		return;

	bool sticksCentered = (abs(rc.yaw) == 0 && abs(rc.thr) == 0);

	if (!g_armed)
	{
		if (sticksCentered && (normToggled || airToggled))
		{
			g_mode = airToggled ? MODE_AIR : MODE_NORMAL;
			g_armed = true;
			// Latch current (near zero) setpoints for Air mode
			g_airYawSet = rc.yaw;
			g_airThrSet = rc.thr;
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
			Serial.println(F("ARMED"));
#endif
		}
		return;
	}

	if (airToggled)
	{
		if (g_mode == MODE_AIR)
		{
			// Toggle manual override mode (does NOT reset setpoints)
			g_airManualOverride = !g_airManualOverride;
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
			if (g_airManualOverride)
				Serial.println(F("AIR: manual override ON"));
			else
				Serial.println(F("AIR: cruise resumed"));
#endif
		}
		else
		{
			if (g_mode == MODE_HEADING)
			{
				g_headingHoldActive = false;
				g_headingModeSpeed = 0;
			}
			g_mode = MODE_AIR;
			g_airManualOverride = false; // Start in cruise mode
			// Initialize setpoints from current commands to avoid jump
			g_airYawSet = rc.yaw;
			g_airThrSet = rc.thr;
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
			Serial.println(F("MODE -> AIR"));
#endif
		}
		return;
	}

	if (normToggled)
	{
		if (g_mode != MODE_NORMAL)
		{
			if (g_mode == MODE_HEADING)
			{
				g_headingHoldActive = false;
				g_headingModeSpeed = 0;
			}
			g_mode = MODE_NORMAL;
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
			Serial.println(F("MODE -> NORMAL"));
#endif
		}
		return;
	}

	if (holdToggled)
	{
		if (!ConfigStore::headingHoldEnabled())
			return; // feature disabled
		if (g_mode != MODE_HEADING && g_armed)
		{
			float h;
			if (readHeadingDeg(h))
			{
				g_headingTargetDeg = h;
				g_headTrim = 0.0f; // each engage re-learns the standing trim
				g_headLastMs = millis();
				// Capture existing forward speed when entering heading mode from RC toggle
				int16_t baseSpeed = 0;
				if (g_mode == MODE_AIR)
					baseSpeed = g_airThrSet;
				else if (g_mode == MODE_NORMAL)
					baseSpeed = (int16_t)((g_lastCmdL + g_lastCmdR) / 2);
				if (baseSpeed < 0)
					baseSpeed = 0;
				if (baseSpeed > 1000)
					baseSpeed = 1000;
				g_headingModeSpeed = baseSpeed;
				g_headingHoldActive = true; // active within heading mode
				g_mode = MODE_HEADING;
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
				Serial.print(F("MODE -> HEADING tgt="));
				Serial.println(g_headingTargetDeg);
#endif
			}
			else
			{
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
				Serial.println(F("HEADING MODE FAILED (no heading)"));
#endif
			}
		}
		return;
	}
}

void loop()
{
	static uint32_t nextTickMs = 0;
	static uint8_t invalidCount = 0; // debounce invalid RC

	// Poll serial for incoming command characters
	handleSerial();

	uint32_t nowMs = millis();
	if (nowMs < nextTickMs)
	{
		// Maintain ~20ms cadence
		delay((unsigned long)(nextTickMs - nowMs));
	}
	nextTickMs = millis() + 20; // schedule next

	RcInputs rc = readRc();

	// Heading estimate every loop. Gyro/I2C work only happens while armed: when
	// disarmed (e.g. connected to the app for tuning/bench tests) no BNO055 I2C
	// runs at all so the serial link stays fully responsive, but the GPS-only
	// path still runs so the external heading shows on the app's compass dial.
	// The sensor is brought up on the first armed loop, before hold can engage.
	if (ConfigStore::headingHoldEnabled())
	{
		// heading_mode 2 (GPS raw) never touches the BNO055 at all - usable as a
		// clean "disable the IMU" switch when the sensor is suspect.
		if (g_armed && ConfigStore::headingMode() != 2)
			initBnoIfNeeded();
		updateHeading(g_armed);
	}

	// Failsafe with debounce on invalid RC
	if (!rc.valid)
	{
		if (invalidCount < 3)
			invalidCount++;
		if (invalidCount >= 3)
		{
			if (g_armed)
			{
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
				Serial.println(F("RC STALE -> DISARM"));
#endif
			}
			disarm();
		}
	}
	else
	{
		invalidCount = 0;
		maybeArmOrSwitchMode(rc);
	}

	int16_t cmdL = 0, cmdR = 0; // -1000..1000

	if (!g_armed)
	{
		writeEscOutputsUs(1500, 1500);
		cmdL = 0; // reflect neutral in debug
		cmdR = 0;
		g_lastCmdL = cmdL;
		g_lastCmdR = cmdR;
		g_lastUsL = 1500;
		g_lastUsR = 1500;
	}
	else
	{
		if (g_holdFailsafe)
		{
			// Hold neutral outputs without changing setpoints
			writeEscOutputsUs(1500, 1500);
			cmdL = 0;
			cmdR = 0;
			g_lastCmdL = cmdL;
			g_lastCmdR = cmdR;
			g_lastUsL = 1500;
			g_lastUsR = 1500;
		}
		else
		{
			switch (g_mode)
			{
			case MODE_NORMAL:
			{
				mixDifferential(rc.thr, rc.yaw, cmdL, cmdR);
				break;
			}
			case MODE_AIR:
			{
				// Check if manual override mode is active (toggled by Air button click)
				if (g_airManualOverride)
				{
					// Manual override: add joystick deflection to latched setpoints
					// This allows temporary adjustments while preserving the cruise baseline
					int16_t overrideThr = g_airThrSet + rc.thr;
					int16_t overrideYaw = g_airYawSet + rc.yaw;
					// Clamp to valid range
					if (overrideThr > 1000)
						overrideThr = 1000;
					if (overrideThr < -1000)
						overrideThr = -1000;
					if (overrideYaw > 1000)
						overrideYaw = 1000;
					if (overrideYaw < -1000)
						overrideYaw = -1000;
					mixDifferential(overrideThr, overrideYaw, cmdL, cmdR);
				}
				else
				{
					// Normal cruise mode: latched setpoints with incremental adjustment
					if (g_skipAirUpdateOnce)
					{
						// Skip one update so neutral takes effect immediately
						g_skipAirUpdateOnce = false;
					}
					else
					{
						updateAirSetpoints(rc.thr, rc.yaw);
					}
					mixDifferential(g_airThrSet, g_airYawSet, cmdL, cmdR);
				}
				break;
			}
			case MODE_HEADING:
			{
				// Incremental forward speed adjustment similar to Air mode but one-dimensional and slower
				int16_t gain = ConfigStore::hdgGainPerCycle();
				if (gain < 0)
					gain = 0;
				// rc.thr is -1000..1000 after deadband; treat positive as accelerate, negative as decelerate
				int32_t step = ((int32_t)rc.thr * gain) / 1000; // could be negative
				int32_t newSpeed = (int32_t)g_headingModeSpeed + step;
				if (newSpeed < 0)
					newSpeed = 0;
				if (newSpeed > 1000)
					newSpeed = 1000;
				g_headingModeSpeed = (int16_t)newSpeed;
				cmdL = g_headingModeSpeed;
				cmdR = g_headingModeSpeed;

				// Yaw-based target heading adjustment: when yaw exceeds 80% (800), adjust target
				// by 3 degrees per trigger (initial + every 1 second held)
				static uint32_t lastYawAdjustMs = 0;
				static bool yawWasTriggered = false;
				const int16_t yawThreshold = 800;		// 80% of 1000
				const float headingStepDeg = 3.0f;		// degrees per adjustment
				const uint32_t repeatIntervalMs = 1000; // 1 second repeat rate

				if (abs(rc.yaw) > yawThreshold)
				{
					uint32_t now = millis();
					bool doAdjust = false;

					if (!yawWasTriggered)
					{
						// First trigger - immediate adjustment
						doAdjust = true;
						yawWasTriggered = true;
						lastYawAdjustMs = now;
					}
					else if (now - lastYawAdjustMs >= repeatIntervalMs)
					{
						// Held past repeat interval - another adjustment
						doAdjust = true;
						lastYawAdjustMs = now;
					}

					if (doAdjust)
					{
						// Positive yaw = turn right = increase heading
						// Negative yaw = turn left = decrease heading
						float delta = (rc.yaw > 0) ? headingStepDeg : -headingStepDeg;
						g_headingTargetDeg = normalizeAngleDeg(g_headingTargetDeg + delta);
#if DEBUG_ENABLED && (DEBUG_STYLE == 0)
						Serial.print(F("HDG TGT ADJ -> "));
						Serial.println(g_headingTargetDeg, 1);
#endif
					}
				}
				else
				{
					// Yaw below threshold - reset trigger state
					yawWasTriggered = false;
				}
				break;
			}
			case MODE_EXT:
			{
				// API-controlled motor mode
				// Check watchdog - if no EXT command received recently, zero motors
				if (millis() - g_lastExtCmdMs > EXT_WATCHDOG_MS)
				{
					g_extMotorL = 0;
					g_extMotorR = 0;
				}
				// Use stored motor values directly (already in -1000..1000 range)
				cmdL = g_extMotorL;
				cmdR = g_extMotorR;
				break;
			}
			default:
				cmdL = 0;
				cmdR = 0;
				break;
			}

			// Apply heading-hold correction before expo and reversal
			// Runtime heading hold application
			if (ConfigStore::headingHoldEnabled())
			{
				// In MODE_HEADING we force g_headingHoldActive true; other modes depend on user toggle
				applyHeadingHoldIfNeeded(cmdL, cmdR);
			}

			// Apply output shaping: exponential and optional reversal
			cmdL = applyExpoSigned1000(cmdL, motorExpoL());
			cmdR = applyExpoSigned1000(cmdR, motorExpoR());
			if (reverseLeft())
				cmdL = -cmdL;
			if (reverseRight())
				cmdR = -cmdR;

			// Per-motor start offset & scaling (affects final thrust symmetry). Applied symmetrically.
			// Only apply start offset for small magnitude commands just above zero so motors spin up together.
			uint16_t startL = cfgMotorStartUsL();
			uint16_t startR = cfgMotorStartUsR();
			float scaleL = cfgMotorScaleL();
			float scaleR = cfgMotorScaleR();
			if (scaleL < 0.5f)
				scaleL = 0.5f;
			else if (scaleL > 1.5f)
				scaleL = 1.5f;
			if (scaleR < 0.5f)
				scaleR = 0.5f;
			else if (scaleR > 1.5f)
				scaleR = 1.5f;
			// Region threshold for applying start offset (command domain)
			int16_t startRegion = (int16_t)cfgMotorStartRegion();
			if (startRegion < 0)
				startRegion = 0;
			else if (startRegion > 400)
				startRegion = 400; // clamp reasonable range
			if (cmdL != 0)
			{
				int16_t mag = abs(cmdL);
				long scaled = (long)mag;
				if (mag < startRegion && startL > 0)
					scaled += startL; // add microsecond-equivalent offset in command space approximation
				// Apply scale after offset approximation
				scaled = (long)(scaled * scaleL);
				if (scaled > 1000)
					scaled = 1000;
				cmdL = (cmdL > 0) ? (int16_t)scaled : (int16_t)(-scaled);
			}
			if (cmdR != 0)
			{
				int16_t mag = abs(cmdR);
				long scaled = (long)mag;
				if (mag < startRegion && startR > 0)
					scaled += startR;
				scaled = (long)(scaled * scaleR);
				if (scaled > 1000)
					scaled = 1000;
				cmdR = (cmdR > 0) ? (int16_t)scaled : (int16_t)(-scaled);
			}

			uint16_t usL = mapSigned1000ToUs(cmdL);
			uint16_t usR = mapSigned1000ToUs(cmdR);
			writeEscOutputsUs(usL, usR);
			g_lastCmdL = cmdL;
			g_lastCmdR = cmdR;
			g_lastUsL = usL;
			g_lastUsR = usR;
		}
	}

	maybeStreamTelem();
}
