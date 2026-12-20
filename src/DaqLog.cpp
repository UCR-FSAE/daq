// Glue between the sensors, the fault tracker (faults.h) and the SD logger.
// main.cpp only calls sdLoggerBegin() in setup() and logSensorsToSD() in loop().
#include <Wire.h>
#include "SensorSamples.h"
#include "SensorHealth.h"
#include "SDLogger.h"
#include "LogConfig.h"
#include "faults.h"

#ifndef DAQLOG_SERIAL_STATUS
#define DAQLOG_SERIAL_STATUS 1     // print the 1 Hz status table row on USB Serial (0 = off)
#endif

#if DAQLOG_SERIAL_STATUS
#include "TeensyAdc.h"
// Set when the fault tracker hands us a record, i.e. right after it printed fault-table rows,
// so the next status row re-prints its own header.
static bool faultTablePrinted = false;
#endif

// ---------------------------------------------------------------------------
// Hot-plug probes. Weak so the bench env (src/bench/bench_fakes.cpp) can
// replace them with fake devices.
// ---------------------------------------------------------------------------

// IMU (26E board only, IMU_PROBE_WIRE2=1): ICM-20948 on Wire2 (SDA 25 / SCL 24), WHO_AM_I register 0x00 reads 0xEA,
// address 0x69 (AD0 high) or 0x68 (same as WILL/IMU). Probe only; once WILL/IMU is
// merged, imuProbe() should call IMU::begin() and imuPoll() IMU::update() + fill imuSample.
// IMU_PROBE_WIRE2: 1 = probe the IMU on Wire2 pins 24/25 (26E board).
// 0 (default) = never touch Wire2, imu reports ABSENT. On the 27E Rev1 the IMU's SDA/SCL
// aren't routed to the Teensy (only INT -> pin 5), and pins 24/25 are SHOCK_1/SHOCK_2:
// starting Wire2 there turns on the I2C pull-ups and the shocks read ~4095.
#ifndef IMU_PROBE_WIRE2
#define IMU_PROBE_WIRE2 0
#endif
#if IMU_PROBE_WIRE2
static bool readWhoAmI(uint8_t addr, uint8_t& v) {
    Wire2.beginTransmission(addr);
    Wire2.write((uint8_t)0x00);
    if (Wire2.endTransmission(false) != 0) return false;
    if (Wire2.requestFrom(addr, (uint8_t)1) != 1) return false;
    v = Wire2.read();
    return true;
}
#endif
__attribute__((weak)) bool imuProbe() {
#if IMU_PROBE_WIRE2
    static bool wireStarted = false;
    if (!wireStarted) { Wire2.setSDA(25); Wire2.setSCL(24); Wire2.begin(); Wire2.setClock(400000); wireStarted = true; }
    uint8_t v;
    return (readWhoAmI(0x69, v) && v == 0xEA) || (readWhoAmI(0x68, v) && v == 0xEA);
#else
    return false;
#endif
}
__attribute__((weak)) void imuPoll() {}            // real driver fills imuSample here

// LoRa radio (Elias/wireless-telemetry, Serial2 57600): a transparent serial radio can't be
// detected without a reply protocol, so the default probe says "absent". Replace once the
// radio's AUX/AT handshake is known.
__attribute__((weak)) bool loraProbe() { return false; }
__attribute__((weak)) void loraSendAlert(const char* msg) { (void)msg; }   // telemetry module: telemSendString(msg)

// ---------------------------------------------------------------------------
// Fault tracker -> SD log (same writeRecord() path as sensor data)
// ---------------------------------------------------------------------------
static uint8_t loraIdx = 0xFF;

static void faultRecordToSd(FaultRecord type, uint32_t time_ms, const void* data, uint8_t len) {
    const uint8_t id = (type == FREC_DAQ_FAULTS) ? REC_FAULT_DAQ : REC_FAULT_INV;
    SDLogger::writeRecord(id, time_ms, data, len);   // a refusal is counted in SDLogger stats
#if DAQLOG_SERIAL_STATUS
    faultTablePrinted = true;                        // Serial only: fault rows just printed
#endif
}

static void pitAlert(Fault f, bool active) {
    const bool loraUp = loraIdx != 0xFF && (SensorHealth::presentMask() & (1u << loraIdx));
    if (loraUp) {
        char msg[40];
        snprintf(msg, sizeof(msg), "ALERT,%s,%s", faultName(f), active ? "ON" : "OFF");
        loraSendAlert(msg);
    }
    const PitAlertData d = {(uint8_t)f, (uint8_t)active, (uint8_t)loraUp};
    SDLogger::writeRecord(REC_PIT_ALERT, current_time_ms, &d, sizeof(d));
}

static const char* faultNames[FAULT_COUNT];
static SDLogger::HeaderInfo hdr;

// Fault recovery for the SD card. The fault tracker calls this every RECOVER_PERIOD_MS (1 s)
// for each active SD fault, but a retry with a card that isn't answering can block ~1 s
// (sd.begin() timing out), so SD retries are throttled here to once every SD_RETRY_PERIOD_MS.
// With no card at all SDLogger's card-detect check skips sd.begin() (microseconds), so this
// throttle is the backstop: worst case 1 s blocked per 5 s. Each retry that succeeds opens
// the next part.
static constexpr uint32_t SD_RETRY_PERIOD_MS = 5000;
static void sdRecover() {
    static uint32_t lastTryMs = 0;
    static bool tried = false;
    const uint32_t now = current_time_ms;
    if (tried && now - lastTryMs < SD_RETRY_PERIOD_MS) return;   // also stops 3 SD faults = 3 retries per pass
    tried = true; lastTryMs = now;
    SDLogger::begin(hdr);
}

static void registerSensors() {
    //                 name         timestamp                          timeout  probe      poll
    SensorHealth::add("car_speed",  &carSpeedSample.timestampMs,       100);
    SensorHealth::add("imu",        &imuSample.timestampMs,            50,      imuProbe,  imuPoll);
    SensorHealth::add("brake_temp", &brakeTempSample.timestampMs,      500);
    SensorHealth::add("shock_pot",  &shockPotSample.timestampMs,       50);
    SensorHealth::add("steering",   &steeringSample.timestampMs,       50);
    SensorHealth::add("gps",        &last_gps_ms,                      3000);
    loraIdx = SensorHealth::add("lora", nullptr,                       0,       loraProbe);
}

bool sdLoggerBegin() {
    registerSensors();
    for (uint8_t i = 0; i < FAULT_COUNT; i++) faultNames[i] = faultName((Fault)i);
    setLogHandler(faultRecordToSd);
    setPitAlertHandler(pitAlert);
    setRecoverHandler(FAULT_SD_INIT_FAIL, sdRecover);
    setRecoverHandler(FAULT_SD_OPEN_FAIL, sdRecover);
    setRecoverHandler(FAULT_SD_WRITE_FAIL, sdRecover);
    hdr = {kLogTypes, kNumLogTypes, SensorHealth::names(), SensorHealth::count(), faultNames, FAULT_COUNT};
    return SDLogger::begin(hdr);
}

// SD state -> Brian's SD faults. Called from loop() only (setFault rule).
static void updateSdFaults() {
    static uint32_t lastErrors = 0;
    static uint32_t sectorsAtError = 0;   // SDLogger sector count when the last error was seen
    const SDLogger::Stats s = SDLogger::stats();
    const bool newErrors = s.writeErrors > lastErrors;
    lastErrors = s.writeErrors;
    if (newErrors) sectorsAtError = s.sectorsWritten;
    if (s.ok) {
        clearFault(FAULT_SD_INIT_FAIL); clearFault(FAULT_SD_OPEN_FAIL);
        // SD_WRITE_FAIL clears only after real progress since the last error, never just because
        // a second went by without a new error (a pulled card can look "ok" until the stall check
        // fires). >= 2 sectors, not 1: SdFat accepts a sector into the FIFO before the card has
        // it, and only the next sector's write confirms the previous one actually completed.
        if (newErrors) setFault(FAULT_SD_WRITE_FAIL);
        else if (s.sectorsWritten - sectorsAtError >= 2) clearFault(FAULT_SD_WRITE_FAIL);
    } else if (newErrors || hasFault(FAULT_SD_WRITE_FAIL)) {
        // Died mid-run (write error or stall). Stays ON while !s.ok, i.e. until sdRecover()
        // (every SD_RETRY_PERIOD_MS) reopens a new part; only the s.ok branch above clears it.
        setFault(FAULT_SD_WRITE_FAIL);
    } else if (!SDLogger::cardPresent()) {
        setFault(FAULT_SD_INIT_FAIL);                // no card / card not answering
    } else {
        setFault(FAULT_SD_OPEN_FAIL);                // card ok but the part could not be created
    }
    if (s.full) setFault(FAULT_SD_FULL); else clearFault(FAULT_SD_FULL);
}

#if DAQLOG_SERIAL_STATUS
// 1 Hz Serial status: one fixed-width table row per second (Serial only; the SD status
// record is written by writeStatus()). Header + legend look like:
//    TIME  SD      B/P   FREE     BUF/MAX     D/E/S       SVC/PRE  | FLT       |   SPD  STEER     FL     FR | spd imu brk shk str gps lora
//    39.3  ok      7/0   2284   0.5K/0.8K     0/0/0     1.2/337ms  | 6 (7E)    |   0.0   47.0   OPEN   12.4 |  O   -   S   O   O   S   -
// Header: at the first row the monitor sees, every STATUS_HEADER_ROWS rows, after the
// monitor reconnects, and right after the fault tracker printed fault-table rows.
static constexpr uint8_t STATUS_HEADER_ROWS = 20;
static const char* const STATUS_FMT = "%7s  %-4s %6s %6s %11s %9s %13s  | %-9s | %5s %6s %6s %6s |";
static const char* const STATUS_LEGEND =
    "B/P=boot/part  D/E/S=dropped bytes/write errors/stalls  SVC/PRE=slowest SD call/prealloc  "
    "FLT=fault count (hex)  O=OK S=STALE -=ABSENT";

// Short health-column names; sensors not listed use their first 4 letters.
static const char* healthName(const char* name, char (&buf)[5]) {
    static const char* const map[][2] = {
        {"car_speed", "spd"}, {"imu", "imu"}, {"brake_temp", "brk"}, {"shock_pot", "shk"},
        {"steering", "str"},  {"gps", "gps"}, {"lora", "lora"},
    };
    for (const auto& m : map)
        if (strcmp(name, m[0]) == 0) return m[1];
    snprintf(buf, sizeof(buf), "%.4s", name);
    return buf;
}

static void printStatusHeader() {
    Serial.printf(STATUS_FMT, "TIME", "SD", "B/P", "FREE", "BUF/MAX", "D/E/S", "SVC/PRE", "FLT", "SPD", "STEER", "FL", "FR");
    char buf[5];
    for (uint8_t i = 0; i < SensorHealth::count(); i++)
        Serial.printf(" %s", healthName(SensorHealth::names()[i], buf));
    Serial.println();
}

// value with 1 decimal, "OPEN" for an unplugged ADC channel, "nan" for NaN
static void fmtValue(char (&out)[12], float v, bool open) {
    if (open)          snprintf(out, sizeof(out), "OPEN");
    else if (isnan(v)) snprintf(out, sizeof(out), "nan");
    else               snprintf(out, sizeof(out), "%.1f", v);
}

static void printStatusRow(uint32_t now, const SDLogger::Stats& s, const StatusData& d) {
    static bool legendShown = false, monitorWasOpen = false;
    static uint8_t rowsSinceHeader = 0;
    if (!Serial) { monitorWasOpen = false; return; }
    if (!legendShown) { Serial.println(STATUS_LEGEND); legendShown = true; }
    if (!monitorWasOpen || faultTablePrinted || rowsSinceHeader >= STATUS_HEADER_ROWS) {
        printStatusHeader();
        rowsSinceHeader = 0;
    }
    monitorWasOpen = true;
    faultTablePrinted = false;
    rowsSinceHeader++;

    using namespace TeensyAdc;
    char t[12], bp[16], fr[12], buf[24], des[36], svc[24], flt[16], spd[12], steer[12], fl[12], frr[12];
    snprintf(t, sizeof(t), "%lu.%lu", (unsigned long)(now / 1000), (unsigned long)(now % 1000 / 100));
    snprintf(bp, sizeof(bp), "%lu/%u", (unsigned long)s.bootNo, (unsigned)s.part);
    snprintf(fr, sizeof(fr), "%ld", s.freeMB == 0xFFFFFFFFUL ? -1L : (long)s.freeMB);
    snprintf(buf, sizeof(buf), "%.1fK/%.1fK", s.bufUsed / 1024.0f, s.maxBufUsed / 1024.0f);
    snprintf(des, sizeof(des), "%lu/%lu/%lu", (unsigned long)s.droppedBytes, (unsigned long)s.writeErrors, (unsigned long)s.stalls);
    snprintf(svc, sizeof(svc), "%.1f/%lums", s.maxServiceUs / 1000.0f, (unsigned long)s.lastPreallocMs);
    snprintf(flt, sizeof(flt), "%d (%lX)", __builtin_popcount(d.faults), (unsigned long)d.faults);
    fmtValue(spd, carSpeedSample.data.speedMps, false);
    fmtValue(steer, steeringSample.data.angleDeg, isOpen(STEERING));
    fmtValue(fl, shockPotSample.data.travelMm[0], isOpen(SHOCK_FL));
    fmtValue(frr, shockPotSample.data.travelMm[1], isOpen(SHOCK_FR));
    Serial.printf(STATUS_FMT, t, s.ok ? "ok" : (s.full ? "FULL" : "DOWN"), bp, fr, buf, des, svc, flt, spd, steer, fl, frr);

    char nb[5];
    for (uint8_t i = 0; i < SensorHealth::count(); i++) {
        const bool p = d.presentMask & (1u << i), a = d.aliveMask & (1u << i);
        const uint8_t w = strlen(healthName(SensorHealth::names()[i], nb));
        const uint8_t left = (w - 1) / 2;                  // letter under the middle of the name
        Serial.printf(" %*s%c%*s", left, "", a ? 'O' : (p ? 'S' : '-'), w - 1 - left, "");
    }
    Serial.println();
}
#endif

static void writeStatus(uint32_t now) {
    static uint16_t seq = 0;
    const SDLogger::Stats s = SDLogger::stats();
    StatusData d{};
    d.seq = seq++;
    d.presentMask = SensorHealth::presentMask();
    d.aliveMask = SensorHealth::aliveMask();
    d.sdFreeMB = s.freeMB; d.writeErrors = s.writeErrors;
    d.droppedBytes = s.droppedBytes; d.droppedRecords = s.droppedRecords;
    d.bufMaxUsed = s.maxBufUsed; d.bufUsed = s.bufUsed; d.overruns = s.overruns;
    d.faults = getFaults(); d.filePart = s.part; d.fileBytes = s.fileBytes; d.maxServiceUs = s.maxServiceUs;
    SDLogger::writeRecord(REC_STATUS, now, &d, sizeof(d));

#if DAQLOG_SERIAL_STATUS
    printStatusRow(now, s, d);
#endif
}

void logSensorsToSD() {
    const uint32_t now = current_time_ms;
    SensorHealth::service(now);                            // probe/poll hot-plug sensors, alive/stale

    // Bridge for Brian's stale check until drivers set last_imu_ms themselves.
    if (imuSample.newSample) last_imu_ms = imuSample.timestampMs;

    SDLogger::logIfNew(REC_CAR_SPEED,  carSpeedSample);   // writes only if flag set, then clears
    SDLogger::logIfNew(REC_IMU,        imuSample);
    SDLogger::logIfNew(REC_BRAKE_TEMP, brakeTempSample);
    SDLogger::logIfNew(REC_SHOCK_POT,  shockPotSample);
    SDLogger::logIfNew(REC_STEERING,   steeringSample);

    static uint32_t lastStatus = 0;
    if (now - lastStatus >= 1000) { lastStatus = now; updateSdFaults(); writeStatus(now); }

    SDLogger::service();                                   // one sector write if card isn't busy
}
