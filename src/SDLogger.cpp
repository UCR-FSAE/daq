#include "SDLogger.h"
#include <string.h>
#include <stdlib.h>
#include <new>             // placement new (forgetting file handles without touching a dead card)

#ifndef GIT_HASH
#define GIT_HASH "unknown"     // set by tools/pio_git_hash.py at build time
#endif

extern "C" uint32_t rtc_get(void);   // Teensy 4 core: RTC seconds (coin cell keeps it running)

namespace SDLogger {

static SdFs sd;
static FsFile files[FILE_POOL];                 // issue #513: array of preallocated files...
static RingBuf<FsFile, RING_BUF_SIZE> rb;       // ...and one RingBuf, re-pointed with rb.begin(&files[i])

static HeaderInfo hdrInfo{};
static uint8_t  cur = 0;                        // index of the file being written
static bool     spareReady = false;             // files[cur ^ 1] is open + preallocated
static uint16_t sparePart = 0;
static uint16_t curPart = 0;
static uint16_t nextPart = 0;
static uint32_t bootNo = 0;
static bool     bootChosen = false;

static bool     running = false;
static bool     cardOk = false;
static bool     full = false;
static bool     rotatePending = false;
static bool     syncPending = false;
static bool     inOverrun = false;
static bool     freeKnown = false;
static uint64_t freeEst = 0;
static uint32_t fileBytes = 0;                  // bytes queued for the current part (header included)
static uint32_t fileStartMs = 0;
static uint32_t lastArmTryMs = 0;
static elapsedMillis sinceSync;

static uint32_t droppedRecs = 0, droppedBytes = 0, overruns = 0, writeErrors = 0;
static uint32_t maxUsed = 0, maxServiceUs = 0, startupMs = 0, stalls = 0;
static uint32_t sectorsWritten = 0;   // sectors writeOut() accepted since boot (DaqLog uses it as "logging made progress")

static uint32_t lastProgressMs = 0;   // last service() pass where the card wasn't busy (sector written / synced / nothing to do)
static bool     firstBegin = true;    // the boot-time begin() always tries sd.begin() (see cardDetected())
static bool     dat3Unreliable = false; // a card answered while DAT3 read low: this card has no DAT3 pull-up, stop trusting it
static bool     abandonedCard = false; // the last session was dropped without card I/O (affects the next sd.begin(), see begin())

constexpr uint32_t ARM_RETRY_MS   = 5000;   // retry preallocating the spare part this often if it failed
constexpr size_t   IDLE_BUF_BYTES = 4096;   // only do slow FS work when the RingBuf is nearly empty
constexpr uint16_t MAX_PART       = 999;

static void put(const void* p, size_t n) { rb.write((const uint8_t*)p, n); fileBytes += n; }

static void partName(char* out, size_t n, uint32_t boot, uint16_t part) {
    snprintf(out, n, "LOG%05lu_%03u.BIN", (unsigned long)boot, (unsigned)part);
}

// Parses "LOGbbbbb_ppp.BIN" (v2) or "LOGnnnnn.BIN" (v1). key = boot * 1000 + part.
static bool parseName(const char* nm, uint32_t& boot, uint16_t& part) {
    if (strncmp(nm, "LOG", 3) != 0) return false;
    char* end;
    unsigned long b = strtoul(nm + 3, &end, 10);
    if (end == nm + 3) return false;
    unsigned long p = 0;
    if (*end == '_') { char* e2; p = strtoul(end + 1, &e2, 10); end = e2; }
    if (strcasecmp(end, ".BIN") != 0) return false;
    boot = b; part = (uint16_t)p;
    return true;
}

// One pass over the root directory (much faster than probing sd.exists() for every number).
static void scanLogs(uint32_t* maxBoot, bool* any, char* oldest, size_t oldestLen, uint64_t* oldestSize) {
    FsFile root, f;
    if (any) *any = false;
    uint64_t bestKey = UINT64_MAX;
    if (oldest) oldest[0] = 0;
    if (!root.open("/")) return;
    char nm[32];
    while (f.openNext(&root, O_RDONLY)) {
        uint32_t b; uint16_t p;
        if (f.isFile() && f.getName(nm, sizeof(nm)) && parseName(nm, b, p)) {
            if (maxBoot && (!*any || b > *maxBoot)) *maxBoot = b;
            if (any) *any = true;
            const bool open = (b == bootNo && bootChosen && (p == curPart || (spareReady && p == sparePart)));
            const uint64_t key = (uint64_t)b * 1000 + p;
            if (oldest && !open && key < bestKey) {
                bestKey = key; strncpy(oldest, nm, oldestLen - 1); oldest[oldestLen - 1] = 0;
                if (oldestSize) *oldestSize = f.fileSize();
            }
        }
        f.close();
    }
    root.close();
}

static void computeFree() {
    freeEst = (uint64_t)sd.freeClusterCount() * sd.bytesPerCluster();   // slow on big FAT32 cards, done once
    freeKnown = true;
}

// SDLOG_DELETE_OLDEST is OFF by default: logs are never deleted or overwritten.
static void ensureRoom() {
#if SDLOG_DELETE_OLDEST
    if (!freeKnown) computeFree();
    for (int guard = 0; guard < 16 && freeEst < SDLOG_LOW_FREE_BYTES; guard++) {
        char nm[32]; uint64_t sz = 0;
        scanLogs(nullptr, nullptr, nm, sizeof(nm), &sz);
        if (!nm[0] || !sd.remove(nm)) break;
        freeEst += sz;
    }
#endif
}

static bool openPart(uint8_t slot, uint16_t part) {
    char nm[32];
    partName(nm, sizeof(nm), bootNo, part);
    if (!files[slot].open(nm, O_RDWR | O_CREAT | O_EXCL)) return false;     // O_EXCL: never overwrite
    if (!files[slot].preAllocate(SDLOG_FILE_BYTES)) {                        // contiguous, no cluster search mid-run
        files[slot].remove();                                                 // don't leave an empty stub behind
        return false;
    }
    if (freeKnown) freeEst = freeEst > SDLOG_FILE_BYTES ? freeEst - SDLOG_FILE_BYTES : 0;
    return true;
}

static void writeHeader() {
    const char magic[8] = {'F','S','A','E','D','A','Q','\0'};
    const HeaderInfo& h = hdrInfo;
    const uint16_t hdrLen = 8 + 2 + 2 + 4 + 2 + 4 + 4 + 16 + 4
                          + 1 + 34 * h.nTypes + 1 + 12 * h.nSensors + 1 + 16 * h.nFaults;
    const uint32_t startMs = millis();
    uint32_t rtc = rtc_get();
    if (rtc < 1577836800UL) rtc = 0;                     // before 2020 = RTC never set
    char git[16] = {0}; strncpy(git, GIT_HASH, 15);
    const uint32_t cap = SDLOG_FILE_BYTES;
    put(magic, 8); put(&FORMAT_VERSION, 2); put(&hdrLen, 2);
    put(&bootNo, 4); put(&curPart, 2); put(&startMs, 4); put(&rtc, 4); put(git, 16); put(&cap, 4);
    put(&h.nTypes, 1);
    for (uint8_t i = 0; i < h.nTypes; i++) {
        char nm[16] = {0}, fm[16] = {0};
        strncpy(nm, h.types[i].name, 15); strncpy(fm, h.types[i].fmt, 15);
        put(&h.types[i].id, 1); put(&h.types[i].len, 1); put(nm, 16); put(fm, 16);
    }
    put(&h.nSensors, 1);
    for (uint8_t i = 0; i < h.nSensors; i++) { char nm[12] = {0}; strncpy(nm, h.sensors[i], 11); put(nm, 12); }
    put(&h.nFaults, 1);
    for (uint8_t i = 0; i < h.nFaults; i++) { char nm[16] = {0}; strncpy(nm, h.faults[i], 15); put(nm, 16); }
}

// Fast card-detect for the Teensy 4.1 built-in slot, same trick as the Teensy SD library's
// SD.mediaPresent(): switch DAT3 (pin 46) to a GPIO with a pulldown. A card's internal DAT3
// pull-up (~50k, on from power-up; SdFat never turns it off with ACMD42) beats the ~100k
// pulldown, so the pin reads HIGH only when a card is inserted. Takes ~6 us instead of the
// ~1 s sd.begin() spends timing out with no card.
// The pin's mux + pad settings are saved and put back afterwards, so this is also safe
// between transfers of an open session (fail() calls it, then may still close() via SDIO).
// sd.begin() re-muxes all six SDIO pins anyway (initSDHC -> enableGPIO).
static bool cardDetected() {
#if defined(ARDUINO_TEENSY41)
    constexpr uint8_t SD_DAT3_PIN = 46;                  // GPIO_SD_B0_05 = SDIO DAT3
    const uint32_t mux = CORE_PIN46_CONFIG, pad = CORE_PIN46_PADCONFIG;
    pinMode(SD_DAT3_PIN, INPUT_PULLDOWN);
    delayMicroseconds(5);
    const bool present = digitalReadFast(SD_DAT3_PIN);
    CORE_PIN46_PADCONFIG = pad; CORE_PIN46_CONFIG = mux; // back to whatever it was (SDIO DAT3 if a session is open)
    return present;
#else
    return true;   // no known detect pin: always try sd.begin()
#endif
}

// cardGone = the card stopped answering (stall) or isn't in the slot any more. Then
// close()/remove() would each spin ~1 s per SDIO command (SdFat BUSY_TIMEOUT_MICROS) and
// freeze the loop, so the file handles are just forgotten without touching the card. That's
// the same as a power cut: the part keeps everything up to its last 1 s sync (decoder stops
// at "unused preallocated space"), and an armed spare part has no header yet, so the decoder
// skips it ("bad magic"). close()/remove() only run when the card is still in the slot.
static void fail(bool cardGone = false) {
    writeErrors++;
    running = false; cardOk = false; rotatePending = syncPending = false;
    if (!cardGone && !cardDetected()) cardGone = true;   // write error because the card was pulled
    if (cardGone) {
        for (uint8_t i = 0; i < FILE_POOL; i++) new (&files[i]) FsFile();   // no close(): no card I/O
        spareReady = false;
        abandonedCard = true;
        return;
    }
    files[cur].close();
    if (spareReady) { files[cur ^ 1].remove(); spareReady = false; }
}

bool begin(const HeaderInfo& hdr) {
    if (running) return true;
    const uint32_t t0 = millis();
    hdrInfo = hdr;
    // Skip the blocking sd.begin() when no card is detected. The boot-time call always tries,
    // so a card without a DAT3 pull-up still logs (and turns the check off, below).
    const bool detected = cardDetected();
    if (!detected && !firstBegin && !dat3Unreliable) { cardOk = false; return false; }
    firstBegin = false;
    bool sdOk = sd.begin(SdioConfig(FIFO_SDIO));
    // After a stall SdFat still thinks the dead transfer is in progress, so the first
    // sector read in sd.begin() waits ~1 s for it, gives up (clearing that flag) and fails.
    // One immediate retry then works, so a reinserted card recovers on the first attempt.
    // Only once per dropped session, so a card that's detected but broken doesn't cost 2 s per retry.
    if (!sdOk && abandonedCard) sdOk = sd.begin(SdioConfig(FIFO_SDIO));
    abandonedCard = false;
    if (!sdOk) { cardOk = false; return false; }
    if (!detected) dat3Unreliable = true;
    cardOk = true;
    if (!bootChosen) {
        uint32_t maxBoot = 0; bool any = false;
        scanLogs(&maxBoot, &any, nullptr, 0, nullptr);
        bootNo = any ? maxBoot + 1 : 0;
        bootChosen = true; nextPart = 0;
    }
    ensureRoom();
    // Only ONE 64 MiB part is preallocated here (was 1 GiB): the spare is armed later from
    // service() when the buffer is nearly empty. This is what cuts the ~6 s startup.
    cur = 0; spareReady = false;
    if (nextPart > MAX_PART) { writeErrors++; full = true; return false; }
    if (!openPart(cur, nextPart)) { writeErrors++; return false; }
    curPart = nextPart++;
    rb.begin(&files[cur]);
    fileBytes = 0; fileStartMs = millis();
    writeHeader();
    running = true; full = false; rotatePending = syncPending = false; sinceSync = 0;
    lastProgressMs = millis();
    startupMs = millis() - t0;
    return true;
}

bool writeRecord(uint8_t id, uint32_t tsMs, const void* payload, uint8_t len) {
    if (!running) return false;
    const size_t need = 7 + len;
    // Never block the loop. Also keep one sector free at the end of the part for padding.
    if (rb.bytesFree() < need || fileBytes + need > SDLOG_FILE_BYTES - SECTOR) {
        droppedRecs++; droppedBytes += need;
        if (!inOverrun) { overruns++; inOverrun = true; }
        if (fileBytes + need > SDLOG_FILE_BYTES - SECTOR && !spareReady) full = true;
        return false;
    }
    inOverrun = false;
    const uint8_t hdr[3] = {0xA5, id, len};
    put(hdr, 3); put(&tsMs, 4); put(payload, len);
    const size_t used = rb.bytesUsed(); if (used > maxUsed) maxUsed = used;
    if (!rotatePending && fileBytes > SDLOG_FILE_BYTES - 2 * RING_BUF_SIZE) rotatePending = true;
    return true;
}

// Fill the current sector with REC_PAD records so the 1 s sync puts EVERYTHING on the card.
static void padToSector() {
    size_t need = (SECTOR - (fileBytes % SECTOR)) % SECTOR;
    if (need == 0) return;
    if (need < 7) need += SECTOR;
    if (rb.bytesFree() < need || fileBytes + need > SDLOG_FILE_BYTES) return;
    static const uint8_t zeros[255] = {0};
    const uint32_t ts = millis();
    while (need > 0) {
        size_t chunk = need > 262 ? 262 : need;
        if (need - chunk > 0 && need - chunk < 7) chunk = need - 7;
        const uint8_t hdr[3] = {0xA5, REC_PAD, (uint8_t)(chunk - 7)};
        put(hdr, 3); put(&ts, 4); put(zeros, chunk - 7);
        need -= chunk;
    }
}

static uint32_t lastPreallocMs = 0;

static void armSpare() {
    lastArmTryMs = millis();
    if (nextPart > MAX_PART) { full = true; return; }
    ensureRoom();
    const uint8_t spare = cur ^ 1;
    const uint32_t t0 = millis();
    if (openPart(spare, nextPart)) { sparePart = nextPart++; spareReady = true; lastArmTryMs = 0; }
    else full = true;
    lastPreallocMs = millis() - t0;   // card full (and deleting is off) or FS error; current part keeps going until its cap
}

static void rotate() {
    if (!spareReady) return;                              // keep filling the current part until the cap
    if (!rb.sync()) { fail(); return; }                   // < 1 sector left, card is idle
    const uint32_t used = fileBytes;
    if (!files[cur].truncate() || !files[cur].sync()) writeErrors++;
    files[cur].close();
    if (freeKnown) freeEst += SDLOG_FILE_BYTES - used;
    cur ^= 1; curPart = sparePart; spareReady = false;
    rb.begin(&files[cur]);                                // issue #513: same RingBuf, next preallocated file
    fileBytes = 0; fileStartMs = millis();
    writeHeader();
    rotatePending = false;
}

static bool armDue() {
    return lastArmTryMs == 0 || millis() - lastArmTryMs >= ARM_RETRY_MS;
}

void service() {
    if (!running) return;
    if ((SDLOG_FILE_MAX_MS) != 0 && !rotatePending && millis() - fileStartMs >= SDLOG_FILE_MAX_MS) rotatePending = true;
    if (!syncPending && sinceSync >= SYNC_PERIOD_MS) { padToSector(); syncPending = true; }

    if (files[cur].isBusy()) {
        // Stall check: a pulled card stays "busy" forever, so without this writeOut() never
        // runs, fail() is never called and the logger looks ok while the buffer fills up.
        if (rb.bytesUsed() >= SECTOR && millis() - lastProgressMs > SDLOG_STALL_MS) {
            stalls++;
            fail(true);
        }
        return;
    }
    const bool idle = rb.bytesUsed() < IDLE_BUF_BYTES;
    if (rb.bytesUsed() >= SECTOR) {
        // TeensySdioLogger pattern: one 512 B sector, only when the card is idle.
        const uint32_t t0 = micros();
        if (rb.writeOut(SECTOR) != SECTOR) { fail(); return; }   // fail() checks whether the card was pulled
        sectorsWritten++;
        const uint32_t dt = micros() - t0;
        if (dt > maxServiceUs) maxServiceUs = dt;
    } else if (syncPending) {
        const uint32_t t0 = micros();
        if (!files[cur].sync()) {
            // Card pulled: drop the session now (no card I/O) instead of keeping sd=ok and
            // paying another ~1 s SdFat timeout on the next writeOut() before failing.
            if (!cardDetected()) { fail(true); return; }
            writeErrors++;
        }
        syncPending = false; sinceSync = 0;
        const uint32_t dt = micros() - t0;
        if (dt > maxServiceUs) maxServiceUs = dt;
    } else if (rotatePending && spareReady) {
        rotate();
    } else if (!spareReady && idle && armDue()) {
        armSpare();                    // the one slow step (preallocate 64 MiB); timed separately
    } else if (!freeKnown && idle) {
        computeFree();
    }
    // Card wasn't busy this pass. Taken AFTER the work above so a slow step
    // (preallocating a spare, free-space count) never looks like a stall.
    if (running) lastProgressMs = millis();
}

void stop() {
    if (!running) return;
    rb.sync(); files[cur].truncate(); files[cur].sync(); files[cur].close();
    if (spareReady) { files[cur ^ 1].remove(); spareReady = false; }
    running = false;
}

Stats stats() {
    Stats s{};
    s.droppedRecords = droppedRecs; s.droppedBytes = droppedBytes; s.overruns = overruns;
    s.writeErrors = writeErrors; s.maxBufUsed = maxUsed; s.bufUsed = running ? rb.bytesUsed() : 0;
    s.maxServiceUs = maxServiceUs;
    s.freeMB = freeKnown ? (uint32_t)(freeEst >> 20) : 0xFFFFFFFFUL;
    s.bootNo = bootNo; s.part = curPart; s.fileBytes = fileBytes; s.startupMs = startupMs;
    s.lastPreallocMs = lastPreallocMs; s.stalls = stalls; s.sectorsWritten = sectorsWritten;
    s.ok = running; s.full = full;
    return s;
}

bool ok()          { return running; }
bool cardPresent() { return cardOk; }

}
