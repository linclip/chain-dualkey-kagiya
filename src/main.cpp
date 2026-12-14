/*
 * Kagiya — Chain DualKey Custom Firmware (v0.20.1)
 *
 * Custom firmware for the M5Stack Chain DualKey. The body keys
 * and chained Chain units (Key / Encoder / Joystick / Angle,
 * plus RGB / Mono / Puzzle displays) get freely assignable keys
 * with modifiers, media keys, mouse actions and 4 layers,
 * configured from a browser over WebHID (index.html) and
 * stored on the device against each unit's hardware UID.
 *
 * Version history and the design notes recorded with it live
 * in CHANGELOG.md; see also DESIGN_FACE8x8.md (the 8x8 face)
 * and DESIGN_STAGE2.md (the stage-2 design).
 */

#include <Arduino.h>
#include <Preferences.h>
#include "USB.h"
#include "USBHIDKeyboard.h"
#include "USBHIDConsumerControl.h"
#include "USBHIDVendor.h"
#include "USBHIDMouse.h"
#include "esp32-hal-tinyusb.h"  // usb_persist_restart() for bootloader entry
#include <M5Chain.h>
#include <Adafruit_NeoPixel.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>

// ---------------------------------------------------------------- pins
static const int PIN_KEY1 = 0;
static const int PIN_KEY2 = 17;
static const int PIN_LED  = 21;
static const int PIN_LED_PWR = 40;
// Front slide switch, 3 positions (official pin map / sample):
// GPIO8 HIGH = BLE position, GPIO7 HIGH = WIFI position, both
// LOW = middle (battery off, runs on USB power only). Kagiya
// treats the BLE position as BLE mode and everything else as
// USB mode. Never drive these pins as outputs: the device
// would not power off normally.
static const int PIN_SW_BLE  = 8;
static const int PIN_SW_WIFI = 7;
static const int PIN_ADC_BAT  = 10;  // battery voltage sense
static const int PIN_ADC_CHRG = 9;   // charging status sense
static const int PIN_ADC_VBUS = 2;   // USB voltage sense

// Operating mode, decided from the switch position at boot.
// Flipping the switch restarts the device into the other mode.
static bool g_bleMode = false;

// ------------------------------------------------------- tuning values
static const uint8_t BTN_PRESSED_LEVEL = 1;   // confirmed on hardware
static const int JOY_THRESHOLD = 70;
static const int JOY_UP_IS_NEGATIVE = 0;
static const int JOY_X_SIGN = 1;              // base calibration corrected in v0.9.5: the
                                              // v0.1.1 signs were measured without
                                              // distinguishing the two buses, and
                                              // both axes proved inverted on the
                                              // right bus at rotation 0
static const int ENC_CW_SIGN = 1;

static const unsigned long RESCAN_INTERVAL_MS = 15000;
static const int MAX_DEVICES_PER_BUS = 16;
static const int MAX_ACTIVE = 16;

// ------------------------------------------------------- HID key codes
static const uint8_t MOD_LCTRL  = 0x01;
static const uint8_t MOD_LSHIFT = 0x02;
static const uint8_t MOD_LALT   = 0x04;
static const uint8_t MOD_LGUI   = 0x08;

// ------------------------------------------------------------- actions
// One assignment. Serialized layout (4 bytes): code lo, code hi, type, mods.
enum ActionType : uint8_t {
    ACT_NONE = 0,
    ACT_KEY = 1,        // code = HID keyboard keycode, mods = modifier bits
    ACT_CONSUMER = 2,   // code = consumer control usage (16 bit)
    ACT_LAYER_TOGGLE = 3,    // code = layer index (0..3)
    ACT_LAYER_MOMENTARY = 4, // code = layer index (0..3)
    ACT_LAYER_CYCLE = 5,
    ACT_MOUSE_CLICK = 6,     // code = button mask (1=left, 2=right, 4=middle), held
    ACT_MOUSE_WHEEL = 7,     // code = wheel steps as int8 (+ = up), fires on press
    ACT_ROTATE = 8,          // rotate the whole setup by +90 deg, fires on press
};
struct Action {
    uint16_t code = 0;
    uint8_t type = ACT_NONE;
    uint8_t mods = 0;
};
static_assert(sizeof(Action) == 4, "Action must stay 4 bytes");

// ------------------------------------------------------------ config
static const int NUM_LAYERS = 4;
static const int EVENTS_PER_DEV = 5;
static const int MAX_UNITS = 16;  // registered units in the config table

// Config events (per device type, unused ones are ignored):
//   Key:     0=press
//   Encoder: 0=push, 1=CW, 2=CCW
//   Joystick:0=push, 1=up, 2=down, 3=left, 4=right
//   Body:    body[layer][key index]

struct UnitConfig {
    uint8_t uid[12];
    uint16_t type;
    uint8_t used;
    uint8_t flags;  // v5: bits0-1 orientation, bits3-4 Angle role,
                    // bits 2/5/6/7 Joystick mouse mode for layers 1-4
    Action actions[NUM_LAYERS][EVENTS_PER_DEV];
};

struct Config {
    uint32_t magic;          // 'CDK2'
    uint16_t version;        // 5 (v1: position-based, v2: UID, v3: +LED cfg, v4: flags layout, v5: mouse per layer)
    uint8_t userConfigured;  // 0 = factory dynamic defaults, 1 = user table
    uint8_t sysFlags;        // bit7 = initialized, bit0 = chord cycle on (legacy),
                             // bits1-2 = cycle limit (max layer), bit3 = limit valid,
                             // bits4-5 = chord mode + 1 (v0.16.0; 0 = legacy bit0 rule)
                             // bits 1-2 = cycle limit (max layer index), bit3 = limit valid
    uint8_t ledDevIdle;      // Chain unit LED brightness (RGB value 0-255)
    uint8_t ledDevPress;
    uint8_t ledBodyIdle;     // body LED brightness (layer colour level)
    uint8_t ledBodyPress;
    Action body[NUM_LAYERS][2];
    UnitConfig units[MAX_UNITS];
    uint32_t crc32;          // CRC32 (IEEE) over all preceding bytes
};
static const uint32_t CFG_MAGIC = 0x324B4443;  // "CDK2"
static const uint16_t CFG_VERSION = 5;

// Joystick mouse-move mode is stored per layer in the unit flags.
static const uint8_t JOY_MOUSE_BIT[NUM_LAYERS] = {0x04, 0x20, 0x40, 0x80};
// Units whose flags bit2 is still a legacy (v0.9.0-0.9.2)
// orientation-manual flag rather than the layer-1 mouse bit.
// Set by the v4 -> v5 migration, persisted in NVS key "lgc",
// cleared per unit when enumerateBus converts it.
static bool g_unitLegacyOrient[MAX_UNITS] = {};

static Config g_cfg;
static Config g_staging;        // WebHID write target
static bool g_stagingValid = false;

static uint32_t crc32Update(uint32_t crc, const uint8_t *data, size_t len)
{
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++) crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320 : (crc >> 1);
    }
    return ~crc;
}
static uint32_t configCrc(const Config &c)
{
    return crc32Update(0, (const uint8_t *)&c, sizeof(Config) - sizeof(uint32_t));
}
static bool configHeaderOk(const Config &c)
{
    return c.magic == CFG_MAGIC && c.version == CFG_VERSION && c.crc32 == configCrc(c);
}

static int findUnit(const Config &cfg, const uint8_t *uid)
{
    for (int i = 0; i < MAX_UNITS; i++) {
        if (cfg.units[i].used && memcmp(cfg.units[i].uid, uid, 12) == 0) return i;
    }
    return -1;
}

static void configSetDefaults()
{
    memset(&g_cfg, 0, sizeof(g_cfg));
    g_cfg.magic = CFG_MAGIC;
    g_cfg.version = CFG_VERSION;
    g_cfg.userConfigured = 0;
    g_cfg.sysFlags = 0x8F;  // initialized, chord on, cycle limit = layer 4
    g_cfg.ledDevIdle = 6;
    g_cfg.ledDevPress = 40;
    g_cfg.ledBodyIdle = 22;
    g_cfg.ledBodyPress = 90;
    g_cfg.crc32 = configCrc(g_cfg);
}

static void configSave()
{
    g_cfg.crc32 = configCrc(g_cfg);
    Preferences prefs;
    prefs.begin("dualkey", false);
    prefs.putBytes("cfg", &g_cfg, sizeof(g_cfg));
    prefs.end();
    Serial.printf("[Cfg] saved (%u bytes, user=%d)\n", (unsigned)sizeof(g_cfg), g_cfg.userConfigured);
}

static void legacyOrientSave()
{
    uint16_t mask = 0;
    for (int i = 0; i < MAX_UNITS; i++) if (g_unitLegacyOrient[i]) mask |= (uint16_t)(1u << i);
    Preferences prefs;
    prefs.begin("dualkey", false);
    prefs.putUShort("lgc", mask);
    prefs.end();
}

static void configLoad()
{
    Preferences prefs;
    prefs.begin("dualkey", true);
    uint16_t lgc = prefs.getUShort("lgc", 0);
    for (int i = 0; i < MAX_UNITS; i++) g_unitLegacyOrient[i] = (lgc >> i) & 1;
    size_t len = prefs.getBytesLength("cfg");
    if (len == sizeof(Config)) {
        Config tmp;
        prefs.getBytes("cfg", &tmp, sizeof(tmp));
        if (configHeaderOk(tmp)) {
            g_cfg = tmp;
            Serial.printf("[Cfg] loaded from NVS (user=%d)\n", g_cfg.userConfigured);
            prefs.end();
            if (!(g_cfg.sysFlags & 0x80) || !(g_cfg.sysFlags & 0x08)) {
                // Pre-v0.13 blobs have sysFlags = 0 (byte was reserved);
                // pre-v0.14 blobs lack the cycle-limit bits. Default
                // both features to their original behaviour (chord on,
                // cycle through all 4 layers) so an update never
                // silently takes a gesture away.
                uint8_t sf = g_cfg.sysFlags;
                if (!(sf & 0x80)) sf = 0x81;
                if (!(sf & 0x08)) sf |= 0x08 | (3 << 1);
                g_cfg.sysFlags = sf;
                configSave();
                Serial.println("[Cfg] sysFlags migrated (chord on, cycle limit 4)");
            }
            return;
        }
        bool haveV4 = false;
        if (tmp.magic == CFG_MAGIC && tmp.version == 3 && tmp.crc32 == configCrc(tmp)) {
            // v3 -> v4: the flags byte is reinterpreted (orientation
            // + Angle role). Translate the two v3 meanings per type.
            for (int i = 0; i < MAX_UNITS; i++) {
                UnitConfig &u = tmp.units[i];
                if (!u.used) continue;
                uint8_t f = 0;
                if (u.type == CHAIN_JOYSTICK_TYPE_CODE && (u.flags & 1)) f = 2 | 0x04;  // invert -> manual 180 deg
                if (u.type == CHAIN_ANGLE_TYPE_CODE && (u.flags & 2)) f = 1 << 3;       // dimmer bit -> role 1
                u.flags = f;
            }
            tmp.version = 4;
            haveV4 = true;
            Serial.println("[Cfg] v3 format found, translating flags");
        } else if (tmp.magic == CFG_MAGIC && tmp.version == 4 && tmp.crc32 == configCrc(tmp)) {
            haveV4 = true;
        }
        if (haveV4) {
            // v4 -> v5: Joystick mouse mode was one bit (bit5, all
            // layers); v5 stores it per layer in bits 2/5/6/7, so
            // expand bit5 to all four layers. A set bit2 in a v4
            // blob is the legacy orientation-manual flag instead:
            // remember those units (persisted via "lgc") so
            // enumerateBus can convert them before bit2 takes its
            // new meaning.
            for (int i = 0; i < MAX_UNITS; i++) {
                UnitConfig &u = tmp.units[i];
                g_unitLegacyOrient[i] = false;
                if (!u.used) continue;
                bool legacy = (u.flags & 0x04) != 0;
                g_unitLegacyOrient[i] = legacy;
                if (u.flags & 0x20) {
                    u.flags |= 0x40 | 0x80;
                    if (!legacy) u.flags |= 0x04;
                }
            }
            tmp.version = CFG_VERSION;
            tmp.sysFlags = 0x8F;  // initialized, chord on, cycle limit = layer 4
            g_cfg = tmp;
            prefs.end();
            configSave();
            legacyOrientSave();
            Serial.println("[Cfg] migrated v4 -> v5 (mouse mode per layer)");
            return;
        }
        Serial.println("[Cfg] NVS data invalid or old format, using factory defaults");
    } else {
        Serial.println("[Cfg] no saved config, using factory defaults");
    }
    prefs.end();
    for (int i = 0; i < MAX_UNITS; i++) g_unitLegacyOrient[i] = false;
    legacyOrientSave();
    configSetDefaults();
}

// ------------------------------------------------------- layer state
static int g_baseLayer = 0;
static int g_momentaryLayer = -1;
static int g_momentarySource = -1;
static int effLayer() { return (g_momentaryLayer >= 0) ? g_momentaryLayer : g_baseLayer; }

// ------------------------------------------------------------- USB HID
USBHIDKeyboard Keyboard;
USBHIDConsumerControl Consumer;
USBHIDVendor VendorHID(32, false);  // 32-byte reports, no size prefix
USBHIDMouse Mouse;

struct ActiveEntry {
    bool used = false;
    int source = -1;
    Action act;
    unsigned long releaseAt = 0;  // 0 = held until explicitly released
    uint32_t seq = 0;
};
static ActiveEntry g_active[MAX_ACTIVE];
static uint32_t g_seqCounter = 0;
static uint16_t g_consumerCurrent = 0;

// BLE transport (implemented in the BLE section below). Report
// builders above the transport stay shared between USB and BLE.
static void bleSendKeyboard(const uint8_t report[8]);
static void bleSendConsumer(uint16_t usage);
static void bleSendMouse(uint8_t buttons, int8_t x, int8_t y, int8_t wheel);
static uint8_t g_mouseSent = 0;  // button mask last sent (either transport)

static void sendCombinedReport()
{
    KeyReport r;
    r.modifiers = 0;
    r.reserved = 0;
    for (int i = 0; i < 6; i++) r.keys[i] = 0;
    int n = 0;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (!g_active[i].used || g_active[i].act.type != ACT_KEY) continue;
        r.modifiers |= g_active[i].act.mods;
        uint8_t k = (uint8_t)(g_active[i].act.code & 0xFF);
        if (k == 0) continue;
        bool dup = false;
        for (int j = 0; j < n; j++) if (r.keys[j] == k) dup = true;
        if (!dup && n < 6) r.keys[n++] = k;
    }
    if (g_bleMode) bleSendKeyboard((const uint8_t *)&r);
    else Keyboard.sendReport(&r);
}

static void updateConsumer()
{
    uint16_t want = 0;
    uint32_t bestSeq = 0;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].act.type == ACT_CONSUMER && g_active[i].seq >= bestSeq) {
            bestSeq = g_active[i].seq;
            want = g_active[i].act.code;
        }
    }
    if (want != g_consumerCurrent) {
        if (g_bleMode) {
            bleSendConsumer(want);
        } else if (want != 0) Consumer.press(want);
        else Consumer.release();
        g_consumerCurrent = want;
    }
}

// Mouse buttons come from two contributors: held ACT_MOUSE_CLICK
// actions (recomputed from g_active, like the keyboard report)
// and Joystick pushes in mouse-move mode (counted in
// g_mouseJoyCount). One shared mask goes to the device.
static uint8_t g_mouseActionButtons = 0;
static int g_mouseJoyCount = 0;
static void applyMouseButtons()
{
    uint8_t want = g_mouseActionButtons | (g_mouseJoyCount > 0 ? (uint8_t)MOUSE_LEFT : 0);
    if (want != g_mouseSent) {
        g_mouseSent = want;
        if (g_bleMode) bleSendMouse(want, 0, 0, 0);
        else Mouse.buttons(want);
    }
}
// Pointer motion / wheel, routed to the active transport. The
// current button mask rides along on BLE (USBHIDMouse tracks
// its own); g_mouseSent is kept in sync by applyMouseButtons().
static void hidMouseMove(int8_t x, int8_t y, int8_t wheel = 0)
{
    if (g_bleMode) bleSendMouse(g_mouseSent, x, y, wheel);
    else Mouse.move(x, y, wheel);
}
static void updateMouseButtons()
{
    uint8_t m = 0;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].act.type == ACT_MOUSE_CLICK) {
            m |= (uint8_t)(g_active[i].act.code & 0xFF);
        }
    }
    g_mouseActionButtons = m;
    applyMouseButtons();
}

static void refreshBodyLeds();  // defined in the LED section below
static void updateDisplays();   // defined in the Chain bus section below
static unsigned long g_smileUntilMs = 0;  // face displays smile until this time (face engine below)

static void setBaseLayer(int layer)
{
    if (layer < 0 || layer >= NUM_LAYERS || layer == g_baseLayer) return;
    g_baseLayer = layer;
    Serial.printf("[Layer] base -> %d (effective %d)\n", g_baseLayer + 1, effLayer() + 1);
    refreshBodyLeds();
}

// Highest layer the "cycle" operations may reach (config sysFlags
// bits 1-2, set on the config page). Toggle/momentary actions and
// the page's layer buttons are explicit choices and ignore it.
static int cycleMaxLayer() { return (g_cfg.sysFlags >> 1) & 3; }

// What a both-body-keys press does (v0.16.0): 0 = nothing,
// 1 = cycle layer, 2 = rotate the whole setup by +90 deg.
// sysFlags bits4-5 store mode+1; 0 there means a legacy config
// where bit0 alone decided (on = cycle, off = nothing).
static int chordMode()
{
    int m = (g_cfg.sysFlags >> 4) & 3;
    if (m == 0) return (g_cfg.sysFlags & 0x01) ? 1 : 0;
    return m - 1;
}
static void cycleLayer()
{
    int next = g_baseLayer + 1;
    if (next > cycleMaxLayer()) next = 0;
    setBaseLayer(next);
}

static void rotateGlobalStep();  // defined with the display code (v0.16.0)

// Press (or re-press) a source with a resolved action. holdMs > 0 makes
// it a tap that auto releases after holdMs. smile = false for continuous
// controls (stick tilts, encoder turns): they move the face's gaze
// instead of making it smile.
static void pressAction(int source, Action a, unsigned long holdMs = 0, bool smile = true)
{
    // Any button/click press smiles, assigned or not (v0.15.4): a layer
    // with no assignments at all still works as a face-play layer.
    if (smile && millis() + 600 > g_smileUntilMs) g_smileUntilMs = millis() + 600;
    if (a.type == ACT_NONE) return;
    if (a.type == ACT_LAYER_TOGGLE) {
        int target = (int)a.code;
        setBaseLayer((g_baseLayer == target) ? 0 : target);
        return;  // fires on press only; nothing is held
    }
    if (a.type == ACT_LAYER_CYCLE) {
        cycleLayer();
        return;
    }
    if (a.type == ACT_ROTATE) {
        rotateGlobalStep();
        return;  // fires on press only; nothing is held
    }
    if (a.type == ACT_MOUSE_WHEEL) {
        hidMouseMove(0, 0, (int8_t)(a.code & 0xFF));
        return;  // fires on press only; nothing is held
    }
    int slot = -1;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].source == source) { slot = i; break; }
    }
    if (slot < 0) {
        for (int i = 0; i < MAX_ACTIVE; i++) {
            if (!g_active[i].used) { slot = i; break; }
        }
    }
    if (slot < 0) return;
    g_active[slot].used = true;
    g_active[slot].source = source;
    g_active[slot].act = a;
    g_active[slot].releaseAt = (holdMs > 0) ? (millis() + holdMs) : 0;
    g_active[slot].seq = ++g_seqCounter;
    if (a.type == ACT_LAYER_MOMENTARY) {
        g_momentaryLayer = (int)a.code;
        g_momentarySource = source;
        Serial.printf("[Layer] momentary -> %d\n", g_momentaryLayer + 1);
        refreshBodyLeds();
    }
    sendCombinedReport();
    updateConsumer();
    updateMouseButtons();
}

static void releaseSource(int source)
{
    bool changed = false;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].source == source) {
            g_active[i].used = false;
            changed = true;
        }
    }
    if (g_momentarySource == source) {
        g_momentaryLayer = -1;
        g_momentarySource = -1;
        Serial.println("[Layer] momentary cleared");
        refreshBodyLeds();
    }
    if (changed) {
        sendCombinedReport();
        updateConsumer();
        updateMouseButtons();
    }
}

static void serviceTaps()
{
    unsigned long now = millis();
    bool changed = false;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].releaseAt != 0 && now >= g_active[i].releaseAt) {
            if (g_momentarySource == g_active[i].source) {
                g_momentaryLayer = -1;
                g_momentarySource = -1;
                refreshBodyLeds();
            }
            g_active[i].used = false;
            changed = true;
        }
    }
    if (changed) {
        sendCombinedReport();
        updateConsumer();
        updateMouseButtons();
    }
}

// ------------------------------------------------------------ body LED
static Adafruit_NeoPixel g_bodyLeds(2, PIN_LED, NEO_GRB + NEO_KHZ800);
// Layer indicator colours (R,G,B): 1=white, 2=purple, 3=orange, 4=green
static const uint8_t LAYER_COLORS[NUM_LAYERS][3] = {
    {255, 255, 255}, {180, 90, 255}, {255, 150, 20}, {60, 230, 90},
};

static void setBodyLedRaw(int idx, uint8_t r, uint8_t g, uint8_t b)
{
    g_bodyLeds.setPixelColor(idx, g_bodyLeds.Color(r, g, b));
    g_bodyLeds.show();
}
static void setBodyLedMono(int idx, uint8_t v) { setBodyLedRaw(idx, v, v, v); }

struct BodyKey {
    int pin = 0;
    int src = -1;
    bool rawPressed = false;
    bool stablePressed = false;
    unsigned long lastChangeMs = 0;
};
static BodyKey g_bodyKeys[2];

// Master brightness scale (percent) driven by a Chain Angle
// designated as the dimmer unit. 100 = config values as-is.
static int g_briPct = 100;
static uint8_t scaleBri(uint8_t v) { return (uint8_t)((int)v * g_briPct / 100); }

static void refreshBodyLeds()
{
    int layer = effLayer();
    const uint8_t *c = LAYER_COLORS[layer];
    for (int i = 0; i < 2; i++) {
        int level = scaleBri(g_bodyKeys[i].stablePressed ? g_cfg.ledBodyPress : g_cfg.ledBodyIdle);
        setBodyLedRaw(i, (uint8_t)(c[0] * level / 255), (uint8_t)(c[1] * level / 255),
                      (uint8_t)(c[2] * level / 255));
    }
    updateDisplays();
}

// ------------------------------------------------------------- BLE HID
// BLE when the front switch is in the BLE position; everything
// else is USB mode. Advertises openly; once a bond exists,
// unbonded peers are rejected at connect time. Holding both
// body keys for 5 s in BLE mode clears the bond (or use the
// config page button, applied on the next BLE boot).
// Input-unit LEDs stay off in BLE mode; display units follow
// the bleDisp setting (off / layer digit only / always).
static bool bothKeysHeld();  // defined with the body-key combo below

static const uint8_t BLE_REPORT_MAP[] = {
    // Keyboard, report ID 1
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08, 0x81, 0x02,              // modifiers
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,              // reserved
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05,
    0x91, 0x02,                                      // LED output
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01,              // LED padding
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x26, 0xFF, 0x00,
    0x05, 0x07, 0x19, 0x00, 0x2A, 0xFF, 0x00, 0x81, 0x00,  // 6 keys
    0xC0,
    // Consumer control, report ID 2 (16-bit usage)
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x02,
    0x19, 0x00, 0x2A, 0xFF, 0xFF, 0x15, 0x00,
    0x27, 0xFF, 0xFF, 0x00, 0x00, 0x75, 0x10, 0x95, 0x01, 0x81, 0x00,
    0xC0,
    // Mouse, report ID 3 (5 buttons, X / Y / wheel)
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, 0x03,
    0x09, 0x01, 0xA1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x05, 0x15, 0x00, 0x25, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x81, 0x02,              // buttons
    0x95, 0x01, 0x75, 0x03, 0x81, 0x01,              // padding
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38,
    0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06,
    0xC0, 0xC0,
};

static NimBLEServer *g_bleServer = nullptr;
static NimBLEHIDDevice *g_bleHid = nullptr;
static NimBLECharacteristic *g_bleKbIn = nullptr;
static NimBLECharacteristic *g_bleConsIn = nullptr;
static NimBLECharacteristic *g_bleMouseIn = nullptr;
static volatile bool g_bleConnected = false;
static volatile uint8_t g_subMask = 0;  // CCCD subscriptions: kb=1 cons=2 mouse=4
static volatile bool g_bleSvcChangedPending = false;
static volatile unsigned long g_notifyOk = 0, g_notifyFail = 0;
static volatile bool g_bleConnectEvent = false;
static volatile bool g_bleDisconnectEvent = false;
static uint16_t g_bleConnHandle = 0xFFFF;

static void bleSendKeyboard(const uint8_t report[8])
{
    if (!g_bleConnected || !g_bleKbIn) return;
    g_bleKbIn->setValue(report, 8);
    if (g_bleKbIn->notify()) g_notifyOk = g_notifyOk + 1; else g_notifyFail = g_notifyFail + 1;
}
static void bleSendConsumer(uint16_t usage)
{
    if (!g_bleConnected || !g_bleConsIn) return;
    uint8_t buf[2] = {(uint8_t)(usage & 0xFF), (uint8_t)(usage >> 8)};
    g_bleConsIn->setValue(buf, 2);
    if (g_bleConsIn->notify()) g_notifyOk = g_notifyOk + 1; else g_notifyFail = g_notifyFail + 1;
}
static void bleSendMouse(uint8_t buttons, int8_t x, int8_t y, int8_t wheel)
{
    if (!g_bleConnected || !g_bleMouseIn) return;
    uint8_t buf[4] = {buttons, (uint8_t)x, (uint8_t)y, (uint8_t)wheel};
    g_bleMouseIn->setValue(buf, 4);
    if (g_bleMouseIn->notify()) g_notifyOk = g_notifyOk + 1; else g_notifyFail = g_notifyFail + 1;
}

// Battery charge estimate from the sense pin (official
// conversion: raw / 4095 * 3.3 * 1.51 volts).
static float batteryVoltage()
{
    long sum = 0;
    for (int i = 0; i < 8; i++) sum += analogRead(PIN_ADC_BAT);
    return (sum / 8.0f) / 4095.0f * 3.3f * 1.51f;
}
static uint8_t batteryPercent()
{
    float v = batteryVoltage();
    static const struct { float v; uint8_t pct; } curve[] = {
        {4.20f, 100}, {4.10f, 90}, {4.00f, 80}, {3.90f, 65}, {3.80f, 50},
        {3.70f, 35}, {3.60f, 20}, {3.50f, 10}, {3.40f, 5}, {3.30f, 0},
    };
    if (v >= curve[0].v) return 100;
    for (int i = 1; i < 10; i++) {
        if (v >= curve[i].v) {
            float f = (v - curve[i].v) / (curve[i - 1].v - curve[i].v);
            return (uint8_t)(curve[i].pct + f * (curve[i - 1].pct - curve[i].pct));
        }
    }
    return 0;
}

static bool batteryCharging()
{
    float chrg = analogRead(PIN_ADC_CHRG) / 4095.0f * 3.3f;
    return chrg >= 1.4f && chrg <= 1.8f;  // official example range
}

static void bleStartAdvertising()
{
    // Always advertise openly. Whitelist-filtered advertising
    // breaks reconnection from hosts that connect with a
    // resolvable private address (Windows): the ESP32 controller
    // cannot match the RPA against the whitelist identity
    // address, so connection requests are silently dropped.
    // Instead, unbonded peers are rejected at connect time
    // (see onConnect) once a bond exists.
    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    adv->stop();
    adv->setScanFilter(false, false);
    adv->start();
    int bonds = NimBLEDevice::getNumBonds();
    Serial.printf("[BLE] advertising (%d bond%s)\n", bonds, bonds == 1 ? "" : "s");
}

class BleServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer *server, NimBLEConnInfo &info) override
    {
        Serial.printf("[BLE] connect from %s (id %s, bonded=%d, enc=%d, bonds=%d)\n",
                      info.getAddress().toString().c_str(),
                      info.getIdAddress().toString().c_str(),
                      info.isBonded() ? 1 : 0, info.isEncrypted() ? 1 : 0,
                      NimBLEDevice::getNumBonds());
        // Once paired, only the bonded host may stay connected:
        // keystrokes must never go to a stranger. (With no bond
        // stored, this connection is the pairing itself.)
        if (NimBLEDevice::getNumBonds() > 0 &&
            !NimBLEDevice::isBonded(info.getIdAddress())) {
            Serial.println("[BLE] rejecting unbonded peer");
            server->disconnect(info);
            return;
        }
        g_bleConnHandle = info.getConnHandle();
        g_bleConnected = true;
        g_bleConnectEvent = true;
        // Ask for encryption (bonded host) or pairing (new host)
        // from our side: some hosts connect but never start
        // security, and HID reports go nowhere unencrypted.
        NimBLEDevice::startSecurity(g_bleConnHandle);
        // Responsiveness first: ask for a short connection interval
        // (7.5-15 ms, no slave latency).
        server->updateConnParams(g_bleConnHandle, 6, 12, 0, 400);
    }
    void onDisconnect(NimBLEServer *server, NimBLEConnInfo &info, int reason) override
    {
        (void)server; (void)info;
        g_bleConnected = false;
        g_bleDisconnectEvent = true;
        g_bleConnHandle = 0xFFFF;
        Serial.printf("[BLE] disconnected (reason %d)\n", reason);
        bleStartAdvertising();
    }
    void onAuthenticationComplete(NimBLEConnInfo &info) override
    {
        Serial.printf("[BLE] authentication complete (enc=%d, bonded=%d, bonds=%d)\n",
                      info.isEncrypted() ? 1 : 0, info.isBonded() ? 1 : 0,
                      NimBLEDevice::getNumBonds());
        // Windows does not re-subscribe to HID report
        // notifications on reconnect, and the stored CCCD is
        // not restored on this stack, so input would go
        // nowhere. A Service Changed indication makes Windows
        // rediscover services and subscribe again.
        if (info.isEncrypted()) g_bleSvcChangedPending = true;
    }
};

// Log CCCD subscriptions: if the host never (re-)subscribes
// after a reconnect, notifications are silently dropped.
class BleReportCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic *chr, NimBLEConnInfo &info, uint16_t subValue) override
    {
        (void)info;
        const char *name = chr == g_bleKbIn ? "kb" : chr == g_bleConsIn ? "cons" : "mouse";
        uint8_t bit = chr == g_bleKbIn ? 1 : chr == g_bleConsIn ? 2 : 4;
        if (subValue) g_subMask |= bit; else g_subMask &= ~bit;
        Serial.printf("[BLE] subscribe %s = %u\n", name, subValue);
    }
};

static void bleBegin()
{
    NimBLEDevice::init("Kagiya");
    // Enable host-based privacy (resolvable private addresses).
    // Without it the peer's identity address is never resolved
    // from its RPA, so stored CCCD subscriptions are not found
    // on reconnect: the host thinks it is still subscribed, the
    // device has CCCD=0, and HID notifications go nowhere
    // (observed with Windows: conn=1 enc=1 sub=0).
    NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_RPA_PUBLIC_DEFAULT);
    // Bond clear requested from the config page (USB mode)
    // takes effect here, on the next BLE-mode boot.
    {
        Preferences prefs;
        prefs.begin("dualkey", false);
        if (prefs.getUChar("bleclr", 0)) {
            prefs.putUChar("bleclr", 0);
            NimBLEDevice::deleteAllBonds();
            Serial.println("[BLE] bonds cleared (requested from config page)");
        }
        prefs.end();
    }
    NimBLEDevice::setSecurityAuth(true, false, true);  // bonding, no MITM, secure connections
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    g_bleServer = NimBLEDevice::createServer();
    g_bleServer->setCallbacks(new BleServerCallbacks());
    g_bleHid = new NimBLEHIDDevice(g_bleServer);
    g_bleHid->setManufacturer("M5Stack");
    g_bleHid->setPnp(0x02, 0x303A, 0x1001, 0x0110);
    g_bleHid->setHidInfo(0x00, 0x01);
    g_bleHid->setReportMap((uint8_t *)BLE_REPORT_MAP, sizeof(BLE_REPORT_MAP));
    g_bleKbIn = g_bleHid->getInputReport(1);
    g_bleHid->getOutputReport(1);  // keyboard LEDs (host writes; unused)
    g_bleConsIn = g_bleHid->getInputReport(2);
    g_bleMouseIn = g_bleHid->getInputReport(3);
    // (services start with the GATT server when advertising begins)
    g_bleHid->setBatteryLevel(batteryPercent());
    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    adv->setAppearance(0x03C1);  // keyboard
    adv->addServiceUUID(g_bleHid->getHidService()->getUUID());
    adv->setName("Kagiya");
    bleStartAdvertising();
}

static void bleClearBonds()
{
    Serial.println("[BLE] clearing bonds (both keys held 5 s)");
    NimBLEDevice::deleteAllBonds();
    if (g_bleConnected && g_bleConnHandle != 0xFFFF) {
        g_bleServer->disconnect(g_bleConnHandle);
    }
    bleStartAdvertising();  // open for pairing again
}

// Per-loop BLE housekeeping: connect/disconnect state cleanup,
// battery level refresh, advertising blink on the body LEDs.
static void serviceBle()
{
    if (g_bleSvcChangedPending) {
        g_bleSvcChangedPending = false;
        if (g_bleConnected && g_bleServer) {
            Serial.println("[BLE] sending service changed indication");
            g_bleServer->sendServiceChangedIndication();
        }
    }
    if (g_bleConnectEvent) {
        g_bleConnectEvent = false;
        refreshBodyLeds();
        if (g_bleHid) g_bleHid->setBatteryLevel(batteryPercent());
        uint8_t zero[8] = {0};  // clean state, nothing stuck
        bleSendKeyboard(zero);
        bleSendConsumer(0);
        bleSendMouse(0, 0, 0, 0);
        g_mouseSent = 0;
        g_consumerCurrent = 0;
    }
    if (g_bleDisconnectEvent) {
        g_bleDisconnectEvent = false;
        for (int i = 0; i < MAX_ACTIVE; i++) g_active[i].used = false;
        g_consumerCurrent = 0;
        g_mouseSent = 0;
        g_mouseActionButtons = 0;
        g_mouseJoyCount = 0;
    }
    static unsigned long lastBattMs = 0;
    if (millis() - lastBattMs > 30000) {
        lastBattMs = millis();
        if (g_bleHid) g_bleHid->setBatteryLevel(batteryPercent());
    }
    // Not connected: blink blue while waiting. The both-keys
    // hold progress blink takes precedence.
    static int lastBlinkPhase = -1;
    if (!g_bleConnected && !bothKeysHeld()) {
        int phase = (int)((millis() / 500) % 2);
        if (phase != lastBlinkPhase) {
            lastBlinkPhase = phase;
            uint8_t v = phase ? 60 : 0;
            setBodyLedRaw(0, 0, 0, v);
            setBodyLedRaw(1, 0, 0, v);
        }
    } else {
        lastBlinkPhase = -1;
    }
}

// Front switch: BLE position or not. A stable move away from
// the boot position restarts the device into the other mode.
static bool switchInBlePosition() { return digitalRead(PIN_SW_BLE) == HIGH; }
static void serviceSwitchFlip()
{
    static unsigned long changedSince = 0;
    if (switchInBlePosition() == g_bleMode) {
        changedSince = 0;
        return;
    }
    if (changedSince == 0) {
        changedSince = millis();
        return;
    }
    if (millis() - changedSince >= 150) {
        Serial.printf("[Mode] switch moved -> restarting into %s mode\n",
                      g_bleMode ? "USB" : "BLE");
        Serial.flush();
        delay(50);
        ESP.restart();
    }
}

// ------------------------------------------------- factory defaults
// Used while no user configuration is saved (userConfigured == 0).
// kind: 0=body key, 1=Chain Key, 2=Encoder, 3=Joystick.
// sub: body index / key order on the bus. ev: config event number.
static Action factoryDefault(int layer, int kind, int sub, int ev)
{
    Action a;
    auto key = [&](uint8_t mods, uint8_t kc) { a.type = ACT_KEY; a.mods = mods; a.code = kc; };
    auto cons = [&](uint16_t usage) { a.type = ACT_CONSUMER; a.code = usage; };
    if (layer == 0) {
        if (kind == 0) {  // body keys
            if (sub == 0) key(MOD_LCTRL, 0x06);                          // Ctrl+C
            else key(MOD_LCTRL, 0x19);                                   // Ctrl+V
        } else if (kind == 1) {  // Chain Key: C, D, E... per bus
            uint8_t kc = (uint8_t)(0x06 + sub);
            if (kc > 0x1D) kc = 0x1D;
            key(0, kc);
        } else if (kind == 2) {  // Encoder
            if (ev == 1) key(MOD_LCTRL, 0x2B);                           // Ctrl+Tab
            else if (ev == 2) key(MOD_LCTRL | MOD_LSHIFT, 0x2B);         // Ctrl+Shift+Tab
            else if (ev == 0) { a.type = ACT_LAYER_CYCLE; }
        } else if (kind == 3) {  // Joystick
            if (ev == 1) key(0, 0x4B);                                   // PgUp
            else if (ev == 2) key(0, 0x4E);                              // PgDn
            else if (ev == 3) key(MOD_LALT, 0x50);                       // Alt+Left
            else if (ev == 4) key(MOD_LALT, 0x4F);                       // Alt+Right
            else if (ev == 0) { a.type = ACT_LAYER_TOGGLE; a.code = 1; } // -> layer 2
        }
    } else if (layer == 1) {
        if (kind == 0) {  // body keys: media
            if (sub == 0) cons(0x00CD);                                  // Play/Pause
            else cons(0x00E2);                                           // Mute
        } else if (kind == 2) {
            if (ev == 1) cons(0x00E9);                                   // Volume +
            else if (ev == 2) cons(0x00EA);                              // Volume -
            else if (ev == 0) { a.type = ACT_LAYER_CYCLE; }
        } else if (kind == 3) {
            if (ev == 1) cons(0x006F);                                   // Brightness +
            else if (ev == 2) cons(0x0070);                              // Brightness -
            else if (ev == 3) cons(0x00B6);                              // Previous track
            else if (ev == 4) cons(0x00B5);                              // Next track
            else if (ev == 0) { a.type = ACT_LAYER_TOGGLE; a.code = 0; } // -> layer 1
        }
    } else {  // layers 3 and 4: only the way back / forward
        if (kind == 2 && ev == 0) { a.type = ACT_LAYER_CYCLE; }
        if (kind == 3 && ev == 0) { a.type = ACT_LAYER_TOGGLE; a.code = 0; }
    }
    return a;
}

// ------------------------------------------------------------ Chain bus
struct DevState {
    uint16_t id = 0;
    chain_device_type_t type = CHAIN_UNKNOWN_TYPE_CODE;
    bool btnPressed = false;
    int joyDirX = 0;  // active Joystick X direction event (3=left, 4=right, 0=none)
    int joyDirY = 0;  // active Joystick Y direction event (1=up, 2=down, 0=none)
    int keyOrder = -1;
    uint8_t uid[12] = {0};
    bool uidOk = false;
    int unitIdx = -1;  // index into g_cfg.units, -1 = unregistered
    int joyRot = 0;     // resolved orientation for a Joystick (0/90/180/270)
    bool mouseHeld = false;  // this Joystick is holding the left mouse button
    float mouseAccX = 0, mouseAccY = 0;  // fractional pointer movement
    unsigned long mouseLastMs = 0;
    int angleRole = 0;  // Chain Angle role: 0=none, 1=dimmer, 2=layer select
    int angleZone = -1; // layer-select zone, -1 = not yet read
    int8_t dispKind = 0;        // display units: 0 = unknown, 1 = digit shown, 2 = face shown
    int8_t dispLayer = -1;      // layer of the content shown (digit value / face colour)
    uint8_t facePrev[8] = {0};  // face rows currently on the unit (dispKind == 2)
    uint32_t faceVer = 0;       // face frame version currently on the unit
    unsigned long mouseRelMs = 0;  // mouse mode: click release pending (grace timer)
    // Encoder push double-click (v0.17.0): while encPend is set, a
    // push is waiting out the double-click window before its
    // single-push action fires (only used when a double-click
    // action is assigned in the current layer).
    bool encPend = false;
    bool encPendFired = false;  // pending single fired while still held
    bool encDblActive = false;  // double-click action fired, until release
    unsigned long encPendMs = 0;
    Action encPendSingle;       // actions captured at the first press
    Action encPendDouble;
};

struct Bus {
    const char *name;
    HardwareSerial *serial;
    int8_t rxPin;
    int8_t txPin;
    int8_t sigPin;  // pin a Unit Puzzle's data line lands on
    Chain chain;
    device_info_t infos[MAX_DEVICES_PER_BUS];
    device_list_t list;
    DevState devs[MAX_DEVICES_PER_BUS];
    int count = 0;
    bool puzzleMode = false;  // no Chain devices: drive a Puzzle here
};

static Bus g_buses[2];
static const int SRC_BODY_KEY1 = 1;
static const int SRC_BODY_KEY2 = 2;
// Chain source id: 1000 + bus*400 + devIndex*20 + config event
static int chainSource(int busIdx, int devIdx, int ev)
{
    return 1000 + busIdx * 400 + devIdx * 20 + ev;
}

static const char *typeName(chain_device_type_t t)
{
    switch (t) {
        case CHAIN_KEY_TYPE_CODE: return "Key";
        case CHAIN_ENCODER_TYPE_CODE: return "Encoder";
        case CHAIN_JOYSTICK_TYPE_CODE: return "Joystick";
        case CHAIN_MONO_TYPE_CODE: return "Mono";
        case CHAIN_RGB_TYPE_CODE: return "RGB";
        case CHAIN_ANGLE_TYPE_CODE: return "Angle";
        case CHAIN_TOF_TYPE_CODE: return "ToF";
        case CHAIN_SWITCH_TYPE_CODE: return "Switch";
        default: return "Other";
    }
}

static bool isSupported(chain_device_type_t t)
{
    return t == CHAIN_KEY_TYPE_CODE || t == CHAIN_ENCODER_TYPE_CODE || t == CHAIN_JOYSTICK_TYPE_CODE ||
           t == CHAIN_ANGLE_TYPE_CODE;
}

// Display-only units (no input events, no config slots): they show
// the current layer number.
static bool isDisplay(chain_device_type_t t)
{
    return t == CHAIN_MONO_TYPE_CODE || t == CHAIN_RGB_TYPE_CODE;
}

static int kindOf(chain_device_type_t t)
{
    if (t == CHAIN_KEY_TYPE_CODE) return 1;
    if (t == CHAIN_ENCODER_TYPE_CODE) return 2;
    if (t == CHAIN_JOYSTICK_TYPE_CODE) return 3;
    if (t == CHAIN_MONO_TYPE_CODE) return 4;
    if (t == CHAIN_RGB_TYPE_CODE) return 5;
    if (t == CHAIN_ANGLE_TYPE_CODE) return 6;
    return -1;
}

// DISPLAY_FLIP_BUS: 0 = BusA(5/6), 1 = BusB(47/48). Per ESPHome's
// DualKey page the left port is BusB (47/48) and the right port is
// BusA (5/6); a unit on the flip bus appears rotated 180 degrees
// (hardware-verified with Chain RGB in v0.4.1).
// Whole-setup rotation in quarter turns (v0.16.0): added on top of
// every unit's own orientation so the user can rotate the entire
// placement (body + units) without touching per-unit settings.
// The body keys are NOT swapped. Stored in the disp blob
// (g_disp.globalRot) and synced with this variable at load.
static int g_globalRot = 0;

static const int DISPLAY_FLIP_BUS = 1;

// Effective orientation of a unit in degrees. The stored value
// is a relative rotation from the standard mounting; the bus
// compensation (flip bus = 180, other = 0) and the whole-setup
// rotation are always added.
// At 90 degrees the top of the image points to 3 o'clock
// (clockwise as seen by the viewer); for Mono/RGB this value is
// sent to the device as-is.
static int resolveRotation(int unitIdx, int busIdx)
{
    int base = (busIdx == DISPLAY_FLIP_BUS) ? 180 : 0;
    int extra = (unitIdx >= 0) ? (g_cfg.units[unitIdx].flags & 0x03) * 90 : 0;
    return (base + extra + g_globalRot * 90) % 360;
}

// Resolve the action for a device event in the effective layer.
// Registered units (matched by UID) use their table; everything else
// uses the factory defaults.
static Action resolveDevAction(int busIdx, const DevState &dev, int devIdx, int ev)
{
    int layer = effLayer();
    int kind = kindOf(dev.type);
    if (g_cfg.userConfigured && dev.unitIdx >= 0) {
        return g_cfg.units[dev.unitIdx].actions[layer][ev];
    }
    int sub = (kind == 1) ? dev.keyOrder : 0;
    return factoryDefault(layer, kind, sub, ev);
}

static Action resolveBodyAction(int idx)
{
    int layer = effLayer();
    if (g_cfg.userConfigured) return g_cfg.body[layer][idx];
    return factoryDefault(layer, 0, idx, 0);
}

// Re-match connected devices against the (possibly new) config table.
static void refreshUnitIndexes()
{
    for (int b = 0; b < 2; b++) {
        for (int i = 0; i < g_buses[b].count; i++) {
            DevState &dev = g_buses[b].devs[i];
            dev.unitIdx = dev.uidOk ? findUnit(g_cfg, dev.uid) : -1;
            dev.joyRot = resolveRotation(dev.unitIdx, b);
            dev.angleRole = (dev.unitIdx >= 0) ? ((g_cfg.units[dev.unitIdx].flags >> 3) & 3) : 0;
        }
    }
}

static void setDeviceLed(Bus &bus, DevState &dev, bool bright)
{
    // BLE mode: input-unit LEDs stay off (body LED only).
    uint8_t v = g_bleMode ? 0 : scaleBri(bright ? g_cfg.ledDevPress : g_cfg.ledDevIdle);
    uint8_t rgb[3] = {v, v, v};
    uint8_t op = 0;
    bus.chain.setRGBValue(dev.id, 0, 1, rgb, 3, &op);
}

static void releaseBusSources(int busIdx)
{
    // a Joystick unplugged mid-hold must not leave the mouse
    // button stuck down
    for (int i = 0; i < g_buses[busIdx].count; i++) {
        DevState &dev = g_buses[busIdx].devs[i];
        if (dev.mouseHeld) {
            dev.mouseHeld = false;
            dev.mouseRelMs = 0;
            if (g_mouseJoyCount > 0) g_mouseJoyCount--;
        }
        dev.encPend = false;  // a pending double-click wait dies with the bus
        dev.encPendFired = false;
        dev.encDblActive = false;
    }
    applyMouseButtons();
    int base = 1000 + busIdx * 400;
    bool changed = false;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].source >= base && g_active[i].source < base + 400) {
            if (g_momentarySource == g_active[i].source) {
                g_momentaryLayer = -1;
                g_momentarySource = -1;
            }
            g_active[i].used = false;
            changed = true;
        }
    }
    if (changed) {
        sendCombinedReport();
        updateConsumer();
        updateMouseButtons();
    }
}

// ------------------------------------------------------- layer displays
// Chain Mono / RGB units show the effective layer number. RGB uses
// the layer colour (same palette as the body LEDs).
static uint16_t layerColor565(int layer)
{
    const uint8_t *c = LAYER_COLORS[layer];
    return (uint16_t)(((c[0] & 0xF8) << 8) | ((c[1] & 0xFC) << 3) | (c[2] >> 3));
}

static void pushLayerDigit(Bus &bus, DevState &dev)
{
    char digit = (char)('1' + effLayer());
    // The 5-wide glyph cell drawn at x=1 centres at dot 3, left of
    // the matrix centre; base x=2 centres all digits. '1' uses only
    // the left 3 columns of its cell, so it gets one extra dot.
    uint8_t x = (digit == '1') ? 3 : 2;
    uint8_t op = 0;
    if (dev.type == CHAIN_MONO_TYPE_CODE) {
        bus.chain.setMonoPrintChar(dev.id, digit, x, 1, &op);
    } else if (dev.type == CHAIN_RGB_TYPE_CODE) {
        bus.chain.setRGBPrintChar(dev.id, digit, x, 1, layerColor565(effLayer()), &op);
    }
}

static int g_displayLayer = -1;  // layer currently shown on the displays

// ------------------------------------------------- face displays
// Chain RGB / Mono (and Puzzle) normally show a small
// Stack-chan style face in the layer colour (Mono is 1-bit, so
// its face is just on/off). For 2 s after a layer change the
// layer digit takes over, then the face returns, smiling for a
// moment. The face blinks (eyes gone for ~130 ms only, so it
// never reads as a floating mouth), glances around, and smiles
// on key presses and at random. Design: DESIGN_FACE8x8.md.
// A frame is 8 rows; bit x of row y is the pixel at (x, y).
static uint8_t g_faceRows[8] = {0};
static uint32_t g_faceVer = 0;            // bumps when the frame changes
static unsigned long g_digitUntilMs = 0;  // layer digit shown until this time
static unsigned long g_blinkUntilMs = 0;
static unsigned long g_nextBlinkMs = 0;
static unsigned long g_nextGazeMs = 0;
static unsigned long g_gazeUntilMs = 0;
static int g_gazeX = 0, g_gazeY = 0;
static unsigned long g_nextSmileMs = 0;
static int g_inputGazeX = 0, g_inputGazeY = 0;  // gaze override from input devices
static unsigned long g_inputGazeUntilMs = 0;
static uint32_t g_rngState = 0x2545;

static uint32_t faceRnd(uint32_t n)
{
    g_rngState = g_rngState * 1103515245UL + 12345UL;
    return (g_rngState >> 16) % n;
}

static void buildFaceFrame()
{
    unsigned long now = millis();
    if (g_nextBlinkMs == 0) {  // first run: stagger the timers
        g_nextBlinkMs = now + 1800;
        g_nextGazeMs = now + 1200;
        g_nextSmileMs = now + 9000;
    }
    if ((long)(now - g_nextBlinkMs) >= 0) {
        g_blinkUntilMs = now + 130;
        g_nextBlinkMs = now + 2400 + faceRnd(2600);
    }
    if ((long)(now - g_nextGazeMs) >= 0) {
        static const int8_t DIRS[5][2] = {{0, 0}, {1, 0}, {-1, 0}, {0, -1}, {0, 1}};
        int pick = (faceRnd(10) < 5) ? 0 : 1 + (int)faceRnd(4);
        g_gazeX = DIRS[pick][0];
        g_gazeY = DIRS[pick][1];
        g_gazeUntilMs = now + 900 + faceRnd(900);
        g_nextGazeMs = g_gazeUntilMs + 500 + faceRnd(1400);
    }
    if ((long)(now - g_nextSmileMs) >= 0) {
        if (now + 800 > g_smileUntilMs) g_smileUntilMs = now + 800;
        g_nextSmileMs = now + 8000 + faceRnd(9000);
    }
    bool inputGaze = (long)(g_inputGazeUntilMs - now) > 0;
    int gx, gy;
    if (inputGaze) {
        gx = g_inputGazeX;
        gy = g_inputGazeY;
    } else {
        bool gazing = (long)(g_gazeUntilMs - now) > 0;
        gx = gazing ? g_gazeX : 0;
        gy = gazing ? g_gazeY : 0;
    }
    bool blinking = !inputGaze && (long)(g_blinkUntilMs - now) > 0;
    bool smiling = (long)(g_smileUntilMs - now) > 0;
    uint8_t rows[8] = {0};
    if (!blinking) {
        rows[3 + gy] |= (uint8_t)((1 << (2 + gx)) | (1 << (5 + gx)));
    }
    // Looking down puts the eyes one row above the mouth; drop
    // the mouth a dot as well so the two never merge (plan C).
    int mouthDy = (gy > 0) ? 1 : 0;
    if (smiling) {
        // mouth corners stay at the mouth row, the middle dips one more
        rows[5 + mouthDy] |= (uint8_t)((1 << 2) | (1 << 5));
        rows[6 + mouthDy] |= (uint8_t)((1 << 3) | (1 << 4));
    } else {
        rows[5 + mouthDy] |= 0x3C;  // mouth: x=2..5 (one row lower when looking down)
    }
    if (memcmp(rows, g_faceRows, 8) != 0) {
        memcpy(g_faceRows, rows, 8);
        g_faceVer++;
    }
}

// Draw the current face frame on a Chain display unit, writing
// only the pixels that changed (after a clear, when the unit
// shows something else or the layer colour changed).
static void pushFaceFrame(Bus &bus, DevState &dev)
{
    uint8_t op = 0;
    if (dev.dispKind != 2 || dev.dispLayer != effLayer()) {
        if (dev.type == CHAIN_MONO_TYPE_CODE) bus.chain.setMonoClear(dev.id, &op);
        else bus.chain.setRGBClear(dev.id, &op);
        memset(dev.facePrev, 0, sizeof(dev.facePrev));
    }
    uint16_t col = layerColor565(effLayer());
    for (int y = 0; y < 8; y++) {
        uint8_t diff = (uint8_t)(g_faceRows[y] ^ dev.facePrev[y]);
        for (int x = 0; x < 8; x++) {
            if (!((diff >> x) & 1)) continue;
            bool on = (g_faceRows[y] >> x) & 1;
            if (dev.type == CHAIN_MONO_TYPE_CODE) {
                bus.chain.setMonoPixel(dev.id, (uint8_t)x, (uint8_t)y, on, &op);
            } else {
                bus.chain.setRGBPixel(dev.id, (uint8_t)x, (uint8_t)y, on ? col : 0, &op);
            }
        }
    }
    memcpy(dev.facePrev, g_faceRows, sizeof(dev.facePrev));
    dev.dispKind = 2;
    dev.dispLayer = effLayer();
    dev.faceVer = g_faceVer;
}

static void pushDigitNow(Bus &bus, DevState &dev)
{
    uint8_t op = 0;
    if (dev.type == CHAIN_MONO_TYPE_CODE) bus.chain.setMonoClear(dev.id, &op);
    else bus.chain.setRGBClear(dev.id, &op);
    pushLayerDigit(bus, dev);
    dev.dispKind = 1;
    dev.dispLayer = effLayer();
}

// Show on one display unit what should be on it right now: the
// layer digit during the 2 s window after a layer change, the
// face otherwise. No bus traffic when already up to date.
// In BLE mode the configured behaviour applies instead:
// 0 = dark, 1 = digit window only, 2 = same as USB.
static int displayMode();  // defined with the display settings below
static void clearDisplay(Bus &bus, DevState &dev)
{
    uint8_t op = 0;
    if (dev.type == CHAIN_MONO_TYPE_CODE) bus.chain.setMonoClear(dev.id, &op);
    else if (dev.type == CHAIN_RGB_TYPE_CODE) bus.chain.setRGBClear(dev.id, &op);
    dev.dispKind = 0;
}
static void refreshDisplay(Bus &bus, DevState &dev)
{
    int mode = displayMode();
    if (mode == 0) return;  // dark (cleared at init)
    if ((long)(g_digitUntilMs - millis()) > 0) {
        if (dev.dispKind != 1 || dev.dispLayer != effLayer()) pushDigitNow(bus, dev);
    } else if (mode == 1) {
        if (dev.dispKind != 0) clearDisplay(bus, dev);  // digit window over
    } else {
        if (dev.dispKind != 2 || dev.faceVer != g_faceVer || dev.dispLayer != effLayer()) {
            pushFaceFrame(bus, dev);
        }
    }
}

static void refreshPuzzle(int busIdx);  // defined with the Puzzle code below

// ------------------------------------------------------- Puzzle display
// A Unit Puzzle (8x8 WS2812E matrix, no MCU) on a bus where no
// Chain device answers. Driven directly via NeoPixel on the bus's
// data-line pin. On both ports the Puzzle data position is the TX
// pin: BusA = GPIO6, BusB = GPIO48 (hardware-verified on BusB; the
// BusA side was dark until it was driven on GPIO6 too).
// Display brightness settings, stored as their own NVS blob,
// separate from the v3 config blob so assignments survive. Caps
// follow the official guidance: Unit Puzzle 10% (25 of 255),
// Chain RGB 50%. Chain Mono (levels 0..7) has no official cap.
static const uint8_t PZ_BRI_MAX = 25, RGB_BRI_MAX = 50, MONO_LVL_MAX = 7;
struct DispSettings {
    uint8_t magic;  // 0xD1
    uint8_t puzzle; // 0..25
    uint8_t rgb;    // 0..50 (%)
    uint8_t mono;   // 0..7 (level)
    uint8_t pzRot[2];  // Puzzle orientation per bus, 0..3 (x90 deg)
    uint8_t globalRot; // whole-setup rotation, 0..3 (x90 deg, v0.16.0)
    uint8_t bleDisp;   // display units in BLE mode (v0.20.0):
                       // 0=off, 1=layer digit only, 2=always (face)
};
static DispSettings g_disp = {0xD1, 25, 15, 3, {0, 0}, 0, 1};

static void dispSettingsLoad()
{
    Preferences prefs;
    prefs.begin("dualkey", true);
    DispSettings tmp = g_disp;
    size_t dl = prefs.getBytesLength("disp");
    if ((dl == sizeof(tmp) || dl == 7 || dl == 6 || dl == 4) &&
        prefs.getBytes("disp", &tmp, dl) == dl && tmp.magic == 0xD1) {
        g_disp = tmp;  // shorter blobs (v0.7-v0.15) leave the newer fields at 0
    } else if (prefs.isKey("pzbri")) {
        g_disp.puzzle = prefs.getUChar("pzbri", g_disp.puzzle);  // v0.6.0 migration
    }
    prefs.end();
    if (g_disp.puzzle > PZ_BRI_MAX) g_disp.puzzle = PZ_BRI_MAX;
    if (g_disp.rgb > RGB_BRI_MAX) g_disp.rgb = RGB_BRI_MAX;
    if (g_disp.mono > MONO_LVL_MAX) g_disp.mono = MONO_LVL_MAX;
    if (g_disp.pzRot[0] > 3) g_disp.pzRot[0] = 0;
    if (g_disp.pzRot[1] > 3) g_disp.pzRot[1] = 0;
    if (g_disp.globalRot > 3) g_disp.globalRot = 0;
    if (g_disp.bleDisp > 2) g_disp.bleDisp = 1;
    g_globalRot = g_disp.globalRot;
}
static void dispSettingsSave()
{
    Preferences prefs;
    prefs.begin("dualkey", false);
    prefs.putBytes("disp", &g_disp, sizeof(g_disp));
    prefs.end();
}
// Effective display behaviour: USB mode is always "always";
// BLE mode follows the configured bleDisp setting.
static int displayMode() { return g_bleMode ? g_disp.bleDisp : 2; }
static Adafruit_NeoPixel g_puzzle[2] = {
    Adafruit_NeoPixel(64, 6, NEO_GRB + NEO_KHZ800),
    Adafruit_NeoPixel(64, 48, NEO_GRB + NEO_KHZ800),
};
// Same 5x7 font the Chain Mono/RGB units carry (digits 1..4), so a
// Puzzle digit matches theirs. Columns, LSB = top pixel.
static const uint8_t DIGIT_FONT[4][5] = {
    {0x42, 0x7F, 0x40, 0x00, 0x00},  // 1
    {0x42, 0x61, 0x51, 0x49, 0x46},  // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31},  // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10},  // 4
};

static int puzzleIndex(int busIdx, int u, int v)
{
    // BusB (left port): calibrated on hardware - index 0 is the
    // top-right corner, columns run right to left, top to bottom.
    if (busIdx == 1) return (7 - u) * 8 + v;
    // BusA (right port): the unit sits rotated 180 degrees vs BusB.
    return u * 8 + (7 - v);
}

// Render a logical 8x8 image (bit x of row y) on a Puzzle,
// applying the per-bus orientation and the calibrated wiring.
static void puzzleRender(int busIdx, const uint8_t rows[8])
{
    Adafruit_NeoPixel &strip = g_puzzle[busIdx];
    const uint8_t *c = LAYER_COLORS[effLayer()];
    uint32_t color = strip.Color(c[0], c[1], c[2]);
    int rot = (g_disp.pzRot[busIdx] + g_globalRot) & 3;
    strip.clear();
    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++) {
            if (!((rows[y] >> x) & 1)) continue;
            int u = x, v = y;
            if (rot == 1) { int t = u; u = 7 - v; v = t; }
            else if (rot == 2) { u = 7 - u; v = 7 - v; }
            else if (rot == 3) { int t = u; u = v; v = 7 - t; }
            strip.setPixelColor(puzzleIndex(busIdx, u, v), color);
        }
    }
    strip.show();
}

static void drawPuzzleDigit(int busIdx)
{
    int layer = effLayer();
    uint8_t rows[8] = {0};
    int gx = (layer == 0) ? 3 : 2;  // '1' gets one extra dot, as on Chain displays
    for (int col = 0; col < 5; col++) {
        uint8_t bits = DIGIT_FONT[layer][col];
        for (int row = 0; row < 7; row++) {
            if ((bits >> row) & 1) rows[1 + row] |= (uint8_t)(1 << (gx + col));
        }
    }
    puzzleRender(busIdx, rows);
}

// What each Puzzle currently shows (same scheme as DevState).
static int8_t g_pzKind[2] = {0, 0};
static int8_t g_pzLayer[2] = {-1, -1};
static uint32_t g_pzFaceVer[2] = {0, 0};

static void refreshPuzzle(int busIdx)
{
    int mode = displayMode();
    if (mode == 0) return;  // dark (cleared at init)
    if ((long)(g_digitUntilMs - millis()) > 0) {
        if (g_pzKind[busIdx] != 1 || g_pzLayer[busIdx] != effLayer()) {
            drawPuzzleDigit(busIdx);
            g_pzKind[busIdx] = 1;
            g_pzLayer[busIdx] = effLayer();
        }
    } else if (mode == 1) {
        if (g_pzKind[busIdx] != 0) {  // digit window over
            g_puzzle[busIdx].clear();
            g_puzzle[busIdx].show();
            g_pzKind[busIdx] = 0;
        }
    } else if (g_pzKind[busIdx] != 2 || g_pzFaceVer[busIdx] != g_faceVer ||
               g_pzLayer[busIdx] != effLayer()) {
        puzzleRender(busIdx, g_faceRows);
        g_pzKind[busIdx] = 2;
        g_pzFaceVer[busIdx] = g_faceVer;
        g_pzLayer[busIdx] = effLayer();
    }
}

static void enterPuzzleMode(int busIdx)
{
    Bus &bus = g_buses[busIdx];
    bus.puzzleMode = true;
    g_puzzle[busIdx].begin();
    g_puzzle[busIdx].setBrightness(scaleBri(g_disp.puzzle));
    g_pzKind[busIdx] = 0;
    if (displayMode() == 0) {  // dark
        g_puzzle[busIdx].clear();
        g_puzzle[busIdx].show();
    } else {
        refreshPuzzle(busIdx);
    }
    Serial.printf("[%s] no Chain devices -> Puzzle display mode\n", bus.name);
}

// Chain Mono brightness is 8 coarse levels; map the configured
// level's percent through the master scale to the nearest level
// at or below the target.
static const uint8_t MONO_LEVEL_PCT[8] = {0, 3, 6, 13, 25, 44, 69, 97};
static mono_brightness_level_t scaledMonoLevel()
{
    int target = MONO_LEVEL_PCT[g_disp.mono] * g_briPct / 100;
    int lvl = 0;
    for (int i = 0; i < 8; i++) {
        if (MONO_LEVEL_PCT[i] <= target) lvl = i;
    }
    return (mono_brightness_level_t)lvl;
}

// Re-apply the display brightness settings everywhere and redraw,
// so a config-page change is visible immediately. All values pass
// through the master dimmer scale (g_briPct).
static void applyDispSettings()
{
    for (int b = 0; b < 2; b++) {
        Bus &bus = g_buses[b];
        if (bus.puzzleMode) {
            g_puzzle[b].setBrightness(scaleBri(g_disp.puzzle));
            g_pzKind[b] = 0;  // force a redraw at the new brightness
            refreshPuzzle(b);
            continue;
        }
        for (int i = 0; i < bus.count; i++) {
            DevState &dev = bus.devs[i];
            uint8_t op = 0;
            if (dev.type == CHAIN_RGB_TYPE_CODE) {
                bus.chain.setRGBBrightness(dev.id, (uint8_t)(g_disp.rgb * g_briPct / 100), &op);
                refreshDisplay(bus, dev);
            } else if (dev.type == CHAIN_MONO_TYPE_CODE) {
                bus.chain.setMonoBrightness(dev.id, scaledMonoLevel(), &op);
                refreshDisplay(bus, dev);
            }
        }
    }
}

// The master scale changed: push it out to every LED there is.
static void applyDimmer()
{
    refreshBodyLeds();
    for (int b = 0; b < 2; b++) {
        Bus &bus = g_buses[b];
        if (bus.puzzleMode) continue;
        for (int i = 0; i < bus.count; i++) {
            DevState &dev = bus.devs[i];
            if (isSupported(dev.type)) setDeviceLed(bus, dev, dev.btnPressed);
        }
    }
    applyDispSettings();
}

// Poll the Chain Angle units that hold a system role (config
// flags bits 3-4): role 1 = brightness dimmer, role 2 = layer
// select. Both read the same absolute knob position; neither
// stores anything.
// - Dimmer: the position IS the scale; with no dimmer unit
//   connected the scale falls back to 100%.
// - Layer select: zones split the range 40:20:20:40 with
//   hysteresis. The first read only records the zone (the layer
//   still boots at 1); afterwards crossing into a new zone sets
//   the base layer, so key-based layer actions keep working.
static const uint16_t ANGLE_ZONE_BOUNDS[3] = {1365, 2048, 2730};
static const int ANGLE_ZONE_HYST = 120;
static unsigned long g_lastAnglePollMs = 0;
static void pollAngleRoles()
{
    int dBus = -1, dDev = -1, lBus = -1, lDev = -1;
    for (int b = 0; b < 2; b++) {
        if (g_buses[b].puzzleMode) continue;
        for (int i = 0; i < g_buses[b].count; i++) {
            DevState &dev = g_buses[b].devs[i];
            if (dev.type != CHAIN_ANGLE_TYPE_CODE) continue;
            if (dev.angleRole == 1 && dBus < 0) { dBus = b; dDev = i; }
            if (dev.angleRole == 2 && lBus < 0) { lBus = b; lDev = i; }
        }
    }
    if (dBus < 0 && g_briPct != 100) {
        g_briPct = 100;
        applyDimmer();
        Serial.println("[Dimmer] unit gone -> scale 100%");
    }
    if (millis() - g_lastAnglePollMs < 30) return;
    g_lastAnglePollMs = millis();
    if (dBus >= 0) {
        DevState &dev = g_buses[dBus].devs[dDev];
        uint16_t adc = 0;
        if (g_buses[dBus].chain.getAngle12BitAdc(dev.id, &adc, 50) == CHAIN_OK) {
            int pct = (int)adc * 100 / 4095;
            if (pct <= 2) pct = 0;
            else if (pct >= 98) pct = 100;
            if (pct != g_briPct) {
                g_briPct = pct;
                applyDimmer();
                Serial.printf("[Dimmer] scale %d%%\n", pct);
            }
        }
    }
    if (lBus >= 0) {
        DevState &dev = g_buses[lBus].devs[lDev];
        uint16_t adc = 0;
        if (g_buses[lBus].chain.getAngle12BitAdc(dev.id, &adc, 50) == CHAIN_OK) {
            // The whole-setup rotation shifts the zone pattern by
            // the same quarter turns, so a remembered knob position
            // keeps its layer after the setup is rotated. This is
            // approximate (the knob travels ~280 deg, not a full
            // circle) and the sign is a best guess until it is
            // checked on hardware.
            int adcZ = g_globalRot ? ((int)adc + 4096 - g_globalRot * 1024) & 4095 : (int)adc;
            // Zone count follows the cycle limit: with fewer layers
            // in use the knob splits into that many zones (the ends
            // stay wider: L2 = 50%, L3 = 40:20:40, L4 = 40:20:20:40).
            static const uint16_t BOUNDS_L2[1] = {2048};
            static const uint16_t BOUNDS_L3[2] = {1638, 2458};
            int maxZ = cycleMaxLayer();
            const uint16_t *bounds = (maxZ == 1) ? BOUNDS_L2 : (maxZ == 2) ? BOUNDS_L3 : ANGLE_ZONE_BOUNDS;
            if (dev.angleZone < 0) {
                int z = 0;
                while (z < maxZ && adcZ >= bounds[z]) z++;
                dev.angleZone = z;
                Serial.printf("[LayerKnob] initial zone %d (layer stays %d)\n", z + 1, g_baseLayer + 1);
            } else {
                int z = dev.angleZone;
                if (z > maxZ) z = maxZ;  // limit was lowered since
                while (z < maxZ && adcZ >= (int)bounds[z] + ANGLE_ZONE_HYST) z++;
                while (z > 0 && adcZ < (int)bounds[z - 1] - ANGLE_ZONE_HYST) z--;
                if (z != dev.angleZone) {
                    dev.angleZone = z;
                    Serial.printf("[LayerKnob] zone -> %d\n", z + 1);
                    setBaseLayer(z);
                }
            }
        }
    }
}

static void updateDisplays()
{
    int layer = effLayer();
    if (layer == g_displayLayer) return;
    g_displayLayer = layer;
    // Show the digit for 2 s; the face then returns, smiling.
    g_digitUntilMs = millis() + 2000;
    if (g_digitUntilMs + 800 > g_smileUntilMs) g_smileUntilMs = g_digitUntilMs + 800;
    // the drawing itself happens in serviceDisplays()
}

// Advance the face animation and push any display whose content
// is stale (digit window transitions, blinks, gaze, smiles).
static void serviceDisplays()
{
    buildFaceFrame();
    for (int b = 0; b < 2; b++) {
        Bus &bus = g_buses[b];
        if (bus.puzzleMode) {
            refreshPuzzle(b);
            continue;
        }
        for (int i = 0; i < bus.count; i++) {
            DevState &dev = bus.devs[i];
            if (isDisplay(dev.type)) refreshDisplay(bus, dev);
        }
    }
}

// Set up a display unit found at enumeration and show the layer.
// The two Chain ports are mounted rotated 180 degrees to each
// other (same reason a Joystick reads inverted on one side), so
// displays on one bus need the device-side 180-degree rotation.
// The bus rule lives in resolveRotation() with the config helpers;
// a per-unit manual orientation overrides it.

static void initDisplay(int busIdx, Bus &bus, DevState &dev)
{
    uint8_t op = 0;
    int rot = resolveRotation(dev.unitIdx, busIdx);
    if (dev.type == CHAIN_MONO_TYPE_CODE) {
        bus.chain.setMonoMode(dev.id, MONO_PIXEL_MODE, &op);
        bus.chain.setMonoBrightness(dev.id, scaledMonoLevel(), &op);
        bus.chain.setMonoRotation(dev.id, (mono_rotation_t)(rot / 90), &op);
    } else if (dev.type == CHAIN_RGB_TYPE_CODE) {
        bus.chain.setRGBMode(dev.id, RGB_PIXEL_MODE, &op);
        bus.chain.setRGBBrightness(dev.id, (uint8_t)(g_disp.rgb * g_briPct / 100), &op);
        bus.chain.setRGBRotation(dev.id, (rgb_rotation_t)(rot / 90), &op);
    }
    if (displayMode() == 0) {  // dark: clear any leftover image
        clearDisplay(bus, dev);
        return;
    }
    dev.dispKind = 0;  // force a full redraw under the new settings
    refreshDisplay(bus, dev);
}

// Re-send mode/brightness/rotation to all connected displays.
// Needed when a committed config changes their orientation: the
// device-side rotation is otherwise only set at enumeration.
static void reinitDisplays()
{
    for (int b = 0; b < 2; b++) {
        Bus &bus = g_buses[b];
        if (bus.puzzleMode) continue;
        for (int i = 0; i < bus.count; i++) {
            if (isDisplay(bus.devs[i].type)) initDisplay(b, bus, bus.devs[i]);
        }
    }
}

// Set the whole-setup rotation (quarter turns), save it with the
// display settings and re-apply it everywhere: display devices get
// the new rotation, Puzzle frames redraw, Joystick direction
// rotations are re-resolved and the Angle layer knob re-derives
// its zone silently (no layer change).
static void setGlobalRotation(int rot)
{
    g_globalRot = rot & 3;
    g_disp.globalRot = (uint8_t)g_globalRot;
    dispSettingsSave();
    for (int b = 0; b < 2; b++) {
        Bus &bus = g_buses[b];
        if (bus.puzzleMode) { g_pzKind[b] = 0; continue; }
        for (int i = 0; i < bus.count; i++) {
            DevState &dev = bus.devs[i];
            if (dev.type == CHAIN_JOYSTICK_TYPE_CODE) dev.joyRot = resolveRotation(dev.unitIdx, b);
            if (dev.type == CHAIN_ANGLE_TYPE_CODE) dev.angleZone = -1;
        }
    }
    reinitDisplays();
    Serial.printf("[Rotate] global rotation -> %d deg\n", g_globalRot * 90);
}

static void rotateGlobalStep() { setGlobalRotation((g_globalRot + 1) & 3); }

static void enumerateBus(int busIdx)
{
    Bus &bus = g_buses[busIdx];
    releaseBusSources(busIdx);
    bus.count = 0;
    bus.list.count = 0;
    bus.list.devices = bus.infos;

    if (!bus.chain.isDeviceConnected()) {
        Serial.printf("[%s] no device connected\n", bus.name);
        return;
    }
    uint16_t num = 0;
    if (bus.chain.getDeviceNum(&num) != CHAIN_OK || num == 0) {
        Serial.printf("[%s] getDeviceNum failed / 0\n", bus.name);
        return;
    }
    if (num > MAX_DEVICES_PER_BUS) num = MAX_DEVICES_PER_BUS;
    bus.list.count = num;
    if (!bus.chain.getDeviceList(&bus.list)) {
        Serial.printf("[%s] getDeviceList failed\n", bus.name);
        return;
    }
    bus.count = num;
    int keyOrder = 0;
    bool orientMigrated = false;
    for (int i = 0; i < bus.count; i++) {
        DevState &dev = bus.devs[i];
        dev.id = bus.infos[i].id;
        dev.type = bus.infos[i].device_type;
        dev.btnPressed = false;
        dev.joyDirX = 0;
        dev.joyDirY = 0;
        dev.keyOrder = (dev.type == CHAIN_KEY_TYPE_CODE) ? keyOrder++ : -1;
        if (isSupported(dev.type) || isDisplay(dev.type)) {
            uint8_t op = 0;
            if (bus.chain.getUID(dev.id, UID_TYPE_12_BYTE, dev.uid, 12, &op, 200) == CHAIN_OK && op == 1) {
                dev.uidOk = true;
            }
        }
        dev.unitIdx = dev.uidOk ? findUnit(g_cfg, dev.uid) : -1;
        if (dev.unitIdx >= 0 && g_unitLegacyOrient[dev.unitIdx]) {
            // Legacy (v0.9.0-0.9.2) absolute orientation in bit2:
            // convert to the relative value that keeps the same
            // effective rotation on this bus, then clear the
            // manual bit (bit2 means layer-1 mouse mode in v5).
            uint8_t &f = g_cfg.units[dev.unitIdx].flags;
            int newQ = ((f & 3) - ((busIdx == DISPLAY_FLIP_BUS) ? 2 : 0) + 4) & 3;
            f = (uint8_t)((f & ~0x07) | newQ);
            g_unitLegacyOrient[dev.unitIdx] = false;
            orientMigrated = true;
        }
        dev.joyRot = resolveRotation(dev.unitIdx, busIdx);
        dev.angleRole = (dev.unitIdx >= 0) ? ((g_cfg.units[dev.unitIdx].flags >> 3) & 3) : 0;
        if (dev.uidOk) {
            char hex[25];
            for (int k = 0; k < 12; k++) sprintf(hex + k * 2, "%02X", dev.uid[k]);
            Serial.printf("[%s] #%d id=%d type=%s uid=%s tag=%02X%02X%02X%s\n", bus.name, i, dev.id,
                          typeName(dev.type), hex, dev.uid[9], dev.uid[10], dev.uid[11],
                          dev.unitIdx >= 0 ? " (registered)" : "");
        } else {
            Serial.printf("[%s] #%d id=%d type=%s%s\n", bus.name, i, dev.id, typeName(dev.type),
                          isSupported(dev.type) ? " (UID read failed)" : " (not supported)");
        }
        if (isSupported(dev.type)) {
            uint8_t op = 0;
            bus.chain.setRGBLight(dev.id, g_bleMode ? 0 : 50, &op);
            setDeviceLed(bus, dev, false);
            // Pause the unit's own click detection: its LED fade overlay
            // (click=green / double=blue / long=red, full brightness) is
            // added after the unit's brightness scaling, so host LED
            // settings cannot dim it. Button state is polled as a raw pin
            // level (0xE1), which keeps working with detection paused.
            // The mode is RAM-only in the unit, so send it every time.
            uint8_t mop = 0;
            if (dev.type == CHAIN_KEY_TYPE_CODE) {
                bus.chain.setKeyButtonMode(dev.id, CHAIN_BUTTON_NONE_REPORT_MODE, &mop);
            } else if (dev.type == CHAIN_ENCODER_TYPE_CODE) {
                bus.chain.setEncoderButtonMode(dev.id, CHAIN_BUTTON_NONE_REPORT_MODE, &mop);
            } else if (dev.type == CHAIN_JOYSTICK_TYPE_CODE) {
                bus.chain.setJoystickButtonMode(dev.id, CHAIN_BUTTON_NONE_REPORT_MODE, &mop);
            }
        }
        if (isDisplay(dev.type)) {
            initDisplay(busIdx, bus, dev);
        }
    }
    if (orientMigrated) {
        configSave();
        legacyOrientSave();
        Serial.println("[Cfg] orientation settings converted to relative values");
    }
}

// ------------------------------------------------------------- polling
static void pollKeyDevice(int busIdx, Bus &bus, int devIdx)
{
    DevState &dev = bus.devs[devIdx];
    uint8_t st = 0;
    if (bus.chain.getKeyButtonStatus(dev.id, &st, 50) != CHAIN_OK) return;
    bool pressed = (st == BTN_PRESSED_LEVEL);
    if (pressed != dev.btnPressed) {
        dev.btnPressed = pressed;
        Serial.printf("[%s] Key id=%d %s (raw=%d)\n", bus.name, dev.id, pressed ? "DOWN" : "UP", st);
        if (pressed) pressAction(chainSource(busIdx, devIdx, 0), resolveDevAction(busIdx, dev, devIdx, 0));
        else releaseSource(chainSource(busIdx, devIdx, 0));
        setDeviceLed(bus, dev, pressed);
    }
}

// Encoder push with double-click detection (v0.17.0, event 3).
// When a double-click action is assigned in the current layer, a
// push waits out the window (300 ms): a second press inside it
// fires the double-click action instead of the single one, and
// the single action fires when the window ends (as a hold if the
// button is still down, as a tap if it was already released).
// With no double-click assignment the push fires immediately,
// exactly as before.
static const unsigned long ENC_DBLCLICK_MS = 300;

static void encPushDown(int busIdx, Bus &bus, int devIdx)
{
    DevState &dev = bus.devs[devIdx];
    if (dev.encPend) {
        dev.encPend = false;
        dev.encDblActive = true;
        pressAction(chainSource(busIdx, devIdx, 3), dev.encPendDouble);
        Serial.printf("[%s] Encoder id=%d double-click\n", bus.name, dev.id);
        return;
    }
    Action single = resolveDevAction(busIdx, dev, devIdx, 0);
    Action dbl = resolveDevAction(busIdx, dev, devIdx, 3);
    if (dbl.type != ACT_NONE) {
        dev.encPend = true;
        dev.encPendFired = false;
        dev.encPendMs = millis();
        dev.encPendSingle = single;
        dev.encPendDouble = dbl;
    } else {
        pressAction(chainSource(busIdx, devIdx, 0), single);
    }
}

static void encPushUp(int busIdx, Bus &bus, int devIdx)
{
    DevState &dev = bus.devs[devIdx];
    if (dev.encDblActive) {
        dev.encDblActive = false;
        releaseSource(chainSource(busIdx, devIdx, 3));
    } else if (dev.encPendFired) {
        dev.encPendFired = false;
        releaseSource(chainSource(busIdx, devIdx, 0));
    } else if (!dev.encPend) {
        releaseSource(chainSource(busIdx, devIdx, 0));
    }
    // encPend && !encPendFired: still waiting; the single action
    // fires as a tap when the window ends (see pollEncoderDevice).
}

static void pollEncoderDevice(int busIdx, Bus &bus, int devIdx)
{
    DevState &dev = bus.devs[devIdx];
    int16_t inc = 0;
    if (bus.chain.getEncoderIncValue(dev.id, &inc, 50) == CHAIN_OK && inc != 0) {
        Serial.printf("[%s] Encoder id=%d inc=%d\n", bus.name, dev.id, inc);
        int steps = abs((int)inc);
        if (steps > 4) steps = 4;
        bool cw = (inc * ENC_CW_SIGN) > 0;
        // The face displays glance the way the knob turns.
        g_inputGazeX = cw ? 1 : -1;
        g_inputGazeY = 0;
        g_inputGazeUntilMs = millis() + 350;
        int ev = cw ? 1 : 2;
        for (int s = 0; s < steps; s++) {
            pressAction(chainSource(busIdx, devIdx, ev), resolveDevAction(busIdx, dev, devIdx, ev), 60, false);
        }
    }
    uint8_t st = 0;
    if (bus.chain.getEncoderButtonStatus(dev.id, &st, 50) == CHAIN_OK) {
        bool pressed = (st == BTN_PRESSED_LEVEL);
        if (pressed != dev.btnPressed) {
            dev.btnPressed = pressed;
            Serial.printf("[%s] Encoder id=%d button %s (raw=%d)\n", bus.name, dev.id,
                          pressed ? "DOWN" : "UP", st);
            if (pressed) encPushDown(busIdx, bus, devIdx);
            else encPushUp(busIdx, bus, devIdx);
            setDeviceLed(bus, dev, pressed);
        }
    }
    if (dev.encPend && millis() - dev.encPendMs >= ENC_DBLCLICK_MS) {
        dev.encPend = false;
        if (dev.btnPressed) {
            dev.encPendFired = true;  // hold starts late; release pairs in encPushUp
            pressAction(chainSource(busIdx, devIdx, 0), dev.encPendSingle);
        } else {
            pressAction(chainSource(busIdx, devIdx, 0), dev.encPendSingle);
            releaseSource(chainSource(busIdx, devIdx, 0));
        }
    }
}

static unsigned long g_lastJoyLogMs = 0;

static void pollJoystickDevice(int busIdx, Bus &bus, int devIdx)
{
    DevState &dev = bus.devs[devIdx];
    // Mouse-move mode is per layer: the current effective
    // layer's bit in the unit's flags decides. Checked every
    // poll, so layer switches and config commits apply at once.
    bool mouseMode = (dev.unitIdx >= 0) &&
                     ((g_cfg.units[dev.unitIdx].flags & JOY_MOUSE_BIT[effLayer()]) != 0);
    if (!mouseMode && dev.mouseHeld) {
        // left mouse mode (layer switch / config change) while held
        dev.mouseHeld = false;
        dev.mouseRelMs = 0;
        if (g_mouseJoyCount > 0) g_mouseJoyCount--;
        applyMouseButtons();
    }
    if (mouseMode && dev.mouseHeld && dev.mouseRelMs != 0 &&
        millis() - dev.mouseRelMs >= 200 && !dev.btnPressed) {
        // The push really ended. The 200 ms grace bridges the
        // switch's mechanical dropouts while the stick is tilted,
        // which used to break drags halfway.
        dev.mouseHeld = false;
        dev.mouseRelMs = 0;
        if (g_mouseJoyCount > 0) g_mouseJoyCount--;
        applyMouseButtons();
    }
    int8_t x = 0, y = 0;
    if (bus.chain.getJoystickMappedInt8Value(dev.id, &x, &y, 50) == CHAIN_OK) {
        // Rotate the stick vector by the unit's effective
        // orientation (the unit is mounted rotated by that much
        // clockwise). Base calibration (v0.9.5, right bus at
        // rotation 0): raw right = +x, raw up = +y. The 90/270
        // transforms were swapped in v0.14.0 on a hardware report
        // (they behaved as each other and clashed with the display
        // units' orientation sense).
        if (dev.joyRot == 90) {
            int8_t t = x; x = (int8_t)(-y); y = t;
        } else if (dev.joyRot == 180) {
            x = (int8_t)(-x); y = (int8_t)(-y);
        } else if (dev.joyRot == 270) {
            int8_t t = x; x = y; y = (int8_t)(-t);
        }
        // The face displays follow the stick: while it is
        // tilted, the gaze override aims the eyes the same way.
        {
            int exg = (int)x * JOY_X_SIGN;
            if (abs(exg) > 50 || abs((int)y) > 50) {
                g_inputGazeX = (abs(exg) > 50) ? ((exg > 0) ? 1 : -1) : 0;
                // raw up is +y, screen up is -1
                g_inputGazeY = (abs((int)y) > 50) ? (((int)y > 0) ? -1 : 1) : 0;
                g_inputGazeUntilMs = millis() + 300;
            }
        }
        if ((abs(x) > 30 || abs(y) > 30) && millis() - g_lastJoyLogMs > 300) {
            g_lastJoyLogMs = millis();
            Serial.printf("[%s] Joystick id=%d x=%d y=%d\n", bus.name, dev.id, x, y);
        }
        if (mouseMode) {
            // Mouse-move mode: tilt is pointer velocity. The
            // orientation transform above has already been
            // applied, so x/y are in viewer terms here.
            unsigned long nowMs = millis();
            if (nowMs - dev.mouseLastMs >= 8) {
                dev.mouseLastMs = nowMs;
                int vx = (int)x * JOY_X_SIGN;                    // + = right
                int vy = JOY_UP_IS_NEGATIVE ? (int)y : -(int)y;  // screen: + = down
                auto axisStep = [](int v) -> float {
                    const int DZ = 18;
                    int a = abs(v);
                    if (a <= DZ) return 0.0f;
                    float f = (float)(a - DZ) / (float)(127 - DZ);  // 0..1
                    float sp = f * 1.8f + f * f * 16.8f;           // px per step (~1.2x of the original curve; 1.5x in v0.15.0 was too fast)
                    return (v < 0) ? -sp : sp;
                };
                dev.mouseAccX += axisStep(vx);
                dev.mouseAccY += axisStep(vy);
                int mx = (int)dev.mouseAccX;
                int my = (int)dev.mouseAccY;
                if (mx != 0 || my != 0) {
                    dev.mouseAccX -= mx;
                    dev.mouseAccY -= my;
                    if (mx > 127) mx = 127; else if (mx < -127) mx = -127;
                    if (my > 127) my = 127; else if (my < -127) my = -127;
                    hidMouseMove((int8_t)mx, (int8_t)my);
                }
            }
        } else {
            // X and Y axes are judged independently, so a diagonal
            // tilt presses both directions at once (e.g. W+D for
            // diagonal movement in games). Config events for
            // directions are 1..4 (up/down/left/right).
            int ex = (int)x * JOY_X_SIGN;
            int dirX = 0, dirY = 0;
            if (ex >= JOY_THRESHOLD) dirX = 4;
            else if (ex <= -JOY_THRESHOLD) dirX = 3;
            bool up = JOY_UP_IS_NEGATIVE ? (y <= -JOY_THRESHOLD) : (y >= JOY_THRESHOLD);
            bool down = JOY_UP_IS_NEGATIVE ? (y >= JOY_THRESHOLD) : (y <= -JOY_THRESHOLD);
            if (up) dirY = 1;
            else if (down) dirY = 2;
            if (dirX != dev.joyDirX || dirY != dev.joyDirY) {
                if (dev.joyDirX != 0 && dev.joyDirX != dirX)
                    releaseSource(chainSource(busIdx, devIdx, dev.joyDirX));
                if (dev.joyDirY != 0 && dev.joyDirY != dirY)
                    releaseSource(chainSource(busIdx, devIdx, dev.joyDirY));
                // a tilt moves the gaze only - no smile
                if (dirX != 0 && dirX != dev.joyDirX)
                    pressAction(chainSource(busIdx, devIdx, dirX), resolveDevAction(busIdx, dev, devIdx, dirX), 0, false);
                if (dirY != 0 && dirY != dev.joyDirY)
                    pressAction(chainSource(busIdx, devIdx, dirY), resolveDevAction(busIdx, dev, devIdx, dirY), 0, false);
                Serial.printf("[%s] Joystick id=%d dirX=%d dirY=%d\n", bus.name, dev.id, dirX, dirY);
                dev.joyDirX = dirX;
                dev.joyDirY = dirY;
            }
        }
    }
    uint8_t st = 0;
    if (bus.chain.getJoystickButtonStatus(dev.id, &st, 50) == CHAIN_OK) {
        bool pressed = (st == BTN_PRESSED_LEVEL);
        if (pressed != dev.btnPressed) {
            dev.btnPressed = pressed;
            Serial.printf("[%s] Joystick id=%d button %s (raw=%d)\n", bus.name, dev.id,
                          pressed ? "DOWN" : "UP", st);
            if (mouseMode) {
                // push = left mouse button (held = drag). A raw
                // release only starts the grace timer; the click
                // is dropped by the expiry check above if the
                // push does not come back within 200 ms.
                if (pressed) {
                    dev.mouseRelMs = 0;
                    if (!dev.mouseHeld) {
                        dev.mouseHeld = true;
                        g_mouseJoyCount++;
                        applyMouseButtons();
                        // a push here is a click: it smiles (a tilt never does)
                        if (millis() + 600 > g_smileUntilMs) g_smileUntilMs = millis() + 600;
                    }
                } else if (dev.mouseHeld && dev.mouseRelMs == 0) {
                    dev.mouseRelMs = millis();
                }
            }
            else if (pressed) pressAction(chainSource(busIdx, devIdx, 0), resolveDevAction(busIdx, dev, devIdx, 0));
            else releaseSource(chainSource(busIdx, devIdx, 0));
            setDeviceLed(bus, dev, pressed);
        }
    }
}

static void pollBus(int busIdx)
{
    Bus &bus = g_buses[busIdx];
    for (int i = 0; i < bus.count; i++) {
        switch (bus.devs[i].type) {
            case CHAIN_KEY_TYPE_CODE: pollKeyDevice(busIdx, bus, i); break;
            case CHAIN_ENCODER_TYPE_CODE: pollEncoderDevice(busIdx, bus, i); break;
            case CHAIN_JOYSTICK_TYPE_CODE: pollJoystickDevice(busIdx, bus, i); break;
            default: break;
        }
    }
}

// ------------------------------------------------------------ body keys
static void pollBodyKeys()
{
    for (int i = 0; i < 2; i++) {
        BodyKey &k = g_bodyKeys[i];
        bool raw = (digitalRead(k.pin) == LOW);
        if (raw != k.rawPressed) {
            k.rawPressed = raw;
            k.lastChangeMs = millis();
        }
        if (k.rawPressed != k.stablePressed && millis() - k.lastChangeMs >= 20) {
            k.stablePressed = k.rawPressed;
            Serial.printf("[Body] Key%d %s\n", i + 1, k.stablePressed ? "DOWN" : "UP");
            if (k.stablePressed) pressAction(k.src, resolveBodyAction(i));
            else releaseSource(k.src);
            refreshBodyLeds();
        }
    }
}

// ------------------------------------------- download mode entry (both keys)
static unsigned long g_bothPressedSince = 0;
static bool g_bootloaderTriggered = false;
static bool g_bondClearDone = false;  // BLE 5 s hold fired this episode
static bool bothKeysHeld() { return g_bothPressedSince != 0; }

static void enterDownloadMode()
{
    g_bootloaderTriggered = true;
    for (int i = 0; i < MAX_ACTIVE; i++) g_active[i].used = false;
    sendCombinedReport();
    if (g_consumerCurrent != 0) {
        Consumer.release();
        g_consumerCurrent = 0;
    }
    Serial.println("[Body] Both keys held 3s -> rebooting into USB download mode");
    Serial.flush();
    for (int i = 0; i < 3; i++) {  // farewell blink
        setBodyLedMono(0, 140);
        setBodyLedMono(1, 140);
        delay(120);
        setBodyLedMono(0, 0);
        setBodyLedMono(1, 0);
        delay(120);
    }
    usb_persist_restart(RESTART_BOOTLOADER);  // does not return on success
    Serial.println("[Body] usb_persist_restart failed");
}

static void checkBootloaderCombo()
{
    bool both = (digitalRead(PIN_KEY1) == LOW) && (digitalRead(PIN_KEY2) == LOW);
    if (!both) {
        if (g_bothPressedSince != 0 && !g_bootloaderTriggered) refreshBodyLeds();
        g_bothPressedSince = 0;
        g_bondClearDone = false;
        return;
    }
    releaseSource(SRC_BODY_KEY1);
    releaseSource(SRC_BODY_KEY2);
    if (g_bootloaderTriggered) return;
    if (g_bothPressedSince == 0) {
        g_bothPressedSince = millis();
        // Chord: a deliberate both-keys press is a system gesture.
        // What it does is configurable in the config page (chordMode):
        // cycle the layer, rotate the whole setup by +90 deg, or
        // nothing. Fires once per press episode; individual body
        // actions stay suppressed while both keys are held. In
        // USB mode the 3 s download-mode hold below stays active;
        // in BLE mode a 5 s hold clears the bond instead.
        int cm = chordMode();
        if (cm == 1) {
            cycleLayer();
            Serial.printf("[Body] Both keys pressed -> layer %d\n", g_baseLayer + 1);
        } else if (cm == 2) {
            rotateGlobalStep();
            Serial.printf("[Body] Both keys pressed -> rotate %d deg\n", g_globalRot * 90);
        }
        return;
    }
    unsigned long held = millis() - g_bothPressedSince;
    if (held >= 1000) {  // progress feedback: blink while holding
        uint8_t v = ((millis() / 200) % 2 == 0) ? 90 : 10;
        setBodyLedMono(0, v);
        setBodyLedMono(1, v);
    }
    if (g_bleMode) {
        // BLE mode: 5 s hold clears the bond instead of entering
        // download mode (that stays a USB-mode gesture; Key1 held
        // while plugging USB always works regardless of mode).
        if (held >= 5000 && !g_bondClearDone) {
            g_bondClearDone = true;
            bleClearBonds();
            for (int i = 0; i < 3; i++) {  // confirmation blink
                setBodyLedMono(0, 140);
                setBodyLedMono(1, 140);
                delay(120);
                setBodyLedMono(0, 0);
                setBodyLedMono(1, 0);
                delay(120);
            }
        }
    } else if (held >= 3000) {
        enterDownloadMode();
    }
}

// ------------------------------------------- WebHID config protocol
// 32-byte reports. Byte 0 = command. See DESIGN_STAGE2.md.
//   0x01 INFO     -> proto/fw versions, layers, slots, config size, user flag
//   0x02 LIST     req[1]=bus -> device types on that bus (3 bytes each)
//   0x03 READ     req[1..2]=offset -> config bytes (materialized, see below)
//   0x04 WRITE    req[1..2]=offset, req[3]=len, data at req[4..] -> staging
//   0x05 COMMIT   validate staging (magic/version/CRC) -> apply + save NVS
//   0x06 DEFAULTS factory defaults (dynamic) + save
//   0x07 GET_LAYER-> base layer, effective layer
// Config blob layout (little endian), format v3:
//   0..3 magic "CDK2", 4..5 version=3, 6 userConfigured, 7 sysFlags,
//   8..11 LED brightness: dev idle, dev press, body idle, body press,
//   12.. body actions: (layer*2 + key) * 4 bytes each, 32 bytes total,
//   44.. unit entries, 96 bytes each x 16: uid[12], type u16, used u8,
//        flags u8 (bit0 = joystick invert), actions (layer*5+ev)*4.
//   Each action = [code lo, code hi, type, mods].
//   Last 4 bytes: CRC32 (IEEE) over all preceding bytes.
static const uint8_t CMD_INFO = 0x01, CMD_LIST = 0x02, CMD_READ = 0x03, CMD_WRITE = 0x04,
                     CMD_COMMIT = 0x05, CMD_DEFAULTS = 0x06, CMD_GET_LAYER = 0x07,
                     CMD_DISP_GET = 0x08, CMD_DISP_SET = 0x09, CMD_ORIENT_PREVIEW = 0x0A,
                     CMD_SET_LAYER = 0x0B, CMD_ROT_SET = 0x0C, CMD_BLE_CLEAR = 0x0D;

// Build the config image the page should see: the live table, with
// factory defaults materialized for connected units that have no stored
// (or no non-empty) actions, and for the body keys while no user
// configuration exists. Newly seen units claim a free table slot in the
// image only (they become permanent when the page writes it back).
static void buildReadImage(uint8_t *out)
{
    memcpy(out, &g_cfg, sizeof(Config));
    Config *img = (Config *)out;
    if (!g_cfg.userConfigured) {
        for (int layer = 0; layer < NUM_LAYERS; layer++) {
            for (int i = 0; i < 2; i++) {
                Action &slot = img->body[layer][i];
                if (slot.type == ACT_NONE) slot = factoryDefault(layer, 0, i, 0);
            }
        }
    }
    for (int b = 0; b < 2; b++) {
        Bus &bus = g_buses[b];
        for (int d = 0; d < bus.count; d++) {
            DevState &dev = bus.devs[d];
            int kind = kindOf(dev.type);
            if (kind < 0 || !dev.uidOk) continue;
            int ui = findUnit(*img, dev.uid);
            bool fresh = false;
            if (ui < 0) {
                for (int i = 0; i < MAX_UNITS; i++) {
                    if (!img->units[i].used) { ui = i; break; }
                }
                if (ui < 0) continue;  // table full
                memset(&img->units[ui], 0, sizeof(UnitConfig));
                memcpy(img->units[ui].uid, dev.uid, 12);
                img->units[ui].type = (uint16_t)dev.type;
                img->units[ui].used = 1;
                fresh = true;
            }
            bool inLive = findUnit(g_cfg, dev.uid) >= 0;
            if (!g_cfg.userConfigured || (fresh && !inLive)) {
                int sub = (kind == 1) ? dev.keyOrder : 0;
                for (int layer = 0; layer < NUM_LAYERS; layer++) {
                    for (int ev = 0; ev < EVENTS_PER_DEV; ev++) {
                        Action &slot = img->units[ui].actions[layer][ev];
                        if (slot.type == ACT_NONE) slot = factoryDefault(layer, kind, sub, ev);
                    }
                }
            }
        }
    }
    img->crc32 = configCrc(*img);
}

static void sendVendorResponse(const uint8_t *resp)
{
    VendorHID.write(resp, 32);
    VendorHID.flush();
}

static void handleVendorReport(const uint8_t *req)
{
    uint8_t resp[32];
    memset(resp, 0, sizeof(resp));
    resp[0] = req[0];
    switch (req[0]) {
        case CMD_INFO: {
            resp[1] = 2;  // protocol version
            resp[2] = 0;  // fw major
            resp[3] = 20;  // fw minor
            resp[4] = NUM_LAYERS;
            resp[5] = MAX_UNITS;
            uint16_t sz = sizeof(Config);
            resp[6] = sz & 0xFF;
            resp[7] = sz >> 8;
            resp[8] = g_cfg.userConfigured;
            resp[9] = 1;  // fw patch level (v0.20.1)
            resp[10] = batteryPercent();
            resp[11] = batteryCharging() ? 1 : 0;
            break;
        }
        case CMD_LIST: {
            // req[1]=bus, req[2]=start index. Up to 2 devices per report:
            // per device: type (2 bytes) + UID (12 bytes).
            int b = req[1] < 2 ? req[1] : 0;
            int startIdx = req[2];
            Bus &bus = g_buses[b];
            resp[1] = b;
            resp[2] = bus.count;
            int n = 0;
            for (int i = startIdx; i < bus.count && n < 2; i++, n++) {
                uint16_t t = (uint16_t)bus.devs[i].type;
                resp[4 + n * 14] = t & 0xFF;
                resp[5 + n * 14] = t >> 8;
                memcpy(&resp[6 + n * 14], bus.devs[i].uid, 12);
            }
            resp[3] = n;
            break;
        }
        case CMD_READ: {
            static uint8_t img[sizeof(Config)];
            buildReadImage(img);
            uint16_t off = req[1] | (req[2] << 8);
            resp[1] = 0;
            resp[2] = req[1];
            resp[3] = req[2];
            int len = 0;
            if (off < sizeof(Config)) {
                len = sizeof(Config) - off;
                if (len > 27) len = 27;
                memcpy(&resp[5], img + off, len);
            }
            resp[4] = len;
            break;
        }
        case CMD_WRITE: {
            if (!g_stagingValid) {
                memcpy(&g_staging, &g_cfg, sizeof(Config));
                g_stagingValid = true;
            }
            uint16_t off = req[1] | (req[2] << 8);
            int len = req[3];
            if (len > 28) len = 28;
            if (off + len <= sizeof(Config)) {
                memcpy((uint8_t *)&g_staging + off, &req[4], len);
                resp[1] = 0;
            } else {
                resp[1] = 1;
            }
            break;
        }
        case CMD_COMMIT: {
            if (g_stagingValid && configHeaderOk(g_staging)) {
                g_cfg = g_staging;
                for (int i = 0; i < MAX_UNITS; i++) g_unitLegacyOrient[i] = false;
                legacyOrientSave();
                configSave();
                refreshUnitIndexes();
                reinitDisplays();
                resp[1] = 0;
                Serial.println("[Cfg] committed via WebHID");
            } else {
                resp[1] = 1;
                Serial.println("[Cfg] commit rejected (bad header/CRC)");
            }
            g_stagingValid = false;
            break;
        }
        case CMD_DEFAULTS: {
            configSetDefaults();
            for (int i = 0; i < MAX_UNITS; i++) g_unitLegacyOrient[i] = false;
            legacyOrientSave();
            configSave();
            refreshUnitIndexes();
            reinitDisplays();
            resp[1] = 0;
            Serial.println("[Cfg] reset to factory defaults via WebHID");
            break;
        }
        case CMD_GET_LAYER: {
            resp[1] = g_baseLayer;
            resp[2] = effLayer();
            break;
        }
        case CMD_ORIENT_PREVIEW: {
            // req[1..12] = unit UID, req[13] = orientation
            // (0..3 = x90 degrees, 0xFF = auto bus rule). Applies
            // to the live device only; nothing is stored.
            resp[1] = 1;
            for (int b = 0; b < 2 && resp[1] != 0; b++) {
                Bus &bus = g_buses[b];
                if (bus.puzzleMode) continue;
                for (int i = 0; i < bus.count; i++) {
                    DevState &dev = bus.devs[i];
                    if (!dev.uidOk || memcmp(dev.uid, req + 1, 12) != 0) continue;
                    // req[13] is the relative value (x90 deg); the
                    // effective orientation adds the bus baseline
                    // and the whole-setup rotation.
                    int baseQ = (b == DISPLAY_FLIP_BUS) ? 2 : 0;
                    int rot = ((baseQ + (req[13] & 3) + g_globalRot) % 4) * 90;
                    uint8_t op = 0;
                    if (dev.type == CHAIN_MONO_TYPE_CODE) {
                        bus.chain.setMonoRotation(dev.id, (mono_rotation_t)(rot / 90), &op);
                        dev.dispKind = 0;  // redraw under the new rotation
                        refreshDisplay(bus, dev);
                        resp[1] = 0;
                    } else if (dev.type == CHAIN_RGB_TYPE_CODE) {
                        bus.chain.setRGBRotation(dev.id, (rgb_rotation_t)(rot / 90), &op);
                        dev.dispKind = 0;
                        refreshDisplay(bus, dev);
                        resp[1] = 0;
                    } else if (dev.type == CHAIN_JOYSTICK_TYPE_CODE) {
                        dev.joyRot = rot;
                        resp[1] = 0;
                    }
                    if (resp[1] == 0) Serial.printf("[Orient] preview %s -> %d deg\n", typeName(dev.type), rot);
                }
            }
            break;
        }
        case CMD_SET_LAYER: {
            // req[1] = base layer (0..3). Page-side layer switch.
            if (req[1] < NUM_LAYERS) {
                setBaseLayer(req[1]);
                resp[1] = 0;
            } else {
                resp[1] = 1;
            }
            break;
        }
        case CMD_DISP_GET: {
            resp[1] = g_disp.puzzle;
            resp[2] = g_disp.rgb;
            resp[3] = g_disp.mono;
            resp[4] = g_disp.pzRot[0];
            resp[5] = g_disp.pzRot[1];
            resp[6] = (uint8_t)g_globalRot;
            resp[7] = g_disp.bleDisp;
            break;
        }
        case CMD_BLE_CLEAR: {
            // Schedule a bond clear for the next BLE-mode boot
            // (the BLE stack is not running in USB mode).
            Preferences prefs;
            prefs.begin("dualkey", false);
            prefs.putUChar("bleclr", 1);
            prefs.end();
            resp[1] = 0;
            Serial.println("[BLE] bond clear scheduled for next BLE boot");
            break;
        }
        case CMD_ROT_SET: {
            // req[1] = whole-setup rotation (0..3 = x90 deg), or
            // 0xFF to step +90 deg. Applied and saved immediately,
            // like the other display settings.
            if (req[1] == 0xFF) rotateGlobalStep();
            else setGlobalRotation(req[1] & 3);
            resp[1] = 0;
            resp[2] = (uint8_t)g_globalRot;
            break;
        }
        case CMD_DISP_SET: {
            g_disp.puzzle = req[1] > PZ_BRI_MAX ? PZ_BRI_MAX : req[1];
            g_disp.rgb = req[2] > RGB_BRI_MAX ? RGB_BRI_MAX : req[2];
            g_disp.mono = req[3] > MONO_LVL_MAX ? MONO_LVL_MAX : req[3];
            g_disp.pzRot[0] = req[4] > 3 ? 0 : req[4];
            g_disp.pzRot[1] = req[5] > 3 ? 0 : req[5];
            // req[6] = BLE display behaviour + 1 (0 = unchanged,
            // so older pages that send 0 here cannot reset it)
            if (req[6] >= 1 && req[6] <= 3) g_disp.bleDisp = req[6] - 1;
            dispSettingsSave();
            applyDispSettings();
            resp[1] = 0;
            Serial.printf("[Disp] puzzle=%d rgb=%d%% mono=%d pzRot=%d/%d\n",
                          g_disp.puzzle, g_disp.rgb, g_disp.mono, g_disp.pzRot[0], g_disp.pzRot[1]);
            break;
        }
        default:
            return;  // unknown command: no response
    }
    sendVendorResponse(resp);
}

static unsigned long g_lastVendorMs = 0;

static void pollVendor()
{
    static uint8_t buf[32];
    static int have = 0;
    while (VendorHID.available() > 0) {
        int c = VendorHID.read();
        if (c < 0) break;
        buf[have++] = (uint8_t)c;
        if (have == 32) {
            handleVendorReport(buf);
            g_lastVendorMs = millis();
            have = 0;
        }
    }
}

// ------------------------------------------------------------ rescan
static unsigned long g_lastRescanMs = 0;

static void rescanIfChanged()
{
    if (millis() - g_lastRescanMs < RESCAN_INTERVAL_MS) return;
    // While the config page is talking (a full read/write is ~120
    // round trips), a re-enumeration would starve the vendor
    // replies for seconds and the page reports a timeout. Defer
    // the rescan until the page has been quiet for a while.
    if (g_stagingValid || millis() - g_lastVendorMs < 8000) return;
    g_lastRescanMs = millis();
    for (int b = 0; b < 2; b++) {
        Bus &bus = g_buses[b];
        if (bus.puzzleMode) {
            // Never send UART traffic on a Puzzle bus (the Puzzle
            // decodes it as LED data). Just refresh the display,
            // which also lights a Puzzle plugged in mid-session.
            refreshPuzzle(b);
            continue;
        }
        uint16_t num = 0;
        chain_status_t st = bus.chain.getDeviceNum(&num);
        int known = (st == CHAIN_OK) ? (int)num : 0;
        if (known != bus.count) {
            Serial.printf("[%s] device count changed: %d -> %d, re-enumerating\n", bus.name, bus.count, known);
            enumerateBus(b);
            if (bus.count == 0) enterPuzzleMode(b);
        }
    }
}

// --------------------------------------------------------------- setup
void setup()
{
    pinMode(PIN_KEY1, INPUT_PULLUP);
    pinMode(PIN_KEY2, INPUT_PULLUP);
    pinMode(PIN_SW_BLE, INPUT);
    pinMode(PIN_SW_WIFI, INPUT);
    pinMode(PIN_LED_PWR, OUTPUT);
    // LED power switch is a P-channel MOSFET on the VIN rail
    // with the gate pulled up to VIN: LOW turns it fully on.
    // Driving it HIGH (3.3 V) barely opens it when VIN is the
    // battery voltage, starving the LEDs (dim, red only).
    digitalWrite(PIN_LED_PWR, LOW);
    g_bodyLeds.begin();

    // Mode from the front switch: BLE position -> BLE mode,
    // middle / WIFI position -> USB mode.
    delay(10);
    g_bleMode = switchInBlePosition();

    g_bodyKeys[0].pin = PIN_KEY1;
    g_bodyKeys[0].src = SRC_BODY_KEY1;
    g_bodyKeys[1].pin = PIN_KEY2;
    g_bodyKeys[1].src = SRC_BODY_KEY2;

    configLoad();
    dispSettingsLoad();

    USB.productName("DualKey Custom");
    USB.manufacturerName("M5Stack");
    if (!g_bleMode) {
        Keyboard.begin();
        Consumer.begin();
        Mouse.begin();
        VendorHID.begin();
    }
    // USB starts either way: in BLE mode only the CDC serial
    // console enumerates (handy for logs while charging).
    USB.begin();
    Serial.begin(115200);
    delay(1500);

    Serial.println();
    Serial.printf("=== Kagiya v0.20.1 (Chain DualKey custom FW, %s mode) ===\n",
                  g_bleMode ? "BLE" : "USB");
    Serial.printf("[Mode] switch GPIO8(BLE)=%d GPIO7(WIFI)=%d battery=%u%%\n",
                  digitalRead(PIN_SW_BLE), digitalRead(PIN_SW_WIFI), batteryPercent());
    if (g_bleMode) bleBegin();
    refreshBodyLeds();

    g_buses[0].name = "BusA(5/6)";
    g_buses[0].serial = &Serial1;
    g_buses[0].rxPin = GPIO_NUM_5;
    g_buses[0].txPin = GPIO_NUM_6;
    g_buses[0].sigPin = GPIO_NUM_6;
    g_buses[1].name = "BusB(47/48)";
    g_buses[1].serial = &Serial2;
    g_buses[1].rxPin = GPIO_NUM_47;
    g_buses[1].txPin = GPIO_NUM_48;
    g_buses[1].sigPin = GPIO_NUM_48;

    for (int b = 0; b < 2; b++) {
        g_buses[b].chain.begin(g_buses[b].serial, 115200, g_buses[b].rxPin, g_buses[b].txPin);
        enumerateBus(b);
        if (g_buses[b].count == 0) enterPuzzleMode(b);
    }
    g_lastRescanMs = millis();
    // BLE digit-only display: show the layer once at boot.
    if (g_bleMode && g_disp.bleDisp == 1) g_digitUntilMs = millis() + 2000;
    Serial.println("setup done.");
}

void loop()
{
    serviceSwitchFlip();
    // Battery diagnostics (also feeds stage-3 power tuning):
    // raw sense values every 10 s on the serial console.
    static unsigned long lastBattLogMs = 0;
    if (millis() - lastBattLogMs > 10000) {
        lastBattLogMs = millis();
        float chrg = analogRead(PIN_ADC_CHRG) / 4095.0f * 3.3f;
        float vbus = analogRead(PIN_ADC_VBUS) / 4095.0f * 3.3f * 1.51f;
        Serial.printf("[Batt] %.2f V (%u%%) chrg=%.2f vbus=%.2f\n",
                      batteryVoltage(), batteryPercent(), chrg, vbus);
        if (g_bleMode && g_bleServer) {
            int enc = -1;
            if (g_bleConnected && g_bleConnHandle != 0xFFFF) {
                enc = g_bleServer->getPeerInfoByHandle(g_bleConnHandle).isEncrypted() ? 1 : 0;
            }
            Serial.printf("[BLE] status: conn=%u enc=%d adv=%d bonds=%d sub=%u ntf=%lu/%lu\n",
                          g_bleServer->getConnectedCount(), enc,
                          NimBLEDevice::getAdvertising()->isAdvertising() ? 1 : 0,
                          NimBLEDevice::getNumBonds(), g_subMask,
                          g_notifyOk, g_notifyFail);
        }
    }
    pollBodyKeys();
    checkBootloaderCombo();
    if (!g_bleMode) pollVendor();
    else serviceBle();
    pollBus(0);
    pollBus(1);
    pollAngleRoles();
    serviceDisplays();
    serviceTaps();
    rescanIfChanged();
    delay(4);
}
