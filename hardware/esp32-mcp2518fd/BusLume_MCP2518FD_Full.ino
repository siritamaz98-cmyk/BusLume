#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <U8g2lib.h>
#include <ACAN2517FD.h>
#include <BluetoothSerial.h>
#include <stdio.h>
#include <string.h>
#include <Preferences.h>

// BusLume ESP32 USB-CAN adapter — MCP2518FD + Sensor Presets firmware
// ESP32-WROOM-32 <-> MCP2518FD (CAN 2.0B / CAN FD controller)
// USB serial: 115200 baud, Lawicel/SLCAN-compatible commands
// This is the working firmware. v1-v13 remain available as backups.
// Bluetooth Classic SPP name: BusLume-ESP32
//
// fix1 (based on SensorPresets, GPIO and SLCAN commands unchanged):
//  1. Local idle/Monitor use ListenOnly; Normal is entered only to transmit.
//  2. One write per frame, no SerialBT.flush(); lost frames are counted.
//  3. Local periodic TX stops as soon as a USB/Bluetooth host connects.
//  4. SEND ALL works on SAVED FRAMES: hold GPIO26 for 1 s, press to stop.
//  5. Bus-off is detected and recovered, with a retry limit.
//
// fix2_UI: redesigned OLED screens. The Monitor now lists live frames; a short
// press of the joystick or GPIO26 there pauses the list. CAN, SLCAN and GPIO
// are the same as in fix1.
//
// fix3: 800 kbit/s (SLCAN S7) added; S accepts only the digits 0-9.

const byte SCK_PIN  = 18;
const byte MISO_PIN = 19;
const byte MOSI_PIN = 23;
const byte CS_PIN   = 5;
const byte INT_PIN  = 27;

// На перевіреному MCP2518FD встановлено кварц 20 MHz.
// Якщо на іншому модулі буде маркування 40 MHz або 4 MHz, змінити
// відповідно на OSC_40MHz або OSC_4MHz.
static constexpr auto MCP2518_OSC = ACAN2517FDSettings::OSC_20MHz;

const byte OLED_SDA_PIN = 21;
const byte OLED_SCL_PIN = 22;

const byte DEFAULT_BITRATE = 6; // S6 = 500 kbit/s (SLCAN compatibility)
const unsigned long SERIAL_SPEED = 115200;
const char *BLUETOOTH_NAME = "BusLume-ESP32";
const unsigned long USB_FORCE_UNLOCK_MS = 3000;
const unsigned long BT_COMMAND_IDLE_MS = 80;

// Analog joystick acceleration.  A light deflection repeats slowly so one
// value can be selected precisely; a full deflection repeats quickly for
// scanning through IDs, bytes, periods, or menu entries.
const int JOY_CENTER = 2048;
const int JOY_DEADZONE = 550;
const int JOY_MAX_DEFLECTION = 2047;
const unsigned long JOY_REPEAT_SLOW_MS = 300;
const unsigned long JOY_REPEAT_FAST_MS = 30;
const unsigned long JOY_X_REPEAT_MS = 180;

// Local controls: all buttons are active LOW and connect to GND.
const byte BTN_MODE_PIN = 25;  // BACK
const byte BTN_SHOT_PIN = 26;  // TX: SEND ALL
const byte JOY_SW_PIN = 32;    // short: SIGNAL SHOT, long: SAVE
const byte JOY_X_PIN = 34;     // VRx, input-only ADC
const byte JOY_Y_PIN = 35;     // VRy, input-only ADC

// Sensor Presets v1 deliberately ships with the external simulator hardware
// locked out.  The OLED workflow, connection guide, confirmation checklist,
// reference values and automatic demo are fully usable, but no ESP32 pin is
// driven into a vehicle circuit.  Change this only after the protected output
// board (relay disconnect, current limiting, 12/24 V protection and voltage
// feedback) has been assembled and its driver has been implemented below.
#define BUSLUME_SENSOR_HARDWARE_PRESENT 0
const byte SENSOR_OUTPUT_RESERVED_PIN = 13;

ACAN2517FD canController(CS_PIN, SPI, INT_PIN);
bool canControllerStarted = false;
ACAN2517FDSettings::OperationMode canHardwareMode = ACAN2517FDSettings::Configuration;

// Small internal record retained by the UI/SLCAN layer. It is converted to
// and from ACAN2517FD's CANFDMessage at the driver boundary.
struct can_frame {
  uint32_t can_id = 0;
  uint8_t can_dlc = 0;
  uint8_t data[8] = {0};
};

static constexpr uint32_t CAN_EFF_FLAG = 0x80000000UL;
static constexpr uint32_t CAN_RTR_FLAG = 0x40000000UL;
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
BluetoothSerial SerialBT;

// Arbitration rates for the MCP2518FD at the selected 20 MHz oscillator.
// SLCAN codes are retained where the standard table defines them.
struct CanSpeedOption {
  const char *label;
  uint32_t value;
  byte slcanCode;
};

const CanSpeedOption CAN_SPEEDS[] = {
  {"5K",     5000UL,     0xFF},
  {"10K",    10000UL,    0},
  {"20K",    20000UL,    1},
  {"31.25K", 31250UL,    0xFF},
  {"33.33K", 33330UL,    0xFF},
  {"40K",    40000UL,    0xFF},
  {"50K",    50000UL,    2},
  {"80K",    80000UL,    0xFF},
  {"100K",   100000UL,   3},
  {"125K",   125000UL,   4},
  {"200K",   200000UL,   0xFF},
  {"250K",   250000UL,   5},
  {"500K",   500000UL,   6},
  {"800K",   800000UL,   7},
  {"1M",     1000000UL,  8}
};

const byte CAN_SPEED_COUNT = sizeof(CAN_SPEEDS) / sizeof(CAN_SPEEDS[0]);
const byte DEFAULT_SPEED_INDEX = 12; // 500 kbit/s

enum HostProtocol : byte {
  HOST_NONE,
  HOST_USB,
  HOST_BLUETOOTH
};

HostProtocol activeCommandHost = HOST_USB;
Print *commandReply = &Serial;
bool usbHostActive = false;
bool bluetoothHostActive = false;
bool hostScreenVisible = false;
bool lastBluetoothClientState = false;

// Keep host receive buffers globally so a Bluetooth disconnect can discard a
// half-received command instead of mixing it with the next connection.
char usbCommandBuffer[80];
char bluetoothCommandBuffer[80];
byte usbCommandLength = 0;
byte bluetoothCommandLength = 0;
unsigned long usbLastByteAt = 0;
unsigned long bluetoothLastByteAt = 0;

enum AdapterMode : byte {
  MODE_CLOSED,
  MODE_NORMAL,
  MODE_LISTEN_ONLY,
  MODE_LOOPBACK
};

AdapterMode adapterMode = MODE_CLOSED;
bool oledOK = false;
bool haveFrame = false;
bool lastFrameWasRx = false;
bool timestampsEnabled = false;

byte bitrateCode = DEFAULT_BITRATE;
byte speedIndex = DEFAULT_SPEED_INDEX;
unsigned long rxCount = 0;
unsigned long txCount = 0;
unsigned long errorCount = 0;
uint16_t lastErrorFlags = 0;

// Frames that did not reach the host plus MCP2518FD RX FIFO overflow events.
unsigned long lostCount = 0;
byte lastRxOverflowCount = 0;

// True after the host has chosen the CAN mode itself (O/L/Q/C). While false,
// the mode belongs to the local UI and a host TX may open the channel, as the
// previous firmware (which booted in Normal) allowed.
bool modeSetByHost = false;

// Bluetooth frames are collected and sent as one SPP packet.
const size_t BT_BATCH_SIZE = 330;             // one full SPP packet
const unsigned long BT_BATCH_MAX_AGE_MS = 10;
const unsigned long BT_STALL_BACKOFF_MS = 500;
uint8_t btBatch[BT_BATCH_SIZE];
size_t btBatchLength = 0;
unsigned int btBatchFrames = 0;
unsigned long btBatchStartedAt = 0;
bool btStalled = false;
unsigned long btStalledAt = 0;

const size_t USB_TX_BUFFER_SIZE = 2048;
const int USB_TX_REPLY_RESERVE = 64;          // keep room for SLCAN replies

// TREC bit 21 (TXBO): the MCP2518FD is in bus-off.
const uint32_t TREC_BUS_OFF = 1UL << 21;
const unsigned long CAN_HEALTH_INTERVAL_MS = 10;
const unsigned long BUS_OFF_STABLE_MS = 10000;
const byte BUS_OFF_MAX_RETRIES = 3;
unsigned long lastCanHealthCheck = 0;
unsigned long lastBusOffAt = 0;
byte busOffRetries = 0;

unsigned long lastFrameId = 0;
byte lastFrameDlc = 0;
byte lastFrameData[8] = {0};
unsigned long lastTimestamp = 0;

// Standard 11-bit acceptance filter. Mask 0 means receive all frames.
unsigned long filterCode = 0;
unsigned long filterMask = 0;

char statusLine[21] = "READY - SEND O";
unsigned long statusAt = 0; // time of the last message, 0 = nothing to show
unsigned long lastDisplay = 0;
unsigned long lastRecovery = 0;
enum PopupIcon : byte {
  POPUP_NONE,
  POPUP_SAVE,
  POPUP_DELETE
};

PopupIcon popupIcon = POPUP_NONE;
unsigned long popupUntil = 0;
enum UiScreen : byte {
  UI_MENU,
  UI_MONITOR,
  UI_EDITOR,
  UI_SAVED,
  UI_PRESETS,
  UI_PRESET_DETAIL,
  UI_PRESET_WIRING,
  UI_PRESET_SAFETY
};

UiScreen uiBeforeHost = UI_MENU;

struct SavedFrame {
  uint32_t can_id;
  uint8_t dlc;
  uint8_t data[8];
};

const byte MAX_SAVED_FRAMES = 16;
const unsigned long DEFAULT_PERIOD_MS = 1000;
const unsigned long MIN_PERIOD_MS = 10;
const unsigned long MAX_PERIOD_MS = 60000;
const unsigned long PERIOD_STEP_MS = 10;
const byte STORAGE_SCHEMA_VERSION = 1;

Preferences preferences;
SavedFrame savedFrames[MAX_SAVED_FRAMES];
unsigned long savedPeriods[MAX_SAVED_FRAMES];
byte savedCount = 0;
byte savedIndex = 0;

UiScreen uiScreen = UI_MENU;
byte menuIndex = 0;

uint16_t canId = 0x141;
byte canDlc = 8;
byte canData[8] = {0, 1, 2, 3, 4, 5, 6, 7};
byte selectedField = 0; // 0=ID, 1=DLC, 2..9=D0..D7, 10=PERIOD
unsigned long currentPeriodMs = DEFAULT_PERIOD_MS;
byte localShotCounter = 0;
bool sendAllActive = false;
unsigned long lastCurrentTx = 0;
unsigned long lastSavedTx[MAX_SAVED_FRAMES] = {0};

bool lastModeButton = HIGH;
bool lastShotButton = HIGH;
bool lastJoyButton = HIGH;
unsigned long lastModeButtonChange = 0;
unsigned long lastShotButtonChange = 0;
unsigned long lastJoyButtonChange = 0;
unsigned long joyPressedAt = 0;
bool joyIsPressed = false;
bool joyLongHandled = false;
unsigned long shotPressedAt = 0;
bool shotIsPressed = false;
bool shotLongHandled = false;
unsigned long lastXAction = 0;
unsigned long lastYAction = 0;

struct PresetPoint {
  const char *value;
  const char *electrical;
};

struct SensorPreset {
  const char *menuLabel;
  const char *title;
  const char *mode;
  const PresetPoint *points;
  byte pointCount;
  const char *wire1;
  const char *wire2;
  const char *wire3;
};

const PresetPoint COOLANT_POINTS[] = {
  {"-40 C", "R: PROFILE"}, {"-20 C", "R: PROFILE"},
  {"0 C", "R: PROFILE"},   {"20 C", "R: PROFILE"},
  {"40 C", "R: PROFILE"},  {"80 C", "R: PROFILE"},
  {"100 C", "R: PROFILE"}, {"120 C", "R: PROFILE"}
};

const PresetPoint VEHICLE_SPEED_POINTS[] = {
  {"0 km/h", "0 Hz"},      {"5 km/h", "CAL REQ"},
  {"10 km/h", "CAL REQ"}, {"20 km/h", "CAL REQ"},
  {"40 km/h", "CAL REQ"}, {"60 km/h", "CAL REQ"},
  {"100 km/h", "CAL REQ"},{"160 km/h", "CAL REQ"}
};

const PresetPoint ABS_POINTS[] = {
  {"0 km/h", "ABS IFACE"},   {"5 km/h", "ABS IFACE"},
  {"10 km/h", "ABS IFACE"}, {"20 km/h", "ABS IFACE"},
  {"40 km/h", "ABS IFACE"}, {"80 km/h", "ABS IFACE"},
  {"120 km/h", "ABS IFACE"}
};

const PresetPoint PRESSURE_POINTS[] = {
  {"0 %", "0.50 V"}, {"25 %", "1.50 V"}, {"50 %", "2.50 V"},
  {"75 %", "3.50 V"}, {"100 %", "4.50 V"}
};

const PresetPoint SWITCH_POINTS[] = {
  {"OPEN", "HI-Z"}, {"CLOSED", "TO GND"}
};

const SensorPreset SENSOR_PRESETS[] = {
  {"COOLANT NTC", "COOLANT TEMP", "NTC RESISTANCE",
   COOLANT_POINTS, sizeof(COOLANT_POINTS) / sizeof(COOLANT_POINTS[0]),
   "SIM OUT -> ECU SIG", "GND -> SENSOR GND", "UNPLUG SENSOR"},
  {"VEHICLE / HALL", "VEHICLE SPEED", "HALL PULSE",
   VEHICLE_SPEED_POINTS, sizeof(VEHICLE_SPEED_POINTS) / sizeof(VEHICLE_SPEED_POINTS[0]),
   "PULSE -> ECU SIG", "GND -> SENSOR GND", "NOT 2-WIRE ABS"},
  {"ABS SENSOR", "ABS SENSOR", "DEDICATED IFACE",
   ABS_POINTS, sizeof(ABS_POINTS) / sizeof(ABS_POINTS[0]),
   "USE ABS INTERFACE", "MATCH SENSOR TYPE", "NO HALL OUTPUT"},
  {"PRESSURE 0-5V", "PRESSURE", "VOLTAGE 0.5-4.5V",
   PRESSURE_POINTS, sizeof(PRESSURE_POINTS) / sizeof(PRESSURE_POINTS[0]),
   "SIM OUT -> ECU SIG", "GND -> SENSOR GND", "VERIFY 0.5-4.5V"},
  {"SWITCH TO GND", "SWITCH INPUT", "OPEN-DRAIN",
   SWITCH_POINTS, sizeof(SWITCH_POINTS) / sizeof(SWITCH_POINTS[0]),
   "SW OUT -> ECU SIG", "GND -> SENSOR GND", "OPEN-DRAIN ONLY"}
};

const byte SENSOR_PRESET_COUNT =
  sizeof(SENSOR_PRESETS) / sizeof(SENSOR_PRESETS[0]);
byte presetIndex = 0;
byte presetPointIndex = 0;
byte presetSafetyCursor = 0;
bool presetSafetyChecks[3] = {false, false, false};
bool presetConnectionApproved = false;
bool presetOutputEnabled = false;
bool presetAutoTest = false;
unsigned long presetAutoNextAt = 0;
const unsigned long PRESET_AUTO_STEP_MS = 1000;

bool restoreMode();
bool applyCanSpeed(byte index);
bool setLocalMode(AdapterMode mode);
bool recoverCanController();
void stopSensorActivity();
void setStatus(const char *text);

int joystickDirection(int value) {
  if (value < JOY_CENTER - JOY_DEADZONE) return -1;
  if (value > JOY_CENTER + JOY_DEADZONE) return 1;
  return 0;
}

unsigned long joystickRepeatDelay(int value) {
  int deflection = abs(value - JOY_CENTER);
  if (deflection <= JOY_DEADZONE) return 0;
  if (deflection > JOY_MAX_DEFLECTION) deflection = JOY_MAX_DEFLECTION;

  return (unsigned long)map(deflection,
                             JOY_DEADZONE, JOY_MAX_DEFLECTION,
                             JOY_REPEAT_SLOW_MS, JOY_REPEAT_FAST_MS);
}

const SensorPreset &activePreset() {
  return SENSOR_PRESETS[presetIndex];
}

bool allPresetSafetyChecksComplete() {
  return presetSafetyChecks[0] && presetSafetyChecks[1] &&
         presetSafetyChecks[2];
}

void resetPresetSafety() {
  presetSafetyCursor = 0;
  presetSafetyChecks[0] = false;
  presetSafetyChecks[1] = false;
  presetSafetyChecks[2] = false;
  presetConnectionApproved = false;
  presetOutputEnabled = false;
  presetAutoTest = false;
}

void stopSensorActivity() {
  presetOutputEnabled = false;
  presetAutoTest = false;

#if BUSLUME_SENSOR_HARDWARE_PRESENT
  // The protected output board driver must open its physical disconnect relay
  // here before this build flag is enabled. Never replace this with a direct
  // digitalWrite into a vehicle circuit.
  pinMode(SENSOR_OUTPUT_RESERVED_PIN, INPUT);
#endif
}

void applyPresetPoint() {
#if BUSLUME_SENSOR_HARDWARE_PRESENT
  // Intentionally left as a hardware-abstraction boundary. The final board
  // must select the correct protected backend for resistance, voltage,
  // open-drain pulse, switch, or the dedicated ABS interface, verify voltage
  // feedback, then close the relay. A raw ESP32 GPIO is never a valid backend.
#else
  // DEMO build: reference changes are visible on OLED and can be correlated
  // with live CAN traffic, while the physical output remains disconnected.
  presetOutputEnabled = false;
#endif
}

void changePresetPoint(int delta) {
  const SensorPreset &preset = activePreset();
  int next = (int)presetPointIndex + delta;
  if (next < 0) next = preset.pointCount - 1;
  if (next >= preset.pointCount) next = 0;
  presetPointIndex = (byte)next;
  applyPresetPoint();
}

void beginPresetConnectionGuide() {
  stopSensorActivity();
  resetPresetSafety();
  uiScreen = UI_PRESET_WIRING;
  setStatus("OUTPUT LOCKED OFF");
}

void approvePresetConnection() {
  if (!allPresetSafetyChecksComplete()) {
    setStatus("COMPLETE ALL CHECKS");
    return;
  }

  presetConnectionApproved = true;
  uiScreen = UI_PRESET_DETAIL;
#if BUSLUME_SENSOR_HARDWARE_PRESENT
  setStatus("WIRING APPROVED");
#else
  setStatus("SAFE DEMO - OUT OFF");
#endif
}

void togglePresetOutput() {
  if (!presetConnectionApproved) {
    beginPresetConnectionGuide();
    return;
  }

#if BUSLUME_SENSOR_HARDWARE_PRESENT
  presetOutputEnabled = !presetOutputEnabled;
  if (presetOutputEnabled) {
    applyPresetPoint();
    setStatus("SENSOR OUTPUT ON");
  } else {
    stopSensorActivity();
    setStatus("SENSOR OUTPUT OFF");
  }
#else
  presetOutputEnabled = false;
  setStatus("DEMO ONLY - OUT OFF");
#endif
}

void startPresetAutoTest() {
  if (!presetConnectionApproved) {
    beginPresetConnectionGuide();
    return;
  }

  presetAutoTest = !presetAutoTest;
  if (presetAutoTest) {
    presetPointIndex = 0;
    presetAutoNextAt = millis() + PRESET_AUTO_STEP_MS;
    applyPresetPoint();
#if BUSLUME_SENSOR_HARDWARE_PRESENT
    presetOutputEnabled = true;
    setStatus("AUTO TEST RUNNING");
#else
    setStatus("AUTO DEMO RUNNING");
#endif
  } else {
    stopSensorActivity();
    setStatus("AUTO TEST STOPPED");
  }
}

void servicePresetAutoTest() {
  if (!presetAutoTest) return;
  if (millis() < presetAutoNextAt) return;

  const SensorPreset &preset = activePreset();
  if (presetPointIndex + 1 >= preset.pointCount) {
    stopSensorActivity();
    setStatus("AUTO TEST COMPLETE");
    return;
  }

  presetPointIndex++;
  presetAutoNextAt = millis() + PRESET_AUTO_STEP_MS;
  applyPresetPoint();
}

const char HEX_DIGITS[] = "0123456789ABCDEF";

byte findOLED() {
  const byte addresses[2] = {0x3C, 0x3D};
  for (byte i = 0; i < 2; i++) {
    Wire.beginTransmission(addresses[i]);
    if (Wire.endTransmission() == 0) return addresses[i];
  }
  return 0;
}

void setStatus(const char *text) {
  snprintf(statusLine, sizeof(statusLine), "%s", text);
  statusAt = millis();
}

bool hostLockActive() {
  return usbHostActive || bluetoothHostActive;
}

void updateHostScreenState() {
  bool btConnected = SerialBT.hasClient();
  if (btConnected && !lastBluetoothClientState) {
    // A fresh SPP session starts with a clean command boundary.
    bluetoothCommandLength = 0;
    bluetoothLastByteAt = 0;
    btBatchLength = 0;
    btBatchFrames = 0;
    btStalled = false;
    setStatus("BT CONNECTED");
  } else if (!btConnected && lastBluetoothClientState) {
    bluetoothCommandLength = 0;
    bluetoothLastByteAt = 0;
    setStatus("BT DISCONNECTED");
  }
  lastBluetoothClientState = btConnected;
  bluetoothHostActive = btConnected;

  if (hostLockActive() && !hostScreenVisible) {
    // Host control always wins. Any local sensor test is stopped before the
    // OLED and buttons are locked by USB/Bluetooth.
    stopSensorActivity();
    resetPresetSafety();
    // The buttons are locked from here on, so a local periodic sender could
    // not be stopped by the user and would mix with the host's own frames.
    sendAllActive = false;
    if (!modeSetByHost && adapterMode == MODE_NORMAL) {
      setLocalMode(MODE_LISTEN_ONLY);
    }
    uiBeforeHost = uiScreen;
    hostScreenVisible = true;
  } else if (!hostLockActive() && hostScreenVisible) {
    hostScreenVisible = false;
    uiScreen = uiBeforeHost;
    // The host is gone: stay passive on the bus until the user transmits.
    // A channel closed with C stays closed.
    if (adapterMode != MODE_CLOSED) setLocalMode(MODE_LISTEN_ONLY);
  }
}

void noteHostActivity(HostProtocol protocol) {
  if (protocol == HOST_BLUETOOTH) {
    bluetoothHostActive = true;
  } else if (protocol == HOST_USB) {
    usbHostActive = true;
  }
  updateHostScreenState();
}

void clearActiveHost() {
  if (activeCommandHost == HOST_BLUETOOTH) {
    bluetoothHostActive = false;
  } else if (activeCommandHost == HOST_USB) {
    usbHostActive = false;
  }
  updateHostScreenState();
}

void handleHostUnlock() {
  // CH340C/UART cannot report a physical USB cable removal to the ESP32.
  // Holding the BACK button provides a deterministic local recovery after
  // unplugging USB. Bluetooth remains locked while its client is connected.
  static unsigned long pressedAt = 0;

  if (bluetoothHostActive) {
    pressedAt = 0;
    return;
  }

  if (digitalRead(BTN_MODE_PIN) == LOW) {
    if (pressedAt == 0) pressedAt = millis();
    if (millis() - pressedAt >= USB_FORCE_UNLOCK_MS) {
      usbHostActive = false;
      pressedAt = 0;
      updateHostScreenState();
      setStatus("USB UNLOCKED");
    }
  } else {
    pressedAt = 0;
  }
}

void selectCommandReply(HostProtocol protocol) {
  activeCommandHost = protocol;
  commandReply = protocol == HOST_BLUETOOTH
               ? (Print *)&SerialBT
               : (Print *)&Serial;
}

void prepareStorage() {
  // v12 starts with an empty saved-frame list. Clear the old v10/v11 records
  // once, then keep all future saves persistent across reboots.
  byte storedSchema = preferences.getUChar("schema", 0);
  if (storedSchema != STORAGE_SCHEMA_VERSION) {
    preferences.clear();
    preferences.putUChar("schema", STORAGE_SCHEMA_VERSION);
  }
}

void saveFramesToPreferences() {
  preferences.putUChar("count", savedCount);
  for (byte i = 0; i < savedCount; i++) {
    char key[5];
    char periodKey[5];
    snprintf(key, sizeof(key), "f%u", (unsigned)i);
    snprintf(periodKey, sizeof(periodKey), "p%u", (unsigned)i);
    preferences.putBytes(key, &savedFrames[i], sizeof(SavedFrame));
    preferences.putULong(periodKey, savedPeriods[i]);
  }
}

void loadFramesFromPreferences() {
  savedCount = preferences.getUChar("count", 0);
  if (savedCount > MAX_SAVED_FRAMES) savedCount = 0;

  for (byte i = 0; i < savedCount; i++) {
    char key[5];
    char periodKey[5];
    snprintf(key, sizeof(key), "f%u", (unsigned)i);
    snprintf(periodKey, sizeof(periodKey), "p%u", (unsigned)i);
    if (preferences.getBytes(key, &savedFrames[i], sizeof(SavedFrame))
        != sizeof(SavedFrame)) {
      savedCount = i;
      break;
    }
    savedPeriods[i] = preferences.getULong(periodKey, DEFAULT_PERIOD_MS);
    if (savedPeriods[i] < MIN_PERIOD_MS || savedPeriods[i] > MAX_PERIOD_MS) {
      savedPeriods[i] = DEFAULT_PERIOD_MS;
    }
  }
}

void saveCurrentFrame() {
  byte slot = savedCount;

  if (savedCount < MAX_SAVED_FRAMES) {
    savedCount++;
  } else {
    for (byte i = 1; i < MAX_SAVED_FRAMES; i++) {
      savedFrames[i - 1] = savedFrames[i];
      savedPeriods[i - 1] = savedPeriods[i];
    }
    slot = MAX_SAVED_FRAMES - 1;
  }

  savedFrames[slot].can_id = canId & 0x7FF;
  savedFrames[slot].dlc = canDlc;
  for (byte i = 0; i < 8; i++) savedFrames[slot].data[i] = canData[i];
  savedPeriods[slot] = currentPeriodMs;

  saveFramesToPreferences();
  savedIndex = slot;
  popupIcon = POPUP_SAVE;
  popupUntil = millis() + 1400;
  setStatus("FRAME SAVED");
}

void deleteSavedFrame() {
  if (savedCount == 0) {
    setStatus("NO SAVED FRAMES");
    return;
  }

  for (byte i = savedIndex; i + 1 < savedCount; i++) {
    savedFrames[i] = savedFrames[i + 1];
    savedPeriods[i] = savedPeriods[i + 1];
  }

  savedCount--;
  if (savedCount == 0) {
    savedIndex = 0;
  } else if (savedIndex >= savedCount) {
    savedIndex = savedCount - 1;
  }

  // Removing a saved frame must also stop any periodic list transmission.
  sendAllActive = false;
  saveFramesToPreferences();
  popupIcon = POPUP_DELETE;
  popupUntil = millis() + 1400;
  setStatus("FRAME DELETED");
}

void copySavedToEditor() {
  if (savedCount == 0) {
    setStatus("NO SAVED FRAMES");
    return;
  }
  canId = savedFrames[savedIndex].can_id & 0x7FF;
  canDlc = savedFrames[savedIndex].dlc;
  for (byte i = 0; i < 8; i++) canData[i] = savedFrames[savedIndex].data[i];
  currentPeriodMs = savedPeriods[savedIndex];
  sendAllActive = false; // SEND ALL of the list must not become an ID loop
  selectedField = 0;
  uiScreen = UI_EDITOR;
  setStatus("FRAME LOADED");
}

void setStatusForScreen() {
  if (uiScreen == UI_MENU) setStatus("MAIN MENU");
  else if (uiScreen == UI_MONITOR) setStatus("CAN MONITOR");
  else if (uiScreen == UI_EDITOR) setStatus("TX EDITOR");
  else if (uiScreen == UI_SAVED) setStatus("SAVED FRAMES");
  else if (uiScreen == UI_PRESETS) setStatus("SENSOR PRESETS");
  else if (uiScreen == UI_PRESET_DETAIL) setStatus("PRESET READY");
  else if (uiScreen == UI_PRESET_WIRING) setStatus("OUTPUT LOCKED OFF");
  else if (uiScreen == UI_PRESET_SAFETY) setStatus("VERIFY CONNECTION");
}

void printHex(unsigned long value, byte digits) {
  for (int i = digits - 1; i >= 0; i--) {
    commandReply->write(HEX_DIGITS[(value >> (i * 4)) & 0x0F]);
  }
}

int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

bool parseHex(const char *text, byte digits, unsigned long &value) {
  value = 0;
  for (byte i = 0; i < digits; i++) {
    int nibble = hexValue(text[i]);
    if (nibble < 0) return false;
    value = (value << 4) | (unsigned long)nibble;
  }
  return true;
}

const char *bitrateText() {
  return speedIndex < CAN_SPEED_COUNT ? CAN_SPEEDS[speedIndex].label : "---";
}

const char *modeText() {
  switch (adapterMode) {
    case MODE_NORMAL: return "NORMAL";
    case MODE_LISTEN_ONLY: return "LISTEN";
    case MODE_LOOPBACK: return "LOOP";
    default: return "CLOSED";
  }
}

bool applyBitrate(byte code) {
  for (byte i = 0; i < CAN_SPEED_COUNT; i++) {
    if (CAN_SPEEDS[i].slcanCode == code) {
      return applyCanSpeed(i);
    }
  }
  return false;
}

static ACAN2517FDSettings::OperationMode acanModeFor(AdapterMode mode) {
  if (mode == MODE_NORMAL) return ACAN2517FDSettings::Normal20B;
  if (mode == MODE_LISTEN_ONLY) return ACAN2517FDSettings::ListenOnly;
  if (mode == MODE_LOOPBACK) return ACAN2517FDSettings::InternalLoopBack;
  return ACAN2517FDSettings::Configuration;
}

static bool beginCanController(AdapterMode mode) {
  if (speedIndex >= CAN_SPEED_COUNT) return false;

  // ACAN2517FD applies oscillator/bit timing during begin(). Re-starting the
  // driver is the safe equivalent of changing MCP2515's configuration mode.
  if (canControllerStarted) {
    canController.end();
    canControllerStarted = false;
  }

  ACAN2517FDSettings settings(MCP2518_OSC,
                               CAN_SPEEDS[speedIndex].value,
                               DataBitRateFactor::x1);
  settings.mRequestedMode = acanModeFor(mode);
  settings.mDriverTransmitFIFOSize = 16;
  // Covers the ~25 ms OLED refresh on a busy bus.
  settings.mDriverReceiveFIFOSize = 128;
  settings.mControllerTransmitFIFORetransmissionAttempts =
      ACAN2517FDSettings::ThreeAttempts;

  const uint32_t errorCode = canController.begin(settings, [] {
    canController.isr();
  });
  if (errorCode != 0) {
    lastErrorFlags = static_cast<uint16_t>(errorCode & 0xFFFFU);
    return false;
  }

  canControllerStarted = true;
  canHardwareMode = settings.mRequestedMode;
  lastRxOverflowCount = 0; // begin() clears the driver's counter
  return true;
}

// Select the CAN mode for local (OLED) operation. The controller is restarted
// only when the mode really changes.
bool setLocalMode(AdapterMode mode) {
  modeSetByHost = false;
  if (adapterMode == mode && canControllerStarted) return true;

  adapterMode = mode;
  if (beginCanController(mode)) return true;

  adapterMode = MODE_CLOSED;
  return false;
}

// The speed is stored in bit/s, so the saved value stays correct when the table
// changes. Up to fix2 its index was stored under "speed", with 1M at index 13.
const char *SPEED_KEY = "speedBps";

byte loadSpeedIndex() {
  const uint32_t stored = preferences.getULong(SPEED_KEY, 0);
  for (byte i = 0; i < CAN_SPEED_COUNT; i++) {
    if (CAN_SPEEDS[i].value == stored) return i;
  }
  const byte oldIndex = preferences.getUChar("speed", DEFAULT_SPEED_INDEX);
  if (oldIndex <= DEFAULT_SPEED_INDEX) return oldIndex;
  return oldIndex == 13 ? 14 : DEFAULT_SPEED_INDEX;
}

bool applyCanSpeed(byte index) {
  if (index >= CAN_SPEED_COUNT) return false;

  speedIndex = index;
  bitrateCode = CAN_SPEEDS[index].slcanCode;
  preferences.putULong(SPEED_KEY, CAN_SPEEDS[speedIndex].value);
  return adapterMode == MODE_CLOSED || beginCanController(adapterMode);
}

bool restoreMode() {
  if (adapterMode == MODE_CLOSED) {
    canHardwareMode = ACAN2517FDSettings::Configuration;
    return true;
  }
  return beginCanController(adapterMode);
}

bool applyAcceptanceFilter() {
  // The ACAN2517FD driver accepts filters through ACAN2517FDFilters. The
  // legacy SLCAN M/m commands are kept as a software filter so all six
  // historical MCP2515 filter slots retain the same user-visible behavior.
  return true;
}

// Latest frames for the OLED Monitor, one row per ID. An ID keeps its row; a
// new ID replaces the row that has been silent the longest.
struct MonitorRow {
  bool used;
  uint32_t can_id;
  uint8_t dlc;
  uint8_t data[8];
  unsigned long at;
};
const byte MONITOR_ROWS = 4;
MonitorRow monitorRows[MONITOR_ROWS] = {};
bool monitorPaused = false;

void clearMonitorRows() {
  memset(monitorRows, 0, sizeof(monitorRows));
  monitorPaused = false;
}

void updateMonitorRows(const struct can_frame &frame) {
  if (monitorPaused || uiScreen != UI_MONITOR) return;

  byte target = 0;
  for (byte i = 0; i < MONITOR_ROWS; i++) {
    if (monitorRows[i].used && monitorRows[i].can_id == frame.can_id) {
      target = i;
      break;
    }
    if (!monitorRows[target].used) continue; // first free row already found
    if (!monitorRows[i].used ||
        (long)(monitorRows[i].at - monitorRows[target].at) < 0) target = i;
  }

  MonitorRow &row = monitorRows[target];
  row.used = true;
  row.can_id = frame.can_id;
  row.dlc = frame.can_dlc;
  memcpy(row.data, frame.data, sizeof(row.data));
  row.at = millis();
}

void rememberFrame(const struct can_frame &frame, bool received) {
  if (received) updateMonitorRows(frame);
  lastFrameId = frame.can_id & (frame.can_id & CAN_EFF_FLAG ? 0x1FFFFFFF : 0x7FF);
  lastFrameDlc = frame.can_dlc & 0x0F;
  lastFrameWasRx = received;
  lastTimestamp = millis() & 0xFFFF;
  haveFrame = true;
  for (byte i = 0; i < 8; i++) lastFrameData[i] = frame.data[i];
}

// Longest frame: T + 8 ID + DLC + 16 data + 4 timestamp + CR = 31 characters.
const size_t SLCAN_FRAME_MAX = 32;

static size_t appendHex(char *output, size_t position,
                        unsigned long value, byte digits) {
  for (int i = digits - 1; i >= 0; i--) {
    output[position++] = HEX_DIGITS[(value >> (i * 4)) & 0x0F];
  }
  return position;
}

size_t formatFrame(const struct can_frame &frame, char *output) {
  const bool extended = (frame.can_id & CAN_EFF_FLAG) != 0;
  const bool remote = (frame.can_id & CAN_RTR_FLAG) != 0;
  const unsigned long id = frame.can_id & (extended ? 0x1FFFFFFF : 0x7FF);
  size_t length = 0;

  output[length++] = remote ? (extended ? 'R' : 'r') : (extended ? 'T' : 't');
  length = appendHex(output, length, id, extended ? 8 : 3);
  output[length++] = HEX_DIGITS[frame.can_dlc & 0x0F];

  if (!remote) {
    for (byte i = 0; i < frame.can_dlc && i < 8; i++) {
      length = appendHex(output, length, frame.data[i], 2);
    }
  }

  if (timestampsEnabled) length = appendHex(output, length, lastTimestamp, 4);
  output[length++] = '\r';
  return length;
}

void sendBluetoothBatch() {
  if (btBatchLength == 0) return;

  if (SerialBT.hasClient()) {
    if (SerialBT.write(btBatch, btBatchLength) != btBatchLength) {
      // The phone does not accept data. Drop frames for a moment instead of
      // blocking CAN reception on every new packet.
      lostCount += btBatchFrames;
      btStalled = true;
      btStalledAt = millis();
    }
  }
  btBatchLength = 0;
  btBatchFrames = 0;
}

void serviceBluetoothBatch() {
  if (btStalled && millis() - btStalledAt >= BT_STALL_BACKOFF_MS) {
    btStalled = false;
  }
  if (btBatchLength > 0 && millis() - btBatchStartedAt >= BT_BATCH_MAX_AGE_MS) {
    sendBluetoothBatch();
  }
}

void queueBluetoothFrame(const char *text, size_t length) {
  if (btStalled) {
    lostCount++;
    return;
  }
  if (btBatchLength + length > BT_BATCH_SIZE) sendBluetoothBatch();
  if (btStalled) {
    lostCount++;
    return;
  }
  if (btBatchLength == 0) btBatchStartedAt = millis();
  memcpy(btBatch + btBatchLength, text, length);
  btBatchLength += length;
  btBatchFrames++;
}

void emitFrame(const struct can_frame &frame) {
  // Every CAN frame goes to USB and is mirrored to the Bluetooth client. Each
  // frame is written whole or dropped whole, so a line is never corrupted, and
  // the slow 115200 USB port no longer limits Bluetooth.
  char text[SLCAN_FRAME_MAX];
  const size_t length = formatFrame(frame, text);

  if (Serial.availableForWrite() >= (int)length + USB_TX_REPLY_RESERVE) {
    Serial.write((const uint8_t *)text, length);
  } else if (usbHostActive) {
    lostCount++; // without a USB host nobody misses the frame
  }

  // Use the live connection state here; the OLED lock flag is only a UI state
  // and can otherwise become stale during a reconnect.
  if (SerialBT.hasClient()) queueBluetoothFrame(text, length);
}

static CANFDMessage toAcanMessage(const struct can_frame &frame) {
  CANFDMessage message;
  const bool extended = (frame.can_id & CAN_EFF_FLAG) != 0;
  const bool remote = (frame.can_id & CAN_RTR_FLAG) != 0;

  message.id = frame.can_id & (extended ? 0x1FFFFFFFUL : 0x7FFUL);
  message.ext = extended;
  message.type = remote ? CANFDMessage::CAN_REMOTE : CANFDMessage::CAN_DATA;
  message.len = frame.can_dlc > 8 ? 8 : frame.can_dlc;
  for (byte i = 0; i < message.len; ++i) message.data[i] = frame.data[i];
  return message;
}

static void fromAcanMessage(const CANFDMessage &message,
                            struct can_frame &frame) {
  frame = {};
  frame.can_id = message.id & (message.ext ? 0x1FFFFFFFUL : 0x7FFUL);
  if (message.ext) frame.can_id |= CAN_EFF_FLAG;
  if (message.type == CANFDMessage::CAN_REMOTE) frame.can_id |= CAN_RTR_FLAG;
  frame.can_dlc = message.len > 8 ? 8 : message.len;
  for (byte i = 0; i < frame.can_dlc; ++i) frame.data[i] = message.data[i];
}

static bool sendToAcan(const struct can_frame &frame) {
  if (!canControllerStarted || adapterMode != MODE_NORMAL) return false;
  CANFDMessage message = toAcanMessage(frame);
  return canController.tryToSend(message);
}

void rejectCommand(const char *status) {
  commandReply->write('\a');
  setStatus(status);
}

void processCommand(const char *command);

// Some Bluetooth serial terminals do not append CR/LF.  Return true only
// when the buffer contains one complete, unambiguous SLCAN command; the
// caller still waits briefly for the end of the Bluetooth packet so a
// fragmented command is not processed too early.
bool hostCommandComplete(const char *command, byte length) {
  if (length == 0) return false;

  char type = command[0];
  if (type == 'S' || type == 'Z') return length == 2;
  if (type == 'O' || type == 'L' || type == 'Q' || type == 'C' ||
      type == 'V' || type == 'N' || type == 'F') return length == 1;

  if (type == 'M' || type == 'm') return length == 4 || length == 9;

  if (type == 't' || type == 'T' || type == 'r' || type == 'R') {
    bool extended = type == 'T' || type == 'R';
    bool remote = type == 'r' || type == 'R';
    byte idDigits = extended ? 8 : 3;
    byte headerLength = 1 + idDigits + 1;
    if (length < headerLength) return false;

    int dlc = hexValue(command[1 + idDigits]);
    if (dlc < 0 || dlc > 8) return false;
    byte expected = headerLength + (remote ? 0 : (byte)(dlc * 2));
    return length == expected;
  }

  return false;
}

void commitHostCommand(HostProtocol protocol, char *buffer, byte &length) {
  if (length == 0) return;
  buffer[length] = '\0';
  selectCommandReply(protocol);
  processCommand(buffer);
  length = 0;
  commandReply = &Serial;
}

bool parseAndSendFrame(const char *command) {
  // The device idles in ListenOnly. A host that transmits without sending O
  // first still works, unless it asked for L, Q or C itself.
  if (adapterMode == MODE_LISTEN_ONLY && !modeSetByHost) {
    setLocalMode(MODE_NORMAL);
    modeSetByHost = true;
  }

  if (adapterMode != MODE_NORMAL) {
    rejectCommand("TX NOT READY");
    return false;
  }

  bool extended = command[0] == 'T' || command[0] == 'R';
  bool remote = command[0] == 'r' || command[0] == 'R';
  byte idDigits = extended ? 8 : 3;
  size_t headerLength = 1 + idDigits + 1;

  if (strlen(command) < headerLength) {
    rejectCommand("BAD TX");
    return false;
  }

  unsigned long id = 0;
  unsigned long dlc = 0;
  if (!parseHex(command + 1, idDigits, id) ||
      !parseHex(command + 1 + idDigits, 1, dlc) || dlc > 8) {
    rejectCommand("BAD TX");
    return false;
  }

  size_t expectedLength = headerLength + (remote ? 0 : dlc * 2);
  if (strlen(command) != expectedLength) {
    rejectCommand("BAD TX");
    return false;
  }

  struct can_frame frame = {};
  frame.can_id = id & (extended ? 0x1FFFFFFF : 0x7FF);
  if (extended) frame.can_id |= CAN_EFF_FLAG;
  if (remote) frame.can_id |= CAN_RTR_FLAG;
  frame.can_dlc = dlc;

  for (byte i = 0; i < frame.can_dlc && !remote; i++) {
    unsigned long dataByte = 0;
    if (!parseHex(command + headerLength + i * 2, 2, dataByte)) {
      rejectCommand("BAD TX");
      return false;
    }
    frame.data[i] = dataByte;
  }

  if (sendToAcan(frame)) {
    txCount++;
    rememberFrame(frame, false);
    commandReply->write('\r');
    setStatus("TX OK");
    return true;
  }

  lastErrorFlags = static_cast<uint16_t>(canController.errorCounters() & 0xFFFFU);
  errorCount++;
  rejectCommand("TX ERROR");
  return false;
}

void processCommand(const char *command) {
  if (command[0] == '\0') return;

  // SLCAN bitrate selection. S6 = 500 kbit/s.
  // It is accepted both before and after opening so the local UI can start
  // the CAN controller while BusLume can still perform its normal handshake.
  if (command[0] == 'S' && command[1] != '\0' && command[2] == '\0') {
    if (command[1] >= '0' && command[1] <= '9' &&
        applyBitrate(command[1] - '0')) {
      commandReply->write('\r');
      setStatus("BITRATE OK");
    } else {
      rejectCommand("BAD BITRATE");
    }
    return;
  }

  // Open in normal, listen-only, or loopback mode.
  if (command[0] == 'O' || command[0] == 'L' || command[0] == 'Q') {
    // A host mode change always ends the local periodic sender. This avoids
    // continuing to transmit after BusLume requests listen-only or loopback.
    sendAllActive = false;
    AdapterMode requestedMode = command[0] == 'O' ? MODE_NORMAL :
                                command[0] == 'L' ? MODE_LISTEN_ONLY :
                                MODE_LOOPBACK;
    adapterMode = requestedMode;
    modeSetByHost = true;
    busOffRetries = 0;
    if (restoreMode()) {
      commandReply->write('\r');
      setStatus(command[0] == 'O' ? "OPEN" : command[0] == 'L' ? "LISTEN" : "LOOPBACK");
    } else {
      adapterMode = MODE_CLOSED;
      rejectCommand("OPEN ERROR");
    }
    return;
  }

  if (command[0] == 'C' && command[1] == '\0') {
    sendAllActive = false;
    if (canControllerStarted) {
      canController.end();
      canControllerStarted = false;
    }
    canHardwareMode = ACAN2517FDSettings::Configuration;
    adapterMode = MODE_CLOSED;
    modeSetByHost = true;
    commandReply->write('\r');
    // BusLume's close command ends a USB host session for the local UI.
    // For Bluetooth, hasClient() keeps the lock while the SPP link remains.
    clearActiveHost();
    setStatus("CLOSED");
    return;
  }

  if (command[0] == 't' || command[0] == 'T' ||
      command[0] == 'r' || command[0] == 'R') {
    parseAndSendFrame(command);
    return;
  }

  // Standard SLCAN acceptance code/mask. Use 3 hex digits for 11-bit CAN.
  if (command[0] == 'M' || command[0] == 'm') {
    size_t filterLength = strlen(command);
    byte filterDigits = filterLength == 4 ? 3 : filterLength == 9 ? 8 : 0;
    unsigned long value = 0;
    if (filterDigits == 0 || !parseHex(command + 1, filterDigits, value)) {
      rejectCommand("BAD FILTER");
      return;
    }
    // This firmware applies standard 11-bit filtering; for an 8-digit
    // command only the lower 11 bits are used.
    if (command[0] == 'M') filterCode = value & 0x7FF;
    else filterMask = value & 0x7FF;

    if (applyAcceptanceFilter()) {
      commandReply->write('\r');
      setStatus(filterMask ? "FILTER ON" : "FILTER OFF");
    } else {
      rejectCommand("FILTER ERROR");
    }
    return;
  }

  // Timestamp extension: Z0 disables, Z1 enables 4 hex timestamp after data.
  if (command[0] == 'Z' && (command[1] == '0' || command[1] == '1') && command[2] == '\0') {
    timestampsEnabled = command[1] == '1';
    commandReply->write('\r');
    setStatus(timestampsEnabled ? "TIME ON" : "TIME OFF");
    return;
  }

  if (command[0] == 'V' && command[1] == '\0') {
    commandReply->print("V0100\r");
    return;
  }

  if (command[0] == 'N' && command[1] == '\0') {
    commandReply->print("N0001\r");
    return;
  }

  // F returns a compact ACAN2517FD diagnostic/error value as four
  // hexadecimal digits for SLCAN compatibility.
  if (command[0] == 'F' && command[1] == '\0') {
    lastErrorFlags = canControllerStarted
                   ? static_cast<uint16_t>(canController.errorCounters() & 0xFFFFU)
                   : 0;
    commandReply->print("F");
    printHex(lastErrorFlags, 4);
    commandReply->write('\r');
    return;
  }

  rejectCommand("UNKNOWN CMD");
}

void readHostStream(Stream &input, HostProtocol protocol,
                    char *buffer, byte &length, unsigned long &lastByteAt) {
  while (input.available() > 0) {
    char c = (char)input.read();
    noteHostActivity(protocol);
    lastByteAt = millis();

    if (c == '\r' || c == '\n') {
      commitHostCommand(protocol, buffer, length);
    } else if (length < 79) {
      buffer[length++] = c;
    } else {
      length = 0;
      selectCommandReply(protocol);
      rejectCommand("CMD TOO LONG");
      commandReply = &Serial;
    }
  }

  if (protocol == HOST_BLUETOOTH && length > 0 &&
      hostCommandComplete(buffer, length) &&
      millis() - lastByteAt >= BT_COMMAND_IDLE_MS) {
    commitHostCommand(protocol, buffer, length);
  }
}

void readHostCommands() {
  readHostStream(Serial, HOST_USB, usbCommandBuffer, usbCommandLength,
                 usbLastByteAt);
  readHostStream(SerialBT, HOST_BLUETOOTH, bluetoothCommandBuffer,
                 bluetoothCommandLength, bluetoothLastByteAt);
  updateHostScreenState();
}

void handleBusOff() {
  if (millis() - lastRecovery < 1000) return;

  if (busOffRetries >= BUS_OFF_MAX_RETRIES) {
    // Something is wrong (speed, wiring, short circuit). Stop disturbing the
    // bus; O from the host or a new local transmission tries again.
    sendAllActive = false;
    busOffRetries = 0;
    adapterMode = MODE_LISTEN_ONLY;
    beginCanController(adapterMode);
    modeSetByHost = hostLockActive(); // host TX must fail visibly
    lastRecovery = millis();
    setStatus("BUS OFF-CHECK SPEED");
    return;
  }

  busOffRetries++;
  lastBusOffAt = millis();
  errorCount++;
  recoverCanController();
}

void serviceCanHealth() {
  if (adapterMode == MODE_CLOSED) return;
  if (millis() - lastCanHealthCheck < CAN_HEALTH_INTERVAL_MS) return;
  lastCanHealthCheck = millis();

  if (!canControllerStarted) {
    recoverCanController(); // a restart failed earlier; retry once per second
    return;
  }

  // An overflow event means at least one frame was lost inside MCP2518FD.
  const byte overflow = canController.hardwareReceiveBufferOverflowCount();
  if (overflow > lastRxOverflowCount) lostCount += overflow - lastRxOverflowCount;
  lastRxOverflowCount = overflow;
  if (overflow >= 200) { // the driver's counter saturates at 255
    canController.resetHardwareReceiveBufferOverflowCount();
    lastRxOverflowCount = 0;
  }

  const uint32_t trec = canController.errorCounters();
  if ((trec & TREC_BUS_OFF) != 0 && adapterMode == MODE_NORMAL) {
    lastErrorFlags = static_cast<uint16_t>(trec & 0xFFFFU);
    handleBusOff();
    return;
  }
  if (busOffRetries > 0 && millis() - lastBusOffAt >= BUS_OFF_STABLE_MS) {
    busOffRetries = 0;
  }

  const uint16_t counters = static_cast<uint16_t>(trec & 0xFFFFU);
  if (counters != 0) {
    if (counters != lastErrorFlags) ++errorCount;
    lastErrorFlags = counters;
    setStatus("CAN ERROR");
  }
}

bool recoverCanController() {
  if (adapterMode == MODE_CLOSED || millis() - lastRecovery < 1000) return false;
  lastRecovery = millis();
  setStatus("BUS RECOVERY");
  const bool recovered = beginCanController(adapterMode);
  if (recovered) lastErrorFlags = 0;
  return recovered;
}

bool pressedEdge(byte pin, bool &lastState, unsigned long &lastChange) {
  bool state = digitalRead(pin);
  unsigned long now = millis();

  if (state != lastState && now - lastChange >= 35) {
    lastChange = now;
    lastState = state;
    return state == LOW;
  }
  return false;
}

void changeSelectedField(int delta) {
  if (selectedField == 0) {
    int value = (int)canId + delta;
    if (value < 0) value = 0x7FF;
    if (value > 0x7FF) value = 0;
    canId = value;
  } else if (selectedField == 1) {
    int value = (int)canDlc + delta;
    if (value < 0) value = 8;
    if (value > 8) value = 0;
    canDlc = value;
  } else if (selectedField == 10) {
    long value = (long)currentPeriodMs + (long)delta * (long)PERIOD_STEP_MS;
    if (value < (long)MIN_PERIOD_MS) value = MAX_PERIOD_MS;
    if (value > (long)MAX_PERIOD_MS) value = MIN_PERIOD_MS;
    currentPeriodMs = (unsigned long)value;
  } else {
    byte index = selectedField - 2;
    int value = (int)canData[index] + delta;
    if (value < 0) value = 255;
    if (value > 255) value = 0;
    canData[index] = value;
  }
}

bool transmitLocalFrame(const struct can_frame &frame) {
  if (hostLockActive()) return false;

  // Local idle is ListenOnly (or closed by the host): enter Normal only now,
  // when the user really transmits.
  if (!setLocalMode(MODE_NORMAL)) {
    setStatus("CAN OPEN ERROR");
    return false;
  }

  if (sendToAcan(frame)) {
    txCount++;
    localShotCounter++;
    rememberFrame(frame, false);

    // Echo a successful OLED transmission to USB so BusLume can display it.
    // This does not echo failed frames and does not change host-command TX.
    emitFrame(frame);

    snprintf(statusLine, sizeof(statusLine), "OLED TX #%u", (unsigned)localShotCounter);
    return true;
  }

  errorCount++;
  lastErrorFlags = canControllerStarted
                 ? static_cast<uint16_t>(canController.errorCounters() & 0xFFFFU)
                 : 0;
  setStatus("OLED TX ERROR");
  return false;
}

void sendEditorFrame() {
  struct can_frame frame = {};
  frame.can_id = canId & 0x7FF;
  frame.can_dlc = canDlc;
  for (byte i = 0; i < 8; i++) frame.data[i] = canData[i];
  transmitLocalFrame(frame);
}

bool transmitSavedFrameAt(byte index) {
  if (index >= savedCount) return false;

  struct can_frame frame = {};
  frame.can_id = savedFrames[index].can_id & 0x7FF;
  frame.can_dlc = savedFrames[index].dlc;
  for (byte i = 0; i < 8; i++) frame.data[i] = savedFrames[index].data[i];
  return transmitLocalFrame(frame);
}

void sendSavedFrame() {
  if (savedCount == 0) {
    setStatus("NO SAVED FRAMES");
    return;
  }
  transmitSavedFrameAt(savedIndex);
}

void toggleSendAll() {
  bool currentIdMode = uiScreen == UI_EDITOR;

  if (!currentIdMode && savedCount == 0) {
    setStatus("NO SAVED FRAMES");
    return;
  }

  sendAllActive = !sendAllActive;
  unsigned long now = millis();

  if (sendAllActive) {
    if (currentIdMode) {
      // While the current frame is being sent periodically, lock the editor
      // cursor on PERIOD.  This prevents an accidental joystick movement from
      // changing the ID, DLC, or data bytes that are on the bus.
      selectedField = 10;
      lastXAction = now;
      lastYAction = now;
      // GPIO26 in the transmitter schedules the ID/Data currently visible in
      // the editor, using its currently selected period.
      lastCurrentTx = now - currentPeriodMs;
      setStatus("CURRENT ID ON");
    } else {
      for (byte i = 0; i < savedCount; i++) {
        lastSavedTx[i] = now - savedPeriods[i];
      }
      setStatus("SEND ALL ON");
    }
  } else {
    setStatus(currentIdMode ? "CURRENT ID OFF" : "SEND ALL OFF");
  }
}

void serviceSendAll() {
  if (!sendAllActive) return;
  unsigned long now = millis();

  if (uiScreen == UI_EDITOR) {
    if (now - lastCurrentTx >= currentPeriodMs) {
      // Send exactly the frame currently edited on the OLED, never a saved
      // frame. The scheduler advances even on a CAN error.
      sendEditorFrame();
      lastCurrentTx = now;
    }
    return;
  }

  if (savedCount == 0) {
    sendAllActive = false;
    return;
  }

  for (byte i = 0; i < savedCount; i++) {
    if (now - lastSavedTx[i] >= savedPeriods[i]) {
      // Advance the scheduler even when a frame fails. This keeps a missing
      // CAN acknowledgement from flooding the bus with retries.
      transmitSavedFrameAt(i);
      lastSavedTx[i] = now;
    }
  }
}

void enterMenuItem() {
  if (menuIndex == 0) {
    uiScreen = UI_MONITOR;
    clearMonitorRows();
    // Monitor never acknowledges or sends error frames, so trying a wrong
    // speed cannot disturb the vehicle network.
    setStatus(setLocalMode(MODE_LISTEN_ONLY) ? "CAN MONITOR"
                                             : "CAN OPEN ERROR");
  } else if (menuIndex == 1) {
    uiScreen = UI_EDITOR;
    setStatus("TX EDITOR");
  } else if (menuIndex == 2) {
    uiScreen = UI_SAVED;
    savedIndex = savedCount == 0 ? 0 : min(savedIndex, (byte)(savedCount - 1));
    setStatus(savedCount == 0 ? "NO SAVED FRAMES" : "SAVED FRAMES");
  } else if (menuIndex == 3) {
    stopSensorActivity();
    uiScreen = UI_PRESETS;
    setStatus("SENSOR PRESETS");
  }
}

void performPrimaryAction() {
  if (uiScreen == UI_MENU) enterMenuItem();
  else if (uiScreen == UI_MONITOR) monitorPaused = !monitorPaused;
  else if (uiScreen == UI_EDITOR) sendEditorFrame();
  else if (uiScreen == UI_SAVED) sendSavedFrame();
  else if (uiScreen == UI_PRESETS) {
    stopSensorActivity();
    resetPresetSafety();
    presetPointIndex = 0;
    uiScreen = UI_PRESET_DETAIL;
    setStatus("PRESET READY");
  } else if (uiScreen == UI_PRESET_DETAIL) {
    togglePresetOutput();
  } else if (uiScreen == UI_PRESET_WIRING) {
    uiScreen = UI_PRESET_SAFETY;
    presetSafetyCursor = 0;
    setStatus("VERIFY CONNECTION");
  } else if (uiScreen == UI_PRESET_SAFETY) {
    presetSafetyChecks[presetSafetyCursor] =
      !presetSafetyChecks[presetSafetyCursor];
    setStatus(allPresetSafetyChecksComplete() ? "READY TO CONTINUE"
                                              : "CHECK EACH ITEM");
  }
}

void changeMonitorSpeed(int delta) {
  int next = (int)speedIndex + delta;
  if (next < 0) next = CAN_SPEED_COUNT - 1;
  if (next >= CAN_SPEED_COUNT) next = 0;

  clearMonitorRows(); // frames of the previous speed would mislead
  if (applyCanSpeed((byte)next)) {
    char message[21];
    snprintf(message, sizeof(message), "SPEED %s", bitrateText());
    setStatus(message);
  } else {
    setStatus("SPEED ERROR");
  }
}

void handleJoystick() {
  if (hostLockActive()) return;

  int x = analogRead(JOY_X_PIN);
  int y = analogRead(JOY_Y_PIN);
  unsigned long now = millis();
  int yDirection = joystickDirection(y);
  int xDirection = joystickDirection(x);
  unsigned long yRepeatDelay = joystickRepeatDelay(y);
  // X only selects a field. Keep its original fixed repeat speed so a
  // sideways movement cannot rapidly jump across ID/DLC/data fields.
  unsigned long xRepeatDelay = JOY_X_REPEAT_MS;

  if (uiScreen == UI_MENU) {
    if (yDirection != 0 && now - lastYAction >= yRepeatDelay) {
      // Main-menu navigation follows the physical joystick direction:
      // up goes to the previous item, down goes to the next item.
      if (yDirection > 0) {
        if (menuIndex > 0) menuIndex--;
        lastYAction = now;
      } else if (yDirection < 0) {
        if (menuIndex < 3) menuIndex++;
        lastYAction = now;
      }
    } else if (yDirection == 0) {
      lastYAction = now;
    }
    return;
  }

  if (uiScreen == UI_PRESETS) {
    if (yDirection != 0 && now - lastYAction >= yRepeatDelay) {
      if (yDirection > 0) {
        if (presetIndex > 0) presetIndex--;
        lastYAction = now;
      } else if (yDirection < 0) {
        if (presetIndex + 1 < SENSOR_PRESET_COUNT) presetIndex++;
        lastYAction = now;
      }
    } else if (yDirection == 0) {
      lastYAction = now;
    }
    return;
  }

  if (uiScreen == UI_PRESET_DETAIL) {
    if (!presetAutoTest && yDirection != 0 &&
        now - lastYAction >= yRepeatDelay) {
      // Match the corrected main-menu direction: joystick up selects the
      // previous reference point, down selects the next one.
      if (yDirection > 0) changePresetPoint(-1);
      else if (yDirection < 0) changePresetPoint(1);
      lastYAction = now;
    } else if (yDirection == 0) {
      lastYAction = now;
    }
    return;
  }

  if (uiScreen == UI_PRESET_SAFETY) {
    if (yDirection != 0 && now - lastYAction >= yRepeatDelay) {
      if (yDirection > 0 && presetSafetyCursor > 0) {
        presetSafetyCursor--;
      } else if (yDirection < 0 && presetSafetyCursor < 2) {
        presetSafetyCursor++;
      }
      lastYAction = now;
    } else if (yDirection == 0) {
      lastYAction = now;
    }
    return;
  }

  if (uiScreen == UI_PRESET_WIRING) return;

  if (uiScreen == UI_MONITOR) {
    if (yDirection != 0 && now - lastYAction >= yRepeatDelay) {
      // The Y axis is intentionally inverted: up = previous speed,
      // down = next speed.  The new rate is applied immediately.
      if (yDirection < 0) {
        changeMonitorSpeed(-1);
        lastYAction = now;
      } else if (yDirection > 0) {
        changeMonitorSpeed(1);
        lastYAction = now;
      }
    } else if (yDirection == 0) {
      lastYAction = now;
    }
    return;
  }

  if (uiScreen == UI_SAVED) {
    if (yDirection != 0 && now - lastYAction >= yRepeatDelay && savedCount > 0) {
      if (yDirection < 0) {
        if (savedIndex > 0) savedIndex--;
        lastYAction = now;
      } else if (yDirection > 0) {
        if (savedIndex + 1 < savedCount) savedIndex++;
        lastYAction = now;
      }
    } else if (yDirection == 0) {
      lastYAction = now;
    }
    return;
  }

  if (uiScreen != UI_EDITOR) return;

  if (sendAllActive) {
    // SEND ALL in the transmitter permits changing only the period.  X is
    // deliberately ignored until transmission is stopped.
    selectedField = 10;
    if (yDirection != 0 && now - lastYAction >= yRepeatDelay) {
      if (yDirection < 0) {
        changeSelectedField(-1);
        lastYAction = now;
      } else if (yDirection > 0) {
        changeSelectedField(1);
        lastYAction = now;
      }
    } else if (yDirection == 0) {
      lastYAction = now;
    }
    return;
  }

  // Left/right selects ID, DLC, or a data byte.
  if (xDirection != 0 && now - lastXAction >= xRepeatDelay) {
    if (xDirection < 0) {
      if (selectedField > 0) selectedField--;
      lastXAction = now;
    } else if (xDirection > 0) {
      if (selectedField < 10) selectedField++;
      lastXAction = now;
    }
  } else if (xDirection == 0) {
    lastXAction = now;
  }

  // Y axis is intentionally inverted: up decrements, down increments.
  if (yDirection != 0 && now - lastYAction >= yRepeatDelay) {
    if (yDirection < 0) {
      changeSelectedField(-1);
      lastYAction = now;
    } else if (yDirection > 0) {
      changeSelectedField(1);
      lastYAction = now;
    }
  } else if (yDirection == 0) {
    lastYAction = now;
  }
}

void handleShotButton() {
  bool state = digitalRead(BTN_SHOT_PIN);
  unsigned long now = millis();

  if (state != lastShotButton && now - lastShotButtonChange >= 35) {
    lastShotButtonChange = now;
    lastShotButton = state;

    if (state == LOW) {
      shotPressedAt = now;
      shotIsPressed = true;
      shotLongHandled = false;
    } else if (shotIsPressed) {
      shotIsPressed = false;
      if (shotLongHandled) return; // the hold already did its work
      unsigned long duration = now - shotPressedAt;
      if (uiScreen == UI_EDITOR) {
        // In the transmitter GPIO26 controls the periodic sender.
        // The current frame itself is sent by the joystick short press.
        if (duration >= 35) toggleSendAll();
      } else if (uiScreen == UI_PRESET_DETAIL && duration >= 35) {
        // GPIO26 is the automatic test control in Sensor Presets.
        startPresetAutoTest();
      } else if (uiScreen == UI_PRESET_SAFETY && duration >= 35) {
        approvePresetConnection();
      } else if (uiScreen == UI_SAVED && sendAllActive) {
        toggleSendAll(); // a short press stops SEND ALL
      } else if (duration >= 35) {
        performPrimaryAction();
      }
    }
  }

  // SAVED FRAMES: short press sends one frame, a 1 s hold starts SEND ALL.
  if (shotIsPressed && !shotLongHandled && uiScreen == UI_SAVED &&
      !sendAllActive && now - shotPressedAt >= 1000) {
    shotLongHandled = true;
    toggleSendAll();
  }
}

void handleJoystickButton() {
  bool state = digitalRead(JOY_SW_PIN);
  unsigned long now = millis();

  if (state != lastJoyButton && now - lastJoyButtonChange >= 35) {
    lastJoyButtonChange = now;
    lastJoyButton = state;

    if (state == LOW) {
      joyIsPressed = true;
      joyPressedAt = now;
      joyLongHandled = false;
    } else if (joyIsPressed) {
      unsigned long duration = now - joyPressedAt;

      if (uiScreen == UI_EDITOR && !joyLongHandled && duration >= 1000) {
        saveCurrentFrame();
        joyLongHandled = true;
      } else if (uiScreen == UI_SAVED && !joyLongHandled && duration >= 1000) {
        deleteSavedFrame();
        joyLongHandled = true;
      } else if (uiScreen == UI_SAVED && !joyLongHandled && duration >= 35) {
        // A short press loads the selected saved frame into the transmitter.
        // GPIO26 remains the one-shot test button on this screen.
        copySavedToEditor();
        joyLongHandled = true;
      } else if (uiScreen == UI_EDITOR && !joyLongHandled && duration >= 35) {
        // Short press in the transmitter is SIGNAL SHOT. Other screens keep
        // their existing primary action.
        performPrimaryAction();
        joyLongHandled = true;
      } else if (uiScreen != UI_EDITOR && uiScreen != UI_SAVED && duration >= 35) {
        // Other screens keep their existing primary action.
        performPrimaryAction();
        joyLongHandled = true;
      }

      // A long action is triggered while the button is still held. The short
      // action is triggered after the release, unless the long action already
      // handled this press.
      if (state == HIGH) {
        joyIsPressed = false;
        joyPressedAt = 0;
        joyLongHandled = false;
      }
    }
  }

  // Debounced button transitions above run only on edges. Check the hold
  // threshold continuously so the user sees the confirmation immediately,
  // without guessing how long to keep the joystick pressed.
  if (joyIsPressed && !joyLongHandled && uiScreen == UI_EDITOR &&
      now - joyPressedAt >= 1000) {
    saveCurrentFrame();
    joyLongHandled = true;
  } else if (joyIsPressed && !joyLongHandled && uiScreen == UI_SAVED &&
             now - joyPressedAt >= 1000) {
    deleteSavedFrame();
    joyLongHandled = true;
  }
}

void handleLocalButtons() {
  if (hostLockActive()) {
    shotIsPressed = false;
    joyIsPressed = false;
    handleHostUnlock();
    return;
  }

  // GPIO25 is BACK in every local screen, including the transmitter.
  if (pressedEdge(BTN_MODE_PIN, lastModeButton, lastModeButtonChange)) {
    if (uiScreen == UI_MENU) return;

    sendAllActive = false;
    if (uiScreen == UI_PRESET_DETAIL) {
      stopSensorActivity();
      uiScreen = UI_PRESETS;
    } else if (uiScreen == UI_PRESET_WIRING) {
      stopSensorActivity();
      uiScreen = UI_PRESET_DETAIL;
    } else if (uiScreen == UI_PRESET_SAFETY) {
      stopSensorActivity();
      uiScreen = UI_PRESET_WIRING;
    } else if (uiScreen == UI_PRESETS) {
      stopSensorActivity();
      uiScreen = UI_MENU;
    } else {
      uiScreen = UI_MENU;
    }
    // Leaving the transmitter or the saved list: go passive again.
    if (adapterMode == MODE_NORMAL) setLocalMode(MODE_LISTEN_ONLY);
    setStatusForScreen();
  }

  handleShotButton();

  handleJoystickButton();
}

void readCanFrames() {
  if (adapterMode == MODE_CLOSED || !canControllerStarted) return;

  for (byte i = 0; i < 32; i++) {
    CANFDMessage message;
    if (!canController.receive(message)) break;

    struct can_frame frame = {};
    fromAcanMessage(message, frame);
    const uint32_t plainId = frame.can_id &
      ((frame.can_id & CAN_EFF_FLAG) ? 0x1FFFFFFFUL : 0x7FFUL);
    if (filterMask != 0 && (plainId & filterMask) != (filterCode & filterMask)) {
      continue;
    }

    rxCount++;
    rememberFrame(frame, true);
    emitFrame(frame);
  }
}

// ---------------------------------------------------------------------------
// OLED interface. Every screen has the same three zones:
//   y 0..10  inverted header: title on the left, state on the right
//   y 12..53 content
//   y 55..63 footer: key hints, or a short status message
// ---------------------------------------------------------------------------
const unsigned long TOAST_MS = 1500;

void drawRight(const char *text, int right, int y) {
  display.drawStr(right - display.getStrWidth(text), y, text);
}

void drawCenteredText(const char *text, int y) {
  display.drawStr((128 - display.getStrWidth(text)) / 2, y, text);
}

void drawHeader(const char *title, const char *state) {
  display.drawBox(0, 0, 128, 11);
  display.setDrawColor(0);
  display.setFont(u8g2_font_helvB08_tr);
  display.drawStr(3, 9, title);
  display.setFont(u8g2_font_5x7_tf);
  drawRight(state, 126, 8);
  display.setDrawColor(1);
}

// Inverted key cap followed by its action. Returns the next free x.
int drawKey(int x, const char *key, const char *action) {
  display.setFont(u8g2_font_5x7_tf);
  const int width = display.getStrWidth(key) + 4;
  display.drawBox(x, 55, width, 9);
  display.setDrawColor(0);
  display.drawStr(x + 2, 62, key);
  display.setDrawColor(1);
  x += width + 1;
  display.drawStr(x, 62, action);
  return x + display.getStrWidth(action) + 3;
}

// Shows a fresh status message in place of the key hints.
bool drawToast() {
  if (statusAt == 0 || millis() - statusAt >= TOAST_MS) return false;
  display.setFont(u8g2_font_5x7_tf);
  display.drawFrame(0, 54, 128, 10);
  drawCenteredText(statusLine, 62);
  return true;
}

void drawSendingFooter() {
  char line[24];
  display.drawBox(0, 54, 128, 10);
  display.setDrawColor(0);
  display.setFont(u8g2_font_5x7_tf);
  snprintf(line, sizeof(line), "TX %lu", txCount);
  display.drawStr(3, 62, line);
  drawRight("26 = STOP", 125, 62);
  display.setDrawColor(1);
}

// Text that is inverted while selected.
void drawField(const char *text, int x, int y, int height, bool selected) {
  if (selected) {
    display.drawBox(x - 2, y - height - 1, display.getStrWidth(text) + 3, height + 3);
    display.setDrawColor(0);
  }
  display.drawStr(x, y, text);
  display.setDrawColor(1);
}

void drawScrollbar(int y, int height, byte index, byte count) {
  if (count < 2) return;
  int thumb = height / count;
  if (thumb < 4) thumb = 4;
  display.drawVLine(126, y, height);
  display.drawBox(125, y + (height - thumb) * index / (count - 1), 3, thumb);
}

void drawSplash() {
  if (!oledOK) return;
  display.clearBuffer();
  display.setFont(u8g2_font_helvB18_tr);
  drawCenteredText("BusLume", 27);
  // CAN-H and CAN-L: recessive, dominant, recessive...
  const byte edges[] = {0, 22, 36, 46, 60, 82, 92, 106, 128};
  for (byte i = 0; i + 1 < (byte)sizeof(edges); i++) {
    const bool dominant = (i & 1) != 0;
    const int width = edges[i + 1] - edges[i] + 1;
    display.drawHLine(edges[i], dominant ? 35 : 40, width);
    display.drawHLine(edges[i], dominant ? 47 : 42, width);
    if (i > 0) {
      display.drawVLine(edges[i], 35, 6);
      display.drawVLine(edges[i], 42, 6);
    }
  }
  display.setFont(u8g2_font_5x7_tf);
  drawCenteredText("CAN BUS ANALYZER", 61);
  display.sendBuffer();
}

void drawUsbIcon(int cx, int cy) {
  display.drawVLine(cx, cy - 13, 25);
  display.drawTriangle(cx, cy - 18, cx - 4, cy - 11, cx + 4, cy - 11);
  display.drawLine(cx, cy + 7, cx - 8, cy);
  display.drawVLine(cx - 8, cy - 5, 5);
  display.drawDisc(cx - 8, cy - 6, 2);
  display.drawLine(cx, cy + 3, cx + 8, cy - 4);
  display.drawVLine(cx + 8, cy - 8, 4);
  display.drawBox(cx + 6, cy - 11, 5, 5);
  display.drawDisc(cx, cy + 14, 3);
}

void drawBluetoothIcon(int cx, int cy) {
  for (byte i = 0; i < 2; i++) { // two passes make the strokes 2 px thick
    const int x = cx + i;
    display.drawLine(x, cy - 16, x, cy + 16);
    display.drawLine(x, cy - 16, x + 8, cy - 8);
    display.drawLine(x + 8, cy - 8, x - 8, cy + 8);
    display.drawLine(x - 8, cy - 8, x + 8, cy + 8);
    display.drawLine(x + 8, cy + 8, x, cy + 16);
  }
}

void drawHostConnectionScreen() {
  if (!oledOK) return;
  char line[24];

  display.clearBuffer();
  snprintf(line, sizeof(line), "%s %s", bitrateText(), modeText());
  drawHeader(bluetoothHostActive ? (usbHostActive ? "BT + USB" : "BT")
                                 : "USB", line);
  if (bluetoothHostActive) drawBluetoothIcon(20, 33);
  else drawUsbIcon(20, 33);

  const char *labels[] = {"RX", "TX", "LOST"};
  const unsigned long values[] = {rxCount, txCount, lostCount};
  for (byte i = 0; i < 3; i++) {
    const int y = 23 + i * 13;
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(48, y, labels[i]);
    display.setFont(u8g2_font_helvB08_tr);
    snprintf(line, sizeof(line), "%lu", values[i]);
    drawRight(line, 126, y);
  }

  // The unlock button works only for USB; see handleHostUnlock().
  if (bluetoothHostActive) {
    display.setFont(u8g2_font_5x7_tf);
    drawCenteredText("DISCONNECT TO UNLOCK", 62);
  } else {
    drawKey(0, "25", "HOLD 3s TO UNLOCK");
  }
}

void drawMenuIcon(byte item, int x, int y) { // 9 x 9 px
  if (item == 0) {        // monitor: signal
    display.drawLine(x, y + 5, x + 2, y + 5);
    display.drawLine(x + 2, y + 5, x + 3, y);
    display.drawLine(x + 3, y, x + 5, y + 8);
    display.drawLine(x + 5, y + 8, x + 6, y + 4);
    display.drawLine(x + 6, y + 4, x + 8, y + 4);
  } else if (item == 1) { // transmitter: arrow
    display.drawBox(x, y + 3, 5, 3);
    display.drawTriangle(x + 4, y, x + 4, y + 9, x + 9, y + 4);
  } else if (item == 2) { // saved frames: list
    for (byte i = 0; i < 3; i++) {
      display.drawBox(x, y + i * 3 + 1, 2, 2);
      display.drawHLine(x + 3, y + i * 3 + 1, 6);
    }
  } else {                // sensor presets: sliders
    for (byte i = 0; i < 3; i++) {
      display.drawVLine(x + 1 + i * 3, y, 9);
      display.drawBox(x + i * 3, y + (i == 1 ? 5 : 2), 3, 2);
    }
  }
}

void drawMenuScreen() {
  if (!oledOK) return;
  const char *items[] = {"Monitor", "Transmitter", "Saved frames", "Sensor presets"};
  char line[8];

  display.clearBuffer();
  drawHeader("BusLume", bitrateText());
  for (byte i = 0; i < 4; i++) {
    const int top = 12 + i * 13;
    if (i == menuIndex) {
      display.drawRBox(0, top, 128, 13, 2);
      display.setDrawColor(0);
    }
    drawMenuIcon(i, 5, top + 2);
    display.setFont(u8g2_font_helvB08_tr);
    display.drawStr(21, top + 10, items[i]);
    if (i == 2) {
      snprintf(line, sizeof(line), "%u", (unsigned)savedCount);
      drawRight(line, 122, top + 10);
    }
    display.setDrawColor(1);
  }
}

void drawMonitorScreen() {
  if (!oledOK) return;
  static unsigned long rateAt = 0;
  static unsigned long rateRx = 0;
  static unsigned long rate = 0;
  char line[32];

  const unsigned long now = millis();
  if (now - rateAt >= 1000) {
    rate = (rxCount - rateRx) * 1000UL / (now - rateAt);
    rateRx = rxCount;
    rateAt = now;
  }

  display.clearBuffer();
  snprintf(line, sizeof(line), "%s %s", bitrateText(),
           monitorPaused ? "PAUSE" : modeText());
  drawHeader("MONITOR", line);

  display.setFont(u8g2_font_5x7_tf);
  bool any = false;
  for (byte i = 0; i < MONITOR_ROWS; i++) {
    const MonitorRow &row = monitorRows[i];
    if (!row.used) continue;
    any = true;
    const int y = 20 + i * 10;
    const bool extended = (row.can_id & CAN_EFF_FLAG) != 0;
    int x = 22;
    byte pitch = 13;
    if (extended) {
      // 8 ID digits leave room only for bytes without gaps.
      snprintf(line, sizeof(line), "%08lX", (unsigned long)(row.can_id & 0x1FFFFFFFUL));
      x = 44;
      pitch = 10;
    } else {
      snprintf(line, sizeof(line), "%03lX", (unsigned long)(row.can_id & 0x7FFUL));
    }
    display.drawStr(1, y, line);
    if (row.can_id & CAN_RTR_FLAG) {
      display.drawStr(x + 2, y, "RTR");
      continue;
    }
    for (byte b = 0; b < row.dlc && b < 8; b++) {
      snprintf(line, sizeof(line), "%02X", row.data[b]);
      display.drawStr(x + 2 + b * pitch, y, line);
    }
  }
  if (!any) {
    display.setFont(u8g2_font_helvB08_tr);
    drawCenteredText("No CAN traffic", 30);
    display.setFont(u8g2_font_5x7_tf);
    drawCenteredText("JOY UP/DOWN: SPEED", 43);
  }

  if (statusAt != 0 && millis() - statusAt < TOAST_MS &&
      strcmp(statusLine, "CAN ERROR") == 0) {
    display.drawBox(0, 54, 128, 10);
    display.setDrawColor(0);
    drawCenteredText("CAN ERROR - CHECK SPEED", 62);
    display.setDrawColor(1);
    return;
  }
  display.drawHLine(0, 54, 128);
  snprintf(line, sizeof(line), "RX %lu", rxCount);
  display.drawStr(1, 63, line);
  snprintf(line, sizeof(line), "%lu/s", rate);
  display.drawStr(56, 63, line);
  snprintf(line, sizeof(line), "LOST %lu", lostCount);
  drawRight(line, 127, 63);
}

void drawEditorScreen() {
  if (!oledOK) return;
  char line[16];

  display.clearBuffer();
  drawHeader("TRANSMIT", sendAllActive ? "ID LOOP" : bitrateText());

  display.setFont(u8g2_font_5x7_tf);
  display.drawStr(1, 30, "ID");
  display.drawStr(60, 20, "DLC");
  display.drawStr(60, 32, "PERIOD");

  display.setFont(u8g2_font_logisoso16_tr);
  snprintf(line, sizeof(line), "%03X", (unsigned)canId);
  drawField(line, 16, 30, 16, selectedField == 0);

  display.setFont(u8g2_font_helvB08_tr);
  snprintf(line, sizeof(line), "%u", (unsigned)canDlc);
  drawField(line, 95, 21, 8, selectedField == 1);
  snprintf(line, sizeof(line), "%lu", currentPeriodMs);
  drawField(line, 95, 33, 8, selectedField == 10);

  // Bytes outside DLC are not transmitted and are shown as dots.
  for (byte i = 0; i < 8; i++) {
    const int x = 2 + i * 16;
    display.setFont(u8g2_font_4x6_tr);
    snprintf(line, sizeof(line), "%u", (unsigned)i);
    display.drawStr(x + 4, 41, line);
    display.setFont(u8g2_font_6x10_tr);
    if (i < canDlc) snprintf(line, sizeof(line), "%02X", canData[i]);
    else snprintf(line, sizeof(line), "..");
    drawField(line, x, 50, 7, selectedField == i + 2);
  }

  if (sendAllActive) drawSendingFooter();
  else if (!drawToast()) {
    int x = drawKey(0, "JOY", "SEND");
    x = drawKey(x, "HOLD", "SAVE");
    drawKey(x, "26", "LOOP");
  }
}

void drawSavedScreen() {
  if (!oledOK) return;
  char line[24];

  display.clearBuffer();
  if (savedCount == 0) {
    drawHeader("SAVED", "0/16");
    display.setFont(u8g2_font_helvB08_tr);
    drawCenteredText("No saved frames", 29);
    display.setFont(u8g2_font_5x7_tf);
    drawCenteredText("TRANSMITTER: HOLD JOY", 42);
    drawKey(0, "25", "BACK");
    return;
  }

  snprintf(line, sizeof(line), "%u/%u", (unsigned)(savedIndex + 1), (unsigned)savedCount);
  drawHeader(sendAllActive ? "SEND ALL" : "SAVED", line);

  byte first = 0;
  if (savedCount > 3 && savedIndex > 1) {
    first = min((int)savedIndex - 1, (int)savedCount - 3);
  }
  for (byte row = 0; row < 3 && first + row < savedCount; row++) {
    const byte index = first + row;
    const int y = 20 + row * 10;
    if (index == savedIndex) {
      display.drawBox(0, y - 8, 123, 10);
      display.setDrawColor(0);
    }
    display.setFont(u8g2_font_6x10_tr);
    snprintf(line, sizeof(line), "%03lX", (unsigned long)(savedFrames[index].can_id & 0x7FF));
    display.drawStr(3, y, line);
    display.setFont(u8g2_font_5x7_tf);
    snprintf(line, sizeof(line), "DLC %u", (unsigned)savedFrames[index].dlc);
    display.drawStr(35, y, line);
    snprintf(line, sizeof(line), "%lu ms", savedPeriods[index]);
    drawRight(line, 121, y);
    display.setDrawColor(1);
  }
  drawScrollbar(12, 30, savedIndex, savedCount);

  display.setFont(u8g2_font_6x10_tr);
  for (byte i = 0; i < savedFrames[savedIndex].dlc && i < 8; i++) {
    snprintf(line, sizeof(line), "%02X", savedFrames[savedIndex].data[i]);
    display.drawStr(2 + i * 16, 51, line);
  }

  if (sendAllActive) drawSendingFooter();
  else if (!drawToast()) {
    // Two keys with two actions each: the hints alternate.
    if ((millis() / 2500) & 1) drawKey(drawKey(0, "26", "SEND"), "HOLD", "SEND ALL");
    else drawKey(drawKey(0, "JOY", "EDIT"), "HOLD", "DELETE");
  }
}

void drawPresetListScreen() {
  if (!oledOK) return;
  char line[8];
  display.clearBuffer();
  snprintf(line, sizeof(line), "%u/%u", (unsigned)(presetIndex + 1),
           (unsigned)SENSOR_PRESET_COUNT);
  drawHeader("SENSORS", line);

  byte first = presetIndex >= 4 ? presetIndex - 3 : 0;
  for (byte row = 0; row < 4 && first + row < SENSOR_PRESET_COUNT; row++) {
    const int top = 12 + row * 13;
    const bool selected = first + row == presetIndex;
    if (selected) {
      display.drawRBox(0, top, 123, 13, 2);
      display.setDrawColor(0);
    }
    display.setFont(u8g2_font_helvB08_tr);
    display.drawStr(6, top + 10, SENSOR_PRESETS[first + row].menuLabel);
    display.setDrawColor(1);
  }
  drawScrollbar(12, 52, presetIndex, SENSOR_PRESET_COUNT);
}

void drawPresetDetailScreen() {
  if (!oledOK) return;
  const SensorPreset &preset = activePreset();
  const PresetPoint &point = preset.points[presetPointIndex];
  char line[28];

  display.clearBuffer();
#if BUSLUME_SENSOR_HARDWARE_PRESENT
  drawHeader(preset.title, presetOutputEnabled ? "OUT ON" : "OUT OFF");
#else
  drawHeader(preset.title, "DEMO");
#endif

  display.setFont(u8g2_font_logisoso16_tr);
  drawCenteredText(point.value, 31);
  display.setFont(u8g2_font_5x7_tf);
  snprintf(line, sizeof(line), "%s", point.electrical);
  drawCenteredText(line, 41);
  if (haveFrame && lastFrameWasRx) {
    snprintf(line, sizeof(line), "CAN RX %lX", lastFrameId);
  } else {
    snprintf(line, sizeof(line), "CAN RX ---");
  }
  drawCenteredText(line, 51);
  drawScrollbar(13, 39, presetPointIndex, preset.pointCount);

  if (drawToast()) return;
#if BUSLUME_SENSOR_HARDWARE_PRESENT
  drawKey(drawKey(0, "JOY", presetOutputEnabled ? "OFF" : "ON"), "26", "AUTO TEST");
#else
  if (presetAutoTest) drawKey(0, "26", "STOP DEMO");
  else drawKey(drawKey(0, "JOY", "GUIDE"), "26", "AUTO DEMO");
#endif
}

void drawPresetWiringScreen() {
  if (!oledOK) return;
  const SensorPreset &preset = activePreset();
  const char *wires[] = {preset.wire1, preset.wire2, preset.wire3};
  char line[4];

  display.clearBuffer();
  drawHeader("CONNECT", "OUTPUT OFF");
  display.setFont(u8g2_font_5x7_tf);
  for (byte i = 0; i < 3; i++) {
    const int y = 22 + i * 13;
    display.drawRFrame(1, y - 9, 11, 11, 2);
    snprintf(line, sizeof(line), "%u", (unsigned)(i + 1));
    display.drawStr(4, y, line);
    display.drawStr(18, y, wires[i]);
  }
  drawKey(0, "JOY", "NEXT");
  drawRight("NO WIRE COLORS", 127, 62);
}

void drawSafetyCheckLine(byte index, int y, const char *label) {
  display.drawFrame(3, y - 8, 9, 9);
  if (presetSafetyChecks[index]) {
    display.drawLine(5, y - 4, 7, y - 2);
    display.drawLine(7, y - 2, 13, y - 9);
    display.drawLine(5, y - 5, 7, y - 3);
    display.drawLine(7, y - 3, 13, y - 10);
  }
  display.setFont(u8g2_font_5x7_tf);
  drawField(label, 20, y, 7, presetSafetyCursor == index);
}

void drawPresetSafetyScreen() {
  if (!oledOK) return;
  char line[8];
  byte done = 0;
  for (byte i = 0; i < 3; i++) done += presetSafetyChecks[i] ? 1 : 0;

  display.clearBuffer();
  snprintf(line, sizeof(line), "%u/3", (unsigned)done);
  drawHeader("SAFETY CHECK", line);
  drawSafetyCheckLine(0, 23, "SENSOR DISCONNECTED");
  drawSafetyCheckLine(1, 36, "PINS IDENTIFIED");
  drawSafetyCheckLine(2, 49, "VOLTAGE MEASURED");
  if (allPresetSafetyChecksComplete()) drawKey(0, "26", "CONTINUE");
  else drawKey(0, "JOY", "CHECK EACH ITEM");
}

void drawPopup() {
  if (popupIcon == POPUP_NONE) return;
  if (millis() >= popupUntil) {
    popupIcon = POPUP_NONE;
    return;
  }

  // The base screen and popup are sent together once, without OLED flashes.
  display.setDrawColor(0);
  display.drawBox(16, 15, 96, 34);
  display.setDrawColor(1);
  display.drawRBox(18, 17, 92, 30, 4);
  display.setDrawColor(0);
  for (byte i = 0; i < 2; i++) { // 2 px strokes
    if (popupIcon == POPUP_SAVE) {
      display.drawLine(27, 32 + i, 31, 36 + i);
      display.drawLine(31, 36 + i, 39, 26 + i);
    } else {
      display.drawLine(28 + i, 27, 37 + i, 36);
      display.drawLine(37 + i, 27, 28 + i, 36);
    }
  }
  display.setFont(u8g2_font_helvB08_tr);
  display.drawStr(50, 36, popupIcon == POPUP_SAVE ? "Saved" : "Deleted");
  display.setDrawColor(1);
}

void drawScreen() {
  // Messages set while changing screens only repeat the header.
  static UiScreen lastDrawnScreen = UI_MENU;
  if (uiScreen != lastDrawnScreen) {
    lastDrawnScreen = uiScreen;
    statusAt = 0;
  }

  if (hostLockActive()) {
    drawHostConnectionScreen();
    display.sendBuffer();
    return;
  }
  if (uiScreen == UI_MENU) drawMenuScreen();
  else if (uiScreen == UI_MONITOR) drawMonitorScreen();
  else if (uiScreen == UI_EDITOR) drawEditorScreen();
  else if (uiScreen == UI_SAVED) drawSavedScreen();
  else if (uiScreen == UI_PRESETS) drawPresetListScreen();
  else if (uiScreen == UI_PRESET_DETAIL) drawPresetDetailScreen();
  else if (uiScreen == UI_PRESET_WIRING) drawPresetWiringScreen();
  else if (uiScreen == UI_PRESET_SAFETY) drawPresetSafetyScreen();
  drawPopup();
  display.sendBuffer();
}

void setup() {
  Serial.setTxBufferSize(USB_TX_BUFFER_SIZE); // must precede begin()
  Serial.begin(SERIAL_SPEED);
  SerialBT.begin(BLUETOOTH_NAME);
  delay(300);
  pinMode(INT_PIN, INPUT);
  pinMode(BTN_MODE_PIN, INPUT_PULLUP);
  pinMode(BTN_SHOT_PIN, INPUT_PULLUP);
  pinMode(JOY_SW_PIN, INPUT_PULLUP);
  // Keep the reserved simulator pin high-impedance in the UI-only build.
  pinMode(SENSOR_OUTPUT_RESERVED_PIN, INPUT);
  analogReadResolution(12);

  preferences.begin("buslume", false);
  prepareStorage();
  speedIndex = loadSpeedIndex();
  bitrateCode = CAN_SPEEDS[speedIndex].slcanCode;

  Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
  byte oledAddress = findOLED();
  if (oledAddress != 0) {
    display.setI2CAddress(oledAddress << 1);
    display.begin();
    display.setFontMode(1); // transparent text for inverted fields
    oledOK = true;
  }

  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
  loadFramesFromPreferences();

  // Start passively: the stored speed may not match the connected bus. BusLume
  // can still send S6/O over USB or Bluetooth, and a local transmission
  // switches to Normal by itself.
  if (!setLocalMode(MODE_LISTEN_ONLY)) {
    setStatus("CAN INIT ERROR");
  } else {
    setStatus("LOCAL READY");
  }
  drawSplash();
  delay(2000);
  drawScreen();
}

void loop() {
  readHostCommands();
  updateHostScreenState();
  handleLocalButtons();
  handleJoystick();
  serviceSendAll();
  servicePresetAutoTest();
  readCanFrames();
  serviceCanHealth();
  serviceBluetoothBatch();
  if (millis() - lastDisplay >= 200) {
    lastDisplay = millis();
    drawScreen();
  }
}
