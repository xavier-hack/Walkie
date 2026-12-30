// WalkieBox - MP3 soundboard over FM for LilyGo T-Embed CC1101 (Plus)
// Turn = move, press knob = select, side button = back / stop.
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <TFT_eSPI.h>
#include <Preferences.h>
#include <driver/i2s.h>
#include <vector>
#include <math.h>
#include <AudioFileSourceSD.h>
#include <AudioGeneratorMP3.h>
#include <AudioOutput.h>

#define PIN_PWR 15
#define PIN_SD_CS 13
#define PIN_CC_CS 12
#define PIN_GDO0 3
#define PIN_SW1 47
#define PIN_SW0 48
#define PIN_NRF_CE 43
#define PIN_NRF_CS 44
#define PIN_TFT_CS_ 41
#define PIN_ENC_A 4
#define PIN_ENC_B 5
#define PIN_OK 0
#define PIN_BACK 6

const int RATE = 8000;
const int MAX_SECONDS = 10;              // hard limit per transmission
const size_t MAX_SAMPLES = RATE * MAX_SECONDS;
const uint32_t FREQ_MIN = 430000, FREQ_MAX = 464000;   // kHz
const uint8_t PA_VAL[] = {0x12, 0x0E, 0x34, 0x60};     // 433 MHz table
const char *PA_NAME[] = {"-30 dBm", "-20 dBm", "-10 dBm", "0 dBm"};

TFT_eSPI tft;
Preferences prefs;
int16_t *clip = nullptr;
size_t clipLen = 0;
bool sdOk = false, radioOk = false;

uint32_t freqKHz = 446000;
int power = 1;
bool wide = false, roger = true, preview = false, busyCheck = true;

// ---------------- input ----------------
volatile int encAcc = 0;
void IRAM_ATTR encISR() {
  static uint8_t prev = 3;
  static const int8_t T[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
  uint8_t cur = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  encAcc += T[(prev << 2) | cur];
  prev = cur;
}
int turned() {
  noInterrupts();
  int steps = encAcc / 2;
  encAcc -= steps * 2;
  interrupts();
  return steps;
}
bool pressed(int pin) {
  if (digitalRead(pin) != LOW) return false;
  delay(25);
  if (digitalRead(pin) != LOW) return false;
  while (digitalRead(pin) == LOW) delay(5);
  return true;
}

// ---------------- screen ----------------
void header(const String &title) {
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 320, 28, TFT_NAVY);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.drawString(title, 8, 6, 2);
  tft.drawRightString(String(freqKHz / 1000.0, 4), 312, 6, 2);
}
void message(const String &a, const String &b = "") {
  header("WalkieBox");
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString(a, 8, 60, 4);
  tft.drawString(b, 8, 100, 2);
}

// Returns chosen index, or -1 for back.
int menu(const String &title, const std::vector<String> &items, int sel = 0) {
  if (items.empty()) return -1;
  int shown = -1;
  turned();
  while (true) {
    int n = items.size();
    sel = ((sel + turned()) % n + n) % n;
    if (sel != shown) {
      header(title);
      int top = (sel / 5) * 5;
      for (int i = top; i < n && i < top + 5; i++) {
        uint16_t bg = (i == sel) ? TFT_DARKGREEN : TFT_BLACK;
        int y = 34 + (i - top) * 27;
        tft.fillRect(0, y, 320, 26, bg);
        tft.setTextColor(TFT_WHITE, bg);
        tft.drawString(items[i], 8, y + 5, 2);
      }
      shown = sel;
    }
    if (pressed(PIN_OK)) return sel;
    if (pressed(PIN_BACK)) return -1;
    delay(5);
  }
}

// ---------------- CC1101 ----------------
SPIClass &bus() { return tft.getSPIinstance(); }
void ccSelect() {
  bus().beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CC_CS, LOW);
  uint32_t t = millis();
  while (digitalRead(10) && millis() - t < 10) {}
}
void ccDeselect() {
  digitalWrite(PIN_CC_CS, HIGH);
  bus().endTransaction();
}
void ccStrobe(uint8_t c) { ccSelect(); bus().transfer(c); ccDeselect(); }
void ccWrite(uint8_t a, uint8_t v) { ccSelect(); bus().transfer(a); bus().transfer(v); ccDeselect(); }
uint8_t ccStatus(uint8_t a) {
  ccSelect(); bus().transfer(a | 0xC0); uint8_t v = bus().transfer(0); ccDeselect();
  return v;
}
void ccSetup() {
  ccStrobe(0x30);                       // reset
  delay(5);
  ccWrite(0x02, 0x2E);                  // GDO0 high-impedance
  ccWrite(0x00, 0x2E);
  uint32_t word = (uint32_t)(((uint64_t)freqKHz * 1000 * 65536) / 26000000);
  ccWrite(0x0D, word >> 16);
  ccWrite(0x0E, word >> 8);
  ccWrite(0x0F, word);
  ccWrite(0x08, 0x32);                  // async serial mode
  ccWrite(0x0B, 0x06);
  ccWrite(0x10, 0x8D);                  // fast sampling of GDO0
  ccWrite(0x11, 0x3B);
  ccWrite(0x12, 0x00);                  // 2-FSK
  ccWrite(0x13, 0x22);
  ccWrite(0x14, 0xF8);
  ccWrite(0x15, wide ? 0x15 : 0x05);    // deviation ~5.2 or ~2.6 kHz
  ccWrite(0x18, 0x18);                  // auto-calibrate
  ccWrite(0x22, 0x10);
  ccWrite(0x23, 0xE9); ccWrite(0x24, 0x2A); ccWrite(0x25, 0x00); ccWrite(0x26, 0x1F);
  ccWrite(0x2C, 0x81); ccWrite(0x2D, 0x35); ccWrite(0x2E, 0x09);
  ccWrite(0x3E, PA_VAL[power]);
}
bool channelBusy() {
  ccSetup();
  ccWrite(0x10, 0xF8);                  // narrow receive filter
  ccStrobe(0x34);                       // RX
  delay(20);
  int peak = -200;
  for (int i = 0; i < 40; i++) {
    int r = ccStatus(0x34);
    if (r >= 128) r -= 256;
    peak = max(peak, r / 2 - 74);
    delay(5);
  }
  ccStrobe(0x36);                       // idle
  return peak > -85;
}

// ---------------- speaker preview ----------------
void speakerPlay() {
  i2s_config_t c = {};
  c.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  c.sample_rate = RATE;
  c.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  c.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  c.dma_buf_count = 8;
  c.dma_buf_len = 256;
  c.tx_desc_auto_clear = true;
  i2s_pin_config_t p = {};
  p.mck_io_num = I2S_PIN_NO_CHANGE;
  p.bck_io_num = 46; p.ws_io_num = 40; p.data_out_num = 7;
  p.data_in_num = I2S_PIN_NO_CHANGE;
  i2s_driver_install(I2S_NUM_0, &c, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &p);
  size_t done;
  for (size_t i = 0; i < clipLen && digitalRead(PIN_BACK); i += 256) {
    size_t n = min((size_t)256, clipLen - i);
    i2s_write(I2S_NUM_0, clip + i, n * 2, &done, portMAX_DELAY);
  }
  delay(300);
  i2s_driver_uninstall(I2S_NUM_0);
}

// ---------------- transmit ----------------
void transmit(const String &name) {
  if (clipLen == 0) return;
  if (preview) { message("Preview", name); speakerPlay(); return; }
  if (!radioOk) { message("Radio not found"); delay(1500); return; }
  if (busyCheck) {
    message("Checking channel...");
    if (channelBusy()) { message("Channel busy", "Try again in a moment"); delay(1500); return; }
  }
  message("ON AIR", name + "  (side button stops)");
  ccSetup();
  ledcSetup(0, 32000, 8);
  ledcAttachPin(PIN_GDO0, 0);
  ledcWrite(0, 128);
  ccStrobe(0x35);                       // TX
  delay(350);                           // let the walkie's squelch open
  uint32_t next = micros();
  for (size_t i = 0; i < clipLen && digitalRead(PIN_BACK); i++) {
    ledcWrite(0, 128 + (clip[i] >> 8));
    next += 1000000 / RATE;
    while ((int32_t)(micros() - next) < 0) {}
  }
  ledcWrite(0, 128);
  delay(100);
  ccStrobe(0x36);                       // idle
  ledcDetachPin(PIN_GDO0);
  pinMode(PIN_GDO0, INPUT);
  while (digitalRead(PIN_BACK) == LOW) delay(5);
  delay(1000);                          // short cooldown
}

// ---------------- sounds ----------------
void addSample(int16_t v) { if (clipLen < MAX_SAMPLES) clip[clipLen++] = v; }
void addTone(float hz, int ms, float amp = 0.7f) {
  int n = RATE * ms / 1000;
  for (int i = 0; i < n; i++)
    addSample(hz > 0 ? (int16_t)(sinf(2 * PI * hz * i / RATE) * 32000 * amp) : 0);
}
void addRoger() { addTone(0, 80); addTone(1320, 90); addTone(1760, 120); }

class ClipOutput : public AudioOutput {
 public:
  int rate = 44100, chans = 2;
  long acc = 0, sum = 0, count = 0;
  bool begin() override { return true; }
  bool stop() override { return true; }
  bool SetRate(int hz) override { rate = hz; return true; }
  bool SetBitsPerSample(int) override { return true; }
  bool SetChannels(int c) override { chans = c; return true; }
  bool ConsumeSample(int16_t s[2]) override {
    sum += (chans == 2) ? ((int)s[0] + s[1]) / 2 : s[0];
    count++;
    acc += RATE;
    if (acc >= rate) {                  // average down to 8 kHz
      acc -= rate;
      addSample(sum / count);
      sum = 0; count = 0;
    }
    return clipLen < MAX_SAMPLES;     // stop decoding when full
  }
};

bool loadMp3(const String &path) {
  clipLen = 0;
  AudioFileSourceSD src(path.c_str());
  ClipOutput out;
  AudioGeneratorMP3 mp3;
  if (!mp3.begin(&src, &out)) return false;
  while (mp3.isRunning() && clipLen < MAX_SAMPLES) {
    if (!mp3.loop()) break;
  }
  mp3.stop();
  int peak = 1;                         // normalise volume
  for (size_t i = 0; i < clipLen; i++) peak = max(peak, abs((int)clip[i]));
  float g = min(8.0f, 30000.0f / peak);
  for (size_t i = 0; i < clipLen; i++) clip[i] = (int16_t)(clip[i] * g);
  return clipLen > 0;
}

void soundboard() {
  std::vector<String> names;
  File dir = sdOk ? SD.open("/sounds") : File();
  if (dir) {
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
      String n = f.name();
      n = n.substring(n.lastIndexOf('/') + 1);
      String low = n; low.toLowerCase();
      if (!f.isDirectory() && low.endsWith(".mp3") && !n.startsWith(".")) names.push_back(n);
    }
    dir.close();
  }
  if (names.empty()) { message("No MP3s found", "Put files in /sounds on the SD card"); delay(2500); return; }
  int sel = 0;
  while ((sel = menu("Soundboard", names, sel)) >= 0) {
    message("Loading...", names[sel]);
    if (!loadMp3("/sounds/" + names[sel])) { message("Could not read MP3"); delay(1500); continue; }
    if (roger) addRoger();
    transmit(names[sel]);
  }
}

void tones() {
  std::vector<String> items = {"Roger beep", "Siren", "Phone ring", "Laser", "Level up"};
  int sel = 0;
  while ((sel = menu("Built-in sounds", items, sel)) >= 0) {
    clipLen = 0;
    if (sel == 0) addRoger();
    if (sel == 1) for (int r = 0; r < 3; r++) {
      for (int f = 600; f <= 1400; f += 40) addTone(f, 25);
      for (int f = 1400; f >= 600; f -= 40) addTone(f, 25);
    }
    if (sel == 2) for (int r = 0; r < 2; r++) {
      for (int i = 0; i < 20; i++) addTone(i % 2 ? 480 : 440, 50);
      addTone(0, 600);
    }
    if (sel == 3) for (int r = 0; r < 4; r++) {
      for (int f = 2400; f > 300; f -= 100) addTone(f, 8);
      addTone(0, 80);
    }
    if (sel == 4) { addTone(523, 100); addTone(659, 100); addTone(784, 100); addTone(1047, 300); }
    transmit(items[sel]);
  }
}

void morse() {
  String text = "HELLO";
  if (sdOk) {
    File f = SD.open("/morse.txt");
    if (f) { text = f.readStringUntil('\n'); f.close(); }
  }
  text.trim();
  text.toUpperCase();
  const char *AZ[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--",
                      "-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."};
  const char *NUM[] = {"-----",".----","..---","...--","....-",".....","-....","--...","---..","----."};
  clipLen = 0;
  for (char c : text) {
    const char *code = isalpha(c) ? AZ[c - 'A'] : isdigit(c) ? NUM[c - '0'] : nullptr;
    if (!code) { addTone(0, 240); continue; }
    for (; *code; code++) { addTone(700, *code == '-' ? 240 : 80); addTone(0, 80); }
    addTone(0, 160);
  }
  transmit("Morse: " + text);
}

// ---------------- settings ----------------
void save() {
  prefs.putUInt("freq", freqKHz);
  prefs.putInt("power", power);
  prefs.putBool("wide", wide);
  prefs.putBool("roger", roger);
  prefs.putBool("busy", busyCheck);
}
// Turn to change, press to move to the next step size.
void editFrequency() {
  const uint32_t fine[] = {1000, 25, 1};
  for (int s = 0; s < 3; s++) {
    uint32_t last = 0;
    turned();
    while (!pressed(PIN_OK)) {
      long f = (long)freqKHz + turned() * (long)fine[s];
      freqKHz = constrain(f, (long)FREQ_MIN, (long)FREQ_MAX);
      if (freqKHz != last) {
        message(String(freqKHz / 1000.0, 3) + " MHz", "Step " + String(fine[s]) + " kHz. Press for next.");
        last = freqKHz;
      }
      if (pressed(PIN_BACK)) return;
      delay(5);
    }
  }
}
void settings() {
  int sel = 0;
  while (true) {
    std::vector<String> items = {
      "Frequency: " + String(freqKHz / 1000.0, 3),
      String("Power: ") + PA_NAME[power],
      String("Width: ") + (wide ? "wide FM" : "narrow FM"),
      String("Roger beep after MP3: ") + (roger ? "on" : "off"),
      String("Busy-channel check: ") + (busyCheck ? "on" : "off"),
      String("Speaker preview (no TX): ") + (preview ? "on" : "off")};
    sel = menu("Settings", items, sel);
    if (sel < 0) break;
    if (sel == 0) editFrequency();
    if (sel == 1) power = (power + 1) % 4;
    if (sel == 2) wide = !wide;
    if (sel == 3) roger = !roger;
    if (sel == 4) busyCheck = !busyCheck;
    if (sel == 5) preview = !preview;
  }
  save();
}

// ---------------- main ----------------
void setup() {
  pinMode(PIN_PWR, OUTPUT); digitalWrite(PIN_PWR, HIGH);
  for (int cs : {PIN_SD_CS, PIN_CC_CS, PIN_NRF_CS, PIN_TFT_CS_}) { pinMode(cs, OUTPUT); digitalWrite(cs, HIGH); }
  pinMode(PIN_NRF_CE, OUTPUT); digitalWrite(PIN_NRF_CE, LOW);
  pinMode(PIN_SW1, OUTPUT); digitalWrite(PIN_SW1, HIGH);   // 434 MHz antenna path
  pinMode(PIN_SW0, OUTPUT); digitalWrite(PIN_SW0, HIGH);
  pinMode(PIN_GDO0, INPUT);
  for (int p : {PIN_ENC_A, PIN_ENC_B, PIN_OK, PIN_BACK}) pinMode(p, INPUT_PULLUP);
  delay(100);
  tft.init();
  tft.setRotation(3);
  pinMode(21, OUTPUT); digitalWrite(21, HIGH);
  attachInterrupt(PIN_ENC_A, encISR, CHANGE);
  attachInterrupt(PIN_ENC_B, encISR, CHANGE);

  prefs.begin("walkie");
  freqKHz = prefs.getUInt("freq", freqKHz);
  power = prefs.getInt("power", power);
  wide = prefs.getBool("wide", wide);
  roger = prefs.getBool("roger", roger);
  busyCheck = prefs.getBool("busy", busyCheck);

  clip = (int16_t *)ps_malloc(MAX_SAMPLES * sizeof(int16_t));
  if (!clip) { message("No PSRAM", "Check build settings"); while (true) delay(1000); }
  sdOk = SD.begin(PIN_SD_CS, bus(), 20000000);
  uint8_t ver = ccStatus(0x31);
  radioOk = ver != 0x00 && ver != 0xFF;
  if (!sdOk) { message("No SD card", "MP3s unavailable"); delay(1500); }
}

void loop() {
  static int sel = 0;
  int c = menu("WalkieBox", {"Soundboard (MP3)", "Built-in sounds", "Morse (/morse.txt)", "Settings"}, sel);
  if (c < 0) return;
  sel = c;
  if (c == 0) soundboard();
  if (c == 1) tones();
  if (c == 2) morse();
  if (c == 3) settings();
}
