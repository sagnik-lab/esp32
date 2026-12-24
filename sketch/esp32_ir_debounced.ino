/*
 * ESP32 Universal IR Transceiver — Serial Controlled
 * ---------------------------------------------------
 * Hardware:
 *   - Black 3-pin IR receiver (e.g. TL1838 / VS1838B) -> signal pin to IR_RECV_PIN
 *   - IR LED (through transistor or directly with resistor) -> IR_SEND_PIN
 *
 * Library required (install via Library Manager):
 *   IRremoteESP8266  by crankyoldgit  (includes IRrecv, IRsend, IRutils)
 *
 * Commands (type in Serial Monitor, 115200 baud, newline ending):
 *   receive <button_name>        - learn a new button (3 presses, needs 2 of 3 matching)
 *   list                         - list all saved buttons
 *   edit <button_name>           - re-learn an existing button (same 3-press flow)
 *   delete <button_name>         - delete a saved button
 *   press <button_name>          - send a single button once, immediately
 *   run loop <b1> <d1>ms <b2> <d2>ms ...   - send buttons in sequence, repeat forever
 *   run once <b1> <d1>ms ...               - send sequence one time
 *   run <N>times <b1> <d1>ms ...           - send sequence N times (no space before "times")
 *   stop                         - stop a running loop
 *
 * Example:
 *   receive power
 *   press power
 *   run once power 500ms volup 500ms voldown
 *   run 5times ok 100ms prev 100ms
 */

#include <Arduino.h>
#include <Preferences.h>
#include <IRrecv.h>
#include <IRsend.h>
#include <IRutils.h>
#include <IRac.h>

// ---------------- Pin configuration ----------------
const uint16_t IR_RECV_PIN = 4;   // signal pin of the 3-pin IR receiver
const uint16_t IR_SEND_PIN = 5;    // IR LED (base of driver transistor, or direct w/ resistor)

// ---------------- Globals ----------------
IRrecv irrecv(IR_RECV_PIN, 1200, 15, true); // bufsize, timeout(ms), save buffer
IRsend irsend(IR_SEND_PIN);
Preferences prefs;

decode_results results;

const char* NS_BUTTONS = "irbtns";       // Preferences namespace
const unsigned long RECEIVE_TIMEOUT_MS = 20000; // 20s idle abort
const int REQUIRED_PRESSES = 3;
const int REQUIRED_MATCHES = 2; // minimum presses (out of REQUIRED_PRESSES) that must agree to save
const unsigned long IR_PRESS_DEBOUNCE_MS = 400; // quiet time required before another physical press

// ---------------- Button data model ----------------
// A captured IR signal is either:
//   - Decoded: protocol + 64-bit value + bits   (works for NEC/Sony/RC5/Samsung/etc.)
//   - Raw:     array of mark/space durations (unknown/unsupported protocol -> universal fallback)
struct CapturedSignal {
  bool isRaw = false;
  // decoded form
  decode_type_t protocol = decode_type_t::UNKNOWN;
  uint64_t value = 0;
  uint16_t bits = 0;
  // raw form
  uint16_t rawLen = 0;
  uint16_t rawData[250]; // raw timing buffer (microseconds), capped
};

// ---------------- State machine ----------------
enum class Mode { IDLE, RECEIVING };
Mode mode = Mode::IDLE;

String pendingButtonName = "";
CapturedSignal pressBuffer[REQUIRED_PRESSES];
int pressCount = 0;
unsigned long lastPressMillis = 0;
unsigned long lastIRActivityMillis = 0;
bool hasAcceptedIRPress = false;

// run/loop sending state
struct SendStep {
  String buttonName;
  unsigned long delayMs;
};
std::vector<SendStep> sendSequence;
int sendRepeatTotal = 0;   // 0 = infinite loop, 1 = once, N = N times
int sendRepeatDone = 0;
int sendStepIndex = 0;
unsigned long sendNextAt = 0;
bool sending = false;
bool sendWaiting = false; // waiting for the per-step delay before moving to next

// ---------------- Forward declarations ----------------
void handleLine(String line);
void startReceive(String name, bool isEdit);
void abortReceive(const char* reason);
void pollReceive();
void listButtons();
void rmButton(String name);
void beginRun(std::vector<SendStep> seq, int repeatCount);
void pollSend();
void sendButton(String name);
bool loadButton(String name, CapturedSignal &sig);
void saveButton(String name, CapturedSignal &sig);
bool buttonExists(String name);
String signalSummary(CapturedSignal &sig);
bool capturesMatch(CapturedSignal &a, CapturedSignal &b);

void setup() {
  Serial.begin(115200);
  delay(300);
  irrecv.enableIRIn();
  irsend.begin();
  prefs.begin(NS_BUTTONS, false);

  Serial.println();
  Serial.println(F("=== ESP32 Universal IR Transceiver Ready ==="));
  Serial.println(F("Type commands. e.g. "));
  Serial.println(F("receive <name> | edit <name> | delete <name> | press <name> | list | run loop/once/<N>times <b1> <d1>ms ... | stop"));
  printPrompt();
}

void loop() {
  // ---- read serial lines ----
  static String lineBuf = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineBuf.length() > 0) {
        handleLine(lineBuf);
        lineBuf = "";
      }
    } else {
      lineBuf += c;
    }
  }

  if (mode == Mode::RECEIVING) {
    pollReceive();
  }

  if (sending) {
    pollSend();
  }
}

void printPrompt() {
  Serial.print(F("> "));
}

// =====================================================
//                    COMMAND PARSING
// =====================================================

String trimLower(String s) {
  s.trim();
  return s;
}

std::vector<String> splitWS(String s) {
  std::vector<String> out;
  int i = 0;
  int n = s.length();
  while (i < n) {
    while (i < n && isspace(s[i])) i++;
    int start = i;
    while (i < n && !isspace(s[i])) i++;
    if (i > start) out.push_back(s.substring(start, i));
  }
  return out;
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) { printPrompt(); return; }

  std::vector<String> tok = splitWS(line);
  String cmd = tok[0];
  cmd.toLowerCase();

  if (mode == Mode::RECEIVING) {
    // While receiving, only allow 'stop'/'abort' as an escape hatch; presses come from IR itself.
    if (cmd == "stop" || cmd == "abort" || cmd == "cancel") {
      abortReceive("Manually cancelled.");
    } else {
      Serial.println(F("[Busy] Currently in receive mode. Waiting for button presses or 20s timeout. Type 'stop' to cancel."));
    }
    printPrompt();
    return;
  }

  if (cmd == "receive" && tok.size() >= 2) {
    String name = tok[1];
    startReceive(name, false);
  } else if (cmd == "edit" && tok.size() >= 2) {
    String name = tok[1];
    if (!buttonExists(name)) {
      Serial.println("[Error] Button '" + name + "' does not exist. Use 'receive " + name + "' to create it.");
    } else {
      startReceive(name, true);
    }
  } else if (cmd == "delete" && tok.size() >= 2) {
    rmButton(tok[1]);
  } else if (cmd == "press" && tok.size() >= 2) {
    String bname = tok[1];
    if (!buttonExists(bname)) {
      Serial.println("[Error] Unknown button '" + bname + "'.");
    } else {
      sendButton(bname);
    }
  } else if (cmd == "list") {
    listButtons();
  } else if (cmd == "stop") {
    if (sending) {
      sending = false;
      Serial.println(F("[Run] Stopped."));
    } else {
      Serial.println(F("[Run] Nothing is running."));
    }
  } else if (cmd == "run" && tok.size() >= 2) {
    // run loop <...> | run once <...> | run <N>times <...>  (N and "times" as ONE token, no space)
    int repeatCount = -1;
    size_t seqStart = 2;
    String second = tok[1];
    second.toLowerCase();

    if (second == "loop") {
      repeatCount = 0; // infinite
      seqStart = 2;
    } else if (second == "once") {
      repeatCount = 1;
      seqStart = 2;
    } else {
      // look for "<N>times" or "<N>time" glued together, e.g. "5times"
      int idx = second.indexOf("times");
      if (idx < 0) idx = second.indexOf("time");
      if (idx > 0) {
        String numPart = second.substring(0, idx);
        if (numPart.toInt() > 0) {
          repeatCount = numPart.toInt();
          seqStart = 2;
        }
      }
    }

    if (repeatCount < 0) {
      Serial.println(F("[Error] Usage: run loop|once|<N>times <button> <delay>ms <button> <delay>ms ..."));
      printPrompt();
      return;
    }

    std::vector<SendStep> seq;
    bool ok = true;
    for (size_t i = seqStart; i < tok.size(); i += 2) {
      String bname = tok[i];
      if (!buttonExists(bname)) {
        Serial.println("[Error] Unknown button '" + bname + "'. Aborting run.");
        ok = false;
        break;
      }
      unsigned long d = 300; // default delay if omitted at tail
      if (i + 1 < tok.size()) {
        String dtok = tok[i + 1];
        dtok.toLowerCase();
        int msIdx = dtok.indexOf("ms");
        if (msIdx >= 0) dtok = dtok.substring(0, msIdx);
        d = (unsigned long) dtok.toInt();
      }
      seq.push_back({bname, d});
    }

    if (ok && seq.empty()) {
      Serial.println(F("[Error] No buttons specified."));
      ok = false;
    }

    if (ok) {
      beginRun(seq, repeatCount);
    }
  } else {
    Serial.println("[Error] Unknown command: '" + line + "'");
    Serial.println(F("Commands: receive <name> | edit <name> | delete <name> | press <name> | list | run loop/once/<N>times <b1> <d1>ms ... | stop"));
  }

  printPrompt();
}

// =====================================================
//                    RECEIVE (LEARN) MODE
// =====================================================

void startReceive(String name, bool isEdit) {
  pendingButtonName = name;
  pressCount = 0;
  mode = Mode::RECEIVING;
  lastPressMillis = millis();
  lastIRActivityMillis = 0;
  hasAcceptedIRPress = false;
  irrecv.resume();
  Serial.println("Esp32 Receiving " + name + " ...");
  Serial.println(F("Press the remote button 3 times. (20s timeout between presses aborts.)"));
}

void abortReceive(const char* reason) {
  Serial.print(F("[Receive Aborted] "));
  Serial.println(reason);
  mode = Mode::IDLE;
  pendingButtonName = "";
  pressCount = 0;
  hasAcceptedIRPress = false;
  lastIRActivityMillis = 0;
}

const char* ordinal(int n) {
  switch (n) {
    case 1: return "1st";
    case 2: return "2nd";
    case 3: return "3rd";
    case 4: return "4th";
    case 5: return "5th";
    default: return "?";
  }
}

void pollReceive() {
  // 20s idle timeout between presses
  if (millis() - lastPressMillis > RECEIVE_TIMEOUT_MS) {
    abortReceive("No input received for 20 seconds. Returning to command mode.");
    printPrompt();
    return;
  }

  if (irrecv.decode(&results)) {
    unsigned long now = millis();

    // Treat closely spaced IR frames as one physical button press.
    // Repeat frames received while the remote button is held keep extending
    // the quiet-time window, so they cannot be counted as extra presses.
    bool isNewPhysicalPress =
        !hasAcceptedIRPress ||
        (now - lastIRActivityMillis >= IR_PRESS_DEBOUNCE_MS);

    lastIRActivityMillis = now;
    irrecv.resume();

    if (!isNewPhysicalPress) {
      return; // Ignore repeat frames from the same physical press.
    }

    hasAcceptedIRPress = true;

    CapturedSignal sig;
    if (results.decode_type != decode_type_t::UNKNOWN && results.bits > 0) {
      sig.isRaw = false;
      sig.protocol = results.decode_type;
      sig.value = results.value;
      sig.bits = results.bits;
    } else {
      // Fallback: store raw timings so ANY remote/protocol is supported
      sig.isRaw = true;
      uint16_t len = results.rawlen - 1;
      if (len > 250) len = 250;
      sig.rawLen = len;
      for (uint16_t i = 0; i < len; i++) {
        sig.rawData[i] = results.rawbuf[i + 1] * kRawTick; // convert ticks to microseconds
      }
    }

    pressCount++;
    pressBuffer[pressCount - 1] = sig;
    lastPressMillis = millis();

    if (pressCount == 1) {
      Serial.print(F("received 1st press successfully"));
      Serial.println();
    } else {
      bool match = capturesMatch(pressBuffer[pressCount - 2], pressBuffer[pressCount - 1]);
      Serial.print("received ");
      Serial.print(ordinal(pressCount));
      Serial.print(" press successfully and ");
      Serial.print(match ? "matched" : "not matched");
      Serial.print(" with ");
      Serial.print(ordinal(pressCount - 1));
      Serial.println(" one");
    }

    if (pressCount >= REQUIRED_PRESSES) {
      // Find which press has the most matches among the other 4 ("majority" signal)
      int bestIdx = -1;
      int bestMatchCount = -1;
      for (int i = 0; i < REQUIRED_PRESSES; i++) {
        int matches = 0;
        for (int j = 0; j < REQUIRED_PRESSES; j++) {
          if (i == j) continue;
          if (capturesMatch(pressBuffer[i], pressBuffer[j])) matches++;
        }
        if (matches > bestMatchCount) {
          bestMatchCount = matches;
          bestIdx = i;
        }
      }
      // bestMatchCount counts *other* presses matching bestIdx; +1 includes itself
      int agreement = bestMatchCount + 1;

      if (agreement >= REQUIRED_MATCHES) {
        saveButton(pendingButtonName, pressBuffer[bestIdx]);
        Serial.print(pendingButtonName);
        Serial.print(F(" Saved Successfully. ("));
        Serial.print(agreement);
        Serial.print(F("/"));
        Serial.print(REQUIRED_PRESSES);
        Serial.println(F(" presses matched)"));
      } else {
        Serial.print(F("[Error] Only "));
        Serial.print(agreement);
        Serial.print(F("/"));
        Serial.print(REQUIRED_PRESSES);
        Serial.print(F(" presses matched (need at least "));
        Serial.print(REQUIRED_MATCHES);
        Serial.println(F("). Button NOT saved. Try 'receive <name>' again."));
      }

      mode = Mode::IDLE;
      pressCount = 0;
      pendingButtonName = "";
      hasAcceptedIRPress = false;
      lastIRActivityMillis = 0;
      printPrompt();
    }
  }
}

bool capturesMatch(CapturedSignal &a, CapturedSignal &b) {
  if (a.isRaw != b.isRaw) return false;
  if (!a.isRaw) {
    return (a.protocol == b.protocol) && (a.value == b.value) && (a.bits == b.bits);
  } else {
    // Raw match: same length within tolerance, and each timing within +-25% or 150us
    if (abs((int)a.rawLen - (int)b.rawLen) > 2) return false;
    uint16_t n = min(a.rawLen, b.rawLen);
    int mismatches = 0;
    for (uint16_t i = 0; i < n; i++) {
      long diff = labs((long)a.rawData[i] - (long)b.rawData[i]);
      long tol = max((long)150, (long)(a.rawData[i] * 0.25));
      if (diff > tol) mismatches++;
    }
    // allow a couple of noisy samples
    return mismatches <= (n / 10 + 1);
  }
}

// =====================================================
//                    STORAGE (Preferences/NVS)
// =====================================================
// Each button stored as 3 keys:
//   <name>_t  -> type: 0 = decoded, 1 = raw
//   decoded:  <name>_p (protocol int), <name>_v (value, stored as 2x uint32), <name>_b (bits)
//   raw:      <name>_n (count), <name>_r (bytes blob of uint16_t array)

bool buttonExists(String name) {
  String key = name + "_t";
  return prefs.isKey(key.c_str());
}

void saveButton(String name, CapturedSignal &sig) {
  String kt = name + "_t";
  if (!sig.isRaw) {
    prefs.putUChar(kt.c_str(), 0);
    prefs.putUInt((name + "_p").c_str(), (uint32_t) sig.protocol);
    prefs.putULong64((name + "_v").c_str(), sig.value);
    prefs.putUShort((name + "_b").c_str(), sig.bits);
    // clear any stale raw data from a previous 'edit'
    prefs.remove((name + "_n").c_str());
    prefs.remove((name + "_r").c_str());
  } else {
    prefs.putUChar(kt.c_str(), 1);
    prefs.putUShort((name + "_n").c_str(), sig.rawLen);
    prefs.putBytes((name + "_r").c_str(), sig.rawData, sig.rawLen * sizeof(uint16_t));
    prefs.remove((name + "_p").c_str());
    prefs.remove((name + "_v").c_str());
    prefs.remove((name + "_b").c_str());
  }
  // maintain an index of button names (comma separated) for 'list'
  String idx = prefs.getString("___index", "");
  bool found = false;
  {
    std::vector<String> names = splitWS(idx); // reuse splitter; idx stored space-separated
    for (auto &n : names) if (n == name) found = true;
  }
  if (!found) {
    if (idx.length() > 0) idx += " ";
    idx += name;
    prefs.putString("___index", idx);
  }
}

bool loadButton(String name, CapturedSignal &sig) {
  String kt = name + "_t";
  if (!prefs.isKey(kt.c_str())) return false;
  uint8_t t = prefs.getUChar(kt.c_str(), 0);
  if (t == 0) {
    sig.isRaw = false;
    sig.protocol = (decode_type_t) prefs.getUInt((name + "_p").c_str(), 0);
    sig.value = prefs.getULong64((name + "_v").c_str(), 0);
    sig.bits = prefs.getUShort((name + "_b").c_str(), 0);
  } else {
    sig.isRaw = true;
    sig.rawLen = prefs.getUShort((name + "_n").c_str(), 0);
    if (sig.rawLen > 250) sig.rawLen = 250;
    prefs.getBytes((name + "_r").c_str(), sig.rawData, sig.rawLen * sizeof(uint16_t));
  }
  return true;
}

void rmButton(String name) {
  if (!buttonExists(name)) {
    Serial.println("[Error] Button '" + name + "' not found.");
    return;
  }
  prefs.remove((name + "_t").c_str());
  prefs.remove((name + "_p").c_str());
  prefs.remove((name + "_v").c_str());
  prefs.remove((name + "_b").c_str());
  prefs.remove((name + "_n").c_str());
  prefs.remove((name + "_r").c_str());

  String idx = prefs.getString("___index", "");
  std::vector<String> names = splitWS(idx);
  String newIdx = "";
  for (auto &n : names) {
    if (n != name) {
      if (newIdx.length() > 0) newIdx += " ";
      newIdx += n;
    }
  }
  prefs.putString("___index", newIdx);
  Serial.println("[OK] Removed '" + name + "'.");
}

void listButtons() {
  String idx = prefs.getString("___index", "");
  std::vector<String> names = splitWS(idx);
  if (names.empty()) {
    Serial.println(F("[List] No buttons saved yet."));
    return;
  }
  Serial.println(F("[List] Saved buttons:"));
  for (auto &n : names) {
    CapturedSignal sig;
    if (loadButton(n, sig)) {
      Serial.println("  - " + n + "  (" + signalSummary(sig) + ")");
    }
  }
}

String signalSummary(CapturedSignal &sig) {
  if (!sig.isRaw) {
    String protoName = typeToString(sig.protocol);
    return protoName + " 0x" + String((uint32_t)(sig.value & 0xFFFFFFFF), HEX) + " / " + String(sig.bits) + "bits";
  } else {
    return "RAW " + String(sig.rawLen) + " samples";
  }
}

// =====================================================
//                    SEND (RUN) MODE
// =====================================================

void beginRun(std::vector<SendStep> seq, int repeatCount) {
  sendSequence = seq;
  sendRepeatTotal = repeatCount; // 0 = infinite
  sendRepeatDone = 0;
  sendStepIndex = 0;
  sending = true;
  sendWaiting = false;
  sendNextAt = millis();
  Serial.print(F("[Run] Starting sequence ("));
  if (repeatCount == 0) Serial.print(F("loop"));
  else Serial.print(String(repeatCount) + "x");
  Serial.println(F(")."));
}

void pollSend() {
  if (!sending) return;
  unsigned long now = millis();
  if (now < sendNextAt) return;

  if (sendStepIndex >= (int)sendSequence.size()) {
    sendRepeatDone++;
    sendStepIndex = 0;
    if (sendRepeatTotal != 0 && sendRepeatDone >= sendRepeatTotal) {
      sending = false;
      Serial.println(F("[Run] Sequence complete."));
      printPrompt();
      return;
    }
  }

  SendStep &step = sendSequence[sendStepIndex];
  sendButton(step.buttonName);
  sendStepIndex++;
  sendNextAt = now + step.delayMs;
}

void sendButton(String name) {
  CapturedSignal sig;
  if (!loadButton(name, sig)) {
    Serial.println("[Error] Button '" + name + "' not found, skipping.");
    return;
  }
  if (!sig.isRaw) {
    irsend.send(sig.protocol, sig.value, sig.bits);
  } else {
    // raw send expects ticks (microseconds / kRawTick) per IRremoteESP8266 convention,
    // but sendRaw accepts raw microsecond array with a frequency.
    irsend.sendRaw(sig.rawData, sig.rawLen, 38); // 38kHz default carrier
  }
  Serial.println("[Sent] " + name + " (" + signalSummary(sig) + ")");
}
