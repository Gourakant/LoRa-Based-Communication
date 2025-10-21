/* LoRa-Based-Communication
Basic code, no security features
  Reliable_LoRa_Chat.ino
  - ESP32 + LoRa + Bluetooth reliable messaging example
  - Stores outbound (not-sent) messages in EEPROM
  - Stores inbound (received-but-phone-not-connected) messages in EEPROM
  - Implements MSG, DELIVERED, SEEN acknowledgements
  - Retries not-sent messages until DELIVERED and then waits for SEEN
  - When receiver's phone connects, sends stored inbound messages over BT and sends SEEN to sender
  - Buzzer alerts on events
*/

#include <SPI.h>
#include <LoRa.h>
#include "BluetoothSerial.h"
#include <EEPROM.h>

// --------- HARDWARE CONFIG ----------
BluetoothSerial SerialBT;

// LoRa pin configuration (adjust to your board)
#define SCK   18
#define MISO  19
#define MOSI  23
#define SS    5
#define RST   14
#define DIO0  2

// Buzzer pin (assumed active-high)
#define BUZZER_PIN 25

// --------- EEPROM CONFIG ----------
#define EEPROM_SIZE 4096

// Region division: first half => outbound queue, second half => inbound queue
#define HALF_REGION (EEPROM_SIZE/2)
#define OUTBOUND_BASE 0
#define INBOUND_BASE HALF_REGION

// Slot design
#define MAX_MSG_LENGTH 80       // max chars per message
#define SLOT_META_SIZE 6        // 1 byte status + 4 bytes id + 1 byte len = 6
#define SLOT_SIZE (SLOT_META_SIZE + MAX_MSG_LENGTH)  // total bytes per slot

// number of slots per region:
#define SLOTS_PER_REGION (HALF_REGION / SLOT_SIZE)

// statuses for slots
#define SLOT_EMPTY 0
#define SLOT_NOT_SENT 1     // for outbound: not yet DELIVERED
#define SLOT_DELIVERED 2    // for outbound: DELIVERED received, waiting for SEEN
#define SLOT_INBOUND_STORED 3 // for inbound: message stored (DELIVERED at receiver side)

// --------- BEHAVIOR TIMERS ----------
#define RETRY_INTERVAL 5000         // try resending NOT_SENT every 5 seconds
#define LOOP_DELAY 20               // small loop delay

// --------- GLOBALS ----------
unsigned long lastRetryMillis = 0;
uint32_t nextMessageID = 1;   // incremental message ID for messages originated by this node

// --------- HELPERS: EEPROM read/write primitives ----------
void writeUInt32(int addr, uint32_t value) {
  EEPROM.write(addr, (value >> 24) & 0xFF);
  EEPROM.write(addr+1, (value >> 16) & 0xFF);
  EEPROM.write(addr+2, (value >> 8) & 0xFF);
  EEPROM.write(addr+3, (value) & 0xFF);
}

uint32_t readUInt32(int addr) {
  uint32_t v = ((uint32_t)EEPROM.read(addr) << 24) |
               ((uint32_t)EEPROM.read(addr+1) << 16) |
               ((uint32_t)EEPROM.read(addr+2) << 8) |
               (uint32_t)EEPROM.read(addr+3);
  return v;
}

void writeSlot(int baseRegion, int slotIndex, uint8_t status, uint32_t id, const String &msg) {
  int addr = baseRegion + slotIndex * SLOT_SIZE;
  EEPROM.write(addr, status);          // 1 byte
  writeUInt32(addr + 1, id);           // 4 bytes
  uint8_t len = (uint8_t)min((int)msg.length(), MAX_MSG_LENGTH);
  EEPROM.write(addr + 5, len);         // 1 byte
  // write message chars
  for (int i = 0; i < MAX_MSG_LENGTH; ++i) {
    char c = (i < len) ? msg[i] : 0;
    EEPROM.write(addr + SLOT_META_SIZE + i, (uint8_t)c);
  }
  EEPROM.commit();
}

void readSlot(int baseRegion, int slotIndex, uint8_t &status, uint32_t &id, String &msg) {
  int addr = baseRegion + slotIndex * SLOT_SIZE;
  status = EEPROM.read(addr);
  id = readUInt32(addr + 1);
  uint8_t len = EEPROM.read(addr + 5);
  msg = "";
  if (len > MAX_MSG_LENGTH) len = MAX_MSG_LENGTH;
  for (int i = 0; i < len; ++i) {
    char c = (char)EEPROM.read(addr + SLOT_META_SIZE + i);
    if (c == 0) break;
    msg += c;
  }
}

// find first empty slot index; returns -1 if none
int findEmptySlot(int baseRegion) {
  for (int i = 0; i < SLOTS_PER_REGION; ++i) {
    uint8_t status = EEPROM.read(baseRegion + i * SLOT_SIZE);
    if (status == SLOT_EMPTY || status == 0xFF) return i;
  }
  return -1;
}

// find slot index by message id; returns -1 if not found
int findSlotByID(int baseRegion, uint32_t id) {
  for (int i = 0; i < SLOTS_PER_REGION; ++i) {
    uint8_t st = EEPROM.read(baseRegion + i * SLOT_SIZE);
    if (st != SLOT_EMPTY && st != 0xFF) {
      uint32_t sid = readUInt32(baseRegion + i * SLOT_SIZE + 1);
      if (sid == id) return i;
    }
  }
  return -1;
}

void clearSlot(int baseRegion, int slotIndex) {
  int addr = baseRegion + slotIndex * SLOT_SIZE;
  for (int i = 0; i < SLOT_SIZE; ++i) EEPROM.write(addr + i, 0xFF);
  EEPROM.commit();
}

// --------- BUZZER ----------
void buzz(int duration_ms) {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(duration_ms);
  digitalWrite(BUZZER_PIN, LOW);
}

// --------- PROTOCOL HELPERS ----------
String buildMSGPayload(uint32_t id, const String &txt) {
  // Format: MSG:<id>:<text>
  return "MSG:" + String(id) + ":" + txt;
}
String buildDeliveredPayload(uint32_t id) {
  return "DELIVERED:" + String(id);
}
String buildSeenPayload(uint32_t id) {
  return "SEEN:" + String(id);
}

// parse functions (simple)
bool startsWith(const String &s, const char *prefix) {
  return s.startsWith(prefix);
}

// --------- CORE BEHAVIORS ----------

// Try sending all NOT_SENT outbound messages (resend)
void retryNotSentMessages() {
  for (int i = 0; i < SLOTS_PER_REGION; ++i) {
    uint8_t status = EEPROM.read(OUTBOUND_BASE + i * SLOT_SIZE);
    if (status == SLOT_NOT_SENT) {
      uint32_t id = readUInt32(OUTBOUND_BASE + i * SLOT_SIZE + 1);
      uint8_t len = EEPROM.read(OUTBOUND_BASE + i * SLOT_SIZE + 5);
      String msg = "";
      for (int k = 0; k < len; ++k) {
        char c = (char)EEPROM.read(OUTBOUND_BASE + i * SLOT_SIZE + SLOT_META_SIZE + k);
        if (c == 0) break;
        msg += c;
      }
      // Compose payload and transmit via LoRa
      String payload = buildMSGPayload(id, msg);
      LoRa.beginPacket();
      LoRa.print(payload);
      LoRa.endPacket();
      Serial.println("[RETRY] Sent MSG id=" + String(id) + " -> " + msg);
      buzz(80); // short buzz for attempt
      delay(30); // ensure radio has time
    }
  }
}

// When inbound messages are stored and phone connects, forward to phone and send SEEN back
void flushInboundToPhoneAndNotifySender() {
  bool any = false;
  for (int i = 0; i < SLOTS_PER_REGION; ++i) {
    uint8_t status = EEPROM.read(INBOUND_BASE + i * SLOT_SIZE);
    if (status == SLOT_INBOUND_STORED) {
      uint32_t id = readUInt32(INBOUND_BASE + i * SLOT_SIZE + 1);
      uint8_t len = EEPROM.read(INBOUND_BASE + i * SLOT_SIZE + 5);
      String msg = "";
      for (int k = 0; k < len; ++k) {
        char c = (char)EEPROM.read(INBOUND_BASE + i * SLOT_SIZE + SLOT_META_SIZE + k);
        if (c == 0) break;
        msg += c;
      }
      // send to phone via bluetooth
      SerialBT.println(msg);
      Serial.println("[FLUSH->BT] id=" + String(id) + " msg=" + msg);
      buzz(180); // medium buzz when showing to phone
      delay(50);

      // send SEEN ack back to sender
      String ack = buildSeenPayload(id);
      LoRa.beginPacket();
      LoRa.print(ack);
      LoRa.endPacket();
      Serial.println("[FLUSH] Sent SEEN for id=" + String(id));
      delay(30);

      // clear inbound slot
      clearSlot(INBOUND_BASE, i);
      any = true;
    }
  }
  if (any) Serial.println("All inbound stored messages forwarded & SEEN sent.");
}

// Process inbound LoRa payload
void handleIncomingPayload(const String &payload) {
  Serial.println("[LoRa RX] " + payload);

  if (startsWith(payload, "MSG:")) {
    // parse MSG:<id>:<text>
    int p1 = payload.indexOf(':'); // after MSG
    int p2 = payload.indexOf(':', p1 + 1);
    if (p1 == -1 || p2 == -1) return;
    String idStr = payload.substring(p1 + 1, p2);
    String text = payload.substring(p2 + 1);
    uint32_t id = (uint32_t) idStr.toInt();

    // If phone is connected -> immediately display and send SEEN ack
    if (SerialBT.hasClient()) {
      SerialBT.println(text);
      Serial.println("[MSG] BT client connected -> forwarded to phone: " + text);
      buzz(120); // buzz on receive + forward

      // send SEEN ack
      String seen = buildSeenPayload(id);
      LoRa.beginPacket();
      LoRa.print(seen);
      LoRa.endPacket();
      Serial.println("[MSG] Sent SEEN for id=" + String(id));
      delay(30);
    } else {
      // phone NOT connected -> store in inbound region and send DELIVERED ack
      int slot = findEmptySlot(INBOUND_BASE);
      if (slot >= 0) {
        writeSlot(INBOUND_BASE, slot, SLOT_INBOUND_STORED, id, text);
        Serial.println("[MSG] Stored inbound id=" + String(id) + " msg=" + text);
        buzz(150); // buzz for stored inbound
      } else {
        Serial.println("[MSG] INBOUND EEPROM FULL! cannot store id=" + String(id));
        // still proceed to send DELIVERED to inform sender we got message (optionally)
      }
      // Send DELIVERED ack
      String del = buildDeliveredPayload(id);
      LoRa.beginPacket();
      LoRa.print(del);
      LoRa.endPacket();
      Serial.println("[MSG] Sent DELIVERED for id=" + String(id));
      delay(30);
    }
    return;
  }

  // DELIVERED ack: mark outbound slot status => SLOT_DELIVERED
  if (startsWith(payload, "DELIVERED:")) {
    int p = payload.indexOf(':');
    String idStr = payload.substring(p + 1);
    uint32_t id = (uint32_t) idStr.toInt();
    int slot = findSlotByID(OUTBOUND_BASE, id);
    if (slot >= 0) {
      // read current status
      uint8_t cur = EEPROM.read(OUTBOUND_BASE + slot * SLOT_SIZE);
      if (cur == SLOT_NOT_SENT) {
        // update to delivered
        int addr = OUTBOUND_BASE + slot * SLOT_SIZE;
        EEPROM.write(addr, SLOT_DELIVERED);
        EEPROM.commit();
        Serial.println("[ACK] Message id=" + String(id) + " marked DELIVERED");
        buzz(120); // medium buzz on delivered ack
      } else {
        Serial.println("[ACK] DELIVERED for id=" + String(id) + " but slot status=" + String(cur));
      }
    } else {
      Serial.println("[ACK] DELIVERED for id=" + String(id) + " not found in outbound queue.");
    }
    return;
  }

  // SEEN ack: delete outbound slot and (if present) also delete inbound (defensive)
  if (startsWith(payload, "SEEN:")) {
    int p = payload.indexOf(':');
    String idStr = payload.substring(p + 1);
    uint32_t id = (uint32_t) idStr.toInt();
    int slot = findSlotByID(OUTBOUND_BASE, id);
    if (slot >= 0) {
      clearSlot(OUTBOUND_BASE, slot);
      Serial.println("[ACK] Message id=" + String(id) + " marked SEEN and removed from outbound.");
      buzz(260); // long buzz on seen ack
    } else {
      Serial.println("[ACK] SEEN for id=" + String(id) + " but not found in outbound.");
    }
    // also try to clear inbound if any (rare)
    int s2 = findSlotByID(INBOUND_BASE, id);
    if (s2 >= 0) {
      clearSlot(INBOUND_BASE, s2);
      Serial.println("[ACK] Also removed inbound id=" + String(id));
    }
    return;
  }

  // Unknown payload: ignore or print
  Serial.println("[LoRa RX] Unknown payload: " + payload);
}

// Store a new outbound message in outbound EEPROM and attempt send immediately (if LoRa)
void storeOutboundMessageAndAttemptSend(const String &text) {
  int slot = findEmptySlot(OUTBOUND_BASE);
  if (slot < 0) {
    Serial.println("[OUT] Outbound EEPROM full! Cannot store message.");
    return;
  }
  uint32_t id = nextMessageID++;
  writeSlot(OUTBOUND_BASE, slot, SLOT_NOT_SENT, id, text);
  Serial.println("[OUT] Stored outgoing id=" + String(id) + " text=" + text);
  delay(5);
  // Attempt immediate transmit (will still wait for DELIVERED ack to mark delivered)
  String payload = buildMSGPayload(id, text);
  LoRa.beginPacket();
  LoRa.print(payload);
  LoRa.endPacket();
  Serial.println("[OUT] Attempted send MSG id=" + String(id));
  buzz(80); // short buzz for send attempt
}

// Send any stored outbound messages that are NOT_SENT as part of retry mechanism
// (function implemented above as retryNotSentMessages())

// When Bluetooth connects, flush any inbound stored messages to phone
// (function implemented above as flushInboundToPhoneAndNotifySender())

// --------- SETUP & LOOP ----------
void setup() {
  Serial.begin(115200);
  delay(100);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Initialize EEPROM
  EEPROM.begin(EEPROM_SIZE);

  // Initialize Bluetooth - give a somewhat unique name if desired
  SerialBT.begin("LoRa_Node"); // you can change to unique name if desired
  Serial.println("Bluetooth started as 'LoRa_Node' (change name if you want unique)");

  // Initialize LoRa
  LoRa.setPins(SS, RST, DIO0);
  if (!LoRa.begin(433E6)) {
    Serial.println("Starting LoRa failed!");
    while (1) { delay(1000); }
  }
  Serial.println("LoRa Initialized Successfully.");

  // Initialize nextMessageID from EEPROM if you want persistence across reboots
  // We'll try to read a magic header at the last byte of EEPROM to store nextMessageID.
  // For simplicity we'll not persist in this sketch; nextMessageID starts at 1 on each boot.
  Serial.println("System ready.");
}

void loop() {
  // 1) Check incoming LoRa
  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    String incoming = "";
    while (LoRa.available()) {
      incoming += (char)LoRa.read();
    }
    handleIncomingPayload(incoming);
  }

  // 2) Check Bluetooth input (user typing on phone to send a message)
  if (SerialBT.available()) {
    String message = SerialBT.readStringUntil('\n');
    message.trim();
    if (message.length() > 0) {
      // store outbound and attempt send
      storeOutboundMessageAndAttemptSend(message);
    }
  }

  // 3) If Bluetooth connected, flush inbound stored messages to phone and notify sender
  static bool prevBTConnected = false;
  bool nowConnected = SerialBT.hasClient();
  if (nowConnected && !prevBTConnected) {
    Serial.println("BT client connected -> flushing inbound stored messages...");
    flushInboundToPhoneAndNotifySender();
  }
  prevBTConnected = nowConnected;

  // 4) Retry not-sent messages periodically
  unsigned long now = millis();
  if (now - lastRetryMillis >= RETRY_INTERVAL) {
    lastRetryMillis = now;
    retryNotSentMessages();
  }

  delay(LOOP_DELAY);
}
