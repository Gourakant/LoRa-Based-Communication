/*
  Reliable_Bidirectional_LoRa_Chat_Fixed.ino
  Author: Goura + ChatGPT
  Features:
    - ESP32 + LoRa + Bluetooth
    - Bidirectional messaging
    - EEPROM stores only unsent messages (sender) and unseen messages (receiver when phone disconnected)
    - Beep only when message is seen
    - Fix: Messages seen once are NOT received again
*/

#include <SPI.h>
#include <LoRa.h>
#include "BluetoothSerial.h"
#include <EEPROM.h>

// ---------- CONFIG ----------
BluetoothSerial SerialBT;

// LoRa Pins
#define SCK   18
#define MISO  19
#define MOSI  23
#define SS    5
#define RST   14
#define DIO0  2

#define BUZZER_PIN 25

// Node ID (change for each node)
#define NODE_ID "A"

// EEPROM
#define EEPROM_SIZE 4096
#define HALF_REGION (EEPROM_SIZE/2)
#define OUTBOUND_BASE 0
#define INBOUND_BASE HALF_REGION

#define MAX_MSG_LENGTH 80
#define SLOT_META_SIZE 6
#define SLOT_SIZE (SLOT_META_SIZE + MAX_MSG_LENGTH)
#define SLOTS_PER_REGION (HALF_REGION / SLOT_SIZE)

// Slot statuses
#define SLOT_EMPTY 0
#define SLOT_NOT_SENT 1
#define SLOT_INBOUND_STORED 2

// Timers
#define RETRY_INTERVAL 5000
#define LOOP_DELAY 20

// ---------- GLOBALS ----------
unsigned long lastRetryMillis = 0;
uint32_t nextMessageID = 1;

// ---------- EEPROM HELPERS ----------
void writeUInt32(int addr, uint32_t value){
  EEPROM.write(addr, (value>>24)&0xFF);
  EEPROM.write(addr+1, (value>>16)&0xFF);
  EEPROM.write(addr+2, (value>>8)&0xFF);
  EEPROM.write(addr+3, (value)&0xFF);
}

uint32_t readUInt32(int addr){
  return ((uint32_t)EEPROM.read(addr)<<24) |
         ((uint32_t)EEPROM.read(addr+1)<<16) |
         ((uint32_t)EEPROM.read(addr+2)<<8) |
         ((uint32_t)EEPROM.read(addr+3));
}

void writeSlot(int base, int slotIndex, uint8_t status, uint32_t id, const String &msg){
  int addr = base + slotIndex*SLOT_SIZE;
  EEPROM.write(addr, status);
  writeUInt32(addr+1, id);
  uint8_t len = min((int)msg.length(), MAX_MSG_LENGTH);
  EEPROM.write(addr+5, len);
  for(int i=0;i<MAX_MSG_LENGTH;i++){
    EEPROM.write(addr+SLOT_META_SIZE+i, (i<len)?msg[i]:0);
  }
  EEPROM.commit();
}

void readSlot(int base,int slotIndex,uint8_t &status,uint32_t &id,String &msg){
  int addr = base + slotIndex*SLOT_SIZE;
  status = EEPROM.read(addr);
  id = readUInt32(addr+1);
  uint8_t len = EEPROM.read(addr+5);
  msg="";
  for(int i=0;i<len;i++){
    char c = EEPROM.read(addr+SLOT_META_SIZE+i);
    if(c==0) break;
    msg += c;
  }
}

int findEmptySlot(int base){
  for(int i=0;i<SLOTS_PER_REGION;i++){
    uint8_t st = EEPROM.read(base + i*SLOT_SIZE);
    if(st==SLOT_EMPTY || st==0xFF) return i;
  }
  return -1;
}

int findSlotByID(int base,uint32_t id){
  for(int i=0;i<SLOTS_PER_REGION;i++){
    uint8_t st = EEPROM.read(base+i*SLOT_SIZE);
    if(st!=SLOT_EMPTY && st!=0xFF){
      uint32_t sid = readUInt32(base + i*SLOT_SIZE + 1);
      if(sid==id) return i;
    }
  }
  return -1;
}

void clearSlot(int base,int slotIndex){
  int addr = base + slotIndex*SLOT_SIZE;
  for(int i=0;i<SLOT_SIZE;i++) EEPROM.write(addr+i,0xFF);
  EEPROM.commit();
}

// ---------- BUZZER ----------
void beep(int duration_ms){
  digitalWrite(BUZZER_PIN,HIGH);
  delay(duration_ms);
  digitalWrite(BUZZER_PIN,LOW);
}

// ---------- MESSAGE HELPERS ----------
String buildMsg(uint32_t id,const String &txt){ return String(NODE_ID)+":MSG:"+String(id)+":"+txt; }
String buildDelivered(uint32_t id){ return String(NODE_ID)+":DELIVERED:"+String(id); }
String buildSeen(uint32_t id){ return String(NODE_ID)+":SEEN:"+String(id); }

// ---------- RETRY UNSENT ----------
void retryUnsentMessages(){
  for(int i=0;i<SLOTS_PER_REGION;i++){
    uint8_t st = EEPROM.read(OUTBOUND_BASE+i*SLOT_SIZE);
    if(st==SLOT_NOT_SENT){
      uint32_t id = readUInt32(OUTBOUND_BASE+i*SLOT_SIZE+1);
      uint8_t len = EEPROM.read(OUTBOUND_BASE+i*SLOT_SIZE+5);
      String msg="";
      for(int k=0;k<len;k++){
        char c = EEPROM.read(OUTBOUND_BASE+i*SLOT_SIZE+SLOT_META_SIZE+k);
        if(c==0) break;
        msg += c;
      }
      String payload = buildMsg(id,msg);
      LoRa.beginPacket(); LoRa.print(payload); LoRa.endPacket();
      Serial.println("[RETRY] MSG id="+String(id)+" retried");
    }
  }
}

// ---------- FLUSH INBOUND ----------
void flushInboundToPhone(){
  for(int i=0;i<SLOTS_PER_REGION;i++){
    uint8_t st = EEPROM.read(INBOUND_BASE+i*SLOT_SIZE);
    if(st==SLOT_INBOUND_STORED){
      uint32_t id = readUInt32(INBOUND_BASE+i*SLOT_SIZE+1);
      uint8_t len = EEPROM.read(INBOUND_BASE+i*SLOT_SIZE+5);
      String msg="";
      for(int k=0;k<len;k++){
        char c = EEPROM.read(INBOUND_BASE+i*SLOT_SIZE+SLOT_META_SIZE+k);
        if(c==0) break;
        msg += c;
      }
      // Forward to phone
      SerialBT.println(msg);
      // Delete BEFORE sending SEEN to avoid re-receive
      clearSlot(INBOUND_BASE,i);
      String seen = buildSeen(id);
      LoRa.beginPacket(); LoRa.print(seen); LoRa.endPacket();
      Serial.println("[FLUSH->BT] id="+String(id)+" msg="+msg+" -> SEEN sent");
      beep(250);
    }
  }
}

// ---------- HANDLE INCOMING ----------
void handleIncoming(String payload){
  Serial.println("[LoRa RX] "+payload);
  int colon1 = payload.indexOf(':');
  int colon2 = payload.indexOf(':', colon1+1);
  int colon3 = payload.indexOf(':', colon2+1);
  if(colon1==-1 || colon2==-1) return;
  String sender = payload.substring(0,colon1);
  String type = payload.substring(colon1+1,colon2);
  uint32_t id = payload.substring(colon2+1,colon3>0?colon3:payload.length()).toInt();
  String text = (colon3>0)?payload.substring(colon3+1):"";

  if(type=="MSG"){
    if(SerialBT.hasClient()){
      // Phone connected -> forward and SEEN
      SerialBT.println(text);
      String seen = buildSeen(id);
      LoRa.beginPacket(); LoRa.print(seen); LoRa.endPacket();
      Serial.println("[MSG] Seen -> forwarded and SEEN sent");
      beep(250);
    } else {
      // Phone disconnected -> store
      int slot = findEmptySlot(INBOUND_BASE);
      if(slot>=0){
        writeSlot(INBOUND_BASE,slot,SLOT_INBOUND_STORED,id,text);
        Serial.println("[MSG] Stored unseen msg id="+String(id));
      }
      // Send DELIVERED
      String delivered = buildDelivered(id);
      LoRa.beginPacket(); LoRa.print(delivered); LoRa.endPacket();
    }
    return;
  }

  if(type=="DELIVERED"){
    Serial.println("[ACK] DELIVERED received for id="+String(id));
    return;
  }

  if(type=="SEEN"){
    int slot = findSlotByID(OUTBOUND_BASE,id);
    if(slot>=0){
      clearSlot(OUTBOUND_BASE,slot);
      Serial.println("[ACK] SEEN -> deleted outbound id="+String(id));
      beep(250);
    }
    // Defensive: clear inbound if exists
    int s2 = findSlotByID(INBOUND_BASE,id);
    if(s2>=0) clearSlot(INBOUND_BASE,s2);
    return;
  }
}

// ---------- SEND NEW MESSAGE ----------
void sendNewMessage(const String &msg){
  int slot = findEmptySlot(OUTBOUND_BASE);
  if(slot<0){ Serial.println("Outbound EEPROM full!"); return; }
  uint32_t id = nextMessageID++;
  writeSlot(OUTBOUND_BASE,slot,SLOT_NOT_SENT,id,msg);
  String payload = buildMsg(id,msg);
  LoRa.beginPacket(); LoRa.print(payload); LoRa.endPacket();
  Serial.println("[OUT] Sent MSG id="+String(id));
}

// ---------- SETUP ----------
void setup(){
  Serial.begin(115200);
  pinMode(BUZZER_PIN,OUTPUT); digitalWrite(BUZZER_PIN,LOW);
  EEPROM.begin(EEPROM_SIZE);

  SerialBT.begin("LoRa_Node_"+String(NODE_ID));
  Serial.println("Bluetooth started as 'LoRa_Node_"+String(NODE_ID)+"'");

  LoRa.setPins(SS,RST,DIO0);
  if(!LoRa.begin(433E6)){ Serial.println("LoRa init failed!"); while(1) delay(1000);}
  Serial.println("LoRa ready.");
}

// ---------- LOOP ----------
void loop(){
  int packetSize = LoRa.parsePacket();
  if(packetSize){
    String incoming="";
    while(LoRa.available()) incoming += (char)LoRa.read();
    handleIncoming(incoming);
  }

  if(SerialBT.available()){
    String msg = SerialBT.readStringUntil('\n'); msg.trim();
    if(msg.length()>0) sendNewMessage(msg);
  }

  static bool prevBT=false;
  bool nowBT = SerialBT.hasClient();
  if(nowBT && !prevBT) flushInboundToPhone();
  prevBT = nowBT;

  if(millis()-lastRetryMillis>=RETRY_INTERVAL){
    lastRetryMillis = millis();
    retryUnsentMessages();
  }

  delay(LOOP_DELAY);
}
