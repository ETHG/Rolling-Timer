#include <WiFi.h>
#include <PubSubClient.h>

// ======================= 7-SEG PINS =======================
const int SEG_A  = 25;
const int SEG_B  = 13;
const int SEG_C  = 4;
const int SEG_D  = 17;
const int SEG_E  = 5;
const int SEG_F  = 26;
const int SEG_G  = 2;
const int SEG_DP = 16;

const int DIG1 = 33;
const int DIG2 = 27;
const int DIG3 = 14;
const int DIG4 = 15;

// ======================= OTHER HARDWARE =======================
const int BUZZER_PIN   = 19;
const int STOP_BTN_PIN = 23;

const int escPin1 = 21;
const int escPin2 = 32;
const int freq = 50;       // 50 Hz for RC ESC
const int resolution = 16; // duty 0..65535

// ======================= STICTION STATE =======================
// Non-blocking anti-stiction kick state machine.
// When a stiction kick is needed, we record the pin, target us, and the
// time the kick started. loop() calls tickStiction() each iteration.
struct StictionState {
  bool     active    = false;
  int      pin       = 0;
  int      targetUs  = 0;
  unsigned long startMs = 0;
};
StictionState stiction1, stiction2;  // one per motor

// ======================= WIFI / MQTT =======================
const char *ssid          = "NetworkSpot";
const char *password      = "passdog11!";
const char *mqtt_user     = "sylvester@eley.dk";
const char *mqtt_password = "sylle123";
const char *mqtt_broker   = "maqiatto.com";

WiFiClient espcli;
PubSubClient client(espcli);
String client_id;

const char *TOPIC_ALARM   = "sylvester@eley.dk/alarm";
const char *TOPIC_CONTROL = "sylvester@eley.dk/control";
const char *TOPIC_CURRENT_TIME = "sylvester@eley.dk/current_time";

// Current time tracking
int currentHH = -1;
int currentMM = 0;
unsigned long timeReceivedAt = 0;

// ======================= FONT =======================
const uint8_t DIGITS_FONT[10] = {
  0b11111100,0b01110000,0b11011010,0b11110010,0b01100110,
  0b10110110,0b10111110,0b11100000,0b11111110,0b11110110
};

const uint8_t SEG_BLANK = 0b00000000;
const uint8_t SEG_DASH  = 0b00000010;

// Letter font constants (F_ prefix to avoid clash with pin names)
const uint8_t F_O = 0b11111100;
const uint8_t F_S = 0b10110110;
const uint8_t F_t = 0b00011110;
const uint8_t F_P = 0b11001110;
const uint8_t F_d = 0b01111010;
const uint8_t F_n = 0b00101010;
const uint8_t F_E = 0b10011110;
const uint8_t F_L = 0b00011100;
const uint8_t F_r = 0b00001010;
const uint8_t F_c = 0b10011100;
const uint8_t F_i = 0b00100000;
const uint8_t F_F = 0b10001110;
const uint8_t F_W = 0b01111100;

// ======================= DISPLAY =======================
volatile uint8_t dispBuf[4] = {0};
volatile bool    dispDP[4]  = {0};

const int segPins[8] = {SEG_A,SEG_B,SEG_C,SEG_D,SEG_E,SEG_F,SEG_G,SEG_DP};
const int digPins[4] = {DIG1,DIG2,DIG3,DIG4};

hw_timer_t *muxTimer = NULL;
volatile int currentDigit = 0;

void ARDUINO_ISR_ATTR onMuxTimer() {
  for(int i = 0; i < 4; i++) digitalWrite(digPins[i], HIGH);

  uint8_t s = dispBuf[currentDigit];

  digitalWrite(SEG_A,  (s >> 7) & 1);
  digitalWrite(SEG_B,  (s >> 6) & 1);
  digitalWrite(SEG_C,  (s >> 5) & 1);
  digitalWrite(SEG_D,  (s >> 4) & 1);
  digitalWrite(SEG_E,  (s >> 3) & 1);
  digitalWrite(SEG_F,  (s >> 2) & 1);
  digitalWrite(SEG_G,  (s >> 1) & 1);
  digitalWrite(SEG_DP, dispDP[currentDigit]);

  digitalWrite(digPins[currentDigit], LOW);
  currentDigit = (currentDigit + 1) & 3;
}

// ======================= DISPLAY FUNCS =======================
void showRaw(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
  dispBuf[0]=a; dispBuf[1]=b; dispBuf[2]=c; dispBuf[3]=d;
}

void showDashes() {
  showRaw(SEG_DASH, SEG_DASH, SEG_DASH, SEG_DASH);
}

void showStop()   {
  showRaw(F_S, F_t, F_O, F_P);
}

void showDone()   {
  showRaw(F_d, F_O, F_n, F_E); 
}

void showAlarm()  { 
  showRaw(DIGITS_FONT[8], F_L, DIGITS_FONT[8], F_r);
}

void showTime(int a, int b) {
  dispBuf[0] = DIGITS_FONT[a / 10];
  dispBuf[1] = DIGITS_FONT[a % 10];
  dispBuf[2] = DIGITS_FONT[b / 10];
  dispBuf[3] = DIGITS_FONT[b % 10];
  dispDP[0]=false; dispDP[1]=true; dispDP[2]=false; dispDP[3]=false;
}

// ======================= MOTOR FUNCS =======================
// Accepts either:
//   - Integer speed: -9 (full reverse) to 9 (full forward), 0 = neutral
//     maps to 1300us (-9), 1500us (0), 1900us (9) for motor 1
//     maps to 1300us (-9), 1500us (0), 1700us (9) for motor 2
//   - Direct microseconds: 1300–1900 for motor 1, 1300–1700 for motor 2 
//     (detected when value is in that range)
void motorSpeed(int motor, int speedOrUs) {
  int us;
  if (motor == 1) {
    // Motor 1 can go up to 1900us
    if (speedOrUs >= 1300 && speedOrUs <= 1900) {
      // Treat as direct microsecond value
      us = speedOrUs;
    } else {
      int speed = constrain(speedOrUs, -9, 9);
      // Map -9 to 9 to 1300us to 1900us for motor 1
      us = map(speed, -9, 9, 1300, 1900);
    }
  } else {
    // Motor 2 uses standard range
    if (speedOrUs >= 1300 && speedOrUs <= 1700) {
      // Treat as direct microsecond value
      us = speedOrUs;
    } else {
      int speed = constrain(speedOrUs, -9, 9);
      // Map -9 to 9 to 1300us to 1700us for motor 2
      us = map(speed, -9, 9, 1300, 1700);
    }
  }
  
  int pin = (motor == 1) ? escPin1 : escPin2;
  writeMicroseconds(pin, us);
  
  // Debug output to serial monitor
  Serial.print("Setting motor ");
  Serial.print(motor);
  Serial.print(" to ");
  Serial.print(speedOrUs);
  Serial.print(" (");
  Serial.print(us);
  Serial.println("us)");
}

void _ledcWriteUs(int pin, int us) {
  uint32_t maxDuty = (1UL << resolution) - 1;
  uint32_t duty = (uint32_t)(((uint64_t)us * maxDuty) / 20000UL);
  ledcWrite(pin, duty);
}

void writeMicroseconds(int pin, int us) {
  // Anti-stiction kick: pulse a stronger value for 100ms non-blocking,
  // then settle at the desired value via tickStiction() in loop().
  StictionState &s = (pin == escPin1) ? stiction1 : stiction2;
  if (us >= 1501 && us <= 1550) {
    // Low-forward dead zone — kick to 1550 first
    startStictionKick(s, pin, 1550, us);
  } else if (us >= 1450 && us <= 1499) {
    // Low-reverse dead zone — kick to 1450 first
    startStictionKick(s, pin, 1450, us);
  } else {
    s.active = false;  // cancel any pending kick if a new command arrives
    _ledcWriteUs(pin, us);
  }
}

void startStictionKick(StictionState &s, int pin, int kickUs, int targetUs) {
  s.active   = true;
  s.pin      = pin;
  s.targetUs = targetUs;
  s.startMs  = millis();
  _ledcWriteUs(pin, kickUs);
}

// Call every loop iteration
void tickStiction(StictionState &s) {
  if (s.active && (millis() - s.startMs >= 100)) {
    _ledcWriteUs(s.pin, s.targetUs);
    s.active = false;
  }
}

// ======================= SERIAL COMMAND PROCESSING =======================
void processSerialCommand(String command) {
  command.trim(); // Remove any leading/trailing whitespace
  
  if (command.length() == 0) return; // Ignore empty commands
  
  // Print received command for debugging
  Serial.print("Received command: ");
  Serial.println(command);
  
  // Parse command: "motorSpeed <motor> <speed>"
  if (command.startsWith("motorSpeed")) {
    int firstSpace = command.indexOf(' ');
    if (firstSpace == -1) {
      Serial.println("Error: Invalid command format. Use: motorSpeed <motor> <speed>");
      return;
    }
    
    int secondSpace = command.indexOf(' ', firstSpace + 1);
    if (secondSpace == -1) {
      Serial.println("Error: Invalid command format. Use: motorSpeed <motor> <speed>");
      return;
    }
    
    String motorStr = command.substring(firstSpace + 1, secondSpace);
    String speedStr = command.substring(secondSpace + 1);
    
    int motor = motorStr.toInt();
    int speed = speedStr.toInt();
    
    if (motor < 1 || motor > 2) {
      Serial.println("Error: Motor must be 1 or 2");
      return;
    }
    
    // Check if speed is in valid range
    if (motor == 1) {
      if ((speed < -9 || speed > 9) && (speed < 1300 || speed > 1900)) {
        Serial.println("Warning: Speed outside normal ranges. Valid ranges for motor 1: -9 to 9 (speed) or 1300 to 1900 (microseconds)");
      }
    } else {
      if ((speed < -9 || speed > 9) && (speed < 1300 || speed > 1700)) {
        Serial.println("Warning: Speed outside normal ranges. Valid ranges for motor 2: -9 to 9 (speed) or 1300 to 1700 (microseconds)");
      }
    }
    
    motorSpeed(motor, speed);
    return;
  }
  
  // Help command
  if (command == "help") {
    Serial.println("Available commands:");
    Serial.println("  motorSpeed <motor> <speed>  - Set motor speed (motor: 1 or 2)");
    Serial.println("                                Motor 1: speed -9 to 9 or 1300-1900us");
    Serial.println("                                Motor 2: speed -9 to 9 or 1300-1700us");
    Serial.println("  help                       - Show this help");
    Serial.println("Examples:");
    Serial.println("  motorSpeed 1 0             - Set motor 1 to neutral");
    Serial.println("  motorSpeed 1 9             - Set motor 1 to full forward (1900us)");
    Serial.println("  motorSpeed 2 5             - Set motor 2 to half forward speed");
    Serial.println("  motorSpeed 1 1900          - Set motor 1 to 1900 microseconds");
    return;
  }
  
  Serial.println("Unknown command. Type 'help' for available commands.");
}

// ======================= STATE =======================
unsigned long startTime;
bool alarmActive = false;

// For non-blocking STOP button debounce
unsigned long stopBtnLastPress = 0;
bool stopBtnPressed = false;
const unsigned long stopBtnDebounceMs = 400;

// ======================= WIFI CONNECT =======================
void connectWiFi() {
  // Show "conn" while connecting
  showRaw(F_c, F_O, F_n, F_n);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  unsigned long start = millis();
  int dot = 0;

  while (WiFi.status() != WL_CONNECTED) {
    // Animate a spinning dash across the 4 digits
    uint8_t frame[4] = {SEG_BLANK, SEG_BLANK, SEG_BLANK, SEG_BLANK};
    frame[dot % 4] = SEG_DASH;
    showRaw(frame[0], frame[1], frame[2], frame[3]);
    dot++;
    delay(300);

    // Timeout after 15 seconds — show "Err" and continue anyway
    if (millis() - start > 15000) {
      showRaw(F_E, F_r, F_r, SEG_BLANK);
      delay(2000);
      return;
    }
  }

  // Connected — briefly flash dashes then clear
  showDashes();
  delay(500);
  Serial.print("WiFi connected: ");
  Serial.println(WiFi.localIP());
}

// ======================= MQTT =======================

//TODO: Why is there topic alarm and topic control that do the same thing? Work out parsing..
void callback(char* topic, byte* payload, unsigned int length) {
  String msg;
  for(unsigned int i = 0; i < length; i++) msg += (char)payload[i];

  Serial.printf("MQTT [%s] %s\n", topic, msg.c_str());

  if(String(topic) == TOPIC_ALARM) {
    if(msg == "on")  {
      alarmActive = true;
      showAlarm();
      digitalWrite(BUZZER_PIN, HIGH);
      // TODO: Determine if we want more intresting motor logic
      motorSpeed(1, 1); //TODO: Test if 1 is enough to move vehicle at reasonable speed
      motorSpeed(2, 1);
    }
    if(msg == "off") {
      alarmActive = false;
      showDone();
      digitalWrite(BUZZER_PIN, LOW);
      motorSpeed(1, 0);
      motorSpeed(2, 0);
    }
  }
  if(String(topic) == TOPIC_CONTROL) {
    if(msg == "stop") {
      alarmActive = false; 
      showStop();
      digitalWrite(BUZZER_PIN, LOW);
      motorSpeed(1, 0);
      motorSpeed(2, 0);
    }
  }
  if (strcmp(topic, TOPIC_CURRENT_TIME) == 0) {
    // Expects payload like "14:35"
    int hh, mm;
    if (sscanf(msg.c_str(), "%d:%d", &hh, &mm) == 2) {
      currentHH = hh;
      currentMM = mm;
      timeReceivedAt = millis();
    }
  }
}

// Non-blocking reconnect: attempts one connection per call, rate-limited to
// once every 2 seconds. Call from loop() — does not block.
void reconnect() {
  static unsigned long lastAttempt = 0;
  static int attempts = 0;

  if (client.connected()) { attempts = 0; return; }
  if (attempts >= 10) return;
  if (millis() - lastAttempt < 2000) return;

  lastAttempt = millis();
  Serial.print("MQTT connect...");
  if (client.connect("esp32", mqtt_user, mqtt_password)) {
    Serial.println("OK");
    client.subscribe(TOPIC_ALARM);
    client.subscribe(TOPIC_CONTROL);
    client.subscribe(TOPIC_CURRENT_TIME);
    attempts = 0;
  } else {
    Serial.printf("fail rc=%d retry\n", client.state());
    attempts++;
  }
}

// ======================= SETUP =======================
void setup() {
  Serial.begin(115200);

  ledcAttach(escPin1, freq, resolution);
  ledcAttach(escPin2, freq, resolution);

  // Arm both ESCs at neutral 
  //(note: must be neutral for 3 seconds before starting motors, as per delay at end of method)
  motorSpeed(1, 0);
  motorSpeed(2, 0);

  // Segment pins
  for(int i = 0; i < 8; i++) {
    pinMode(segPins[i], OUTPUT);
    digitalWrite(segPins[i], LOW);
  }
  // Digit pins (HIGH = off for common cathode)
  for(int i = 0; i < 4; i++) {
    pinMode(digPins[i], OUTPUT);
    digitalWrite(digPins[i], HIGH);
  }

  // Multiplex timer — ESP32 core 3.x API
  muxTimer = timerBegin(1000000);          // 1 MHz timebase
  timerAttachInterrupt(muxTimer, &onMuxTimer);
  timerAlarm(muxTimer, 2000, true, 0);     // fire every 2ms, auto-reload

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(STOP_BTN_PIN, INPUT_PULLUP);

  connectWiFi();

  client.setServer(mqtt_broker, 1883);
  client.setCallback(callback);
  reconnect();

  startTime = millis();
  showDashes();
  
  // Print welcome message and help
  Serial.println("Motor Control Ready");
  Serial.println("Send 'help' for available commands");
  Serial.println("Motor 1 can now go up to 1900us!");
  delay(3000);
}

// ======================= LOOP =======================
void loop() {
  if(!client.connected()) reconnect();
  client.loop();

  // Tick stiction state machines for motors
  tickStiction(stiction1);
  tickStiction(stiction2);

  // STOP button non-blocking debounce
  if(digitalRead(STOP_BTN_PIN) == LOW) {
    if (!stopBtnPressed && (millis() - stopBtnLastPress >= stopBtnDebounceMs)) {
      alarmActive = false;
      showStop();
      client.publish(TOPIC_CONTROL, "stop");
      stopBtnLastPress = millis();
      stopBtnPressed = true;
    }
  } else {
    stopBtnPressed = false;
  }
  
  // Process serial commands
  static String serialInput = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      processSerialCommand(serialInput);
      serialInput = "";
    } else {
      serialInput += c;
    }
  }

  // Display current time from MQTT, ticking forward with millis()
  if(!alarmActive) {
    if(currentHH >= 0) {
      // Advance time locally using millis() since last MQTT sync
      unsigned long elapsed = (millis() - timeReceivedAt) / 1000;
      int totalMins = currentMM + (elapsed / 60);
      int totalHH   = (currentHH + totalMins / 60) % 24;
      int totalMM   = totalMins % 60;
      showTime(totalHH, totalMM);
    } else {
      // No time received yet — show dashes
      showDashes();
    }
  }

  // Removed delay(20) for fully non-blocking loop
}