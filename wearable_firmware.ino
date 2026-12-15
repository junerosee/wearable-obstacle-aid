/*
  Wearable obstacle-detection aid: main firmware v2.0
  IoT-Based Wearable Obstacle-Detection Aid, APT4900, USIU-Africa
*/

// ---------------------------------------------------------------- pin map 
const uint8_t LOW_TRIG    = 2;
const uint8_t LOW_ECHO    = 3;
const uint8_t HIGH_TRIG   = 4;
const uint8_t HIGH_ECHO   = 5;
const uint8_t MOTOR_HIGH  = 6;   // PWM-capable pin
const uint8_t BUZZER_PIN  = 8;
const uint8_t MOTOR_LOW   = 9;   // PWM-capable pin

// ---------------------------------------------------------------- settings (FR6)
// Edit these values and upload again to calibrate. No wiring change is needed.
const unsigned int LOW_THRESHOLD_CM   = 150;  // low-zone alert distance
const unsigned int HIGH_THRESHOLD_CM  = 150;  // high-zone alert distance
const unsigned int CLOSE_THRESHOLD_CM = 50;   // buzzer distance for either zone

// Motor strength 0 to 255. Use about 150 for 3 V coin motors on a 5 V supply
// and 255 for motors that are rated for 5 V.
const uint8_t VIBRATION_PWM = 255;

const unsigned long ECHO_TIMEOUT_US = 25000UL; // round trip for 4 m at 340 m/s is about 23.5 ms
const unsigned int  SETTLE_MS       = 30;      // gap between the two sensors (FR5)
const unsigned long CYCLE_MS        = 100;     // length of one full cycle
const uint8_t       FAULT_CYCLES    = 5;       // consecutive bad cycles before a fault is raised
const float MIN_VALID_CM = 2.0;                // HC-SR04 working range is 2 to 400 cm
const float MAX_VALID_CM = 400.0;
const float CM_PER_US    = 0.034;              // 340 m/s expressed in cm per microsecond

enum Zone { ZONE_LOW, ZONE_HIGH };

// ---------------------------------------------------------------- UltrasonicSensor
class UltrasonicSensor {
  public:
    UltrasonicSensor(uint8_t trigPin, uint8_t echoPin, Zone zone)
      : _trig(trigPin), _echo(echoPin), _zone(zone), _faultCount(0) {}

    void begin() {
      pinMode(_trig, OUTPUT);
      digitalWrite(_trig, LOW);
      pinMode(_echo, INPUT_PULLUP);   // a disconnected module then reads as stuck high
    }

    // Returns the distance in cm or -1.0 when there is no valid echo.
    float measureCm() {
      if (digitalRead(_echo) == HIGH) {          // echo line should be low before a trigger
        if (_faultCount < 255) _faultCount++;
        return -1.0;
      }
      _faultCount = 0;
      digitalWrite(_trig, LOW);
      delayMicroseconds(2);
      digitalWrite(_trig, HIGH);
      delayMicroseconds(10);                     // 10 us trigger pulse
      digitalWrite(_trig, LOW);
      unsigned long us = pulseIn(_echo, HIGH, ECHO_TIMEOUT_US);
      if (us == 0) return -1.0;                  // nothing came back in time
      float cm = us * CM_PER_US / 2.0;           // one way is half of the round trip
      if (cm < MIN_VALID_CM || cm > MAX_VALID_CM) return -1.0;
      return cm;
    }

    bool isFaulty() const { return _faultCount >= FAULT_CYCLES; }
    Zone zone() const { return _zone; }

  private:
    uint8_t _trig, _echo;
    Zone _zone;
    uint8_t _faultCount;
};

// ---------------------------------------------------------------- VibrationMotor
class VibrationMotor {
  public:
    VibrationMotor(uint8_t pin, Zone zone) : _pin(pin), _zone(zone) {}
    void begin() { pinMode(_pin, OUTPUT); off(); }
    void on()  { analogWrite(_pin, VIBRATION_PWM); }
    void off() { analogWrite(_pin, 0); }
    Zone zone() const { return _zone; }
  private:
    uint8_t _pin;
    Zone _zone;
};

// ---------------------------------------------------------------- Buzzer
class Buzzer {
  public:
    enum Mode { SILENT, CLOSE, FAULT };
    explicit Buzzer(uint8_t pin) : _pin(pin), _mode(SILENT) {}
    void begin() { pinMode(_pin, OUTPUT); digitalWrite(_pin, LOW); }
    void setMode(Mode m) { _mode = m; }
    Mode mode() const { return _mode; }

    // Call once per cycle. CLOSE is a steady tone. FAULT is two long beeps every 3 seconds.
    void update() {
      bool on = false;
      if (_mode == CLOSE) {
        on = true;
      } else if (_mode == FAULT) {
        unsigned long p = millis() % 3000UL;
        on = (p < 300) || (p >= 450 && p < 750);
      }
      digitalWrite(_pin, on ? HIGH : LOW);
    }

    void beep(unsigned int ms) {
      digitalWrite(_pin, HIGH);
      delay(ms);
      digitalWrite(_pin, LOW);
    }
  private:
    uint8_t _pin;
    Mode _mode;
};

// ---------------------------------------------------------------- SerialLogger
class SerialLogger {
  public:
    void begin(unsigned long baud) {
      Serial.begin(baud);
      Serial.println(F("time_ms,zone,distance_cm,state"));
    }
    void log(Zone zone, float distanceCm, const char* state) {
      Serial.print(millis());
      Serial.print(',');
      Serial.print(zone == ZONE_LOW ? "LOW" : "HIGH");
      Serial.print(',');
      Serial.print(distanceCm, 1);
      Serial.print(',');
      Serial.println(state);
    }
};

// ---------------------------------------------------------------- AlertController
class AlertController {
  public:
    AlertController()
      : _low(LOW_TRIG, LOW_ECHO, ZONE_LOW),
        _high(HIGH_TRIG, HIGH_ECHO, ZONE_HIGH),
        _lowMotor(MOTOR_LOW, ZONE_LOW),
        _highMotor(MOTOR_HIGH, ZONE_HIGH),
        _buzzer(BUZZER_PIN),
        _logger(0) {}

    void begin(SerialLogger* logger) {
      _logger = logger;
      _low.begin();
      _high.begin();
      _lowMotor.begin();
      _highMotor.begin();
      _buzzer.begin();
    }

    // FR9: pulse each motor and the buzzer so the wearer knows the device is on.
    void selfTest() {
      _lowMotor.on();  delay(250); _lowMotor.off();  delay(150);
      _highMotor.on(); delay(250); _highMotor.off(); delay(150);
      _buzzer.beep(150);
    }

    // FR7: motors off and the fault pattern on the buzzer.
    void handleFault() {
      _lowMotor.off();
      _highMotor.off();
      _buzzer.setMode(Buzzer::FAULT);
    }

    // One full cycle (Figure 4.3).
    void update() {
      unsigned long start = millis();

      float dLow = _low.measureCm();
      delay(SETTLE_MS);                          // FR5: sensors are used one after the other
      float dHigh = _high.measureCm();

      _lowMotor.off();
      _highMotor.off();
      _buzzer.setMode(Buzzer::SILENT);

      bool fault = _low.isFaulty() || _high.isFaulty();
      bool lowAlert = false, highAlert = false, lowClose = false, highClose = false;

      if (fault) {
        handleFault();
      } else {
        lowAlert  = (dLow  > 0) && (dLow  < LOW_THRESHOLD_CM);
        highAlert = (dHigh > 0) && (dHigh < HIGH_THRESHOLD_CM);
        lowClose  = (dLow  > 0) && (dLow  < CLOSE_THRESHOLD_CM);
        highClose = (dHigh > 0) && (dHigh < CLOSE_THRESHOLD_CM);
        if (lowAlert)  _lowMotor.on();           // FR1 and FR3
        if (highAlert) _highMotor.on();          // FR2 and FR3
        if (lowClose || highClose) _buzzer.setMode(Buzzer::CLOSE);   // FR4
      }
      _buzzer.update();

      if (_logger) {                             // FR8
        _logger->log(ZONE_LOW,  dLow,  stateOf(fault, lowAlert,  lowClose));
        _logger->log(ZONE_HIGH, dHigh, stateOf(fault, highAlert, highClose));
      }

      while (millis() - start < CYCLE_MS) { delay(1); }   // keep each cycle near 100 ms
    }

  private:
    static const char* stateOf(bool fault, bool alert, bool close) {
      if (fault) return "FAULT";
      if (close) return "CLOSE";
      if (alert) return "ALERT";
      return "CLEAR";
    }

    UltrasonicSensor _low, _high;
    VibrationMotor _lowMotor, _highMotor;
    Buzzer _buzzer;
    SerialLogger* _logger;
};

// ---------------------------------------------------------------- Arduino entry points
SerialLogger logger;
AlertController controller;

void setup() {
  logger.begin(115200);
  controller.begin(&logger);
  controller.selfTest();
}

void loop() {
  controller.update();
}
