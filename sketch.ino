/*
 * Security device: PIR HC-SR501 + ultrasonic HC-SR04 + LCD 1602 (I2C)
 * Course project, variant 2 - Korol Mykyta, group MT-42
 * License: MIT
 *
 * Логіка: PIR виявляє рух -> вимірюється відстань (медіана з N пінгів)
 *         -> якщо відстань <= порогу, вмикається тривога (зумер, LCD, Serial).
 *
 * Бібліотеки:
 *   Wire (ядро Arduino AVR), LiquidCrystal_I2C 1.1.2 (F. de Brabander)
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ---------- Піни (див. таблицю з'єднань пінів) ----------
const uint8_t PIN_PIR   = 2;    // HC-SR501, вихід OUT
const uint8_t PIN_BTN   = 3;    // кнопка ARM/DISARM (до GND, INPUT_PULLUP)
const uint8_t PIN_LED_G = 4;    // зелений світлодіод: охорона знята
const uint8_t PIN_LED_R = 5;    // червоний світлодіод: охорона / тривога
const uint8_t PIN_BUZZ  = 6;    // зумер
const uint8_t PIN_TRIG  = 9;    // HC-SR04, вхід TRIG
const uint8_t PIN_ECHO  = 10;   // HC-SR04, вихід ECHO

// ---------- Налаштування ----------
const uint16_t DIST_THRESHOLD_CM = 100;     // поріг тривоги, см
const uint16_t MAX_DISTANCE_CM   = 400;     // межа діапазону HC-SR04, см
const uint8_t  SAMPLES           = 5;       // к-сть пінгів для медіани
const uint16_t PING_GAP_MS       = 60;      // пауза між пінгами, мс
const uint32_t ECHO_TIMEOUT_US   = 25000UL; // таймаут очікування ехо, мкс
const uint32_t MEASURE_PERIOD_MS = 500UL;   // мін. інтервал між вимірами, мс
const uint32_t WARMUP_MS         = 5000UL;  // прогрів PIR (реально 30-60 с)
const uint32_t ALARM_MS          = 10000UL; // тривалість тривоги, мс
const uint16_t BUZZ_FREQ_HZ      = 2000;    // частота зумера, Гц
const uint16_t DEBOUNCE_MS       = 50;      // антидребезг кнопки, мс
const float    SOUND_CM_PER_US   = 0.0343f; // швидкість звуку (20 C), см/мкс

// ---------- Об'єкти ----------
LiquidCrystal_I2C lcd(0x27, 16, 2);         // адреса PCF8574, 16x2

// ---------- Автомат станів ----------
enum State { ST_WARMUP, ST_DISARMED, ST_ARMED, ST_MEASURE, ST_ALARM };
State    state        = ST_WARMUP;
uint32_t tState       = 0;      // момент входу в поточний стан
uint32_t tLastMeasure = 0;      // момент останнього вимірювання
uint32_t tBtn         = 0;      // момент останньої зміни сигналу кнопки
bool     btnPrev      = false;  // попередній стан кнопки (true = натиснута)
float    distCm       = 0;      // остання виміряна відстань, см
uint32_t tMotionShown = 0;      // момент виводу результату виміру на LCD
bool     motionShown  = false;  // true, поки на LCD видно результат виміру
const uint32_t RESULT_SHOW_MS = 3000UL;     // час показу результату виміру, мс

/* Виводить два рядки на LCD, доповнюючи їх пробілами до 16 символів
   (так не потрібно викликати lcd.clear() і екран не мерехтить). */
void lcdShow(const char *line1, const char *line2) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", line1);
  lcd.setCursor(0, 0);
  lcd.print(buf);
  snprintf(buf, sizeof(buf), "%-16s", line2);
  lcd.setCursor(0, 1);
  lcd.print(buf);
}

/* Встановлює індикацію: зелений LED - знято, червоний - охорона. */
void setLeds(bool green, bool red) {
  digitalWrite(PIN_LED_G, green ? HIGH : LOW);
  digitalWrite(PIN_LED_R, red ? HIGH : LOW);
}

/* Один пінг HC-SR04. Повертає час відлуння, мкс (0 - немає ехо). */
uint32_t pingOnceUs() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);              // керівний імпульс 10 мкс
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  return pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
}

/*
 * Відстань у см = медіана з SAMPLES пінгів: d = v * t / 2,
 * де t - час відлуння (мкс), v - швидкість звуку (см/мкс).
 * Повертає 0, якщо ехо немає.
 */
float measureDistanceCm() {
  uint32_t us[SAMPLES];
  for (uint8_t i = 0; i < SAMPLES; i++) {
    us[i] = pingOnceUs();
    delay(PING_GAP_MS);                      // HC-SR04: не частіше 1 разу/60 мс
  }
  for (uint8_t i = 1; i < SAMPLES; i++) {    // сортування вставками
    uint32_t key = us[i];
    int8_t j = i - 1;
    while (j >= 0 && us[j] > key) { us[j + 1] = us[j]; j--; }
    us[j + 1] = key;
  }
  uint32_t med = us[SAMPLES / 2];            // медіана відкидає викиди
  if (med == 0) return 0;
  return med * SOUND_CM_PER_US / 2.0f;
}

/* Повертає true один раз у момент натискання кнопки (з антидребезгом). */
bool buttonPressed() {
  static bool lastRaw = false;               // попереднє "сире" значення
  bool raw = (digitalRead(PIN_BTN) == LOW);
  if (raw != lastRaw) {                      // сигнал змінився: чекаємо стабілізації
    lastRaw = raw;
    tBtn = millis();
  }
  if (millis() - tBtn >= DEBOUNCE_MS && raw != btnPrev) {
    btnPrev = raw;
    return raw;                              // true лише в момент натискання
  }
  return false;
}

/* Перехід у новий стан з оновленням індикації. */
void enterState(State s) {
  state  = s;
  tState = millis();
  switch (s) {
    case ST_DISARMED:
      noTone(PIN_BUZZ);
      setLeds(true, false);
      lcdShow("DISARMED", "Press button");
      Serial.println(F("Охорону знято."));
      break;
    case ST_ARMED:
      noTone(PIN_BUZZ);
      setLeds(false, true);
      lcdShow("ARMED", "Monitoring...");
      Serial.println(F("Охорона активна. Очікування руху."));
      break;
    case ST_ALARM: {
      char l2[17];
      snprintf(l2, sizeof(l2), "Dist: %d cm", (int)(distCm + 0.5f));
      tone(PIN_BUZZ, BUZZ_FREQ_HZ);
      lcdShow("!!! ALARM !!!", l2);
      char msg[80];
      snprintf(msg, sizeof(msg), "ТРИВОГА! Об'єкт на відстані %d см",
               (int)(distCm + 0.5f));
      Serial.println(msg);
      break;
    }
    default:
      break;
  }
}

void setup() {
  Serial.begin(9600);
  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_BUZZ, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  lcd.init();
  lcd.backlight();
  setLeds(false, false);
  lcdShow("PIR warm-up...", "Please wait");
  Serial.println(F("Прогрів PIR-датчика..."));
  state  = ST_WARMUP;
  tState = millis();
}

void loop() {
  uint32_t now = millis();
  bool pressed = buttonPressed();

  switch (state) {

    case ST_WARMUP:                          // неблокуюча пауза прогріву
      if (now - tState >= WARMUP_MS) {
        Serial.println(F("Система готова."));
        enterState(ST_DISARMED);
      }
      break;

    case ST_DISARMED:                        // охорона знята, PIR ігнорується
      if (pressed) {
        Serial.println(F("Охорону увімкнено."));
        enterState(ST_ARMED);
      }
      break;

    case ST_ARMED:                           // опитування PIR
      if (motionShown && now - tMotionShown >= RESULT_SHOW_MS) {
        motionShown = false;                 // повернути стандартний екран
        lcdShow("ARMED", "Monitoring...");
      }
      if (pressed) {
        motionShown = false;
        enterState(ST_DISARMED);
      } else if (digitalRead(PIN_PIR) == HIGH &&
                 now - tLastMeasure >= MEASURE_PERIOD_MS) {
        Serial.println(F("Виявлено рух (PIR)."));
        lcdShow("Motion detected", "Measuring...");
        state = ST_MEASURE;
      }
      break;

    case ST_MEASURE: {                       // вимірювання відстані
      distCm       = measureDistanceCm();
      tLastMeasure = millis();
      char msg[64];
      if (distCm == 0) {
        Serial.println(F("Відстань: немає ехо (поза зоною)."));
        lcdShow("Motion detected", "No echo");
      } else {
        char val[12];
        dtostrf(distCm, 1, 1, val);
        snprintf(msg, sizeof(msg), "Відстань: %s см", val);
        Serial.println(msg);
        char l2[17];
        snprintf(l2, sizeof(l2), "d = %d cm", (int)(distCm + 0.5f));
        lcdShow("Motion detected", l2);
      }
      if (distCm > 0 && distCm <= DIST_THRESHOLD_CM) {
        motionShown = false;
        enterState(ST_ALARM);
      } else {                               // поза порогом: повернення до охорони,
        state        = ST_ARMED;             // результат лишається на LCD 3 с
        tMotionShown = millis();
        motionShown  = true;
      }
      break;
    }

    case ST_ALARM:                           // зумер + блимання LED без delay
      digitalWrite(PIN_LED_R, ((now / 200) % 2) ? HIGH : LOW);
      if (pressed) {
        enterState(ST_DISARMED);
      } else if (now - tState >= ALARM_MS) {
        Serial.println(F("Тривогу завершено."));
        enterState(ST_ARMED);
      }
      break;
  }
}
