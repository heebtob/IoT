#include "Motion.h"
#include <Arduino.h>
#include <SPI.h>

#if CRANE_SERIAL_OUTPUT
#define CRANE_SERIAL_BEGIN(baud) Serial.begin(baud)
#define CRANE_SERIAL_PRINT(value) Serial.print(value)
#define CRANE_SERIAL_PRINTLN(value) Serial.println(value)
#else
#define CRANE_SERIAL_BEGIN(baud)                                               \
  do {                                                                         \
  } while (0)
#define CRANE_SERIAL_PRINT(value)                                              \
  do {                                                                         \
  } while (0)
#define CRANE_SERIAL_PRINTLN(value)                                            \
  do {                                                                         \
  } while (0)
#endif

using namespace Config;

// Beide Achsen nutzen die SPI-Chip-Select-Pins; STEP/DIR werden nicht
// verwendet.
Axis xAxis(X_CS, X_RSENSE_OHM);
Axis zAxis(Z_CS, Z_RSENSE_OHM);

// Joystick, Start und beide Referenztaster sind Schliesser gegen GND.
Button startButton(START_BUTTON);
Button upButton(JOYSTICK_UP);
Button downButton(JOYSTICK_DOWN);
Button leftButton(JOYSTICK_LEFT);
Button rightButton(JOYSTICK_RIGHT);
Button homeButton(Z_HOME_SWITCH, HOME_SWITCH_DEBOUNCE_MS);
Button xHomeButton(X_HOME_SWITCH, HOME_SWITCH_DEBOUNCE_MS);

// Alle Zeitstempel werden per millis()-Differenz verglichen, damit der
// Zustandsautomat auch nach dem Ueberlauf des 32-Bit-Zaehlers weiterlaeuft.
State state = State::LOCKED;
uint32_t stateAt = 0;
uint32_t lastInputAt = 0;
uint32_t lastControlAt = 0;
uint32_t lastHealthAt = 0;
uint32_t homeSeekStartedAt = 0;
int32_t homeStartPosition = 0;
uint8_t activeHood = PARK_HOOD;
bool xReferenced = false;
bool zReferenced = false;
bool magnetOn = false;
bool joystickReleased = false;
// Laufende Joystickfahrt je Achse: -1, 0 oder +1.
int8_t jogX = 0;
int8_t jogZ = 0;
// Haube, die im LED-Test gerade leuchtet.
uint8_t ledTestHood = 0;
#if CRANE_SERIAL_OUTPUT
bool axesInitialized = false;
#endif
uint32_t backgroundFadeAt = 0;
uint8_t backgroundLevel = 0;
uint8_t backgroundFadeFrom = 0;
uint8_t backgroundTarget = 0;
TMCStatus xTmcStatus;
TMCStatus zTmcStatus;
uint32_t magnetChangedAt = 0;
bool magnetChanged = false;
constexpr uint32_t TMC_CRITICAL_MASK = (0x3UL << 12) | (0xDUL << 25);
constexpr uint32_t TMC_WARNING_MASK = 1UL << 26; // OTPW allein stoppt nicht.

// Relaispolaritaet zentral umsetzen, damit Ein- und Ausschalten konsistent
// sind.
void relay(uint8_t pin, bool on) {
  digitalWrite(pin, on ? RELAY_ON : (RELAY_ON == HIGH ? LOW : HIGH));
}

// Magnetstatus wird separat gespeichert, damit Fehler ihn nicht versehentlich
// loesen.
void magnet(bool on) {
  if (on != magnetOn) {
    magnetChangedAt = millis();
    magnetChanged = true;
  }
  magnetOn = on;
  relay(MAGNET_RELAY, on);
}

// Schaltet beide PWM-Kanaele genau einer Haube gleichzeitig.
void lights(uint8_t hood, bool on) {
  analogWrite(HOODS[hood].lightA, on ? HOODS[hood].brightnessA : 0);
  // Gleicher Pin bedeutet ein gemeinsamer Kanal mit brightnessA.
  if (HOODS[hood].lightB != HOODS[hood].lightA) {
    analogWrite(HOODS[hood].lightB, on ? HOODS[hood].brightnessB : 0);
  }
}

// Sicherheitsabschaltung fuer alle Haubenbeleuchtungen.
void allLightsOff() {
  for (uint8_t i = 0; i < HOOD_COUNT; ++i) {
    lights(i, false);
  }
}

// Hintergrundhelligkeit nicht blockierend und ueber millis()-Ueberlauf hinweg
// interpolieren. Ein neues Ziel beginnt beim aktuell angezeigten Wert.
void updateBackground(uint32_t now) {
  const uint32_t elapsed = now - backgroundFadeAt;
  if (elapsed >= BACKGROUND_FADE_MS) {
    backgroundLevel = backgroundTarget;
  } else {
    const int32_t difference =
        static_cast<int32_t>(backgroundTarget) - backgroundFadeFrom;
    backgroundLevel =
        backgroundFadeFrom + difference * static_cast<int32_t>(elapsed) /
                                 static_cast<int32_t>(BACKGROUND_FADE_MS);
  }
  analogWrite(BACKGROUND_LED, backgroundLevel);
}

void fadeBackground(uint8_t target, uint32_t now) {
  updateBackground(now);
  backgroundFadeFrom = backgroundLevel;
  backgroundTarget = target;
  backgroundFadeAt = now;
}

// Hintergrund ohne Fade sofort auf einen Wert setzen.
void setBackground(uint8_t level) {
  backgroundLevel = level;
  backgroundFadeFrom = level;
  backgroundTarget = level;
  analogWrite(BACKGROUND_LED, level);
}

// Zustandswechsel und Zeitmessung zentralisieren. Bei aktivierter serieller
// Diagnose wird der numerische Wert aus der State-Aufzaehlung ausgegeben.
void enter(State next, uint32_t now) {
  state = next;
  stateAt = now;
  if (next == State::LIFT) {
    fadeBackground(0, now);
  } else if (next == State::MANUAL || next == State::RELEASE) {
    fadeBackground(BACKGROUND_BRIGHTNESS, now);
  } else if (next == State::STANDBY) {
    setBackground(0);
  }
  CRANE_SERIAL_PRINT(F("Zustand: "));
  CRANE_SERIAL_PRINTLN(static_cast<uint8_t>(state));
}

// Standby erst nach dem kontrollierten Parken auf der ersten Haube.
// Die naechste Bewegung erfolgt erst nach dem Startknopf.
void enterStandby(uint32_t now) {
  xAxis.enable(false);
  zAxis.enable(false);
  magnet(false);
  allLightsOff();
  xReferenced = false;
  zReferenced = false;
  relay(SNOWGLOBE_RELAY, true);
  enter(State::STANDBY, now);
  digitalWrite(STANDBY_LED, HIGH);
}

void updateStandbyLed(uint32_t now) {
  if (state == State::STANDBY) {
    const uint32_t cycle = STANDBY_LED_ON_MS + STANDBY_LED_OFF_MS;
    digitalWrite(STANDBY_LED,
                 (now - stateAt) % cycle < STANDBY_LED_ON_MS ? HIGH : LOW);
  } else if (state == State::LOCKED || state == State::FAULT) {
    digitalWrite(STANDBY_LED, ((now - stateAt) / 250) % 2 == 0 ? HIGH : LOW);
  } else {
    digitalWrite(STANDBY_LED, LOW);
  }
}

// Ein Fehler stoppt Bewegungen, behaelt aber Magnet und Haltestrom bei.
// Schneekugelrelais wird aus Sicherheitsgruenden nicht als Standby aktiviert.
void fault(const __FlashStringHelper *reason, uint32_t now) {
#if !CRANE_SERIAL_OUTPUT
  (void)reason;
#endif
  xAxis.freeze();
  zAxis.freeze();
  // Magnet und Haltestrom bleiben unveraendert: schwebende Last nicht abwerfen.
  relay(SNOWGLOBE_RELAY, false);
  CRANE_SERIAL_PRINT(F("FEHLER: "));
  CRANE_SERIAL_PRINTLN(reason);
  enter(State::FAULT, now);
}

// Prueft, ob die eingestellte Geometrie in sich plausibel ist. Das ersetzt
// weder Messungen noch eine mechanische Abnahme der Aufsetzpunkte.
bool configurationValid() {
  if (X_RSENSE_OHM <= 0 || Z_RSENSE_OHM <= 0 || X_DRIVE_DIAMETER_MM <= 0 ||
      Z_MOTOR_GEAR_DIAMETER_MM <= 0 || Z_DRUM_GEAR_DIAMETER_MM <= 0 ||
      Z_CABLE_DRUM_DIAMETER_MM <= 0 || X_MIN <= 0 || X_MAX <= X_MIN ||
      Z_MIN <= 0 || Z_MAX <= Z_MIN || Z_LIFT < Z_MIN || Z_SHOW < Z_MIN ||
      Z_LIFT >= Z_FREE_LIMIT || Z_FREE_LIMIT >= Z_MAX ||
      PLATE_X_TOLERANCE <= 0 || PICKUP_Z_TOLERANCE <= 0 ||
      RELEASE_LIFT <= PICKUP_Z_TOLERANCE || LIGHT_LIFT_THRESHOLD <= 0 ||
      X_HOME_BACKOFF < X_MIN || X_HOME_BACKOFF > X_MAX || Z_HOME_BACKOFF <= 0 ||
      Z_HOME_BACKOFF >= Z_FREE_LIMIT || X_HOME_MAX_TRAVEL <= X_MAX ||
      Z_HOME_MAX_TRAVEL <= Z_MAX || X_VMAX == 0 || Z_VMAX == 0 ||
      X_VMAX > 0x7FFFFF || Z_VMAX > 0x7FFFFF || X_HOME_VMAX == 0 ||
      X_HOME_VMAX > 0x7FFFFF || Z_HOME_VMAX == 0 || Z_HOME_VMAX > 0x7FFFFF ||
      X_HOME_SLOW_VMAX == 0 || X_HOME_SLOW_VMAX > X_HOME_VMAX ||
      Z_HOME_SLOW_VMAX == 0 || Z_HOME_SLOW_VMAX > Z_HOME_VMAX ||
      ACCELERATION == 0 || HOME_TIMEOUT_MS == 0 ||
      Z_HOME_FAST_TIMEOUT_MS == 0 || MOVE_TIMEOUT_MS == 0 ||
      BACKGROUND_FADE_MS == 0 || HOME_SWITCH_DEBOUNCE_MS == 0) {
    return false;
  }

  for (uint8_t i = 0; i < HOOD_COUNT; ++i) {
    const Hood &h = HOODS[i];
    if (h.x < X_MIN + PLATE_X_TOLERANCE || h.x > X_MAX - PLATE_X_TOLERANCE ||
        h.bottomZ <= Z_FREE_LIMIT || h.bottomZ > Z_MAX ||
        h.bottomZ - RELEASE_LIFT < Z_MIN ||
        LIGHT_LIFT_THRESHOLD >= h.bottomZ - Z_SHOW) {
      return false;
    }
    for (uint8_t j = 0; j < i; ++j) {
      if (abs(h.x - HOODS[j].x) <= 2 * PLATE_X_TOLERANCE) {
        return false;
      }
    }
  }
  return true;
}

int8_t hoodAt(int32_t x) {
  for (uint8_t i = 0; i < HOOD_COUNT; ++i) {
    if (abs(x - HOODS[i].x) <= PLATE_X_TOLERANCE) {
      return i;
    }
  }
  return -1;
}

// Nur wenn beide Achsen ihre Zielposition erreicht haben, darf ein Folgeschritt
// der State-Machine beginnen.
bool atRest() { return xAxis.arrived() && zAxis.arrived(); }

// Alle vier Joystickrichtungen muessen losgelassen sein.
bool noJoystick() {
  return !upButton.down() && !downButton.down() && !leftButton.down() &&
         !rightButton.down();
}

// Seitliches Verfahren ist nur bei freier Z-Hoehe und stehendem Z erlaubt.
void moveX(int32_t target, uint32_t now) {
  if (target < X_MIN || target > X_MAX || zAxis.position > Z_FREE_LIMIT ||
      zAxis.target > Z_FREE_LIMIT || !zAxis.arrived()) {
    fault(F("X-Fahrt ausserhalb des sicheren Bereichs"), now);
    return;
  }
  xAxis.moveTo(target, X_VMAX, now);
}

// Unterhalb der freien Fahrhoehe ist Z nur im X-Bereich der aktiven Haube
// und hoechstens bis zu deren kalibrierter Ablageposition freigegeben.
void moveZ(int32_t target, uint32_t now) {
  if (target < Z_MIN || target > Z_MAX ||
      (target > Z_FREE_LIMIT &&
       (!xAxis.arrived() || hoodAt(xAxis.position) != activeHood ||
        target > HOODS[activeHood].bottomZ))) {
    fault(F("Z-Fahrt ausserhalb der Eisenplatte oder des Weges"), now);
    return;
  }
  zAxis.moveTo(target, Z_VMAX, now);
}

// Startet die schnelle oder langsame Suchfahrt und setzt deren Wegbegrenzung.
void startZSeek(bool slow, uint32_t now) {
  homeStartPosition = zAxis.position;
  homeSeekStartedAt = now;
  zAxis.seekNegative(slow ? Z_HOME_SLOW_VMAX : Z_HOME_VMAX, now);
  enter(slow ? State::HOME_Z_SLOW : State::HOME_Z_FAST, now);
}

// X faehrt wie Z zunaechst schnell und nach dem Freifahren langsam auf den
// Taster.
void startXSeek(bool slow, uint32_t now) {
  homeStartPosition = xAxis.position;
  homeSeekStartedAt = now;
  xAxis.seekNegative(slow ? X_HOME_SLOW_VMAX : X_HOME_VMAX, now);
  enter(slow ? State::HOME_X_SLOW : State::HOME_X_FAST, now);
}

// Ein automatischer Parkvorgang hebt immer zuerst an.
void beginParking(uint32_t now) {
  activeHood = PARK_HOOD;
  enter(State::PARK_RAISE, now);
  moveZ(Z_LIFT, now);
}

// Nach automatischen Zyklen muss der Joystick vor der naechsten manuellen
// Bewegung losgelassen werden.
void enterManual(uint32_t now) {
  joystickReleased = false;
  jogX = 0;
  jogZ = 0;
  enter(State::MANUAL, now);
}

// Solange eine Joysticktaste gehalten wird, faehrt die Achse ohne Unterbruch
// bis zur Weggrenze; beim Loslassen bremst sie mit der normalen Rampe ab.
// Unterhalb der freien Tiefengrenze darf nur im X-Bereich einer Haube weiter
// abgesenkt werden. Im kalibrierten X-/Z-Greifbereich beginnt die Automatik.
void runManual(uint32_t now) {
  if (noJoystick()) {
    joystickReleased = true;
  }
  const int8_t xDirection =
      joystickReleased ? rightButton.held() - leftButton.held() : 0;
  const int8_t zDirection =
      joystickReleased ? downButton.held() - upButton.held() : 0;

  // Laufende Fahrt beenden, wenn losgelassen, umgelenkt oder Ziel erreicht.
  if (jogZ != 0 && (zDirection != jogZ || zAxis.arrived())) {
    if (!zAxis.arrived()) {
      zAxis.decelerate(now);
    }
    jogZ = 0;
  }
  if (jogX != 0 &&
      (zDirection != 0 || xDirection != jogX || xAxis.arrived())) {
    if (!xAxis.arrived()) {
      xAxis.decelerate(now);
    }
    jogX = 0;
  }
  if (jogX != 0 || jogZ != 0 || !atRest()) {
    return;
  }
  if (now - lastInputAt >= STANDBY_TIMEOUT_MS) {
    beginParking(now);
    return;
  }
  const int8_t hood = hoodAt(xAxis.position);
  if (hood >= 0 && zAxis.position > Z_FREE_LIMIT &&
      zAxis.position >= HOODS[hood].bottomZ - PICKUP_Z_TOLERANCE &&
      zAxis.position <= HOODS[hood].bottomZ) {
    activeHood = static_cast<uint8_t>(hood);
    magnet(true);
    enter(State::MAGNET_SETTLE, now);
    return;
  }

  // Eine Achse pro Fahrt; Vertikal hat Vorrang.
  if (zDirection < 0 && zAxis.position > Z_MIN) {
    jogZ = -1;
    moveZ(Z_MIN, now);
  } else if (zDirection > 0) {
    // Ueber einer Haube bis zu deren Ablage, sonst bis zur freien Tiefe.
    int32_t limit = Z_FREE_LIMIT;
    if (hood >= 0 && xDirection == 0) {
      activeHood = static_cast<uint8_t>(hood);
      limit = HOODS[hood].bottomZ;
    }
    if (zAxis.position < limit) {
      jogZ = 1;
      moveZ(limit, now);
    }
  } else if (xDirection != 0 && zAxis.position <= Z_FREE_LIMIT) {
    const int32_t target = xDirection > 0 ? X_MAX : X_MIN;
    if (target != xAxis.position) {
      jogX = xDirection;
      moveX(target, now);
    }
  }
}

// Homing-Zustaende haben eigene Suchweg- und Gesamtzeitlimits.
bool homingState() {
  return state >= State::HOME_SWITCH_INIT && state <= State::HOME_X_CLEAR;
}

// Der Rohpegel wird nochmals geprueft, falls er sich seit update() aenderte.
bool homeSwitchStable(Button &button, uint8_t pin, uint32_t now) {
  return button.stable(now) && (digitalRead(pin) == LOW) == button.down();
}

// Erst ein mindestens 100 ms stabiler Kontakt loest die Bremsung und den
// Fehler aus. Kurze Stoerimpulse beeinflussen die laufende Fahrt nicht.
bool checkUnexpectedSwitches(uint32_t now) {
  const bool monitorX = !homingState();
  const bool monitorZ =
      !homingState() || (zReferenced && state >= State::HOME_X_RELEASE);
  if (monitorX && homeSwitchStable(xHomeButton, X_HOME_SWITCH, now) &&
      xHomeButton.down()) {
    fault(F("X-Endschalter im Normalbetrieb"), now);
    return false;
  }
  if (monitorZ && homeSwitchStable(homeButton, Z_HOME_SWITCH, now) &&
      homeButton.down()) {
    fault(F("Z-Endschalter ausserhalb der Z-Referenzfahrt"), now);
    return false;
  }
  return true;
}

void readTMCStatus(Axis &axis, TMCStatus &snapshot, uint32_t now) {
  snapshot.previousVelocity = snapshot.velocity;
  snapshot.velocity = axis.velocity;
  snapshot.position = axis.position;
  snapshot.target = axis.target;
  snapshot.state = state;
  snapshot.capturedAt = now;
  snapshot.ioin = axis.driver.IOIN();
  snapshot.gstat = axis.driver.GSTAT();
  snapshot.drvStatus = axis.driver.DRV_STATUS();
}

// Prueft SPI-Verbindung, TMC5160-Kennung, SD_MODE, DRV_ENN und Treiberfehler.
bool driverHealthy(const TMCStatus &snapshot) {
  const uint8_t version = snapshot.ioin >> 24;
  // TMC5160 VERSION=0x30, SD_MODE muss LOW sein.
  return version == 0x30 &&
         (snapshot.ioin & ((1UL << 6) | (1UL << 4))) == 0 &&
         (snapshot.gstat & 0x07) == 0 &&
         (snapshot.drvStatus & TMC_CRITICAL_MASK) == 0;
}

#if CRANE_SERIAL_OUTPUT
void printTMCError(char axis, const TMCStatus &snapshot) {
  Serial.print(F("TMC5160 Achse: "));
  Serial.println(axis);
  Serial.print(F("GSTAT: 0x"));
  Serial.println(snapshot.gstat, HEX);
  Serial.print(F("DRV_STATUS: 0x"));
  Serial.println(snapshot.drvStatus, HEX);
  Serial.print(F("IOIN: 0x"));
  Serial.println(snapshot.ioin, HEX);
  Serial.print(F("Zeit_ms="));
  Serial.print(snapshot.capturedAt);
  Serial.print(F(" Zustand="));
  Serial.println(stateName(snapshot.state));
  Serial.print(F("Position="));
  Serial.print(snapshot.position);
  Serial.print(F(" Ziel="));
  Serial.print(snapshot.target);
  Serial.print(F(" Geschwindigkeit="));
  Serial.println(snapshot.velocity);
  Serial.print(F("Bewegung="));
  if (snapshot.velocity == 0) {
    Serial.println(snapshot.position == snapshot.target ? F("Stillstand")
                                                        : F("Anfahren / Fahrt angefordert"));
  } else if (abs(snapshot.velocity) < abs(snapshot.previousVelocity) ||
             (snapshot.velocity < 0 && snapshot.target > snapshot.position) ||
             (snapshot.velocity > 0 && snapshot.target < snapshot.position)) {
    Serial.println(F("Bremsen"));
  } else if (abs(snapshot.velocity) > abs(snapshot.previousVelocity)) {
    Serial.println(F("Anfahren / Beschleunigen"));
  } else {
    Serial.println(F("Fahrt mit konstanter Geschwindigkeit"));
  }
  Serial.print(F("Magnet="));
  Serial.print(magnetOn);
  if (magnetChanged) {
    Serial.print(F(" letzter_Schaltvorgang_vor_ms="));
    Serial.print(snapshot.capturedAt - magnetChangedAt);
  }
  Serial.println();
  if (snapshot.gstat & 0x01)
    Serial.println(F("RESET: Treiber neu gestartet"));
  if (snapshot.gstat & 0x02)
    Serial.println(F("DRV_ERR: Treiberfehler"));
  if (snapshot.gstat & 0x04)
    Serial.println(F("UV_CP: Ladungspumpe Unterspannung"));
  if (snapshot.drvStatus & (1UL << 12))
    Serial.println(F("S2VSA: Kurzschluss Versorgung A"));
  if (snapshot.drvStatus & (1UL << 13))
    Serial.println(F("S2VSB: Kurzschluss Versorgung B"));
  if (snapshot.drvStatus & (1UL << 25))
    Serial.println(F("OT: Uebertemperatur"));
  if (snapshot.drvStatus & TMC_WARNING_MASK)
    Serial.println(F("OTPW: Temperaturvorwarnung"));
  if (snapshot.drvStatus & (1UL << 27))
    Serial.println(F("S2GA: Kurzschluss GND A"));
  if (snapshot.drvStatus & (1UL << 28))
    Serial.println(F("S2GB: Kurzschluss GND B"));
  if ((snapshot.ioin >> 24) != 0x30)
    Serial.println(F("SPI / VERSION: TMC5160-Kennung ungueltig"));
  if (snapshot.ioin & (1UL << 6))
    Serial.println(F("SD_MODE: nicht LOW"));
  if (snapshot.ioin & (1UL << 4))
    Serial.println(F("DRV_ENN: Treiber deaktiviert"));
}
#endif

void reportTMCWarning(char axis, TMCStatus &snapshot) {
  const bool warning = (snapshot.drvStatus & TMC_WARNING_MASK) != 0;
#if CRANE_SERIAL_OUTPUT
  if (warning && !snapshot.warningActive) {
    Serial.println(F("WARNUNG: Temperaturvorwarnung, Betrieb bleibt aktiv"));
    printTMCError(axis, snapshot);
  } else if (!warning && snapshot.warningActive) {
    Serial.print(F("Temperaturvorwarnung beendet, Achse "));
    Serial.println(axis);
  }
#else
  (void)axis;
#endif
  snapshot.warningActive = warning;
}

void faultWithTMCStatus(const __FlashStringHelper *reason, uint32_t now) {
  // Vor serieller Ausgabe stoppen; die gespeicherten Werte nicht neu lesen.
  fault(reason, now);
#if CRANE_SERIAL_OUTPUT
  printTMCError('X', xTmcStatus);
  printTMCError('Z', zTmcStatus);
#endif
}

uint16_t spiGlitchCount = 0;

bool checkDrivers(uint32_t now) {
  // Beide Achsen lesen, auch wenn die erste bereits einen Fehler meldet.
  readTMCStatus(xAxis, xTmcStatus, now);
  readTMCStatus(zAxis, zTmcStatus, now);
  if (!driverHealthy(xTmcStatus) || !driverHealthy(zTmcStatus)) {
    // Ein einzelnes gekipptes SPI-Bit sieht wie ein Treiberfehler aus. Echte
    // Fehler bestehen fort oder sind im Treiber gespeichert; darum sofort neu
    // lesen und nur einen bestaetigten Fehler als kritisch werten.
    const TMCStatus firstX = xTmcStatus;
    const TMCStatus firstZ = zTmcStatus;
    readTMCStatus(xAxis, xTmcStatus, now);
    readTMCStatus(zAxis, zTmcStatus, now);
    if (!driverHealthy(xTmcStatus) || !driverHealthy(zTmcStatus)) {
      faultWithTMCStatus(
          F("SPI, SD_MODE, Treiberreset, Unterspannung, Temperatur oder Kurzschluss"), now);
      return false;
    }
    ++spiGlitchCount;
#if CRANE_SERIAL_OUTPUT
    Serial.print(F("WARNUNG: SPI-Lesefehler, zweite Lesung in Ordnung. Anzahl="));
    Serial.println(spiGlitchCount);
    if (!driverHealthy(firstX)) {
      printTMCError('X', firstX);
    }
    if (!driverHealthy(firstZ)) {
      printTMCError('Z', firstZ);
    }
#else
    (void)firstX;
    (void)firstZ;
#endif
  }
  reportTMCWarning('X', xTmcStatus);
  reportTMCWarning('Z', zTmcStatus);
  return true;
}

// Stromlose Achsen koennen ihre Position verlieren. Deshalb wird bei jedem
// Start aus Standby neu referenziert: erst Z freiheben, danach X suchen.
void beginWake(uint32_t now) {
  relay(SNOWGLOBE_RELAY, false);
  digitalWrite(STANDBY_LED, LOW);
  if (!CONFIGURATION_CONFIRMED || !configurationValid()) {
    CRANE_SERIAL_PRINTLN(F("GESPERRT: Config.h kalibrieren und bestaetigen. "
                           "Kein Ausschalt-Signal!"));
    enter(State::LOCKED, now);
    return;
  }
  xReferenced = false;
  zReferenced = false;
  joystickReleased = false;
  xAxis.begin(X_CURRENT_MA, X_REVERSE, 0.3f);
  zAxis.begin(Z_CURRENT_MA, Z_REVERSE, 1.0f);
#if CRANE_SERIAL_OUTPUT
  axesInitialized = true;
#endif
  if (!checkDrivers(millis())) {
    return;
  }
  xAxis.enable(true);
  zAxis.enable(true);
  lastInputAt = now;
  lastHealthAt = now;
  const uint32_t switchesInitAt = millis();
  homeButton.begin(switchesInitAt);
  xHomeButton.begin(switchesInitAt);
  enter(State::HOME_SWITCH_INIT, switchesInitAt);
}

// Periodische Sicherheitspruefungen laufen unabhaengig von der aktiven Phase.
// Positionsgrenzen gelten erst nach erfolgreicher Referenzierung.
bool checkSafety(uint32_t now) {
  if (now - lastHealthAt >= HEALTH_PERIOD_MS) {
    lastHealthAt = now;
    if (!checkDrivers(now)) {
      return false;
    }
  }
  if (xAxis.readError || zAxis.readError) {
    readTMCStatus(xAxis, xTmcStatus, now);
    readTMCStatus(zAxis, zTmcStatus, now);
    faultWithTMCStatus(F("SPI-Positionswerte wiederholt widerspruechlich"), now);
    CRANE_SERIAL_PRINT(F("SPI-Positionslesefehler X="));
    CRANE_SERIAL_PRINT(xAxis.readError);
    CRANE_SERIAL_PRINT(F(" Z="));
    CRANE_SERIAL_PRINTLN(zAxis.readError);
    return false;
  }
  if (zReferenced && state >= State::HOME_X_RELEASE &&
      (zAxis.position < Z_MIN || zAxis.position > Z_MAX)) {
    fault(F("Z-Weggrenze nach Z-Referenzfahrt"), now);
    return false;
  }
  if (!homingState() && xReferenced && zReferenced &&
      (xAxis.position < X_MIN || xAxis.position > X_MAX ||
       zAxis.position < Z_MIN || zAxis.position > Z_MAX)) {
    fault(F("Software-Weggrenze ueberschritten"), now);
    return false;
  }
  if (!checkUnexpectedSwitches(now)) {
    return false;
  }
  if (homingState()) {
    const bool zSeeking =
        state == State::HOME_Z_FAST || state == State::HOME_Z_FAST_CONTACT ||
        state == State::HOME_Z_SLOW || state == State::HOME_Z_SLOW_CONTACT;
    const bool xSeeking =
        state == State::HOME_X_FAST || state == State::HOME_X_FAST_CONTACT ||
        state == State::HOME_X_SLOW || state == State::HOME_X_SLOW_CONTACT;
    const uint32_t timeout =
        state == State::HOME_Z_FAST || state == State::HOME_Z_FAST_CONTACT
            ? Z_HOME_FAST_TIMEOUT_MS
            : HOME_TIMEOUT_MS;
    const uint32_t startedAt =
        zSeeking || xSeeking ? homeSeekStartedAt : stateAt;
    if (now - startedAt >= timeout) {
      fault(F("Referenzfahrt Zeitlimit"), now);
      return false;
    }
    if (zSeeking &&
        abs(zAxis.position - homeStartPosition) > Z_HOME_MAX_TRAVEL) {
      fault(F("Z-Referenzfahrt Weglimit / Taster fehlt"), now);
      return false;
    }
    if (xSeeking &&
        abs(xAxis.position - homeStartPosition) > X_HOME_MAX_TRAVEL) {
      fault(F("X-Referenzfahrt Weglimit / Taster fehlt"), now);
      return false;
    }
  } else {
    if ((xAxis.moving && !xAxis.arrived() &&
         now - xAxis.commandAt >= MOVE_TIMEOUT_MS) ||
        (zAxis.moving && !zAxis.arrived() &&
         now - zAxis.commandAt >= MOVE_TIMEOUT_MS)) {
      fault(F("Bewegung Zeitlimit"), now);
      return false;
    }
  }
  return true;
}

// Fuehrt genau einen nicht blockierenden Zustandsuebergang aus. Bewegungen und
// Wartezeiten laufen parallel im TMC beziehungsweise ueber millis().
void runState(uint32_t now) {
  switch (state) {
  // Einschalttest: Hintergrund, danach jede Haube einzeln; anschliessend nullen.
  case State::LED_TEST_BACKGROUND:
    if (now - stateAt >= LED_TEST_BACKGROUND_MS) {
      setBackground(0);
      ledTestHood = 0;
      lights(ledTestHood, true);
      enter(State::LED_TEST_HOODS, now);
    }
    break;
  case State::LED_TEST_HOODS:
    if (now - stateAt >= LED_TEST_HOODS_MS) {
      lights(ledTestHood, false);
      if (++ledTestHood < HOOD_COUNT) {
        lights(ledTestHood, true);
        enter(State::LED_TEST_HOODS, now);
        break;
      }
      allLightsOff();
      beginWake(now);
    }
    break;
  case State::HOME_SWITCH_INIT:
    if (homeSwitchStable(homeButton, Z_HOME_SWITCH, now) &&
        homeSwitchStable(xHomeButton, X_HOME_SWITCH, now)) {
      if (homeButton.down()) {
        enter(State::HOME_Z_RELEASE, now);
        zAxis.moveTo(zAxis.position + Z_HOME_BACKOFF, Z_HOME_VMAX, now);
      } else {
        startZSeek(false, now);
      }
    }
    break;
  // Z wird erst schnell gesucht, dann freigefahren und langsam erneut
  // angefahren. Die zweite Flanke liefert den reproduzierbaren Nullpunkt.
  case State::HOME_Z_RELEASE:
    if (zAxis.arrived() && homeSwitchStable(homeButton, Z_HOME_SWITCH, now)) {
      if (homeButton.down()) {
        fault(F("Z-Taster loest nicht"), now);
      } else {
        startZSeek(false, now);
      }
    }
    break;
  case State::HOME_Z_FAST:
  case State::HOME_Z_SLOW:
    if (homeSwitchStable(homeButton, Z_HOME_SWITCH, now) && homeButton.down()) {
      const bool slow = state == State::HOME_Z_SLOW;
      zAxis.freeze();
      enter(slow ? State::HOME_Z_SLOW_CONTACT : State::HOME_Z_FAST_CONTACT,
            now);
    }
    break;
  case State::HOME_Z_FAST_CONTACT:
  case State::HOME_Z_SLOW_CONTACT:
    if (homeSwitchStable(homeButton, Z_HOME_SWITCH, now) &&
        zAxis.velocity == 0) {
      if (homeButton.down()) {
        const bool slow = state == State::HOME_Z_SLOW_CONTACT;
        zAxis.zero();
        if (slow) {
          zReferenced = true;
          enter(State::HOME_Z_CLEAR, now);
          zAxis.moveTo(Z_LIFT, Z_VMAX, now);
        } else {
          enter(State::HOME_Z_BACKOFF, now);
          zAxis.moveTo(Z_HOME_BACKOFF, Z_HOME_VMAX, now);
        }
      } else {
        fault(F("Z-Taster nach bestaetigtem Kontakt freigegeben"), now);
      }
    }
    break;
  case State::HOME_Z_BACKOFF:
    if (zAxis.arrived() && homeSwitchStable(homeButton, Z_HOME_SWITCH, now)) {
      if (homeButton.down()) {
        fault(F("Z-Taster loest nach Rueckfahrt nicht"), now);
      } else {
        startZSeek(true, now);
      }
    }
    break;
  case State::HOME_Z_CLEAR:
    if (zAxis.arrived() && homeSwitchStable(homeButton, Z_HOME_SWITCH, now) &&
        homeSwitchStable(xHomeButton, X_HOME_SWITCH, now)) {
      if (homeButton.down()) {
        fault(F("Z-Taster bleibt nach Freifahrt aktiv"), now);
        break;
      }
      if (xHomeButton.down()) {
        enter(State::HOME_X_RELEASE, now);
        xAxis.moveTo(xAxis.position + X_HOME_BACKOFF, X_HOME_VMAX, now);
      } else {
        startXSeek(false, now);
      }
    }
    break;
  // X wird nach 100 ms stabilem Kontakt abgebremst. Der zweite Kontakt
  // nach der langsamen Suche definiert den Nullpunkt.
  case State::HOME_X_RELEASE:
    if (xAxis.arrived() && homeSwitchStable(xHomeButton, X_HOME_SWITCH, now)) {
      if (xHomeButton.down()) {
        fault(F("X-Taster loest nicht"), now);
      } else {
        startXSeek(false, now);
      }
    }
    break;
  case State::HOME_X_FAST:
  case State::HOME_X_SLOW:
    if (homeSwitchStable(xHomeButton, X_HOME_SWITCH, now) &&
        xHomeButton.down()) {
      const bool slow = state == State::HOME_X_SLOW;
      xAxis.freeze();
      enter(slow ? State::HOME_X_SLOW_CONTACT : State::HOME_X_FAST_CONTACT,
            now);
    }
    break;
  case State::HOME_X_FAST_CONTACT:
  case State::HOME_X_SLOW_CONTACT:
    if (homeSwitchStable(xHomeButton, X_HOME_SWITCH, now) &&
        xAxis.velocity == 0) {
      if (xHomeButton.down()) {
        const bool slow = state == State::HOME_X_SLOW_CONTACT;
        xAxis.zero();
        if (slow) {
          xReferenced = true;
          enter(State::HOME_X_CLEAR, now);
        } else {
          enter(State::HOME_X_BACKOFF, now);
        }
        xAxis.moveTo(X_HOME_BACKOFF, X_HOME_VMAX, now);
      } else {
        fault(F("X-Taster nach bestaetigtem Kontakt freigegeben"), now);
      }
    }
    break;
  case State::HOME_X_BACKOFF:
    if (xAxis.arrived() && homeSwitchStable(xHomeButton, X_HOME_SWITCH, now)) {
      if (xHomeButton.down()) {
        fault(F("X-Taster loest nach Rueckfahrt nicht"), now);
      } else {
        startXSeek(true, now);
      }
    }
    break;
  case State::HOME_X_CLEAR:
    if (xAxis.arrived() && homeSwitchStable(xHomeButton, X_HOME_SWITCH, now)) {
      if (xHomeButton.down()) {
        fault(F("X-Taster bleibt nach Freifahrt aktiv"), now);
      } else {
        lastInputAt = now;
        enterManual(now);
      }
    }
    break;
  // Parken und Wecken: seitlich nur bei angehobenem Haken fahren; erst nach
  // mechanischer Ablage werden Chopper und Schneekugelrelais umgeschaltet.
  case State::PARK_RAISE:
    if (zAxis.arrived()) {
      enter(State::PARK_ALIGN, now);
      moveX(HOODS[PARK_HOOD].x, now);
    }
    break;
  case State::PARK_ALIGN:
    if (xAxis.arrived()) {
      enter(State::PARK_LOWER, now);
      moveZ(HOODS[PARK_HOOD].bottomZ, now);
    }
    break;
  case State::PARK_LOWER:
    if (zAxis.arrived()) {
      allLightsOff();
      magnet(false);
      enter(State::PARK_SETTLE, now);
    }
    break;
  case State::PARK_SETTLE:
    if (now - stateAt >= MAGNET_RELEASE_MS) {
      xAxis.freeze();
      zAxis.freeze();
      enterStandby(now);
    }
    break;
  case State::STANDBY:
    if (startButton.pressed()) {
      beginWake(now);
    }
    break;
  // Manuelle Joysticksteuerung: kontinuierliche Fahrt, solange gehalten.
  case State::MANUAL:
    runManual(now);
    break;
  // Nach dem Greifen anheben und nur die Beleuchtung dieser Haube einschalten.
  case State::MAGNET_SETTLE:
    if (now - stateAt >= MAGNET_SETTLE_MS) {
      enter(State::LIFT, now);
      moveZ(Z_SHOW, now);
    }
    break;
  case State::LIFT:
    if (zAxis.position <= HOODS[activeHood].bottomZ - LIGHT_LIFT_THRESHOLD) {
      lights(activeHood, true);
    }
    if (zAxis.arrived()) {
      enter(State::SHOW, now);
    }
    break;
  case State::SHOW:
    if (now - stateAt >= SHOW_TIME_MS) {
      enter(State::LOWER, now);
      moveZ(HOODS[activeHood].bottomZ, now);
    }
    break;
  // Nach der Anzeige zur selben Haube zurueck, Licht/Magnet aus und Haken
  // anheben. Erst danach ist die manuelle Bewegung wieder freigegeben.
  case State::LOWER:
    if (zAxis.arrived()) {
      lights(activeHood, false);
      magnet(false);
      enter(State::RELEASE, now);
    }
    break;
  case State::RELEASE:
    if (now - stateAt >= MAGNET_RELEASE_MS) {
      enter(State::CLEAR, now);
      moveZ(HOODS[activeHood].bottomZ - RELEASE_LIFT, now);
    }
    break;
  case State::CLEAR:
    if (zAxis.arrived()) {
      enterManual(now);
    }
    break;
  case State::LOCKED:
  case State::FAULT:
    break;
  }
}

#if CRANE_SERIAL_OUTPUT
// Namen statt nur der internen Nummern erleichtern das Einmessen.
const __FlashStringHelper *stateName(State current) {
  switch (current) {
  case State::LOCKED:
    return F("LOCKED");
  case State::LED_TEST_BACKGROUND:
    return F("LED_TEST_BACKGROUND");
  case State::LED_TEST_HOODS:
    return F("LED_TEST_HOODS");
  case State::HOME_SWITCH_INIT:
    return F("HOME_SWITCH_INIT");
  case State::HOME_Z_RELEASE:
    return F("HOME_Z_RELEASE");
  case State::HOME_Z_FAST:
    return F("HOME_Z_FAST");
  case State::HOME_Z_FAST_CONTACT:
    return F("HOME_Z_FAST_CONTACT");
  case State::HOME_Z_BACKOFF:
    return F("HOME_Z_BACKOFF");
  case State::HOME_Z_SLOW:
    return F("HOME_Z_SLOW");
  case State::HOME_Z_SLOW_CONTACT:
    return F("HOME_Z_SLOW_CONTACT");
  case State::HOME_Z_CLEAR:
    return F("HOME_Z_CLEAR");
  case State::HOME_X_RELEASE:
    return F("HOME_X_RELEASE");
  case State::HOME_X_FAST:
    return F("HOME_X_FAST");
  case State::HOME_X_FAST_CONTACT:
    return F("HOME_X_FAST_CONTACT");
  case State::HOME_X_BACKOFF:
    return F("HOME_X_BACKOFF");
  case State::HOME_X_SLOW:
    return F("HOME_X_SLOW");
  case State::HOME_X_SLOW_CONTACT:
    return F("HOME_X_SLOW_CONTACT");
  case State::HOME_X_CLEAR:
    return F("HOME_X_CLEAR");
  case State::PARK_RAISE:
    return F("PARK_RAISE");
  case State::PARK_ALIGN:
    return F("PARK_ALIGN");
  case State::PARK_LOWER:
    return F("PARK_LOWER");
  case State::PARK_SETTLE:
    return F("PARK_SETTLE");
  case State::STANDBY:
    return F("STANDBY");
  case State::MANUAL:
    return F("MANUAL");
  case State::MAGNET_SETTLE:
    return F("MAGNET_SETTLE");
  case State::LIFT:
    return F("LIFT");
  case State::SHOW:
    return F("SHOW");
  case State::LOWER:
    return F("LOWER");
  case State::RELEASE:
    return F("RELEASE");
  case State::CLEAR:
    return F("CLEAR");
  case State::FAULT:
    return F("FAULT");
  }
  return F("UNKNOWN");
}

void reportStatus(uint32_t now) {
  static uint32_t lastStatusAt = 0;
  if (now - lastStatusAt < 1000) {
    return;
  }
  lastStatusAt = now;
  Serial.print(F("Zustand="));
  Serial.print(stateName(state));
  if (axesInitialized) {
    xAxis.sample();
    zAxis.sample();
    Serial.print(F(" X_steps="));
    Serial.print(xAxis.position);
    Serial.print(F(" X_mm="));
    Serial.print(xAxis.position / X_STEPS_PER_MM);
    Serial.print(F(" X_ziel="));
    Serial.print(xAxis.target);
    Serial.print(F(" X_v="));
    Serial.print(xAxis.velocity);
    Serial.print(F(" Z_steps="));
    Serial.print(zAxis.position);
    Serial.print(F(" Z_mm="));
    Serial.print(zAxis.position / Z_STEPS_PER_MM);
    Serial.print(F(" Z_ziel="));
    Serial.print(zAxis.target);
    Serial.print(F(" Z_v="));
    Serial.print(zAxis.velocity);
  } else {
    Serial.print(F(" Achsen=nicht_initialisiert"));
  }
  Serial.print(F(" X_ref="));
  Serial.print(xReferenced);
  Serial.print(F(" Z_ref="));
  Serial.print(zReferenced);
  Serial.print(F(" X_home="));
  Serial.print(xHomeButton.down());
  Serial.print(F(" Z_home="));
  Serial.print(homeButton.down());
  Serial.print(F(" Haube_aktiv="));
  Serial.print(activeHood + 1);
  Serial.print(F(" Magnet="));
  Serial.print(magnetOn);
  Serial.print(F(" Hintergrund="));
  Serial.print(backgroundLevel);
  Serial.print(F(" Kugeln="));
  Serial.print(digitalRead(SNOWGLOBE_RELAY) == RELAY_ON);
  Serial.print(F(" Start_LED="));
  Serial.println(digitalRead(STANDBY_LED) == HIGH);
}
#endif

void setup() {
  CRANE_SERIAL_BEGIN(115200);
  // Erst OUTPUT setzen und danach den sicheren AUS-Pegel schreiben. Beim
  // umgekehrten Ablauf koennte der Pull-up einen Relaisimpuls ausloesen.
  pinMode(MAGNET_RELAY, OUTPUT);
  pinMode(SNOWGLOBE_RELAY, OUTPUT);
  relay(MAGNET_RELAY, false);
  relay(SNOWGLOBE_RELAY, false);
  pinMode(STANDBY_LED, OUTPUT);
  digitalWrite(STANDBY_LED, LOW);
  pinMode(BACKGROUND_LED, OUTPUT);
  analogWrite(BACKGROUND_LED, 0);
  for (uint8_t i = 0; i < HOOD_COUNT; ++i) {
    pinMode(HOODS[i].lightA, OUTPUT);
    pinMode(HOODS[i].lightB, OUTPUT);
  }
  allLightsOff();
  pinMode(X_CS, OUTPUT);
  pinMode(Z_CS, OUTPUT);
  digitalWrite(X_CS, HIGH);
  digitalWrite(Z_CS, HIGH);
  pinMode(SS,
          OUTPUT); // Mega Hardware-SS (53) muss fuer SPI Master OUTPUT sein.
  digitalWrite(SS, HIGH);
  SPI.begin();
  // Gilt fuer beide Treiber (statisch in TMCStepper).
  xAxis.driver.setSPISpeed(SPI_SPEED_HZ);
  const uint32_t now = millis();
  startButton.begin(now);
  upButton.begin(now);
  downButton.begin(now);
  leftButton.begin(now);
  rightButton.begin(now);
  homeButton.begin(now);
  xHomeButton.begin(now);
  // Auch nach MCU-Reset autonome Rampen und Chopper zuerst anhalten.
  xAxis.driver.VMAX(0);
  zAxis.driver.VMAX(0);
  xAxis.driver.RAMPMODE(1);
  zAxis.driver.RAMPMODE(1);
  xAxis.enable(false);
  zAxis.enable(false);
  lastInputAt = now;
  lastControlAt = now;
  setBackground(BACKGROUND_BRIGHTNESS);
  enter(State::LED_TEST_BACKGROUND, now);
}

// Ein kurzer periodischer Loop versorgt die Entprellung, Treiberdiagnose,
// Positionsabfrage und Zustandsmaschine, ohne blockierende delays.
void loop() {
  const uint32_t now = millis();
#if CRANE_SERIAL_OUTPUT
  reportStatus(now);
#endif
  updateBackground(now);
  updateStandbyLed(now);
  if (state == State::LOCKED || state == State::FAULT) {
    xHomeButton.update(now);
    homeButton.update(now);
    return; // Fehler nur nach manueller Pruefung und Reset quittieren.
  }
  if (now - lastControlAt < CONTROL_PERIOD_MS) {
    return;
  }
  lastControlAt = now;
  startButton.update(now);
  upButton.update(now);
  downButton.update(now);
  leftButton.update(now);
  rightButton.update(now);
  homeButton.update(now);
  xHomeButton.update(now);
  if (startButton.down() || !noJoystick()) {
    lastInputAt = now;
  }
  // Standby und LED-Test laufen mit stromlosen Motoren: nur Taster einlesen,
  // ohne Referenzkontakte oder stromlose Treiber als Fehler zu werten.
  if (state == State::STANDBY || state == State::LED_TEST_BACKGROUND ||
      state == State::LED_TEST_HOODS) {
    runState(now);
    return;
  }
  xAxis.sample();
  zAxis.sample();
  if (!checkSafety(now)) {
    return;
  }
  runState(now);
}
