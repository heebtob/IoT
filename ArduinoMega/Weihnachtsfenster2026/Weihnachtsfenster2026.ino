#include "Motion.h"
#include <Arduino.h>
#include <SPI.h>

#if CRANE_SERIAL_OUTPUT
#define CRANE_SERIAL_BEGIN(baud) Serial.begin(baud)
#define CRANE_SERIAL_PRINT(value) Serial.print(value)
#define CRANE_SERIAL_PRINTLN(value) Serial.println(value)
#else
#define CRANE_SERIAL_BEGIN(baud)                                                                   \
  do {                                                                                             \
  } while (0)
#define CRANE_SERIAL_PRINT(value)                                                                  \
  do {                                                                                             \
  } while (0)
#define CRANE_SERIAL_PRINTLN(value)                                                                \
  do {                                                                                             \
  } while (0)
#endif

using namespace Config;

// Beide Achsen nutzen die SPI-Chip-Select-Pins; STEP/DIR werden nicht verwendet.
Axis xAxis(X_CS, X_RSENSE_OHM);
Axis zAxis(Z_CS, Z_RSENSE_OHM);

// Joystick, Start und Z-Referenztaster sind gegen GND geschaltet.
Button startButton(START_BUTTON);
Button upButton(JOYSTICK_UP);
Button downButton(JOYSTICK_DOWN);
Button leftButton(JOYSTICK_LEFT);
Button rightButton(JOYSTICK_RIGHT);
Button homeButton(Z_HOME_SWITCH);

// Alle Zeitstempel werden per millis()-Differenz verglichen, damit der
// Zustandsautomat auch nach dem Ueberlauf des 32-Bit-Zaehlers weiterlaeuft.
State state = State::LOCKED;
uint32_t stateAt = 0;
uint32_t lastMovementAt = 0;
uint32_t lastControlAt = 0;
uint32_t lastHealthAt = 0;
int32_t homeStartPosition = 0;
uint8_t activeHood = PARK_HOOD;
bool xReferenced = false;
bool zReferenced = false;
bool stallArmed = false;
bool magnetOn = false;
bool joystickReleased = false;
bool contactStable = false;
int8_t jogX = 0; // Laufende Joystickfahrt: -1, 0 oder +1.
int8_t jogZ = 0;
uint32_t contactAt = 0;

// Relaispolaritaet zentral umsetzen, damit Ein- und Ausschalten konsistent sind.
void relay(uint8_t pin, bool on) {
  digitalWrite(pin, on ? RELAY_ON : (RELAY_ON == HIGH ? LOW : HIGH));
}

// Magnetstatus wird separat gespeichert, damit Fehler ihn nicht versehentlich loesen.
void magnet(bool on) {
  magnetOn = on;
  relay(MAGNET_RELAY, on);
}

// Schaltet beide PWM-Kanaele genau einer Haube gleichzeitig.
void lights(uint8_t hood, bool on) {
  analogWrite(HOODS[hood].lightA, on ? HOODS[hood].brightnessA : 0);
  analogWrite(HOODS[hood].lightB, on ? HOODS[hood].brightnessB : 0);
}

// Sicherheitsabschaltung fuer alle Haubenbeleuchtungen.
void allLightsOff() {
  for (uint8_t i = 0; i < HOOD_COUNT; ++i) {
    lights(i, false);
  }
}

// Zustandswechsel und Zeitmessung zentralisieren. Bei aktivierter serieller
// Diagnose wird der numerische Wert aus der State-Aufzaehlung ausgegeben.
void enter(State next, uint32_t now) {
  state = next;
  stateAt = now;
  CRANE_SERIAL_PRINT(F("Zustand: "));
  CRANE_SERIAL_PRINTLN(static_cast<uint8_t>(state));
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
      Z_CABLE_DRUM_DIAMETER_MM <= 0 || X_MIN <= 0 || X_MAX <= X_MIN || Z_MIN <= 0 ||
      Z_MAX <= Z_MIN || Z_LIFT < Z_MIN || Z_LIFT >= Z_FREE_LIMIT || Z_FREE_LIMIT >= Z_MAX ||
      PLATE_X_TOLERANCE <= 0 || RELEASE_LIFT <= 0 ||
      LIGHT_LIFT_THRESHOLD <= 0 || X_HOME_BACKOFF < X_MIN || X_HOME_BACKOFF > X_MAX ||
      Z_HOME_BACKOFF <= 0 || Z_HOME_BACKOFF >= Z_FREE_LIMIT || X_HOME_MAX_TRAVEL <= X_MAX ||
      Z_HOME_MAX_TRAVEL <= Z_MAX || X_VMAX == 0 || Z_VMAX == 0 || X_VMAX > 0x7FFFFF ||
      Z_VMAX > 0x7FFFFF || X_HOME_VMAX == 0 || X_HOME_VMAX > 0x7FFFFF || Z_HOME_VMAX == 0 ||
      Z_HOME_VMAX > 0x7FFFFF || Z_HOME_SLOW_VMAX == 0 || Z_HOME_SLOW_VMAX > Z_HOME_VMAX ||
      ACCELERATION == 0 || X_STALL_THRESHOLD < -64 || X_STALL_THRESHOLD > 63 ||
      X_STALL_TCOOLTHRS == 0 || X_STALL_TCOOLTHRS > 0xFFFFF || HOME_TIMEOUT_MS <= X_STALL_ARM_MS ||
      MOVE_TIMEOUT_MS == 0) {
    return false;
  }

  for (uint8_t i = 0; i < HOOD_COUNT; ++i) {
    const Hood &h = HOODS[i];
    if (h.x < X_MIN + PLATE_X_TOLERANCE || h.x > X_MAX - PLATE_X_TOLERANCE ||
        h.bottomZ <= Z_FREE_LIMIT || h.bottomZ > Z_MAX || h.bottomZ - RELEASE_LIFT < Z_MIN ||
        LIGHT_LIFT_THRESHOLD >= h.bottomZ - Z_LIFT) {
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
bool atRest() {
  return xAxis.arrived() && zAxis.arrived();
}

// Ein gehaltenes Joystick-Signal darf den automatischen Standby nicht verhindern.
bool noJoystick() {
  return !upButton.down() && !downButton.down() && !leftButton.down() && !rightButton.down();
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

// Unterhalb der freien Fahrhoehe ist Z nur ueber der aktiven Haube freigegeben.
void moveZ(int32_t target, uint32_t now) {
  if (target < Z_MIN || target > Z_MAX ||
      (target > Z_FREE_LIMIT && (!xAxis.arrived() || xAxis.position != HOODS[activeHood].x ||
                                 target > HOODS[activeHood].bottomZ))) {
    fault(F("Z-Fahrt ausserhalb der Eisenplatte oder des Weges"), now);
    return;
  }
  zAxis.moveTo(target, Z_VMAX, now);
}

// Startet die schnelle oder langsame Suchfahrt und setzt deren Wegbegrenzung.
void startZSeek(bool slow, uint32_t now) {
  homeStartPosition = zAxis.position;
  zAxis.seekNegative(slow ? Z_HOME_SLOW_VMAX : Z_HOME_VMAX, now);
  enter(slow ? State::HOME_Z_SLOW : State::HOME_Z_FAST, now);
}

// Ein automatischer Parkvorgang hebt immer zuerst an.
void beginParking(uint32_t now) {
  activeHood = PARK_HOOD;
  enter(State::PARK_RAISE, now);
  moveZ(Z_LIFT, now);
}

// Starttaster aktiviert erst die Achsen und hebt dann den Haken an.
void beginWake(uint32_t now) {
  relay(SNOWGLOBE_RELAY, false);
  digitalWrite(STANDBY_LED, LOW);
  xAxis.enable(true);
  zAxis.enable(true);
  joystickReleased = false;
  enter(State::WAKE_RAISE, now);
  moveZ(Z_LIFT, now);
}

// Nach automatischen Zyklen muss DOWN losgelassen werden, bevor ein neuer
// Greifvorgang angenommen wird.
void enterManual(uint32_t now) {
  lastMovementAt = now;
  joystickReleased = false; // Kein sofortiger erneuter Griff bei gehaltenem DOWN.
  jogX = 0;
  jogZ = 0;
  enter(State::MANUAL, now);
}

// Solange eine Joysticktaste gehalten wird, faehrt die Achse kontinuierlich
// bis zur Weggrenze; beim Loslassen bremst sie mit der normalen Rampe ab.
// DOWN an der freien Tiefengrenze startet nur dann die Automatik, wenn X ueber
// einer Eisenplatte ist.
void runManual(uint32_t now) {
  if (noJoystick()) {
    joystickReleased = true;
  }
  const int8_t xDirection = joystickReleased ? rightButton.held() - leftButton.held() : 0;
  const int8_t zDirection = joystickReleased ? downButton.held() - upButton.held() : 0;

  // Laufende Jogfahrt beenden, wenn die Richtung wechselt oder das Ende erreicht ist.
  if (jogZ != 0 && (zDirection != jogZ || zAxis.arrived())) {
    if (!zAxis.arrived()) {
      zAxis.decelerate(Z_MIN, Z_FREE_LIMIT, now);
    }
    jogZ = 0;
  }
  if (jogX != 0 && (zDirection != 0 || xDirection != jogX || xAxis.arrived())) {
    if (!xAxis.arrived()) {
      xAxis.decelerate(X_MIN, X_MAX, now);
    }
    jogX = 0;
  }
  if (jogX != 0 || jogZ != 0 || !atRest()) {
    return;
  }
  if (now - lastMovementAt >= STANDBY_TIMEOUT_MS) {
    beginParking(now);
    return;
  }

  // Eine Achse pro Jogfahrt; Vertikal hat Vorrang.
  if (zDirection < 0 && zAxis.position > Z_MIN) {
    jogZ = -1;
    moveZ(Z_MIN, now);
  } else if (zDirection > 0 && zAxis.position < Z_FREE_LIMIT) {
    jogZ = 1;
    moveZ(Z_FREE_LIMIT, now);
  } else if (zDirection > 0 && zAxis.position >= Z_FREE_LIMIT && xDirection == 0) {
    const int8_t hood = hoodAt(xAxis.position);
    if (hood >= 0 && zAxis.position == Z_FREE_LIMIT) {
      activeHood = static_cast<uint8_t>(hood);
      enter(State::PICK_ALIGN, now);
      moveX(HOODS[activeHood].x, now);
    }
  } else if (zDirection == 0 && xDirection != 0 && zAxis.position <= Z_FREE_LIMIT) {
    const int32_t target = xDirection > 0 ? X_MAX : X_MIN;
    if (target != xAxis.position) {
      jogX = xDirection;
      moveX(target, now);
    }
  }
}

// Homing-Zustaende haben eigene Suchweg- und Gesamtzeitlimits.
bool homingState() {
  return state >= State::HOME_Z_RELEASE && state <= State::HOME_X_BACKOFF;
}

// Prueft SPI-Verbindung, TMC5160-Kennung, SD_MODE, DRV_ENN und Treiberfehler.
bool driverHealthy(Axis &axis) {
  const uint32_t ioin = axis.driver.IOIN();
  const uint8_t version = ioin >> 24;
  // TMC5160 VERSION=0x30, SD_MODE muss LOW sein.
  if (version != 0x30 || (ioin & ((1UL << 6) | (1UL << 4))) != 0) {
    return false;
  }
  const uint8_t gstat = axis.driver.GSTAT();
  const uint32_t status = axis.driver.DRV_STATUS();
  // Reset, Treiberfehler, Ladungspumpe; Uebertemperatur/Warnung, Kurzschluss.
  return (gstat & 7) == 0 && (status & ((0x3UL << 12) | (0xFUL << 25))) == 0;
}

// Periodische Sicherheitspruefungen laufen unabhaengig von der aktiven Phase.
// Positionsgrenzen gelten erst nach erfolgreicher Referenzierung.
bool checkSafety(uint32_t now) {
  if (now - lastHealthAt >= HEALTH_PERIOD_MS) {
    lastHealthAt = now;
    if (!driverHealthy(xAxis) || !driverHealthy(zAxis)) {
      fault(F("SPI, SD_MODE, Treiberreset, Temperatur oder Kurzschluss"), now);
      return false;
    }
  }
  if (zReferenced && state >= State::HOME_X_SEEK &&
      (digitalRead(Z_HOME_SWITCH) == LOW || zAxis.position < Z_MIN || zAxis.position > Z_MAX)) {
    fault(F("Z-Endschalter / Weggrenze nach Z-Referenzfahrt"), now);
    return false;
  }
  if (homingState()) {
    if (now - stateAt >= HOME_TIMEOUT_MS) {
      fault(F("Referenzfahrt Zeitlimit"), now);
      return false;
    }
    if ((state == State::HOME_Z_FAST || state == State::HOME_Z_SLOW) &&
        abs(zAxis.position - homeStartPosition) > Z_HOME_MAX_TRAVEL) {
      fault(F("Z-Referenzfahrt Weglimit / Taster fehlt"), now);
      return false;
    }
    if (state == State::HOME_X_SEEK &&
        abs(xAxis.position - homeStartPosition) > X_HOME_MAX_TRAVEL) {
      fault(F("X-Referenzfahrt Weglimit / StallGuard fehlt"), now);
      return false;
    }
  } else {
    if ((xAxis.moving && !xAxis.arrived() && now - xAxis.commandAt >= MOVE_TIMEOUT_MS) ||
        (zAxis.moving && !zAxis.arrived() && now - zAxis.commandAt >= MOVE_TIMEOUT_MS)) {
      fault(F("Bewegung Zeitlimit"), now);
      return false;
    }
    if (xReferenced && zReferenced &&
        (xAxis.position < X_MIN || xAxis.position > X_MAX || zAxis.position < Z_MIN ||
         zAxis.position > Z_MAX)) {
      fault(F("Software-Weggrenze ueberschritten"), now);
      return false;
    }
    if (digitalRead(Z_HOME_SWITCH) == LOW) {
      fault(F("Oberer Endschalter im Normalbetrieb"), now);
      return false;
    }
  }
  return true;
}

// Fuehrt genau einen nicht blockierenden Zustandsuebergang aus. Bewegungen und
// Wartezeiten laufen parallel im TMC beziehungsweise ueber millis().
void runState(uint32_t now) {
  switch (state) {
  // Z wird erst schnell gesucht, dann freigefahren und langsam erneut
  // angefahren. Die zweite Flanke liefert den reproduzierbaren Nullpunkt.
  case State::HOME_Z_RELEASE:
    if (zAxis.arrived()) {
      if (digitalRead(Z_HOME_SWITCH) == LOW) {
        fault(F("Z-Taster loest nicht"), now);
      } else if (!homeButton.down()) {
        startZSeek(false, now);
      }
    }
    break;
  case State::HOME_Z_FAST:
  case State::HOME_Z_SLOW:
    if (digitalRead(Z_HOME_SWITCH) == LOW) {
      const bool slow = state == State::HOME_Z_SLOW;
      zAxis.freeze();
      contactStable = false;
      enter(slow ? State::HOME_Z_SLOW_CONTACT : State::HOME_Z_FAST_CONTACT, now);
    }
    break;
  case State::HOME_Z_FAST_CONTACT:
  case State::HOME_Z_SLOW_CONTACT:
    if (digitalRead(Z_HOME_SWITCH) == LOW) {
      if (!contactStable) {
        contactStable = true;
        contactAt = now;
      }
      if (now - contactAt >= DEBOUNCE_MS && zAxis.velocity == 0) {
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
      }
    } else {
      contactStable = false;
    }
    break;
  case State::HOME_Z_BACKOFF:
    if (zAxis.arrived()) {
      if (digitalRead(Z_HOME_SWITCH) == LOW) {
        fault(F("Z-Taster loest nach Rueckfahrt nicht"), now);
      } else if (!homeButton.down()) {
        startZSeek(true, now);
      }
    }
    break;
  case State::HOME_Z_CLEAR:
    if (zAxis.arrived()) {
      if (digitalRead(Z_HOME_SWITCH) == LOW) {
        fault(F("Z-Taster bleibt nach Freifahrt aktiv"), now);
        break;
      }
      if (homeButton.down()) {
        break;
      }
      homeStartPosition = xAxis.position;
      stallArmed = false;
      xAxis.driver.sg_stop(false);
      xAxis.driver.TCOOLTHRS(X_STALL_TCOOLTHRS);
      xAxis.driver.THIGH(0);
      xAxis.driver.sgt(X_STALL_THRESHOLD);
      xAxis.driver.sfilt(true);
      xAxis.seekNegative(X_HOME_VMAX, now);
      enter(State::HOME_X_SEEK, now);
    }
    break;
  // StallGuard wird waehrend des Anlaufs ignoriert und erst bei stabiler
  // Referenzgeschwindigkeit aktiviert. Nach dem Stall wird der Anschlag genullt.
  case State::HOME_X_SEEK:
    if (!stallArmed) {
      if (now - stateAt >= X_STALL_ARM_MS && xAxis.velocity == -static_cast<int32_t>(X_HOME_VMAX)) {
        xAxis.driver.sg_stop(true);
        stallArmed = true;
      }
    } else if ((xAxis.rampStatus & (1UL << 6)) != 0) {
      xAxis.zero();
      xAxis.driver.sg_stop(false);
      xAxis.driver.TCOOLTHRS(0);
      xReferenced = true;
      enter(State::HOME_X_BACKOFF, now);
      xAxis.moveTo(X_HOME_BACKOFF, X_HOME_VMAX, now);
    }
    break;
  case State::HOME_X_BACKOFF:
    if (xAxis.arrived()) {
      beginParking(now);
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
      xAxis.enable(false);
      zAxis.enable(false);
      relay(SNOWGLOBE_RELAY, true);
      enter(State::STANDBY, now);
    }
    break;
  case State::STANDBY:
    if (startButton.pressed()) {
      beginWake(now);
    }
    break;
  case State::WAKE_RAISE:
    if (zAxis.arrived()) {
      enterManual(now);
    }
    break;
  // Manuelle Joysticksteuerung: kontinuierliche Fahrt, solange gehalten.
  case State::MANUAL:
    runManual(now);
    break;
  case State::PICK_ALIGN:
    if (xAxis.arrived()) {
      enter(State::PICK_LOWER, now);
      moveZ(HOODS[activeHood].bottomZ, now);
    }
    break;
  // Greifen nur ueber einer Platte: exakt ausrichten, absenken, Magnet setzen,
  // anheben und nur die Beleuchtung dieser Haube einschalten.
  case State::PICK_LOWER:
    if (zAxis.arrived()) {
      magnet(true);
      enter(State::MAGNET_SETTLE, now);
    }
    break;
  case State::MAGNET_SETTLE:
    if (now - stateAt >= MAGNET_SETTLE_MS) {
      enter(State::LIFT, now);
      moveZ(Z_LIFT, now);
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
  for (uint8_t i = 0; i < HOOD_COUNT; ++i) {
    pinMode(HOODS[i].lightA, OUTPUT);
    pinMode(HOODS[i].lightB, OUTPUT);
  }
  allLightsOff();
  pinMode(X_CS, OUTPUT);
  pinMode(Z_CS, OUTPUT);
  digitalWrite(X_CS, HIGH);
  digitalWrite(Z_CS, HIGH);
  pinMode(SS, OUTPUT); // Mega Hardware-SS (53) muss fuer SPI Master OUTPUT sein.
  digitalWrite(SS, HIGH);
  SPI.begin();
  // Auch nach MCU-Reset autonome Rampen und Chopper zuerst anhalten.
  xAxis.driver.RAMPMODE(3);
  zAxis.driver.RAMPMODE(3);
  xAxis.enable(false);
  zAxis.enable(false);
  // Lampentest: jede Haube nacheinander mit beiden Kanaelen. Blockieren ist hier
  // unkritisch, weil die Motoren noch stromlos sind.
  for (uint8_t i = 0; i < HOOD_COUNT; ++i) {
    lights(i, true);
    delay(LAMP_TEST_MS);
    lights(i, false);
  }
  const uint32_t now = millis();
  startButton.begin(now);
  upButton.begin(now);
  downButton.begin(now);
  leftButton.begin(now);
  rightButton.begin(now);
  homeButton.begin(now);
  if (!CONFIGURATION_CONFIRMED || !configurationValid()) {
    CRANE_SERIAL_PRINTLN(
        F("GESPERRT: Config.h kalibrieren und bestaetigen. Kein Ausschalt-Signal!"));
    return;
  }
  xAxis.begin(X_CURRENT_MA, X_REVERSE, 0.5f);
  zAxis.begin(Z_CURRENT_MA, Z_REVERSE, 1.0f);
  if (!driverHealthy(xAxis) || !driverHealthy(zAxis)) {
    fault(F("TMC5160 nicht bereit / SD_MODE nicht LOW"), now);
    return;
  }
  xAxis.enable(true);
  zAxis.enable(true);
  lastMovementAt = now;
  lastControlAt = now;
  lastHealthAt = now;
  if (homeButton.down()) {
    enter(State::HOME_Z_RELEASE, now);
    zAxis.moveTo(zAxis.position + Z_HOME_BACKOFF, Z_HOME_VMAX, now);
  } else {
    startZSeek(false, now);
  }
}

// Ein kurzer periodischer Loop versorgt die Entprellung, Treiberdiagnose,
// Positionsabfrage und Zustandsmaschine, ohne blockierende delays.
void loop() {
  const uint32_t now = millis();
  if (state == State::LOCKED || state == State::FAULT) {
    digitalWrite(STANDBY_LED, (now / 250) % 2 ? HIGH : LOW);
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
  const int32_t oldX = xAxis.position;
  const int32_t oldZ = zAxis.position;
  xAxis.sample();
  zAxis.sample();
  if (xAxis.position != oldX || zAxis.position != oldZ || xAxis.velocity != 0 ||
      zAxis.velocity != 0) {
    lastMovementAt = now;
  }
  if (!checkSafety(now)) {
    return;
  }
  runState(now);
  if (state != State::FAULT) {
    digitalWrite(STANDBY_LED, state == State::STANDBY ? HIGH : LOW);
  }
}
