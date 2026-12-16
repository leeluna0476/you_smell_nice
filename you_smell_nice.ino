#include <Servo.h>

static const uint8_t SERVO_PIN = 9;
static const uint8_t FAN_PWM_PIN = 3;    // L9110 A-IA (Uno Timer2)
static const uint8_t FAN_OTHER_PIN = 4;  // L9110 A-IB, held LOW
static const uint8_t MQ135_PIN = A0;
static const uint8_t MQ3_PIN = A1;

// Calibrate these angles against the duct after mounting the servo horn.
static const uint8_t ACTIVATED_CARBON_ANGLE = 45;
static const uint8_t ZEOLITE_ANGLE = 135;
static const uint8_t FAN_PWM = 255;  // Same duty cycle for both filters (0–255).
static const unsigned long FAN_STOP_WAIT_MS = 350;
static const unsigned long SERVO_SETTLE_MS = 700;
static const unsigned long SAMPLE_INTERVAL_MS = 100;
static const unsigned long WARMUP_MS = 180000;
static const uint8_t BASELINE_SAMPLES = 100;
static const float BASELINE_RANGE_ADC = 8.0f;
static const unsigned long BASELINE_LOG_INTERVAL_MS = 1000;
static const unsigned long BASELINE_LOG_DURATION_MS = 120000;
static const float SMOOTHING_WEIGHT = 0.2f;
static const float DETECT_SCORE = 0.25f;
static const float RELEASE_SCORE = 0.12f;
static const unsigned long DETECT_MS = 2000;
static const unsigned long RELEASE_MS = 5000;

typedef enum {
  PHASE_IDLE,
  PHASE_WAITING_FOR_FAN_STOP,
  PHASE_WAITING_FOR_SERVO,
  PHASE_FAN_RUNNING
} Phase;

typedef enum {
  ODOR_NONE,
  ODOR_GARLIC,
  ODOR_SOJU
} Odor;

typedef struct {
  float mq135;
  float mq3;
} SensorPair;

// Starting estimates in ADC counts above baseline. Replace with measured responses.
#define GARLIC_MQ135_RESPONSE 120L
#define GARLIC_MQ3_RESPONSE 24L
#define SOJU_MQ135_RESPONSE 24L
#define SOJU_MQ3_RESPONSE 120L
#define RESPONSE_DETERMINANT_COUNTS \
  (GARLIC_MQ135_RESPONSE * SOJU_MQ3_RESPONSE - GARLIC_MQ3_RESPONSE * SOJU_MQ135_RESPONSE)

static const SensorPair GARLIC_RESPONSE = {GARLIC_MQ135_RESPONSE, GARLIC_MQ3_RESPONSE};
static const SensorPair SOJU_RESPONSE = {SOJU_MQ135_RESPONSE, SOJU_MQ3_RESPONSE};
static const float RESPONSE_DETERMINANT = (float)RESPONSE_DETERMINANT_COUNTS;
#if RESPONSE_DETERMINANT_COUNTS == 0L
#error "Odor response patterns must be distinct."
#endif

typedef struct {
  float score;
  bool active;
  bool timing;
  unsigned long since;
} Detection;

static Servo rotor_servo;
static Phase phase = PHASE_IDLE;
static unsigned long phase_started_at = 0;
static Odor selected_odor = ODOR_NONE;
static bool run_fan_after_move = false;
static bool automatic_enabled = true;

static SensorPair filtered_reading;
static SensorPair baseline;
static bool has_baseline = false;
static unsigned long baseline_ready_at = 0;
static unsigned long next_baseline_log_ms = 0;
static Detection garlic;
static Detection soju;
static unsigned long sampled_at = 0;
static unsigned long powered_on_at = 0;
static SensorPair baseline_min;
static SensorPair baseline_max;
static SensorPair baseline_sum;
static uint8_t baseline_sample_count = 0;

static float dot(SensorPair left, SensorPair right) {
  return left.mq135 * right.mq135 + left.mq3 * right.mq3;
}

static float cross(SensorPair left, SensorPair right) {
  return left.mq135 * right.mq3 - left.mq3 * right.mq135;
}

static SensorPair readSensors(void) {
  // Allow the Uno ADC's sampling capacitor to settle after switching channels.
  analogRead(MQ135_PIN);
  const float mq135 = analogRead(MQ135_PIN);
  analogRead(MQ3_PIN);
  const SensorPair reading = {mq135, (float)analogRead(MQ3_PIN)};
  return reading;
}

static void stopFilter(void) {
  digitalWrite(FAN_PWM_PIN, LOW);  // Also disables PWM on D3.
  phase = PHASE_IDLE;
  selected_odor = ODOR_NONE;
}

static void printCommands(void) {
  Serial.println(F("r: resume automatic mode | p: sensor readings and scores"));
  Serial.println(F("a: activated carbon + fan | z: zeolite + fan"));
  Serial.println(F("1: activated carbon only  | 2: zeolite only"));
  Serial.println(F("s: stop and exit automatic mode | ?: help"));
}

static void selectFilter(Odor odor, bool start_fan) {
  stopFilter();
  selected_odor = odor;
  run_fan_after_move = start_fan;
  phase = PHASE_WAITING_FOR_FAN_STOP;
  phase_started_at = millis();
}

static void manualFilter(Odor odor, bool start_fan) {
  automatic_enabled = false;
  selectFilter(odor, start_fan);
}

static void updateBaseline(SensorPair reading, unsigned long now) {
  if (now - powered_on_at < WARMUP_MS || phase != PHASE_IDLE ||
      reading.mq135 <= 1.0f || reading.mq135 >= 1022.0f ||
      reading.mq3 <= 1.0f || reading.mq3 >= 1022.0f) {
    baseline_sample_count = 0;
    return;
  }
  if (baseline_sample_count == 0) {
    baseline_min = reading;
    baseline_max = reading;
    baseline_sum.mq135 = 0.0f;
    baseline_sum.mq3 = 0.0f;
  }
  baseline_min.mq135 = min(baseline_min.mq135, reading.mq135);
  baseline_min.mq3 = min(baseline_min.mq3, reading.mq3);
  baseline_max.mq135 = max(baseline_max.mq135, reading.mq135);
  baseline_max.mq3 = max(baseline_max.mq3, reading.mq3);
  if (baseline_max.mq135 - baseline_min.mq135 > BASELINE_RANGE_ADC ||
      baseline_max.mq3 - baseline_min.mq3 > BASELINE_RANGE_ADC) {
    baseline_sample_count = 0;
    return;
  }
  baseline_sum.mq135 += reading.mq135;
  baseline_sum.mq3 += reading.mq3;

  if (++baseline_sample_count == BASELINE_SAMPLES) {
    baseline.mq135 = baseline_sum.mq135 / BASELINE_SAMPLES;
    baseline.mq3 = baseline_sum.mq3 / BASELINE_SAMPLES;
    filtered_reading = baseline;
    has_baseline = true;
    baseline_ready_at = now;
    digitalWrite(LED_BUILTIN, HIGH);
    Serial.println(F("Air baseline ready."));
  }
}

static void estimateScores(SensorPair delta) {
  garlic.score = cross(delta, SOJU_RESPONSE) / RESPONSE_DETERMINANT;
  soju.score = cross(GARLIC_RESPONSE, delta) / RESPONSE_DETERMINANT;
  if (garlic.score >= 0.0f && soju.score >= 0.0f) {
    return;
  }

  // Outside the mixture cone, use the closest nonnegative single-odor fit.
  const float GARLIC_RESPONSE_SQUARED = dot(GARLIC_RESPONSE, GARLIC_RESPONSE);
  const float SOJU_RESPONSE_SQUARED = dot(SOJU_RESPONSE, SOJU_RESPONSE);
  const float garlic_only = max(0.0f, dot(delta, GARLIC_RESPONSE) / GARLIC_RESPONSE_SQUARED);
  const float soju_only = max(0.0f, dot(delta, SOJU_RESPONSE) / SOJU_RESPONSE_SQUARED);
  if (garlic_only * garlic_only * GARLIC_RESPONSE_SQUARED >=
      soju_only * soju_only * SOJU_RESPONSE_SQUARED) {
    garlic.score = garlic_only;
    soju.score = 0.0f;
  } else {
    garlic.score = 0.0f;
    soju.score = soju_only;
  }
}

static void updateDetection(Detection *detection, unsigned long now) {
  const bool crossing = detection->active ? detection->score <= RELEASE_SCORE
                                         : detection->score >= DETECT_SCORE;
  if (!crossing) {
    detection->timing = false;
    return;
  }
  if (!detection->timing) {
    detection->timing = true;
    detection->since = now;
    return;
  }
  const unsigned long hold_ms = detection->active ? RELEASE_MS : DETECT_MS;
  if (now - detection->since >= hold_ms) {
    detection->active = !detection->active;
    detection->timing = false;
  }
}

static void updateSensors(unsigned long now) {
  if (now - sampled_at < SAMPLE_INTERVAL_MS) {
    return;
  }
  sampled_at = now;
  const SensorPair raw = readSensors();
  filtered_reading.mq135 += SMOOTHING_WEIGHT * (raw.mq135 - filtered_reading.mq135);
  filtered_reading.mq3 += SMOOTHING_WEIGHT * (raw.mq3 - filtered_reading.mq3);

  if (!has_baseline) {
    updateBaseline(raw, now);
    return;
  }

  const SensorPair delta = {filtered_reading.mq135 - baseline.mq135,
                            filtered_reading.mq3 - baseline.mq3};
  estimateScores(delta);
  if (automatic_enabled) {
    updateDetection(&garlic, now);
    updateDetection(&soju, now);
  }
}

static void printReadings(void) {
  Serial.print(F("MQ-135="));
  Serial.print(filtered_reading.mq135, 1);
  Serial.print(F(" MQ-3="));
  Serial.print(filtered_reading.mq3, 1);
  if (has_baseline) {
    Serial.print(F(" baseline135="));
    Serial.print(baseline.mq135, 1);
    Serial.print(F(" baseline3="));
    Serial.print(baseline.mq3, 1);
    Serial.print(F(" delta135="));
    Serial.print(filtered_reading.mq135 - baseline.mq135, 1);
    Serial.print(F(" delta3="));
    Serial.print(filtered_reading.mq3 - baseline.mq3, 1);
    Serial.print(F(" garlic="));
    Serial.print(garlic.score, 3);
    Serial.print(F(" soju="));
    Serial.print(soju.score, 3);
  } else {
    Serial.print(F(" | Waiting for stable air baseline"));
  }
  Serial.println();
}

static void logBaselineReadings(unsigned long now) {
  if (!has_baseline || next_baseline_log_ms >= BASELINE_LOG_DURATION_MS) {
    return;
  }

  const unsigned long elapsed_ms = now - baseline_ready_at;
  if (elapsed_ms >= BASELINE_LOG_DURATION_MS) {
    next_baseline_log_ms = BASELINE_LOG_DURATION_MS;
    return;
  }
  if (elapsed_ms < next_baseline_log_ms) {
    return;
  }

  const unsigned long elapsed_seconds = elapsed_ms / BASELINE_LOG_INTERVAL_MS;
  next_baseline_log_ms = (elapsed_seconds + 1) * BASELINE_LOG_INTERVAL_MS;
  Serial.print(F("t_s="));
  Serial.print(elapsed_seconds);
  Serial.print(' ');
  printReadings();
}

static void startAutomatic(void) {
  stopFilter();
  const Detection RESET_DETECTION = {0.0f, false, false, 0};
  garlic = RESET_DETECTION;
  soju = RESET_DETECTION;
  automatic_enabled = true;
  Serial.println(F("Automatic mode enabled."));
}

static void handleCommand(char command) {
  switch (command) {
    case 'a':
      manualFilter(ODOR_GARLIC, true);
      break;
    case 'z':
      manualFilter(ODOR_SOJU, true);
      break;
    case '1':
      manualFilter(ODOR_GARLIC, false);
      break;
    case '2':
      manualFilter(ODOR_SOJU, false);
      break;
    case 'r':
      startAutomatic();
      break;
    case 'p':
      printReadings();
      break;
    case 's':
      automatic_enabled = false;
      stopFilter();
      Serial.println(F("Fan stopped."));
      break;
    case '?':
      printCommands();
      break;
    case '\r':
    case '\n':
      break;
    default:
      Serial.println(F("Unknown command. Send ? for help."));
      break;
  }
}

static void updateAutomaticControl(void) {
  if (!automatic_enabled || !has_baseline) {
    return;
  }
  if (selected_odor != ODOR_NONE) {
    const bool still_detected = selected_odor == ODOR_GARLIC ? garlic.active : soju.active;
    if (still_detected) {
      return;
    }
    stopFilter();
  }
  if (garlic.active && (!soju.active || garlic.score >= soju.score)) {
    selectFilter(ODOR_GARLIC, true);
  } else if (soju.active) {
    selectFilter(ODOR_SOJU, true);
  }
}

static void updateFilter(void) {
  const unsigned long now = millis();
  const unsigned long elapsed = now - phase_started_at;

  if (phase == PHASE_WAITING_FOR_FAN_STOP && elapsed >= FAN_STOP_WAIT_MS) {
    const uint8_t target_angle =
        selected_odor == ODOR_GARLIC ? ACTIVATED_CARBON_ANGLE : ZEOLITE_ANGLE;
    rotor_servo.write(target_angle);
    if (!rotor_servo.attached()) {
      rotor_servo.attach(SERVO_PIN);
    }
    phase = PHASE_WAITING_FOR_SERVO;
    phase_started_at = now;
    Serial.print(F("Servo target (deg): "));
    Serial.println(target_angle);
  } else if (phase == PHASE_WAITING_FOR_SERVO && elapsed >= SERVO_SETTLE_MS) {
    if (run_fan_after_move) {
      analogWrite(FAN_PWM_PIN, FAN_PWM);
      phase = PHASE_FAN_RUNNING;
    } else {
      phase = PHASE_IDLE;
    }
  }
}

void setup(void) {
  powered_on_at = millis();
  pinMode(FAN_PWM_PIN, OUTPUT);
  pinMode(FAN_OTHER_PIN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(FAN_PWM_PIN, LOW);
  digitalWrite(FAN_OTHER_PIN, LOW);
  digitalWrite(LED_BUILTIN, LOW);

  filtered_reading = readSensors();
  Serial.begin(115200);
  Serial.println(F("Sensor warmup. Monitoring starts after a stable air baseline."));
}

void loop(void) {
  while (Serial.available() > 0) {
    handleCommand((char)Serial.read());
  }
  updateSensors(millis());
  updateAutomaticControl();
  updateFilter();
  logBaselineReadings(millis());
}
