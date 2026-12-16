/*
 * Exercise B - PID control of an inverted pendulum
 * Hardware : Arduino UNO, L298N H-bridge, JGB37-520 gear motor + quadrature encoder,
 *            12V/1A supply (motor side of the L298N)
 * Zero     : the encoder counts from 0 at power-up / RESET, so the pendulum must be
 *            held vertically UP when RESET is pressed (theta = 0 is "up").
 *
 * Serial protocol (115200 baud, "Newline" line ending):
 *   1. Enter Kp, Ki, Kd and the target angle [deg, -15..15] when asked.
 *   2. Tilt the pendulum by hand (up to +-45 deg), type  s  and release it.
 *   3. Type  x  at any time to stop the motor and enter new parameters.
 * Output while running: one CSV line per sample  ->  t_ms,target_deg,angle_deg,pwm
 */


// ---------- pins ----------
#define ENCODER_A   2     // encoder channel A (interrupt pin)
#define ENCODER_B   3     // encoder channel B (interrupt pin)
#define MOTOR_EN    9     // L298N ENA - PWM sets motor voltage
#define MOTOR_CW   10     // L298N IN1
#define MOTOR_CCW  11     // L298N IN2

// ---------- constants ----------
const float TICKS_PER_REV   = 440.0;   // encoder ticks per output-shaft revolution (Lab 7)
const unsigned long DT_MS   = 10;      // fixed sample time [ms] -> 100 Hz
const float DT_S            = DT_MS / 1000.0;
const float TARGET_LIMIT    = 15.0;    // allowed target range [deg]
const float SAFETY_LIMIT    = 90.0;    // stop the motor if |angle| exceeds this [deg]
const int   PWM_MAX         = 255;     // 8-bit PWM
const int   PWM_MIN         = 0;       // dead-zone compensation (0 = off), tune on the kit
const float D_FILTER_ALPHA  = 0.3;     // low-pass on the derivative term (0..1, 1 = no filter)
const float I_DEADBAND      = 0.5;     // [deg] stop integrating inside this band (prevents stick-slip hunting)

// ---------- quadrature encoder (4x decoding on both channels, interrupt driven) ----------
volatile long enc_count = 0;
volatile uint8_t enc_state = 0;
// index = (previous AB << 2) | current AB ; +1 / -1 for valid steps, 0 for no change / invalid
const int8_t QDEC[16] = { 0, -1, +1, 0,  +1, 0, 0, -1,  -1, 0, 0, +1,  0, +1, -1, 0 };

void encoder_isr() {
  uint8_t ab = (digitalRead(ENCODER_A) << 1) | digitalRead(ENCODER_B);
  enc_count += QDEC[(enc_state << 2) | ab];
  enc_state = ab;
}

long encoder_read() {
  noInterrupts();
  long c = enc_count;
  interrupts();
  return c;
}

// ---------- controller state ----------
float Kp = 0, Ki = 0, Kd = 0;          // gains in PWM/deg, PWM/(deg*s), PWM*s/deg
float target_deg = 0;
float integral = 0;
float prev_error = 0;
float d_filtered = 0;
bool  running = false;
unsigned long t_start = 0, t_last = 0;

// ---------- helpers ----------
float read_angle_deg() {
  return encoder_read() * 360.0 / TICKS_PER_REV;
}

// u > 0 -> CW, u < 0 -> CCW (swap MOTOR_CW / MOTOR_CCW if the pendulum runs away)
void drive_motor(int u) {
  if (u >= 0) { digitalWrite(MOTOR_CW, HIGH); digitalWrite(MOTOR_CCW, LOW);  }
  else        { digitalWrite(MOTOR_CW, LOW);  digitalWrite(MOTOR_CCW, HIGH); }
  analogWrite(MOTOR_EN, abs(u));
}

void stop_motor() {
  analogWrite(MOTOR_EN, 0);
  digitalWrite(MOTOR_CW, LOW);
  digitalWrite(MOTOR_CCW, LOW);
}

// blocking read of one number - used only while the motor is stopped
float ask_float(const char *prompt) {
  Serial.print(prompt);
  while (Serial.available() == 0) {}
  float v = Serial.parseFloat();
  while (Serial.available() > 0) Serial.read();   // drop the ENTER char(s)
  Serial.println(v, 4);
  return v;
}

void get_user_parameters() {
  stop_motor();
  running = false;
  delay(20);                                       // let the rest of the line arrive
  while (Serial.available() > 0) Serial.read();   // drop leftovers of the last command
  Serial.println(F("\n--- New run ---"));
  Kp = ask_float("Kp [PWM/deg]      = ");
  Ki = ask_float("Ki [PWM/(deg*s)]  = ");
  Kd = ask_float("Kd [PWM*s/deg]    = ");
  do {
    target_deg = ask_float("Target angle [deg] (-15..15) = ");
    if (fabs(target_deg) > TARGET_LIMIT) Serial.println(F("Out of range, try again."));
  } while (fabs(target_deg) > TARGET_LIMIT);
  Serial.println(F("Tilt the pendulum, type s + ENTER and release. Type x to stop."));
}

void start_run() {
  integral   = 0;
  prev_error = target_deg - read_angle_deg();   // avoids a derivative kick at t = 0
  d_filtered = 0;
  t_start = millis();
  t_last  = t_start;
  running = true;
  Serial.println(F("t_ms,target_deg,angle_deg,pwm"));
}

// one PID step, called every DT_MS
int pid_step(float angle) {
  float error = target_deg - angle;

  // D: derivative of the error, low-pass filtered against encoder quantization noise
  float d_raw = (error - prev_error) / DT_S;
  d_filtered  = D_FILTER_ALPHA * d_raw + (1 - D_FILTER_ALPHA) * d_filtered;
  prev_error  = error;

  float u_unsat = Kp * error + Ki * integral + Kd * d_filtered;

  // I: integrate only while the output is not saturated (anti-windup)
  // and hold the integral once the error is inside the dead band (avoids friction limit cycles)
  if (fabs(u_unsat) < PWM_MAX && fabs(error) > I_DEADBAND) {
    integral += error * DT_S;
  }

  float u = Kp * error + Ki * integral + Kd * d_filtered;
  if (u != 0 && PWM_MIN > 0) u += (u > 0 ? PWM_MIN : -PWM_MIN);
  return (int)constrain(u, -PWM_MAX, PWM_MAX);
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  enc_state = (digitalRead(ENCODER_A) << 1) | digitalRead(ENCODER_B);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoder_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), encoder_isr, CHANGE);
  pinMode(MOTOR_EN, OUTPUT);
  pinMode(MOTOR_CW, OUTPUT);
  pinMode(MOTOR_CCW, OUTPUT);
  stop_motor();
  Serial.println(F("Inverted pendulum PID. Hold the pendulum UP when pressing RESET."));
  get_user_parameters();
}

void loop() {
  // user commands - non-blocking
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 's' && !running) start_run();
    else if (cmd == 'x') get_user_parameters();
  }

  if (!running) return;

  // fixed sample time without delay()
  unsigned long now = millis();
  if (now - t_last < DT_MS) return;
  t_last += DT_MS;

  float angle = read_angle_deg();

  if (fabs(angle) > SAFETY_LIMIT) {           // pendulum fell - safety stop
    stop_motor();
    running = false;
    Serial.println(F("SAFETY STOP: angle out of range. Type x for a new run."));
    return;
  }

  int u = pid_step(angle);
  drive_motor(u);

  // CSV output for analysis
  Serial.print(now - t_start); Serial.print(',');
  Serial.print(target_deg, 2); Serial.print(',');
  Serial.print(angle, 2);      Serial.print(',');
  Serial.println(u);
}
