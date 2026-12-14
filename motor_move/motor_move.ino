// Motor 1 (Right motor?)
const int M1_RPWM = 3;
const int M1_LPWM = 5;

// Motor 2 (Left motor?)
const int M2_RPWM = 6;
const int M2_LPWM = 9;

// If no new command arrives within this time, stop both motors.
const unsigned long COMMAND_TIMEOUT_MS = 1000;
unsigned long lastCommandMs = 0;  // when the last command arrived
bool timedOut = false;            // true once the motors have been stopped for the timeout

void setup() {
  Serial.begin(9600);
  lastCommandMs = millis();

  pinMode(M1_RPWM, OUTPUT);
  pinMode(M1_LPWM, OUTPUT);
  pinMode(M2_RPWM, OUTPUT);
  pinMode(M2_LPWM, OUTPUT);

  Serial.println("Enter motor values as: motor1,motor2");
  Serial.println("Example: 120,-100");
}

void loop() {
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');  // read line
    input.trim();

    int commaIndex = input.indexOf(',');
    if (commaIndex == -1) {
      Serial.println("Invalid format. Use: motor1,motor2");
      return;
    }

    // Parse values
    int m1Val = input.substring(0, commaIndex).toInt();
    int m2Val = input.substring(commaIndex + 1).toInt();

    // Drive motors
    setBTS7960(M1_RPWM, M1_LPWM, m1Val);
    setBTS7960(M2_RPWM, M2_LPWM, m2Val);
    lastCommandMs = millis();
    timedOut = false;

    // No per-command feedback: the Pi never reads it, and a full serial buffer
    // blocks the Arduino and then the Pi's writes.
  }

  // Safety stop: no new command for COMMAND_TIMEOUT_MS means the controller has gone quiet.
  if (!timedOut && millis() - lastCommandMs > COMMAND_TIMEOUT_MS) {
    setBTS7960(M1_RPWM, M1_LPWM, 0);
    setBTS7960(M2_RPWM, M2_LPWM, 0);
    timedOut = true;
  }
}

void setBTS7960(int RPWM, int LPWM, int value) {
  // objective: to allow the user pass it "m1,m2" and given the sign assign the command to the correct pin corresponding to forward or backward motor movement
  int pwm = abs(value);
  if (pwm > 255) pwm = 255;  // clamp to PWM range

  if (value > 0) {
    analogWrite(RPWM, pwm);
    analogWrite(LPWM, 0);
  } else if (value < 0) {
    analogWrite(RPWM, 0);
    analogWrite(LPWM, pwm);
  } else {
    analogWrite(RPWM, 0);
    analogWrite(LPWM, 0);
  }
}
