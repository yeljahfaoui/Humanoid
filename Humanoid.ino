#include <Adafruit_PWMServoDriver.h>
#include <HCSR04.h>

#define USMIN  500
#define USMAX  2500
#define SERVO_FREQ 50 // Analog servos run at ~50 Hz updates

#define TRIG_PIN 9
#define ECHO_PIN 10

const float L = 57.0f;
const float l = 41.0f;
const int OFFSET = 0;

int servosInitialPositions[8] = {90, 0, 90, 90, 90, 0, 90, 90};
int servosPositions[8];

float H = 80.0f;
double x[2], y[2];
bool move = true;
bool justStarted = true;
unsigned long startingTime = 0L;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

void updateServo(int servoNumber, int angle) {
    int microseconds = map(angle, 0, 360, USMIN, USMAX);
    pwm.writeMicroseconds(servoNumber, microseconds);
}

void resetServos() {
  for(int i = 0 ; i < 8 ; i++) {
    updateServo(i, servosInitialPositions[i]);
  }
}

void updatePositions() {
  for(int i = 0 ; i < 8 ; i++) {
    updateServo(i, servosPositions[i]);
  }
}

void IK() {
  double h[2];
  double theta[2], alpha[2], beta[2], gamma[2], phi[2];

  for(int i = 0 ; i < 2 ; i++) {
    theta[i] = atan(x[i] / (H - y[i]));
    h[i] = (H - y[i]) / cos(theta[i]);
    alpha[i] = theta[i] + acos((pow(L, 2) + pow(h[i], 2) - pow(l, 2)) / (2 * L * h[i]));
    beta[i] = acos((pow(L, 2) + pow(l, 2) - pow(h[i], 2)) / (2 * L * l));
    gamma[i] = acos((pow(l, 2) + pow(h[i], 2) - pow(L, 2)) / (2 * l * h[i]));
    phi[i] = gamma[i] - theta[i];
  }

  // right side angles
  int ALPHA0 = alpha[0] * 180 / PI;
  int BETA0 = beta[0] * 180 / PI;
  int PHI0 = phi[0] * 180 / PI;
  
  // left side angles
  int ALPHA1 = alpha[1] * 180 / PI;
  int BETA1 = beta[1] * 180 / PI;
  int PHI1 = phi[1] * 180 / PI;

  Serial.println(BETA1);

  servosPositions[0] = servosInitialPositions[0] - ALPHA0;
  servosPositions[1] = servosInitialPositions[1] + BETA0;
  servosPositions[2] = servosInitialPositions[2] + PHI0;

  servosPositions[4] = servosInitialPositions[4] - ALPHA1;
  servosPositions[5] = servosInitialPositions[5] + BETA1;
  servosPositions[6] = servosInitialPositions[6] - PHI1;
}

void forward() {
  if(!move) return;

  servosPositions[7] = 73;
  servosPositions[3] = 107;
  updatePositions();

  for(x[0] = 0 , x[1] = 0 ; x[0] <= 20 && x[1] >= -20 ; x[0] += 1 , x[1] -= 1) {
    y[0] = sqrt(pow(20, 2) - pow(x[0], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 107;
  servosPositions[3] = 73;
  updatePositions();

  for(x[1] = -20 , x[0] = 20 ; x[1] <= 20 && x[0] >= -20 ; x[1] += 1 , x[0] -= 1) {
    y[1] = sqrt(pow(20, 2) - pow(x[1], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 73;
  servosPositions[3] = 107;
  updatePositions();

  for(x[0] = -20 , x[1] = 20 ; x[0] <= 0 && x[1] >= 0 ; x[0] += 1 , x[1] -= 1) {
    y[0] = sqrt(pow(20, 2) - pow(x[0], 2));
    IK();
    updatePositions();
  }
}

void backward() {
  if(!move) return;

  servosPositions[7] = 105;
  servosPositions[3] = 105;
  updatePositions();

  for(x[0] = 0 , x[1] = 0 ; x[0] >= -20 && x[1] <= 20 ; x[0] -= 1 , x[1] += 1) {
    y[0] = sqrt(pow(20, 2) - pow(x[0], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 75;
  servosPositions[3] = 75;
  updatePositions();

  for(x[1] = 20 , x[0] = -20 ; x[1] >= -20 && x[0] <= 20 ; x[1] -= 1 , x[0] += 1) {
    y[1] = sqrt(pow(20, 2) - pow(x[1], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 105;
  servosPositions[3] = 105;
  updatePositions();

  for(x[0] = 20 , x[1] = -20 ; x[0] >= 0 && x[1] <= 0 ; x[0] -= 1 , x[1] += 1) {
    y[0] = sqrt(pow(20, 2) - pow(x[0], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 90;
  servosPositions[3] = 90;
  updatePositions();
}

void turnRight() {
  if(!move) return;

  servosPositions[7] = 75;
  servosPositions[3] = 75;
  updatePositions();

  for(x[1] = 0; x[1] <= 20 ; x[1] += 1) {
    y[1] = sqrt(pow(20, 2) - pow(x[1], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 90;
  servosPositions[3] = 90;
  updatePositions();

  for(x[1] = 20 ; x[1] >= -20 ; x[1] -= 1) {
    IK();
    updatePositions();
  }

  servosPositions[7] = 75;
  servosPositions[3] = 75;
  updatePositions();

  for(x[1] = -20; x[1] <= 0 ; x[1] += 1) {
    y[1] = sqrt(pow(20, 2) - pow(x[1], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 90;
  servosPositions[3] = 90;
  updatePositions();
}

void turnLeft() {
  if(!move) return;

  servosPositions[7] = 105;
  servosPositions[3] = 105;
  updatePositions();

  for(x[0] = 0; x[0] <= 20 ; x[0] += 1) {
    y[0] = sqrt(pow(20, 2) - pow(x[0], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 90;
  servosPositions[3] = 90;
  updatePositions();

  for(x[0] = 20 ; x[0] >= -20 ; x[0] -= 1) {
    IK();
    updatePositions();
  }

  servosPositions[7] = 105;
  servosPositions[3] = 105;
  updatePositions();

  for(x[0] = -20; x[0] <= 0 ; x[0] += 1) {
    y[0] = sqrt(pow(20, 2) - pow(x[0], 2));
    IK();
    updatePositions();
  }

  servosPositions[7] = 90;
  servosPositions[3] = 90;
  updatePositions();
}

void reset() {
  servosPositions[3] = 90;
  servosPositions[7] = 90;
  x[0] = x[1] = 0;
  y[0] = y[1] = 0;
  IK();
  updatePositions();
}

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);  // Analog servos run at ~50 Hz updates

  HCSR04.begin(TRIG_PIN, ECHO_PIN);

  x[0] = x[1] = 0;
  y[0] = y[1] = 0;

  servosPositions[3] = 90;
  servosPositions[7] = 90;

  IK();
  updatePositions();

  delay(5000);

}

void loop() {
  // put your main code here, to run repeatedly:
  /*double* distances = HCSR04.measureDistanceCm();
  if(distances[0] < 20) {
    startingTime = millis();
    while(millis() - startingTime < 3000) {
      backward();
    }
    startingTime = millis();
    while(millis() - startingTime < 5000) {
      turnLeft();
    }
  } else {
    forward();
  }*/
  forward();
}
