#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <Ramp.h>

// PCA9685
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x41);

// Channels PCA9685
#define J1_CHANNEL 0
#define J2_CHANNEL 1
#define J3_CHANNEL 2

// Servo consts
#define SERVO_MIN 150  // 0 deg
#define SERVO_MAX 600  // 180 deg
#define SERVO_RANGE 180.0

// IK consts
const double J2L = 85.0;  // femur
const double J3L = 124.0; // tibia

const double Y_Rest = 70.0; 
const double Z_Rest = -80.0;

const double J3_LegAngle = 10.4; // angle correction
const double ServoAngleCorrection = 5.0; //just in case
const double ServoAngleMod = 8;

// Neutral pos
double J1Act = 90.0; 
double J2Act = 45.0; 
double J3Act = 45.0;
rampDouble J1Tar = 90.0; 
rampDouble J2Tar = 45.0; 
rampDouble J3Tar = 45.0;

// Control varables
bool started = false;
bool ended = false;
uint8_t commandStep = 0;

// Sample test
bool test = false;

// Commands
const double DRAW_Z = -52.0;
const double LIFT_Z = 0.0;

const double DRAW_OFFSET_X = 0.0;
const double DRAW_OFFSET_Y = 0.0;

#define DRAW_XD      0
#define DRAW_HOUSE   1
#define DRAW_STAR    2
#define DRAW_CHCE_5  3
#define DRAW_TIC_TAC_TOE_BOARD  4
#define DRAW_O       5
#define DRAW_X       6

const double (*activeLines)[4] = nullptr;
uint16_t activeLinesCount = 0;

double runtimeLines[20][4];
uint16_t runtimeLinesCount = 0;

bool drawingActive = false;


// ===== DRAW_XD =====

const double lines_DRAW_XD[][4] = {
  {0.0, 0.0, 0.0, 1000},

  // ===== Litera X =====

  {-40.0, 20.0, LIFT_Z, 500},
  {-40.0, 20.0, DRAW_Z, 300},

  {0.0, 80.0, DRAW_Z, 1200},

  {0.0, 80.0, LIFT_Z, 300},

  {0.0, 20.0, LIFT_Z, 500},
  {0.0, 20.0, DRAW_Z, 300},

  {-40.0, 80.0, DRAW_Z, 1200},

  {-40.0, 80.0, LIFT_Z, 300},


  // ===== Litera D =====

  {20.0, 20.0, LIFT_Z, 500},
  {20.0, 20.0, DRAW_Z, 300},

  {20.0, 80.0, DRAW_Z, 1000},

  {45.0, 75.0, DRAW_Z, 600},
  {60.0, 60.0, DRAW_Z, 600},

  {60.0, 40.0, DRAW_Z, 600},
  {45.0, 25.0, DRAW_Z, 600},
  {20.0, 20.0, DRAW_Z, 600},

  {20.0, 20.0, LIFT_Z, 300},

  {0.0, 0.0, 0.0, 1000}
};


// ===== DRAW_HOUSE =====

const double lines_DRAW_HOUSE[][4] = {
  {0.0, 0.0, 0.0, 1000},

  // --- ściany ---
  {-20.0, 20.0, LIFT_Z, 500},
  {-20.0, 20.0, DRAW_Z, 300},

  {20.0, 20.0, DRAW_Z, 700},
  {20.0, 55.0, DRAW_Z, 700},
  {-20.0, 55.0, DRAW_Z, 700},
  {-20.0, 20.0, DRAW_Z, 700},

  {-20.0, 20.0, LIFT_Z, 300},

  // --- dach ---
  {-20.0, 55.0, LIFT_Z, 500},
  {-20.0, 55.0, DRAW_Z, 300},

  {0.0, 75.0, DRAW_Z, 700},
  {20.0, 55.0, DRAW_Z, 700},
  {-20.0, 55.0, DRAW_Z, 700},

  {-20.0, 55.0, LIFT_Z, 300},

  // --- drzwi ---
  {-7.0, 20.0, LIFT_Z, 500},
  {-7.0, 20.0, DRAW_Z, 300},

  {-7.0, 38.0, DRAW_Z, 400},
  {7.0, 38.0, DRAW_Z, 400},
  {7.0, 20.0, DRAW_Z, 400},

  {7.0, 20.0, LIFT_Z, 300},

  {0.0, 0.0, 0.0, 1000}
};


// ===== DRAW_STAR =====

const double lines_DRAW_STAR[][4] = {
  {0.0, 0.0, 0.0, 1000},

  // przejazd do punktu startowego
  {0.0, 75.0, LIFT_Z, 600},
  {0.0, 75.0, DRAW_Z, 300},

  // gwiazda rysowana jednym ciągłym ruchem
  {12.0, 48.0, DRAW_Z, 600},
  {40.0, 48.0, DRAW_Z, 600},
  {17.0, 32.0, DRAW_Z, 600},
  {25.0, 5.0, DRAW_Z, 600},
  {0.0, 22.0, DRAW_Z, 600},
  {-25.0, 5.0, DRAW_Z, 600},
  {-17.0, 32.0, DRAW_Z, 600},
  {-40.0, 48.0, DRAW_Z, 600},
  {-12.0, 48.0, DRAW_Z, 600},
  {0.0, 75.0, DRAW_Z, 600},

  // podniesienie i powrót
  {0.0, 75.0, LIFT_Z, 300},

  {0.0, 0.0, 0.0, 1000}
};


// ===== DRAW_CHCE_5 =====

const double lines_DRAW_CHCE_5[][4] = {
  {0.0, 0.0, 0.0, 1000},

  // --- C ---
  {-55.0, 60.0, LIFT_Z, 500},
  {-55.0, 60.0, DRAW_Z, 300},
  {-75.0, 60.0, DRAW_Z, 400},
  {-75.0, 20.0, DRAW_Z, 600},
  {-55.0, 20.0, DRAW_Z, 400},
  {-55.0, 20.0, LIFT_Z, 300},

  // --- H: lewa pionowa ---
  {-45.0, 20.0, LIFT_Z, 400},
  {-45.0, 20.0, DRAW_Z, 300},
  {-45.0, 60.0, DRAW_Z, 600},
  {-45.0, 60.0, LIFT_Z, 250},

  // --- H: pozioma środkowa ---
  {-45.0, 40.0, LIFT_Z, 300},
  {-45.0, 40.0, DRAW_Z, 250},
  {-25.0, 40.0, DRAW_Z, 400},
  {-25.0, 40.0, LIFT_Z, 250},

  // --- H: prawa pionowa ---
  {-25.0, 20.0, LIFT_Z, 300},
  {-25.0, 20.0, DRAW_Z, 300},
  {-25.0, 60.0, DRAW_Z, 600},
  {-25.0, 60.0, LIFT_Z, 300},

  // --- C ---
  {5.0, 60.0, LIFT_Z, 400},
  {5.0, 60.0, DRAW_Z, 300},
  {-15.0, 60.0, DRAW_Z, 400},
  {-15.0, 20.0, DRAW_Z, 600},
  {5.0, 20.0, DRAW_Z, 400},
  {5.0, 20.0, LIFT_Z, 300},

  // --- E: pionowa ---
  {15.0, 20.0, LIFT_Z, 400},
  {15.0, 20.0, DRAW_Z, 300},
  {15.0, 60.0, DRAW_Z, 600},
  {15.0, 60.0, LIFT_Z, 250},

  // --- E: górna pozioma ---
  {15.0, 20.0, LIFT_Z, 250},
  {15.0, 20.0, DRAW_Z, 250},
  {35.0, 20.0, DRAW_Z, 400},
  {35.0, 20.0, LIFT_Z, 250},

  // --- E: środkowa pozioma ---
  {15.0, 40.0, LIFT_Z, 250},
  {15.0, 40.0, DRAW_Z, 250},
  {32.0, 40.0, DRAW_Z, 350},
  {32.0, 40.0, LIFT_Z, 250},

  // --- E: dolna pozioma ---
  {15.0, 60.0, LIFT_Z, 250},
  {15.0, 60.0, DRAW_Z, 250},
  {35.0, 60.0, DRAW_Z, 400},
  {35.0, 60.0, LIFT_Z, 300},

  // górna kreska
  {65.0, 20.0, LIFT_Z, 500},
  {65.0, 20.0, DRAW_Z, 300},
  {45.0, 20.0, DRAW_Z, 400},

  // lewa górna pionowa
  {45.0, 40.0, DRAW_Z, 400},

  // środkowa kreska
  {65.0, 40.0, DRAW_Z, 400},

  // prawa dolna pionowa
  {65.0, 60.0, DRAW_Z, 400},

  // dolna kreska
  {45.0, 60.0, DRAW_Z, 400},
  {45.0, 60.0, LIFT_Z, 300},

  // --- ! ---
  {78.0, 20.0, LIFT_Z, 400},
  {78.0, 20.0, DRAW_Z, 250},
  {78.0, 50.0, DRAW_Z, 500},
  {78.0, 50.0, LIFT_Z, 250},

  {78.0, 60.0, LIFT_Z, 250},
  {78.0, 60.0, DRAW_Z, 200},
  {78.0, 62.0, DRAW_Z, 150},
  {78.0, 62.0, LIFT_Z, 250},

  {0.0, 0.0, 0.0, 1000}
};


// ===== DRAW_TIC_TAC_TOE_BOARD =====
//  9 | 8 | 7
// -----------
//  6 | 5 | 4
// -----------
//  3 | 2 | 1


const double lines_DRAW_TIC_TAC_TOE_BOARD[][4] = {
  {0.0, 0.0, 0.0, 1000},

  // pionowa linia 1
  {-15.0, 20.0, LIFT_Z, 500},
  {-15.0, 20.0, DRAW_Z, 300},
  {-15.0, 80.0, DRAW_Z, 1000},
  {-15.0, 80.0, LIFT_Z, 300},

  // pionowa linia 2
  {15.0, 20.0, LIFT_Z, 500},
  {15.0, 20.0, DRAW_Z, 300},
  {15.0, 80.0, DRAW_Z, 1000},
  {15.0, 80.0, LIFT_Z, 300},

  // pozioma linia 1
  {-45.0, 40.0, LIFT_Z, 500},
  {-45.0, 40.0, DRAW_Z, 300},
  {45.0, 40.0, DRAW_Z, 1000},
  {45.0, 40.0, LIFT_Z, 300},

  // pozioma linia 2
  {-45.0, 60.0, LIFT_Z, 500},
  {-45.0, 60.0, DRAW_Z, 300},
  {45.0, 60.0, DRAW_Z, 1000},
  {45.0, 60.0, LIFT_Z, 300},

  {0.0, 0.0, 0.0, 1000}
};


double getFieldX(uint8_t field) {
  if (field == 1 || field == 4 || field == 7) return -30.0;
  if (field == 2 || field == 5 || field == 8) return 0.0;
  return 30.0;
}


double getFieldY(uint8_t field) {
  if (field == 1 || field == 2 || field == 3) return 30.0;
  if (field == 4 || field == 5 || field == 6) return 50.0;
  return 70.0;
}


void prepareX(uint8_t field) {
  double x = getFieldX(field);
  double y = getFieldY(field);
  double s = 8.0;

  runtimeLinesCount = 0;

  runtimeLines[runtimeLinesCount][0] = 0.0;
  runtimeLines[runtimeLinesCount][1] = 0.0;
  runtimeLines[runtimeLinesCount][2] = 0.0;
  runtimeLines[runtimeLinesCount][3] = 1000;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x - s;
  runtimeLines[runtimeLinesCount][1] = y - s;
  runtimeLines[runtimeLinesCount][2] = LIFT_Z;
  runtimeLines[runtimeLinesCount][3] = 500;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x - s;
  runtimeLines[runtimeLinesCount][1] = y - s;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x + s;
  runtimeLines[runtimeLinesCount][1] = y + s;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 500;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x + s;
  runtimeLines[runtimeLinesCount][1] = y + s;
  runtimeLines[runtimeLinesCount][2] = LIFT_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x + s;
  runtimeLines[runtimeLinesCount][1] = y - s;
  runtimeLines[runtimeLinesCount][2] = LIFT_Z;
  runtimeLines[runtimeLinesCount][3] = 500;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x + s;
  runtimeLines[runtimeLinesCount][1] = y - s;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x - s;
  runtimeLines[runtimeLinesCount][1] = y + s;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 500;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x - s;
  runtimeLines[runtimeLinesCount][1] = y + s;
  runtimeLines[runtimeLinesCount][2] = LIFT_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = 0.0;
  runtimeLines[runtimeLinesCount][1] = 0.0;
  runtimeLines[runtimeLinesCount][2] = 0.0;
  runtimeLines[runtimeLinesCount][3] = 1000;
  runtimeLinesCount++;

  activeLines = runtimeLines;
  activeLinesCount = runtimeLinesCount;
}


void prepareO(uint8_t field) {
  double x = getFieldX(field);
  double y = getFieldY(field);
  double s = 8.0;

  runtimeLinesCount = 0;

  runtimeLines[runtimeLinesCount][0] = 0.0;
  runtimeLines[runtimeLinesCount][1] = 0.0;
  runtimeLines[runtimeLinesCount][2] = 0.0;
  runtimeLines[runtimeLinesCount][3] = 1000;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x;
  runtimeLines[runtimeLinesCount][1] = y - s;
  runtimeLines[runtimeLinesCount][2] = LIFT_Z;
  runtimeLines[runtimeLinesCount][3] = 500;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x;
  runtimeLines[runtimeLinesCount][1] = y - s;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x + 6.0;
  runtimeLines[runtimeLinesCount][1] = y - 6.0;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x + s;
  runtimeLines[runtimeLinesCount][1] = y;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x + 6.0;
  runtimeLines[runtimeLinesCount][1] = y + 6.0;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x;
  runtimeLines[runtimeLinesCount][1] = y + s;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x - 6.0;
  runtimeLines[runtimeLinesCount][1] = y + 6.0;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x - s;
  runtimeLines[runtimeLinesCount][1] = y;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x - 6.0;
  runtimeLines[runtimeLinesCount][1] = y - 6.0;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x;
  runtimeLines[runtimeLinesCount][1] = y - s;
  runtimeLines[runtimeLinesCount][2] = DRAW_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = x;
  runtimeLines[runtimeLinesCount][1] = y - s;
  runtimeLines[runtimeLinesCount][2] = LIFT_Z;
  runtimeLines[runtimeLinesCount][3] = 300;
  runtimeLinesCount++;

  runtimeLines[runtimeLinesCount][0] = 0.0;
  runtimeLines[runtimeLinesCount][1] = 0.0;
  runtimeLines[runtimeLinesCount][2] = 0.0;
  runtimeLines[runtimeLinesCount][3] = 1000;
  runtimeLinesCount++;

  activeLines = runtimeLines;
  activeLinesCount = runtimeLinesCount;
}


void startDrawing() {
  commandStep = 0;
  started = false;
  ended = false;
  drawingActive = true;
  test = false;
}


void handleSerialCommand() {
  if (!Serial.available()) {
    return;
  }

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();

  if (cmd.length() == 0) {
    return;
  }

  if (drawingActive && !ended) {
    Serial.println("Rysowanie trwa. Poczekaj na zakonczenie.");
    return;
  }

  if (cmd == "B") {
    activeLines = lines_DRAW_TIC_TAC_TOE_BOARD;
    activeLinesCount = sizeof(lines_DRAW_TIC_TAC_TOE_BOARD) / sizeof(lines_DRAW_TIC_TAC_TOE_BOARD[0]);
    startDrawing();
    Serial.println("Start: plansza");
    return;
  }

  if (cmd == "XD") {
    activeLines = lines_DRAW_XD;
    activeLinesCount = sizeof(lines_DRAW_XD) / sizeof(lines_DRAW_XD[0]);
    startDrawing();
    Serial.println("Start: XD");
    return;
  }

  if (cmd == "H") {
    activeLines = lines_DRAW_HOUSE;
    activeLinesCount = sizeof(lines_DRAW_HOUSE) / sizeof(lines_DRAW_HOUSE[0]);
    startDrawing();
    Serial.println("Start: house");
    return;
  }

  if (cmd == "S") {
    activeLines = lines_DRAW_STAR;
    activeLinesCount = sizeof(lines_DRAW_STAR) / sizeof(lines_DRAW_STAR[0]);
    startDrawing();
    Serial.println("Start: star");
    return;
  }

  if (cmd == "C") {
    activeLines = lines_DRAW_CHCE_5;
    activeLinesCount = sizeof(lines_DRAW_CHCE_5) / sizeof(lines_DRAW_CHCE_5[0]);
    startDrawing();
    Serial.println("Start: chce 5");
    return;
  }

  if (cmd.charAt(0) == 'X') {
    uint8_t field = cmd.substring(1).toInt();

    if (field < 1 || field > 9) {
      Serial.println("Blad: pole X musi byc od 1 do 9");
      return;
    }

    prepareX(field);
    startDrawing();

    Serial.print("Start: X pole ");
    Serial.println(field);
    return;
  }

  if (cmd.charAt(0) == 'O') {
    uint8_t field = cmd.substring(1).toInt();

    if (field < 1 || field > 9) {
      Serial.println("Blad: pole O musi byc od 1 do 9");
      return;
    }

    prepareO(field);
    startDrawing();

    Serial.print("Start: O pole ");
    Serial.println(field);
    return;
  }

  Serial.println("Nieznana komenda. Uzyj: B, X1-X9, O1-O9, XD, H, S, C");
}


void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);

  pwm.begin();
  pwm.setPWMFreq(50); // 60 Hz servo freq, for model 50Hz

  Serial.println("Gotowe.");
  Serial.println("Komendy: B, X1-X9, O1-O9, XD, H, S, C");

  UpdatePosition(0, 45, 45);
  delay(5000);
}


void loop() {
  handleSerialCommand();

  // Position update - ramp
  J1Act = J1Tar.update();
  J2Act = J2Tar.update();
  J3Act = J3Tar.update();

  // Cartesian func
  CartesianMove(J1Act, J2Act, J3Act);

  // Test mode
  if (test) {
    static bool forward = true;
    static bool test_started = false;

    if (!test_started || J2Tar.isFinished()) {
      double T_Move = forward ? 50.0 : -50.0;
      forward = !forward;         
      uint16_t duration = 1000;  

      J1Tar.go(0.0, duration);   
      J2Tar.go(T_Move, duration); 
      J3Tar.go(-50.0, duration);   

      test_started = true;
    }

  } else {
    // Normal mode - moves from selected activeLines array
    if (drawingActive && !ended && activeLines != nullptr) {
      if (!started || J1Tar.isFinished()) {
        commandStep++;

        if (commandStep >= activeLinesCount) {
          ended = true;
          drawingActive = false;
          Serial.println("Rysowanie zakonczone. Podaj kolejna komende.");
          return;
        }

        double xMove = activeLines[commandStep][0];
        double yMove = activeLines[commandStep][1];
        double zMove = activeLines[commandStep][2];
        uint16_t duration = activeLines[commandStep][3] * 1;

        if (!(xMove == 0.0 && yMove == 0.0 && zMove == 0.0)) {
          xMove += DRAW_OFFSET_X;
          yMove += DRAW_OFFSET_Y;
        }

        J1Tar.go(xMove, duration);
        J2Tar.go(yMove, duration);
        J3Tar.go(zMove, duration);

        started = true;
      }
    }
  }
}


void CartesianMove(double X, double Y, double Z) {
  Y += Y_Rest;
  Z += Z_Rest;

  double J1 = atan(X / Y) * (180.0 / PI);
  double H = sqrt((Y * Y) + (X * X));
  double L = sqrt((H * H) + (Z * Z));
  double J3 = acos(((J2L * J2L) + (J3L * J3L) - (L * L)) / (2 * J2L * J3L)) * (180.0 / PI);
  double B = acos(((L * L) + (J2L * J2L) - (J3L * J3L)) / (2 * L * J2L)) * (180.0 / PI);
  double A = atan(Z / H) * (180.0 / PI);
  double J2 = B + A;

  UpdatePosition(J1, J2, J3);
}


void UpdatePosition(double J1, double J2, double J3) {
  
  // MG996R settings (individual)
  setServoAngle(J1_CHANNEL, 90 - J1 - ServoAngleMod);
  setServoAngle(J2_CHANNEL, 90 - J2);
  setServoAngle(J3_CHANNEL, J3 - J3_LegAngle);

/*
  Serial.print("J1: "); Serial.print(J1);
  Serial.print("  J2: "); Serial.print(J2);
  Serial.print("  J3: "); Serial.println(J3);
*/

}


void setServoAngle(uint8_t channel, double angle) {
  angle = constrain(angle, 0.0, 180.0);
  uint16_t pulse = map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
  pwm.setPWM(channel, 0, pulse);
}