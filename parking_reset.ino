#include <Adafruit_MCP3008.h>
#include <Servo.h>

// --- ハードウェア定義 ---
Adafruit_MCP3008 adc;
Servo servoL;
Servo servoR;
Servo arm; 
const int PIN_MOTOR_L = 5;
const int PIN_MOTOR_R = 4;

// --- 追加: 空車判定用 ---
const int PIN_IR_FRONT = A5;
const int EMPTY_THRESHOLD = 400;

// --- 調整用パラメータ ---
int baseSpeedL = 143; 
int baseSpeedR = 34;  

float Kp_align = 0.10;
float Kp = 0.04; 
float Ki = 0.01; 
int CROSS_THRESHOLD = 3000; 

int v[6] = {0, 0, 0, 0, 0, 0}; 
long integral = 0;             

void setup() {
  Serial.begin(9600);
  adc.begin();
  
  servoL.attach(PIN_MOTOR_L);
  servoR.attach(PIN_MOTOR_R);
  arm.attach(8);
  arm.write(90);
  
  servoL.write(93);
  servoR.write(91);
  delay(2000); 
}

// ==========================================
// レイヤ1: ハードウェア抽象化 (HAL)
// ==========================================
void readLineSensors() {
  for (int i = 0; i < 6; i++) {
    v[i] = adc.readADC(i);
  }
}

void setMotors(int valL, int valR) {
  if(valL > 180) valL = 180;
  if(valL < 0)   valL = 0;
  if(valR > 180) valR = 180;
  if(valR < 0)   valR = 0;
  servoL.write(valL);
  servoR.write(valR);
}

// ==========================================
// レイヤ2: 制御ロジック
// ==========================================
int calculateError() {
  return (-3 * v[0]) + (-2 * v[1]) + (-1 * v[2]) + ( 1 * v[3]) + ( 2 * v[4]) + ( 3 * v[5]);
}

void traceLinePI() {
  int error = calculateError();
  integral += error;
  if(integral > 1000) integral = 1000;
  else if(integral < -1000) integral = -1000;
  
  int turn = (error * Kp) + (integral * Ki);
  setMotors(baseSpeedL + turn, baseSpeedR + turn);
}

// 【安定版】バグを排除したシンプルで確実な信地旋回
void alignToLine() {
  Serial.println("Start Alignment...");
  while (true) {
    readLineSensors();
    int error = calculateError();
    
    if (abs(error) < 5) {
      setMotors(93, 91);
      Serial.println("Alignment Complete!");
      break; 
    }
    
    int turnSpeed = error * Kp_align;
    if (turnSpeed > 30) turnSpeed = 30;
    if (turnSpeed < -30) turnSpeed = -30;
    
    setMotors(93 + turnSpeed, 91 + turnSpeed);
    delay(20);
  }
}

// 【センサー駆動版】時間ではなくラインを見つけるまで回る（再現性100%）
void turn90Right() {
  setMotors(150, 150); 
  delay(300); // 最初の線を抜ける
  
  while (true) {
    readLineSensors();
    if (v[2] > 500 || v[3] > 500) break;
    delay(10);
  }
  
  setMotors(93, 91);
  delay(200);
}

// 【センサー駆動版】180度旋回（Step 2用）
void turn180() {
  setMotors(150, 150); 
  // 90度（横）のラインを無視して通り過ぎるため、長めに無条件で回る
  delay(800); 
  
  // 後ろのラインを見つけるまで回り続ける
  while (true) {
    readLineSensors();
    if (v[2] > 500 || v[3] > 500) break;
    delay(10);
  }
  
  setMotors(93, 91);
  delay(200);
}

// 空車判定関数（Step 2用）
bool isEmptySpot() {
  int val = analogRead(PIN_IR_FRONT);
  Serial.print("Front IR: ");
  Serial.println(val);
  return (val < EMPTY_THRESHOLD);
}

// ==========================================
// レイヤ3: 意思決定レイヤ
// ==========================================
bool isCrossroad() {
  int sum = 0;
  for (int i = 0; i < 6; i++) {
    sum += v[i];
  }
  // 曲線での誤検知を防ぐ確実な条件
  if (sum > CROSS_THRESHOLD && v[0] > 600 && v[5] > 600) {
    return true;
  }
  return false;
}

// ==========================================
// レイヤ4: メインループ (Step 1 テスト用)
// ==========================================
void loop() {
  readLineSensors();

  // 【Step1 テスト】ライントレース -> 交差点検知 -> 90度右旋回 -> 姿勢補正 -> 停止
  if (isCrossroad()) {
    setMotors(93, 91);
    delay(500); // 安定待ち
    Serial.println("Crossroad Detected! Turning Right...");
    
    turn90Right();
    setMotors(93, 91);
    delay(500); // 安定待ち
    
    alignToLine();
    
    Serial.println("Test 1 (Turn & Align) Complete.");
    // ▲▲▲ Step 1 はここまで ▲▲▲
    
    // ▼▼▼ Step 2: 空車判定とバック駐車（テスト時はここのコメントアウトを消す） ▼▼▼
    /*
    Serial.println(">>> CHECKING SPOT <<<");
    setMotors(93, 91);
    delay(2000); // 【区切り】動作確認用に2秒停止

    if (isEmptySpot()) {
      Serial.println("Spot is EMPTY! Starting Parking Sequence...");
      int spotVal = analogRead(PIN_IR_FRONT);
      
      // 180度旋回
      Serial.println(">>> TURNING 180 <<<");
      setMotors(93, 91);
      delay(2000); // 【区切り】動作確認用に2秒停止
      
      turn180();
      setMotors(93, 91);
      delay(500);
      alignToLine();
      
      Serial.println(">>> READY TO BACK UP <<<");
      setMotors(93, 91);
      delay(2000); // 【区切り】動作確認用に2秒停止
      
      // バック計算
      float D = 0.00224 * spotVal * spotVal - 2.2585 * spotVal + 654.5;
      float targetDistance = D - 190.0; 
      int backTimeMs = targetDistance * 10.0; 
      if (backTimeMs < 0) backTimeMs = 0;
      
      Serial.print("Target Dist: "); Serial.println(targetDistance);
      Serial.print("Back Time: "); Serial.println(backTimeMs);
      
      Serial.println(">>> REVERSING <<<");
      setMotors(30, 140); // バック出力
      delay(backTimeMs);
      
      Serial.println(">>> PARKING COMPLETE! <<<");
      
      
      // ▼▼▼ Step 3: 駐車枠からの脱出とコース復帰（テスト時はここの /* と下部の */ を消す） ▼▼▼
      /*
      Serial.println(">>> WAITING 3 SECONDS... <<<");
      setMotors(93, 91);
      delay(3000); // 駐車完了のアピール時間
      
      Serial.println(">>> LEAVING SPOT (MOVING FORWARD) <<<");
      setMotors(baseSpeedL, baseSpeedR); // 前進して交差点を探す
      
      // 交差点(メインライン)を見つけるまで前進し続ける
      while (isCrossroad() == false) {
        delay(10);
      }
      
      setMotors(93, 91);
      delay(2000); // 【区切り】動作確認用に2秒停止
      Serial.println(">>> BACK ON MAIN LINE. TURNING RIGHT TO RESUME <<<");
      
      // 右枠にバック駐車した状態から前進してきたため、今はメインラインに対して「左」を向いています。
      // 元の進行方向を向くには「右」に90度旋回します。
      turn90Right();
      setMotors(93, 91);
      delay(500);
      
      alignToLine();
      
      Serial.println(">>> READY TO RESUME TRACE <<<");
      setMotors(93, 91);
      delay(2000); // 【区切り】動作確認用に2秒停止
      
      // 旋回直後に今いる交差点を再び誤検知しないよう、少しだけ強制前進（不感時間）
      setMotors(baseSpeedL, baseSpeedR);
      delay(300);
      
      Serial.println(">>> STEP 3 COMPLETE. RESUMING TRACE! <<<");
      */
      // ▲▲▲ Step 3 はここまで ▲▲▲
      

    } else {
      Serial.println("Spot is FULL.");
    }
    */
    // ▲▲▲ Step 2 はここまで ▲▲▲
    
    // 【注意】Step 3 をテストしてライントレースに復帰させたい場合は、
    // 以下の3行をコメントアウトするか消去してください。
    Serial.println("All Tests Complete. Stopping.");
    setMotors(93, 91);
    while (true) { delay(100); } // テスト終了で永遠に停止
  } else {
    traceLinePI();
  }
  
  delay(10);
}
