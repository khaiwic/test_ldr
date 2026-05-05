#include <Arduino.h>

#define freq 20000
#define resolution 10
#define channela 0
#define channelb 1
const int pwma  = 0;
const int ina_1 = 0;
const int ina_2 = 0;
const int pwmb = 0;
const int inb_1 = 0;
const int inb_2 = 0;
//line
int Kp_line = 0;
int Ki_line = 0;
int Kd_line = 0;
int err_pre_line = 0;
int sum_error_line = 0;

//encoder PI
int Kp_ec_a = 0;
int Ki_ec_a = 0;
int err_pre_ec_a = 0;
int sum_error_ec_a = 0;

int Kp_ec_b = 0;
int Ki_ec_b = 0;
int err_pre_ec_b = 0;
int sum_error_ec_b = 0;

volatile int encoder_val_a = 0;
volatile int encoder_val_b = 0;

const int encodera = 0;
const int encoderb = 0;
const int encoderc = 0;
const int encoderd = 0;

volatile float global_error = 0.0;
volatile bool is_lost_line = false;

const int s[7] = {10, 11, 12, 13, 14, 15, 16};
int values[7];
int weight[7] = {-3, -2, -1, 0, 1, 2, 3};
const int threshold = 500;

void controlmotor(long speedA, long speedB) {
  // Lấy trị tuyệt đối của tốc độ để nạp vào PWM
  int pwmA_val = abs(speedA);
  int pwmB_val = abs(speedB);

  if(speedA >= 0 && speedB >= 0) { // Tiến
    digitalWrite(ina_1, HIGH); digitalWrite(ina_2, LOW);
    digitalWrite(inb_1, HIGH); digitalWrite(inb_2, LOW);
  }
  else if(speedA <= 0 && speedB <= 0) { // Lùi
    digitalWrite(ina_1, LOW); digitalWrite(ina_2, HIGH);
    digitalWrite(inb_1, LOW); digitalWrite(inb_2, HIGH);
  }
  else if(speedA > 0 && speedB < 0) { // Xoay phải
    digitalWrite(ina_1, HIGH); digitalWrite(ina_2, LOW);
    digitalWrite(inb_1, LOW); digitalWrite(inb_2, HIGH);
  }
  else if(speedA < 0 && speedB > 0) { // Xoay trái
    digitalWrite(ina_1, LOW); digitalWrite(ina_2, HIGH);
    digitalWrite(inb_1, HIGH); digitalWrite(inb_2, LOW);
  }

  // Luôn xuất xung dương cho hàm ledcWrite
  ledcWrite(pwma, pwmA_val);
  ledcWrite(pwmb, pwmB_val);
}
void task(void* parameter) {
  TickType_t xLastWakeTime;
  const TickType_t xFrequency = 10 / portTICK_PERIOD_MS; // Chu kỳ 10ms (100Hz)
  xLastWakeTime = xTaskGetTickCount();

  for(;;) {
    if (is_lost_line) {
      controlmotor(0, 0); // Nếu mất line thì dừng xe ngay lập tức
    } 
    else {
      // Đọc Error từ biến toàn cục
      float current_error = global_error;

      float P = Kp_line * current_error;
      sum_error_line += current_error;
      float I = Ki_line * sum_error_line;
      float D = Kd_line * (current_error - err_pre_line);
      err_pre_line = current_error;
      long O_line = (long)P + I + D;
      
      float base_speed = 20.0; 
      float target_speed_a = base_speed + O_line; // Bánh trái
      float target_speed_b = base_speed - O_line; // Bánh phải

      static int pre_encoder_val_a = 0;
      static int pre_encoder_val_b = 0;

      int curr_acctual_a = encoder_val_a - pre_encoder_val_a;
      int curr_acctual_b = encoder_val_b - pre_encoder_val_b;

      pre_encoder_val_a = encoder_val_a;
      pre_encoder_val_b = encoder_val_b;
      //banh A
      float err_ec_a = target_speed_a - curr_acctual_a;
      float P_ec_a = Kp_ec_a * err_ec_a;
      sum_error_ec_a += err_ec_a;
      float I_ec_a = Ki_ec_a * sum_error_ec_a;
      
      long output_1 = (long) P_ec_a + I_ec_a;
      //banh B
      float err_ec_b = target_speed_b - curr_acctual_b;
      float P_ec_b = Kp_ec_b * err_ec_b;
      sum_error_ec_b += err_ec_b;
      float I_ec_b = Ki_ec_b * sum_error_ec_b;
      
      long output_2 = (long) P_ec_b + I_ec_b;

      static long current_pwm_a = 0;
      static long current_pwm_b = 0;
      
      current_pwm_a += output_1;
      current_pwm_b += output_2;

      current_pwm_a = constrain(current_pwm_a, -1023, 1023);
      current_pwm_b = constrain(current_pwm_b, -1023, 1023);

      controlmotor(current_pwm_a, current_pwm_b);
    }

    // Đảm bảo Task chạy đúng 10ms/lần cực kỳ ổn định
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}
void IRAM_ATTR read_a(){
  int a = digitalRead(encodera);
  int b = digitalRead(encoderb);
  if((a == HIGH) != (b == LOW)){
    encoder_val_a++;
  }
  else{
    encoder_val_a--;
  }
}
void IRAM_ATTR read_b(){
  int a = digitalRead(encoderc);
  int b = digitalRead(encoderd);
  if((a == HIGH) != (b == LOW)){
    encoder_val_b--;
  }
  else{
    encoder_val_b++;
  }
}
float read_sensor() {
  float sumweight = 0;
  int act = 0;
  int bitmask = 0b0000000;
  for(int i = 0; i < 7; i++){
    values[i] = analogRead(s[i]);
    int isBlack = (values[i] > threshold) ? 1 : 0;
    bitmask |= (isBlack << (6 - i));
    sumweight += weight[i] * isBlack;
    act += isBlack;
  }
  if(act == 0){
    is_lost_line = true;
    return 0.0; 
  }
  else if(bitmask == 0b0001000) return 0.0;
  else if(bitmask == 0b0111110) return 3.0;
  else {
    is_lost_line = false;
    return sumweight / act; 
  }
}
void setup(){
  Serial.begin(115200);
  Serial.print("Khoi dong he thong"); delay(3000);
  for(int i = 0; i < 7; i++) pinMode(s[i], INPUT);
  Serial.println("Khoi dong xong cam bien"); delay(1000);
  pinMode(ina_1, OUTPUT);
  pinMode(ina_2, OUTPUT);
  pinMode(inb_1, OUTPUT);
  pinMode(inb_2, OUTPUT);
  ledcSetup(channela, freq, resolution);
  ledcAttachPin(pwma, channela);
  ledcSetup(channelb, freq, resolution);
  ledcAttachPin(pwmb, channelb);
  Serial.println("khoi dong xong tb6612"); delay(1000);
  pinMode(encodera, INPUT_PULLUP);
  pinMode(encoderb, INPUT_PULLUP);
  pinMode(encoderc, INPUT_PULLUP);
  pinMode(encoderd, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encodera), &read_a, RISING);
  attachInterrupt(digitalPinToInterrupt(encoderc), &read_b, RISING);  
  Serial.println("Khoi dong xong encoder");
  delay(1000);
  xTaskCreatePinnedToCore(
    task,
    "pid",
    9024,
    NULL, 
    1, 
    NULL,
    1
  );
  
}
void loop(){
  global_error = read_sensor();
  
  delay(1);
}