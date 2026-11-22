#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

// 手势小车 · 车端
// 职责：收 ESP-NOW 指令 → 驱动 L298N 两路电机
// 引脚：ENA=5 IN1=22 IN2=21 / ENB=23 IN3=19 IN4=18（GND 必须与 ESP32 共地）
// 安全：上电先停车；超过 500ms 收不到包自动停车

// L298N pins
#define ENA 5
#define IN1 22
#define IN2 21

#define ENB 23
#define IN3 19
#define IN4 18

// LEDC PWM channels (Arduino-ESP32 2.0.x 旧版 API 用通道号)
#define PWM_CH_A 0
#define PWM_CH_B 1

// Motor PWM settings
const int pwmFreq = 1000;
const int pwmResolution = 8;

// ESP-NOW message
typedef struct struct_message {
    char command[10];
} struct_message;

struct_message incomingData;

// 失联保护：手柄每 100ms 发一包，超过 500ms 没收到就停车
unsigned long lastRecvMs = 0;
bool linkLost = false;
bool commandPending = false;                          // 有新指令等待执行
portMUX_TYPE receiveMux = portMUX_INITIALIZER_UNLOCKED; // 保护回调与主循环共享的数据

// ---------------- MOTOR CONTROL ----------------

void setMotorA(int speed) {
    ledcWrite(PWM_CH_A, speed);
}

void setMotorB(int speed) {
    ledcWrite(PWM_CH_B, speed);
}

void stopMotors() {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);

    setMotorA(0);
    setMotorB(0);
}

void moveCar(const char* cmd) {

    int speed = 220; // default speed


    if (strcmp(cmd, "LEFT") == 0) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);

        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);

        setMotorA(230);
        setMotorB(230);
    }

    else if (strcmp(cmd, "RIGHT") == 0) {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);

        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);

        setMotorA(230);
        setMotorB(230);
    }

    else if (strcmp(cmd, "FORWARD") == 0) {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);

        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);

        setMotorA(speed);
        setMotorB(speed);
    }

    else if (strcmp(cmd, "BACKWARD") == 0) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);

        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);

        setMotorA(speed);
        setMotorB(speed);
    }

    else {
        stopMotors();
    }
}

// ---------------- ESP-NOW CALLBACK ----------------

void OnDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
    if (len != sizeof(incomingData)) {
        return; // 长度不符合约定，不读取
    }

    portENTER_CRITICAL(&receiveMux);
    memcpy(&incomingData, data, sizeof(incomingData));
    incomingData.command[sizeof(incomingData.command) - 1] = '\0';
    lastRecvMs = millis();
    commandPending = true;
    portEXIT_CRITICAL(&receiveMux);
}

// ---------------- SETUP ----------------

void setup() {
    Serial.begin(115200);

    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    // LEDC 旧版 API（Arduino-ESP32 2.0.x）：先 setup 通道，再绑定引脚
    ledcSetup(PWM_CH_A, pwmFreq, pwmResolution);
    ledcAttachPin(ENA, PWM_CH_A);
    ledcSetup(PWM_CH_B, pwmFreq, pwmResolution);
    ledcAttachPin(ENB, PWM_CH_B);

    stopMotors();   // 上电先把电机输出关掉，等手柄指令

    WiFi.mode(WIFI_STA);

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW Init Failed");
        return;
    }

    esp_now_register_recv_cb(OnDataRecv);

    Serial.println("Receiver ready (L298N + ESP32 v3)!");
}

// ---------------- LOOP ----------------

void loop() {
    struct_message latest;
    unsigned long receivedAt;
    bool updated;

    // 把消息和时间一起取出来，避免读到写了一半的数据
    portENTER_CRITICAL(&receiveMux);
    latest = incomingData;
    receivedAt = lastRecvMs;
    updated = commandPending;
    commandPending = false;
    portEXIT_CRITICAL(&receiveMux);

    if (updated) {
        linkLost = false;
    }

    // 先判过期，再执行新指令
    if (millis() - receivedAt >= 500) {
        if (!linkLost) {
            stopMotors();
            linkLost = true;
            Serial.println("Signal lost: STOP");
        }
    } else if (updated) {
        moveCar(latest.command);
        Serial.print("Commands Received: ");
        Serial.println(latest.command);
    }

    delay(5);
}