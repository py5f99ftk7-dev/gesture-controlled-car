#include <Arduino.h>
#include <Wire.h>
#include <MPU6500_WE.h>
#include <esp_now.h>
#include <WiFi.h>

// 手势小车 · 手柄端
// 职责：读六轴数据 → 判断姿态 → ESP-NOW 发指令，每 100ms 一包
// 判断顺序：ax>3.0 LEFT / ax<-3.0 RIGHT / ay>5.0 BACKWARD / ay<-5.0 FORWARD / 否则 STOP
// 单位：加速度 m/s²，角速度 rad/s；判定后对最近 5 次结果投票

MPU6500_WE mpu(0x68);

typedef struct struct_message
{
    char command[10];
} struct_message;

struct_message myData;
uint8_t receiverMAC[] = {0x64, 0x89, 0x14, 0x46, 0xD2, 0xE8};
const float gyroThreshold = 0.6; // rad/s，历史值：左右已改用倾斜判断，OG 现在只打印不参与判断
const float accelYThreshold = 5.0;
const float accelXThreshold = 3.0; // 左右倾斜触发门槛
const float gravityAlpha = 0.02;
float gravityX = 0.0;
float gravityY = 0.0;
float gravityZ = 0.0;

const int commandHistorySize = 5;
int commandHistory[commandHistorySize] = {0};
int historyIndex = 0;

enum GestureCommand
{
    CMD_STOP = 0,
    CMD_FORWARD,
    CMD_BACKWARD,
    CMD_RIGHT,
    CMD_LEFT,
};

const char *commandNames[] = {"STOP", "FORWARD", "BACKWARD", "RIGHT", "LEFT"};

void OnSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    Serial.print("Message Sent Status: ");
    Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

void setup()
{
    Serial.begin(115200);
    WiFi.mode(WIFI_STA);
    Wire.begin(21, 22);
    if (!mpu.init())
    {
        Serial.println("Failed to initialize MPU6500");
        // 检查两个可用地址，并读取芯片身份寄存器，定位初始化失败的原因。
        Serial.println("--- MPU6500 diagnostic ---");
        Serial.printf("I2C pins: SDA=%u, SCL=%u; levels: SDA=%d, SCL=%d\n",
                      SDA, SCL, digitalRead(SDA), digitalRead(SCL));
        for (uint8_t address = 0x68; address <= 0x69; ++address)
        {
            Wire.beginTransmission(address);
            uint8_t probeStatus = Wire.endTransmission();
            Serial.printf("Probe 0x%02X: result=%u (0=ACK)\n", address, probeStatus);
            if (probeStatus != 0)
            {
                continue;
            }

            Wire.beginTransmission(address);
            Wire.write(MPU6500_WE::REGISTER_WHO_AM_I);
            uint8_t registerStatus = Wire.endTransmission(true);
            if (registerStatus != 0)
            {
                Serial.printf("WHO_AM_I register selection failed: %u\n", registerStatus);
                continue;
            }

            if (Wire.requestFrom(address, (uint8_t)1) == 1)
            {
                Serial.printf("WHO_AM_I at 0x%02X: 0x%02X (MPU6500 expects 0x70)\n",
                              address, Wire.read());
            }
            else
            {
                Serial.println("WHO_AM_I read failed: no data returned");
            }
        }
        Serial.println("--- diagnostic complete ---");
        while (true)
        {
            delay(10);
        }
    }
    mpu.setAccRange(MPU6500_ACC_RANGE_2G);
    mpu.setGyrRange(MPU6500_GYRO_RANGE_500);
    mpu.enableGyrDLPF();
    mpu.setGyrDLPF(MPU6500_DLPF_0);
    mpu.enableAccDLPF(true);
    mpu.setAccDLPF(MPU6500_DLPF_0);
    mpu.setSampleRateDivider(0);
    Serial.printf("MPU6500 ready, WHO_AM_I=0x%02X\n", mpu.whoAmI());

    if (esp_now_init() != ESP_OK)
    {
        Serial.println("Error initializing ESP-NOW");
        return;
    }
    esp_now_register_send_cb(OnSent);
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, receiverMAC, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    if (esp_now_add_peer(&peerInfo) != ESP_OK)
    {
        Serial.println("Failed to add peer");
        return;
    }
}
void loop()
{
    xyzFloat acceleration = mpu.getGValues();
    xyzFloat angularVelocity = mpu.getGyrValues();

    // 驱动返回 g 和度/秒，手势算法使用 m/s² 和弧度/秒。
    float ax = acceleration.x * 9.80665f;
    float ay = acceleration.y * 9.80665f;
    float az = acceleration.z * 9.80665f;
    float gx = angularVelocity.x * DEG_TO_RAD;
    float gy = angularVelocity.y * DEG_TO_RAD;
    float gz = angularVelocity.z * DEG_TO_RAD;

    gravityX = gravityX * (1.0 - gravityAlpha) + ax * gravityAlpha;
    gravityY = gravityY * (1.0 - gravityAlpha) + ay * gravityAlpha;
    gravityZ = gravityZ * (1.0 - gravityAlpha) + az * gravityAlpha;

    float gNorm = sqrt(gravityX * gravityX + gravityY * gravityY + gravityZ * gravityZ);
    float gxDeg = gx * 180.0 / PI;
    float gyDeg = gy * 180.0 / PI;
    float gzDeg = gz * 180.0 / PI;

    float omegaGravity = 0.0;
    if (gNorm > 0.1f)
    {
        omegaGravity = (gx * gravityX + gy * gravityY + gz * gravityZ) / gNorm;
    }

    int currentCmd;
    if (ax > accelXThreshold)
    {
        currentCmd = CMD_LEFT;
    }
    else if (ax < -accelXThreshold)
    {
        currentCmd = CMD_RIGHT;
    }
    else if (ay > accelYThreshold)
    {
        currentCmd = CMD_BACKWARD;
    }
    else if (ay < -accelYThreshold)
    {
        currentCmd = CMD_FORWARD;
    }
    else
    {
        currentCmd = CMD_STOP;
    }

    commandHistory[historyIndex] = currentCmd;
    historyIndex = (historyIndex + 1) % commandHistorySize;

    int counts[5] = {0};
    for (int i = 0; i < commandHistorySize; ++i)
    {
        int cmd = commandHistory[i];
        if (cmd >= 0 && cmd <= CMD_LEFT)
        {
            counts[cmd]++;
        }
    }

    int popularCmd = 0;
    int popularCount = counts[0];
    for (int i = 1; i <= CMD_LEFT; ++i)
    {
        if (counts[i] > popularCount)
        {
            popularCount = counts[i];
            popularCmd = i;
        }
    }

    strcpy(myData.command, commandNames[popularCmd]);
    esp_now_send(receiverMAC, (uint8_t *)&myData, sizeof(myData));

    float omegaGravityDeg = omegaGravity * 180.0 / PI;
    Serial.print("AX:");
    Serial.print(ax, 2);
    Serial.print(" AY:");
    Serial.print(ay, 2);
    Serial.print(" GZ:");
    Serial.print(gzDeg, 1);
    Serial.print("d/s OG:");
    Serial.print(omegaGravityDeg, 1);
    Serial.print("d/s | Raw:");
    Serial.print(commandNames[currentCmd]);
    Serial.print(" | Vote:");
    Serial.print(commandNames[popularCmd]);
    Serial.print(" | Cmd:");
    Serial.println(myData.command);

    delay(100);
}
