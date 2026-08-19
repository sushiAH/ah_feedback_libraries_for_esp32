/**
 * @file esp32_s3_test.cpp
 * @brief feedbackデータをpcに送信する
 */

#include <Adafruit_BNO055.h>
#include <Arduino.h>
#include <ah_encoder_esp32.h>
#include <stdint.h>

#include "Adafruit_VL53L0X.h"

#define TCA_ADDR 0x70


SemaphoreHandle_t xI2CMutex;

/**
 * @class SensorData
 * @brief 送信するパケット
 */
//attribute is unpadding 
struct __attribute__((packed)) SensorData {
    uint8_t packet_header = 0xAA;
    uint32_t timestamp_millis = 0;

    float q_w = 0;
    float q_x = 0;
    float q_y = 0;
    float q_z = 0;

    float ang_x_vel = 0;
    float ang_y_vel = 0;
    float ang_z_vel = 0;

    float enc_x_vel = 0;
    float enc_y_vel = 0;

    uint8_t checksum = 0;
};

static bool bno055_read_len(uint8_t reg, uint8_t *buf, uint8_t len)
{
    Wire.beginTransmission(0x29);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    uint8_t read_len = Wire.requestFrom((uint8_t)0x29, len);
    if (read_len != len) {
        return false;
    }

    for (uint8_t i = 0; i < len; i++) {
        buf[i] = Wire.read();
    }
    return true;
}

static bool read_bno055_burst(struct SensorData *pkt)
{
    uint8_t quat_buf[8];
    uint8_t gyro_buf[6];

    float quat_gain = 16384.0f;
    float gyro_gain = 16.0f;

    if (!bno055_read_len(0x20, quat_buf, 8)) {
        return false;
    }

    pkt->q_w = ((int16_t)((quat_buf[1] << 8) | quat_buf[0]) / quat_gain);
    pkt->q_x = ((int16_t)((quat_buf[3] << 8) | quat_buf[2]) / quat_gain);
    pkt->q_y = ((int16_t)((quat_buf[5] << 8) | quat_buf[4]) / quat_gain);
    pkt->q_z = ((int16_t)((quat_buf[7] << 8) | quat_buf[6]) / quat_gain);

    if (!bno055_read_len(0x14,gyro_buf,6)){
        return false;
    }

    pkt->ang_x_vel = (((int16_t)((gyro_buf[1] << 8)  | gyro_buf[0]) /  gyro_gain) * DEG_TO_RAD);
    pkt->ang_y_vel = (((int16_t)((gyro_buf[3] << 8) | gyro_buf[2]) / gyro_gain) * DEG_TO_RAD);
    pkt->ang_z_vel = (((int16_t)((gyro_buf[5] << 8) | gyro_buf[4]) / gyro_gain) * DEG_TO_RAD);

    if(abs(pkt->ang_z_vel)<0.005f){
        pkt->ang_z_vel = 0.0f;
    }

    return true;
}

/**
 * @brief 排他的論理和チェックサム計算
 *
 * @param pkt SensorData pointer
 * @return チェックサム値
 */
static uint8_t calc_checksum(const struct SensorData *pkt)
{
    /**
     * @brief
     * 構造体をバイト列に変換、最初のメモリアドレスを受け取る。__attribute__(packed)されているから
     * アドレスは連続している
     */
    uint8_t sum = 0;
    const uint8_t *p = (const uint8_t *)&pkt->packet_header;
    size_t data_len = sizeof(SensorData) - 1;
    for (size_t i = 0; i < data_len; i++) {
        sum ^= p[i];
    }
    return sum;
}

static int select_i2c_channel(uint8_t channel)
{
    Wire.beginTransmission(TCA_ADDR);
    Wire.write(1 << channel);
    byte error = Wire.endTransmission();
    return error;
}


/**
 * @brief feedbackデータを送信するfreertos_task
 *
 * @param pointer
 */
static void send_feedback(void *pvParameters)
{
    SensorData packet;
    Adafruit_BNO055 bno;
    encoder enc_x;
    encoder enc_y;

    const int send_period = 10;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(send_period);

    // initialize i2c_wire
    Wire.begin(18, 17);
    Wire.setClock(1000000);
    Wire.setTimeOut(10);

    // initialize encoder
    init_enc(0, 9, 10, 2048,&enc_x);
    init_enc(1, 6, 7, 2048,&enc_y);

    // initalize bno055
    xSemaphoreTake(xI2CMutex, portMAX_DELAY);
    select_i2c_channel(1);
    //if adr is connected to 3.3V, address is 0x29
    //55 is sensor id 
    bno = Adafruit_BNO055(55, 0x29, &Wire);
    //imuplus mode is 6axis 
    if (!bno.begin(OPERATION_MODE_IMUPLUS)) {
        while (1) {
            Serial.println("初期化失敗");
        }
    }
    delay(1000);
    bno.setExtCrystalUse(true);
    xSemaphoreGive(xI2CMutex);

    // main loop
    while (1) {
        packet.timestamp_millis = millis();

        // store gyro scope
        if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            select_i2c_channel(1);
            if (read_bno055_burst(&packet))
                ;
            xSemaphoreGive(xI2CMutex);
        }

        // store encoder_velocity
        update_enc(&enc_x);
        update_enc(&enc_y);
        packet.enc_x_vel = enc_x.vel;
        packet.enc_y_vel = enc_y.vel;

        // send to pc
        packet.checksum = calc_checksum(&packet);
        Serial.write((uint8_t *)&packet, sizeof(SensorData));

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void setup()
{
    // serial_speed is 10mbps
    Serial.begin(10000000);
    xI2CMutex = xSemaphoreCreateMutex();


    xTaskCreate(send_feedback, // タスク関数
                "feedback",    // タスク名
                4096,          // スタックサイズ
                NULL,
                5,     // 優先度
                NULL); // タスクハンドル

}

void loop()
{

    vTaskDelete(NULL);

}
