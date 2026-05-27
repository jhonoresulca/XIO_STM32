// ============================================================
//  Proyecto: Detección Parkinson
//  Plataforma: Seeed Studio XIAO ESP32-S3
//  Cambios vs DevKit:
//  - BluetoothSerial → BLE UART (S3 no tiene Bluetooth Clásico)
//  - Wire.begin() → Wire.begin(5, 6)  [SDA=GPIO5, SCL=GPIO6]
//  - PIN_LED 4 → PIN_LED 21           [LED integrado del XIAO]
// ============================================================

#include <EloquentTinyML.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include "model_caidas.h"
#include <Arduino.h>

// --- BLE reemplaza BluetoothSerial ---
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// UUIDs del servicio UART por BLE (Nordic UART Service)
#define SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_UUID_RX  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_UUID_TX  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLEServer*         pServer           = nullptr;
BLECharacteristic* pTxCharacteristic = nullptr;
bool               bleConectado      = false;
String             bleRxBuffer       = "";

// Callback de conexión BLE
class ConexionCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* srv) override {
        bleConectado = true;
    }
    void onDisconnect(BLEServer* srv) override {
        bleConectado = false;
        srv->startAdvertising(); // Permite reconexión automática
    }
};

// Callback de recepción BLE
class RxCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pChar) override {
        bleRxBuffer = pChar->getValue().c_str();
    }
};

// Enviar texto por BLE (equivalente a SerialBT.print)
void SerialBT_print(const char* msg) {
    if (bleConectado && pTxCharacteristic) {
        pTxCharacteristic->setValue((uint8_t*)msg, strlen(msg));
        pTxCharacteristic->notify();
        delay(10);
    }
}

// --- Variables globales de la sesión ---
int   repeticiones_objetivo = 15;
int   nivel_dificultad      = 1; // 1 = normal, 2 = alto
int   errores_consecutivos  = 0;
bool  mov_incorrecto        = false;
float prediccion;

void adaptarTerapia(float calidad, float fatiga, bool movimiento_incorrecto);

// --- Configuración ---
#define NUM_INPUTS        600
#define NUM_OUTPUTS       2
#define TENSOR_ARENA_SIZE 8*1024 // 8KB para mayor estabilidad en la inferencia
#define PIN_LED           21     // LED integrado del XIAO ESP32-S3

Eloquent::TinyML::TfLite<NUM_INPUTS, NUM_OUTPUTS, TENSOR_ARENA_SIZE> ml;
Adafruit_MPU6050 mpu;

float input_buffer[600];
int   sample_count    = 0;
bool  emergenciaActiva = false; // Controla si el LED debe parpadear

void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED, OUTPUT);
//wifi  wifiiiiiiiiiiiiiiiiiiiiiiiiiii-1
    // I2C con pines del XIAO ESP32-S3
    Wire.begin(5, 6); // SDA=GPIO5, SCL=GPIO6
    // I2C con pines del XIAO ESP32-C3
    //Wire.begin(6, 7); // SDA=GPIO5, SCL=GPIO6
    if (!mpu.begin()) {
        Serial.println("❌ Error: MPU6050 no detectado");
        while (1);
    }

    // Cargar modelo
    if (!ml.begin(model_data)) {
        Serial.println("❌ Fallo al cargar TFLite");
        while (1);
    }

    // Inicializar BLE
    BLEDevice::init("ESP32_VScode_XIO");
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ConexionCallbacks());

    BLEService* pService = pServer->createService(SERVICE_UUID);

    pTxCharacteristic = pService->createCharacteristic(
        CHAR_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
    pTxCharacteristic->addDescriptor(new BLE2902());

    BLECharacteristic* pRxChar = pService->createCharacteristic(
        CHAR_UUID_RX, BLECharacteristic::PROPERTY_WRITE);
    pRxChar->setCallbacks(new RxCallbacks());

    pService->start();
    pServer->getAdvertising()->start();

    Serial.println("✅ ¡SISTEMA LISTO! Busca 'ESP32_VScode' en tu app BLE.");
}

void loop() {

    // float fuerza = leerFSR(); // Lee fuerza desde sensor FSR

    // --- Lógica de parpadeo rápido (sin delay) ---
    if (emergenciaActiva) {
        // Parpadea cada 100ms (10 veces por segundo)
        digitalWrite(PIN_LED, (millis() / 100) % 2);
    } else {
        digitalWrite(PIN_LED, LOW); // LED apagado si todo está bien
    }

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    // Llenar buffer de 600 posiciones (100 muestras x 6 ejes)
    if (sample_count < 100) {
        int i = sample_count * 6;
        input_buffer[i + 0] = a.acceleration.x / 20.0;
        input_buffer[i + 1] = a.acceleration.y / 20.0;
        input_buffer[i + 2] = a.acceleration.z / 20.0;
        input_buffer[i + 3] = g.gyro.x / 500.0;
        input_buffer[i + 4] = g.gyro.y / 500.0;
        input_buffer[i + 5] = g.gyro.z / 500.0;
        sample_count++;
    }

    // Realizar predicción al completar la ventana
    if (sample_count >= 100) {
        prediccion = ml.predict(input_buffer);

        // Normal > 0.5 | Parkinson < 0.5
        if (prediccion < 0.5) {
            Serial.println("🚨 ¡PARKINSON DETECTADO!");
            SerialBT_print("🚨 ¡PARKINSON DETECTADO!");
            mov_incorrecto  = true;
            emergenciaActiva = true; // Activa el LED parpadeante
        } else {
            Serial.println("🟢 ESTADO NORMAL");
            SerialBT_print("🟢 ESTADO NORMAL");
            mov_incorrecto  = false;
            emergenciaActiva = false; // Detiene el LED
        }

        sample_count = 0; // Reiniciar para capturar nuevos datos
    }

    // Si recibes algo desde la app del celular
    if (bleRxBuffer.length() > 0) {
        Serial.printf("Recibido desde celular: %s\n", bleRxBuffer.c_str());
        bleRxBuffer = "";
    }

    adaptarTerapia(prediccion, 0.1, mov_incorrecto);

    delay(100); // 10Hz
}

// ===== FUNCIONES =====

// Lee sensor de fuerza (FSR)
float leerFSR() {
    int adc = analogRead(1);  // A0 / GPIO1 en XIAO ESP32-S3
    return adc / 4095.0;      // ADC 12 bits (0-4095)
}

void adaptarTerapia(float calidad, float fatiga, bool movimiento_incorrecto) {
    if (movimiento_incorrecto) {
        errores_consecutivos++;
        Serial.println(".............");
        if (errores_consecutivos == 2) {
            // vibrar();
            Serial.println("Error repetido: Cambiando ejercicio o dando descanso");
        }
        else if (errores_consecutivos > 2) errores_consecutivos = 0;
        mov_incorrecto = false;
    } else {
        // errores_consecutivos = 0;
    }

    if (fatiga > 0.7) {
        repeticiones_objetivo = 10;
        Serial.println("Fatiga detectada: Reduciendo objetivo a 10 repeticiones");
        delay(200);
    }

    if (calidad > 0.85 && fatiga < 0.3) {
        nivel_dificultad      = 2;
        repeticiones_objetivo = 20;
        Serial.println("Mejora detectada: Aumentando dificultad y repeticiones");
    }
}