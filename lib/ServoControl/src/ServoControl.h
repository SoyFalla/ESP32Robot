#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <Arduino.h>

class ServoControl {
public:
    ServoControl();

    //---------------------------------------------------------
    // Inicialización y Hardware
    //---------------------------------------------------------

    /// Inicializa el servo en un pin y canal LEDC del ESP32.
    /// channel: 0-15, freq: Hz (def 50), res: bits (def 16).
    void attach(uint8_t channel, uint8_t pin, uint32_t freq = 50, uint8_t resolution_bits = 16, uint16_t minPulseUs = 500, uint16_t maxPulseUs = 2500);

    /// Libera el canal y el pin.
    void detach();


    //---------------------------------------------------------
    // Movimiento Inmediato (Directo)
    //---------------------------------------------------------

    /// Mueve el servo inmediatamente al ángulo (GRADOS SEXAG).
    void writeAngle(float angle, bool clamp = true);

    /// Control directo por ancho de pulso (Microsegundos).
    void writeMicroseconds(uint16_t pulse_us);


    //---------------------------------------------------------
    // Movimiento Suave (Interpolado)
    //---------------------------------------------------------

    /// Inicia movimiento suave basado en velocidad (grados/seg).
    /// Requiere llamar a updateSmoothMove() en el loop.
    void startSmoothMove(float targetAngle, float maxSpeedDeg, bool clamp = true);

    /// Inicia movimiento suave basado en duración total (ms).
    /// Requiere llamar a updateSmoothMove() en el loop.
    void startSmoothMoveDuration(float targetAngle, unsigned long durationMs, bool clamp = true);

    /// Actualiza la posición del servo (llamar en cada iteración del loop).
    void updateSmoothMove();

    /// Devuelve true si el servo está ejecutando un movimiento suave.
    bool isMoving() const { return _isMoving; }


    //---------------------------------------------------------
    // Lectura de Estado
    //---------------------------------------------------------

    /// Lee el último ángulo objetivo establecido (GRADOS).
    float readAngle() const;


    //---------------------------------------------------------
    // Configuración y Límites
    //---------------------------------------------------------

    /// Define el ángulo inicial lógico (sin mover el servo).
    void setStartAngle(float startAngle);

    /// Define los límites lógicos de operación en grados.
    void setAngleRange(float minAngle, float maxAngle);

    /// Define los límites físicos PWM del servo (us).
    void setPulseRange(uint16_t minPulseUs, uint16_t maxPulseUs);

    /// Invierte la lógica de dirección del servo.
    void setInverted(bool inverted);

private:
    uint8_t _channel = 0xFF;
    uint8_t _pin = 255;
    uint32_t _freq = 50;
    uint8_t _resBits = 16;
    uint32_t _maxDuty = 0;

    // Variables de Movimiento Suave
    bool _isMoving = false;
    float _startAngle = 90;
    float _targetAngle = 0;
    unsigned long _moveStartTime = 0;
    unsigned long _moveDuration = 0;
    float _maxSpeed = 0;

    // Configuración
    float _minAngle = 0.0f;
    float _maxAngle = 180.0f;
    uint16_t _minPulseUs = 500;
    uint16_t _maxPulseUs = 2500;
    float _lastAngle = 90.0f;
    bool _inverted = false;

    // Helpers
    uint32_t angleToDuty(float angle) const;
    uint32_t pulseUsToDuty(uint16_t pulse_us) const;
    float clampFloat(float v, float lo, float hi) const;
};

#endif