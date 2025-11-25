#include "ServoControl.h"

ServoControl::ServoControl() {}

// Configura el hardware PWM (LEDC) del ESP32
void ServoControl::attach(uint8_t channel, uint8_t pin, uint32_t freq, uint8_t resolution_bits, uint16_t minPulseUs, uint16_t maxPulseUs) {
    _channel = channel;
    _pin = pin;
    _freq = freq;
    _resBits = resolution_bits;
    _minPulseUs = minPulseUs;
    _maxPulseUs = maxPulseUs;
    _maxDuty = ((1u << _resBits) - 1u);

    ledcSetup(_channel, _freq, _resBits);
    ledcAttachPin(_pin, _channel);
}

void ServoControl::detach() {
    if (_pin != 255) ledcDetachPin(_pin);
}

// Mueve el servo directamente (usado internamente por las funciones suaves)
void ServoControl::writeAngle(float angle, bool clamp) {
    if (clamp) angle = clampFloat(angle, _minAngle, _maxAngle);
    _lastAngle = angle;
    uint32_t duty = angleToDuty(angle);
    ledcWrite(_channel, duty);
}

void ServoControl::writeMicroseconds(uint16_t pulse_us) {
    pulse_us = (uint16_t)clampFloat((float)pulse_us, (float)_minPulseUs, (float)_maxPulseUs);
    uint32_t duty = pulseUsToDuty(pulse_us);
    float t = (pulse_us - _minPulseUs) / (float)(_maxPulseUs - _minPulseUs);
    _lastAngle = _minAngle + t * (_maxAngle - _minAngle);
    ledcWrite(_channel, duty);
}

float ServoControl::readAngle() const {
    return _lastAngle;
}


void ServoControl::setStartAngle(float startAngle) {
    _startAngle = startAngle;
    _lastAngle = startAngle;
}

void ServoControl::setAngleRange(float minAngle, float maxAngle) {
    _minAngle = minAngle;
    _maxAngle = maxAngle;
}


void ServoControl::setPulseRange(uint16_t minPulseUs, uint16_t maxPulseUs) {
    _minPulseUs = minPulseUs;
    _maxPulseUs = maxPulseUs;
}

void ServoControl::setInverted(bool inverted) {
    _inverted = inverted;
}

// ---------------------------------------------------------
// MATEMÁTICA DE CONTROL
// ---------------------------------------------------------

uint32_t ServoControl::angleToDuty(float angle) const {
    float angle_to_calc = angle;

    // Si el servo está invertido, "espejeamos" el ángulo
    if (_inverted) {
        angle_to_calc = (_maxAngle + _minAngle) - angle;
    }

    // 1. Normalizamos el ángulo de 0.0 a 1.0 (t)
    float t = (angle_to_calc - _minAngle) / (_maxAngle - _minAngle);

    // 2. Interpolamos linealmente para obtener microsegundos
    uint16_t pulse = (uint16_t) (_minPulseUs + t * (_maxPulseUs - _minPulseUs));

    return pulseUsToDuty(pulse);
}

// Convierte microsegundos de pulso a valor entero para el registro LEDC
uint32_t ServoControl::pulseUsToDuty(uint16_t pulse_us) const {
    // Calcula cuánto dura un ciclo completo en microsegundos (ej. 50Hz -> 20000us)
    float period_us = 1000000.0f / (float)_freq;
    
    // Calcula qué porcentaje del periodo debe estar en ALTO
    float dutyFraction = pulse_us / period_us;
    
    // Escala ese porcentaje al rango de bits del hardware (ej. 0-65535)
    uint32_t duty = (uint32_t) roundf(dutyFraction * (float)_maxDuty);
    
    if (duty > _maxDuty) duty = _maxDuty;
    return duty;
}

float ServoControl::clampFloat(float v, float lo, float hi) const {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

// ---------------------------------------------------------
// MOVIMIENTO SUAVE (Curva S)
// ---------------------------------------------------------

// Configura movimiento basado en VELOCIDAD (grados/seg)
void ServoControl::startSmoothMove(float targetAngle, float maxSpeedDeg, bool clamp) {
    if (clamp) targetAngle = clampFloat(targetAngle, _minAngle, _maxAngle);

    _startAngle = _lastAngle;
    _targetAngle = targetAngle;

    float deltaAngle = fabs(_targetAngle - _startAngle);
    if (deltaAngle < 0.01f) {
        _isMoving = false;
        return;
    }

    // Calcula duración necesaria: Tiempo = Distancia / Velocidad
    float durationSec = deltaAngle / maxSpeedDeg;
    _moveDuration = (unsigned long)(durationSec * 1000.0f);
    _moveStartTime = millis();
    _isMoving = true;
}

// Configura movimiento basado en TIEMPO FIJO (ms)
void ServoControl::startSmoothMoveDuration(float targetAngle, unsigned long durationMs, bool clamp) {
    if (clamp) targetAngle = clampFloat(targetAngle, _minAngle, _maxAngle);

    _startAngle = _lastAngle;
    _targetAngle = targetAngle;

    float deltaAngle = fabs(_targetAngle - _startAngle);
    if (deltaAngle < 0.01f || durationMs == 0) {
        writeAngle(_targetAngle, false);
        _isMoving = false;
        return;
    }

    _moveDuration = durationMs;
    _moveStartTime = millis();
    _isMoving = true;
}

// Ejecuta un paso de la interpolación (Llamar en loop)
void ServoControl::updateSmoothMove() {
    if (!_isMoving) return;

    unsigned long now = millis();
    unsigned long elapsed = now - _moveStartTime;

    // Si ya pasó el tiempo, forzar posición final y terminar
    if (elapsed >= _moveDuration) {
        writeAngle(_targetAngle, false);
        _isMoving = false;
        return;
    }

    // 't' va de 0.0 (inicio) a 1.0 (fin) linealmente
    float t = (float)elapsed / (float)_moveDuration;
    
    // 's' aplica la Curva S para suavizar aceleración/desaceleración
    // Fórmula: 3t² - 2t³
    float s = t * t * (3.0f - 2.0f * t); 
    
    // Calcular ángulo actual interpolado
    float currentAngle = _startAngle + s * (_targetAngle - _startAngle);
    writeAngle(currentAngle, false);
}