#include "RobotArm.h"

RobotArm::RobotArm() {
}

void RobotArm::begin() {
    // --- Servo 0 (Cintura) ---
    _servos[0].attach(0, 13); // canal 0 -> GPIO13
    _servos[0].setPulseRange(485, 2445); //    _servos[0].setPulseRange(485, 2445);
    // (Ángulo inicial por defecto 90)

    // --- Servo 1 (Hombro) ---
    _servos[1].attach(1, 12); // canal 1 -> GPIO12
    _servos[1].setPulseRange(485, 2445); //    _servos[1].setPulseRange(485, 2445);
    _servos[1].setStartAngle(45.1);
    _servos[1].setInverted(true);

    // --- Servo 2 (Codo) ---
    _servos[2].attach(2, 14); // canal 2 -> GPIO14
    _servos[2].setPulseRange(465, 2445); //    _servos[2].setPulseRange(465, 2445);
    _servos[2].setStartAngle(180.1);

    // --- Servo 3 (Muñeca) ---
    _servos[3].attach(3, 27); // canal 3 -> GPIO27
    _servos[3].setPulseRange(405, 2345); //_servos[3].setPulseRange(455, 2395);
    _servos[3].setStartAngle(135.1);
    _servos[3].setInverted(true);

    // --- Servo 4 (Herramienta) ---
    _servos[4].attach(4, 26); // canal 4 -> GPIO26
    _servos[4].setPulseRange(595, 2535); //    _servos[4].setPulseRange(595, 2535);
    // (Ángulo inicial por defecto 90)

    // Inicializar posición (movimiento suave al ángulo inicial)
    _servos[1].startSmoothMove(45, 5.0f);
    _servos[2].startSmoothMove(180, 5.0f);
    _servos[3].startSmoothMove(135, 5.0f);
    // Nota: s1 (índice 0) y s5 (índice 4) no tenían movimiento inicial en tu main.cpp
}

void RobotArm::moveToAngles(float targetAngles[NUM_SERVOS], float maxSpeedDeg) {
    
    // --- 1. Encontrar la duración máxima necesaria ---
    unsigned long maxDurationMs = 0;

    for (int i = 0; i < NUM_SERVOS; i++) {
        // Obtener el ángulo actual del servo
        float startAngle = _servos[i].readAngle();
        
        // Calcular cuánto necesita moverse
        float deltaAngle = fabs(targetAngles[i] - startAngle);

        if (maxSpeedDeg > 0.01f) {
            float durationSec = deltaAngle / maxSpeedDeg;
            unsigned long durationMs = (unsigned long)(durationSec * 1000.0f);
    
            // Quedarnos con el tiempo más largo
            if (durationMs > maxDurationMs) {
                maxDurationMs = durationMs;
            }
        }
    }

    // --- 2. Iniciar todos los movimientos CON ESA MISMA DURACIÓN ---
    
    // Si maxDurationMs es 0 (porque no hay movimiento), 
    // la función startSmoothMoveDuration salta al final.
    
    moveToAnglesSync(targetAngles, maxDurationMs);
}


/**
 * @brief Implementación de la nueva función síncrona.
 */
void RobotArm::moveToAnglesSync(float targetAngles[NUM_SERVOS], unsigned long durationMs) {
    for (int i = 0; i < NUM_SERVOS; i++) {
        _servos[i].startSmoothMoveDuration(targetAngles[i], durationMs); 
    }
}


void RobotArm::update() {
    for (int i = 0; i < NUM_SERVOS; i++) {
        _servos[i].updateSmoothMove();
    }
}

float RobotArm::getAngle(int servoIndex) const {
    if (servoIndex >= 0 && servoIndex < NUM_SERVOS) {
        return _servos[servoIndex].readAngle();
    }
    return 0.0f; // Devuelve 0 si el índice es incorrecto
}

bool RobotArm::isMoving() const {
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (_servos[i].isMoving()) {
            return true; // Si cualquier servo se mueve, retorna true
        }
    }
    return false; // Si todos están detenidos, retorna false
}