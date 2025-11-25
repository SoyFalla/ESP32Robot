#include "ProgramPlayer.h"
#include <Arduino.h>

ProgramPlayer::ProgramPlayer(RobotArm& robot, Kinematics& kinematics, MotionPlanner& planner) :
    _robot(robot),
    _kinematics(kinematics),
    _planner(planner)
{
    // Constructor
}

void ProgramPlayer::start(ProgramStep* program, int size) {
    if (size <= 0) {
        Serial.println("Error: Programa vacío.");
        return;
    }
    
    _program = program;
    _programSize = size;
    _currentPlayerStep = 0;
    _isPlaying = true;
    _activeMoveType = 'E'; // El reproductor está inactivo al inicio
    
    Serial.printf("Iniciando programa de %d pasos...\n", _programSize);
    executeCurrentStep(); // Ejecuta el primer paso
}

void ProgramPlayer::stop() {
    _isPlaying = false;
    _activeMoveType = 'E'; // Resetea el estado
    _waitDurationMs = 0;   // Resetea el timer
    Serial.println("Reproducción detenida por el usuario.");
}

void ProgramPlayer::update() {
    if (!_isPlaying) return;

    // Comprobar si el movimiento/pausa activo ha terminado
    bool stepFinished = false;
    switch (_activeMoveType) {
        case 'A': // Esperando un movimiento de Ángulo ('A' o 'G')
            if (!_robot.isMoving()) {
                stepFinished = true;
            }
            break;

        case 'L': // Esperando un movimiento Lineal
            if (!_planner.isMoving()) {
                stepFinished = true;
            }
            break;

        case 'W': // Esperando que termine una pausa
            if (millis() - _waitStartTime >= _waitDurationMs) {
                stepFinished = true;
            }
            break;
            
        case 'E': // Inactivo (significa que el último paso fue instantáneo)
            stepFinished = true;
            break;
    }

    if (stepFinished) {
        advanceToNextStep();
    }
}

void ProgramPlayer::advanceToNextStep() {
    _currentPlayerStep++;

    if (_currentPlayerStep >= _programSize) {
        // El programa terminó
        _isPlaying = false;
        _activeMoveType = 'E';
        Serial.println("Reproducción de programa completada.");
    } else {
        // Ejecutar el siguiente paso
        executeCurrentStep();
    }
}


/**
 * @brief Ejecutor de pasos, AHORA CON EL CASO 'W'
 */
void ProgramPlayer::executeCurrentStep() {
    if (!_program) return;

    ProgramStep& step = _program[_currentPlayerStep];
    Serial.printf("Ejecutando paso %d (Tipo: %c)\n", _currentPlayerStep + 1, step.moveType);

    switch (step.moveType) {
        case 'A': {
            _robot.moveToAngles(step.params, 65.0f);
            _activeMoveType = 'A'; // Informar que esperamos un mov. de Ángulo
            break;
        }
            
        case 'G': {
            float angulos_solucion[5];
            bool exito = _kinematics.calculateIK_Global(
                step.params[0], step.params[1], step.params[2],
                step.params[3], step.params[4], step.params[5],
                step.params[6], step.params[7],
                angulos_solucion);
            
            if (exito) {
                _robot.moveToAngles(angulos_solucion, 85.0f);
                _activeMoveType = 'A'; // Un mov. 'G' sigue siendo un mov. de Ángulo
            } else {
                Serial.printf("Error: Paso %d, IK inalcanzable. Deteniendo.\n", _currentPlayerStep + 1);
                stop();
            }
            break;
        }

        case 'L': {
            _planner.startLinearMove(
                step.params[0], step.params[1], step.params[2],
                step.params[3], step.params[4], step.params[5],
                step.params[6], step.params[7],
                step.params[8]);
            _activeMoveType = 'L'; // Informar que esperamos un mov. Lineal
            break;
        }
            
        // --- NUEVO CASO DE EJECUCIÓN ---
        case 'W': {
            float duration_sec = step.params[0];
            if (duration_sec < 0) duration_sec = 0;
            
            _waitDurationMs = (unsigned long)(duration_sec * 1000.0f);
            _waitStartTime = millis();
            _activeMoveType = 'W'; // Informar que estamos "Esperando"
            
            Serial.printf("Iniciando Pausa: %.2f seg\n", duration_sec);
            break;
        }

        case 'D': {
            int pin = (int)step.params[0];
            int state = (int)step.params[1];
            
            pinMode(pin, OUTPUT);
            digitalWrite(pin, state);
            
            Serial.printf("Digital Out: Pin %d -> %s\n", pin, state == 1 ? "HIGH" : "LOW");
            _activeMoveType = 'E'; // Comando instantáneo, marca como "Idle"
            break;
        }

        case 'E':
        default:
            Serial.printf("Error: Paso %d es desconocido o vacío. Saltando.\n", _currentPlayerStep + 1);
            _activeMoveType = 'E'; // Poner en inactivo
            advanceToNextStep();   // Saltar este paso inmediatamente
            break;
    }
}