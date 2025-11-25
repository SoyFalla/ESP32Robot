#include "MotionPlanner.h"
#include <Arduino.h> 

MotionPlanner::MotionPlanner(RobotArm& robot, Kinematics& kinematics) :
    _robot(robot),          
    _kinematics(kinematics) 
{
    // Constructor
}

bool MotionPlanner::isMoving() const {
    return _isMovingLin;
}

/**
 * @brief Prepara el "viaje" lineal. Obtiene el Punto A (FK actual)
 * y almacena el Punto B (objetivo).
 */
void MotionPlanner::startLinearMove(float Px_end, float Py_end, float Pz_end,
                                    float Vx_end, float Vy_end, float Vz_end,
                                    float AlignAxis, float DesfaseDeg,
                                    float duration_sec)
{
    Serial.println("Iniciando movimiento lineal...");

    // --- 1. OBTENER PUNTO DE INICIO (Punto A) ---
    float current_angles[5];
    float current_euler[3]; // Temporal, no se usa aquí
    
    // Obtiene los ángulos actuales de los servos
    for(int i=0; i<5; i++) {
        current_angles[i] = _robot.getAngle(i);
    }
    // Usa Cinemática Directa (FK) para saber dónde está esa pose (X,Y,Z)
    _kinematics.getForwardKinematics(current_angles, _pos_start, _v_tool_start, current_euler);

    // --- 2. ALMACENAR PUNTO FINAL (Punto B) ---
    _pos_end[0] = Px_end; 
    _pos_end[1] = Py_end; 
    _pos_end[2] = Pz_end;
    _v_tool_end[0] = Vx_end; 
    _v_tool_end[1] = Vy_end; 
    _v_tool_end[2] = Vz_end;
    _alignAxis_end = AlignAxis;
    _desfase_end = DesfaseDeg;

    // --- 3. CONFIGURAR TEMPORIZADORES ---
    _linMoveStartTime = millis();
    _lastStepTime = _linMoveStartTime;
    _linMoveDurationMs = (unsigned long)(duration_sec * 1000.0f);

    // Asegurar que la duración no sea cero o demasiado corta
    if (_linMoveDurationMs < _linStepDurationMs) {
        _linMoveDurationMs = _linStepDurationMs;
    }

    _isMovingLin = true;
    Serial.printf("Mov. Lineal: Duración %lu ms, Pasos de %lu ms\n", _linMoveDurationMs, _linStepDurationMs);
}



// Calcula el siguiente paso de la línea y usa IK para mover el robot.
void MotionPlanner::update() {
    // Si no hay un movimiento lineal activo, no hacer nada.
    if (!_isMovingLin) return;

    unsigned long now = millis();

    // Si no es tiempo para el siguiente paso (ej. 20Hz), salir.
    if (now - _lastStepTime < _linStepDurationMs) {
        return; 
    }
    _lastStepTime = now; // Marcar el tiempo de este paso

    // --- 3. CALCULAR INTERPOLACIÓN (t) ---
    unsigned long elapsed = now - _linMoveStartTime;
    float t = 1.0f; // Factor de interpolación (0.0 = inicio, 1.0 = fin)

    if (elapsed >= _linMoveDurationMs) {
        _isMovingLin = false; // Es el último paso, el movimiento termina
        t = 1.0f;
    } else {
        // Calcula qué porcentaje del camino se ha recorrido
        t = (float)elapsed / (float)_linMoveDurationMs;
    }

    // --- 4. CALCULAR PUNTO INTERMEDIO (Interpolación Lineal - LERP) ---
    
    // Interpolar Posición (Lineal)
    float Px_t = _pos_start[0] + t * (_pos_end[0] - _pos_start[0]);
    float Py_t = _pos_start[1] + t * (_pos_end[1] - _pos_start[1]);
    float Pz_t = _pos_start[2] + t * (_pos_end[2] - _pos_start[2]);

    // Interpolar Orientación (LERP + Normalización)
    // (Para rotación avanzada se usa SLERP, pero esto es una buena aproximación)
    float Vx_t = _v_tool_start[0] + t * (_v_tool_end[0] - _v_tool_start[0]);
    float Vy_t = _v_tool_start[1] + t * (_v_tool_end[1] - _v_tool_start[1]);
    float Vz_t = _v_tool_start[2] + t * (_v_tool_end[2] - _v_tool_start[2]);
    // Normalizar el vector para que tenga longitud 1
    float v_mag = sqrt(Vx_t*Vx_t + Vy_t*Vy_t + Vz_t*Vz_t);
    if (v_mag > 0.001f) {
        Vx_t /= v_mag; Vy_t /= v_mag; Vz_t /= v_mag;
    }

    // --- 5. RESOLVER IK PARA EL PUNTO INTERMEDIO ---
    float angulos_paso[5];
    bool exito = _kinematics.calculateIK_Global(
                                    Px_t, Py_t, Pz_t, // El punto intermedio
                                    Vx_t, Vy_t, Vz_t, // La orientación intermedia
                                    _alignAxis_end, _desfase_end, // Usa el objetivo final
                                    angulos_paso);
    
    if (exito) {
        // Enviar comando síncrono. El robot llegará a esta pose
        // en los próximos _linStepDurationMs milisegundos.
        _robot.moveToAnglesSync(angulos_paso, _linStepDurationMs);
    } else {
        Serial.printf("Error IK-Lineal: Paso (t=%.2f) inalcanzable. Abortando.\n", t);
        _isMovingLin = false; // Abortar movimiento
    }

    if (!_isMovingLin) {
        Serial.println("Movimiento lineal completado.");
    }
}