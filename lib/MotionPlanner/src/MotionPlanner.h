#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include "RobotArm.h" 
#include "Kinematics.h"

class MotionPlanner {
public:
    /**
     * @brief Constructor.
     * @param robot Referencia al objeto RobotArm.
     * @param kinematics Referencia al objeto Kinematics.
     */
    MotionPlanner(RobotArm& robot, Kinematics& kinematics);

    /**
     * @brief Inicia un movimiento lineal interpolado desde la pose actual
     * hasta la pose objetivo.
     * Esta función retorna inmediatamente (no es bloqueante).
     *
     * @param Px_end Posición X final (cartesiana)
     * @param Py_end Posición Y final (cartesiana)
     * @param Pz_end Posición Z final (cartesiana)
     * @param Vx_end Componente X del vector de herramienta (orientación)
     * @param Vy_end Componente Y del vector de herramienta (orientación)
     * @param Vz_end Componente Z del vector de herramienta (orientación)
     * @param AlignAxis Eje de alineación para el roll (0=X, 1=Y)
     * @param DesfaseDeg Grados de desfase para el roll
     * @param duration_sec Duración total del movimiento en segundos
     */
    void startLinearMove(float Px_end, float Py_end, float Pz_end,
                         float Vx_end, float Vy_end, float Vz_end,
                         float AlignAxis, float DesfaseDeg,
                         float duration_sec);

    /**
     * @brief Función de actualización. Debe ser llamada en CADA loop() principal.
     * Se encarga de calcular y enviar los pasos del movimiento lineal.
     */
    void update(); 

    /**
     * @brief Retorna true si un movimiento lineal está en progreso.
     */
    bool isMoving() const;

private:
    RobotArm& _robot;       // Referencia al robot
    Kinematics& _kinematics; // Referencia a la cinemática

    bool _isMovingLin = false;          // Bandera de movimiento
    unsigned long _linMoveStartTime = 0;   // Cuándo empezó el movimiento
    unsigned long _linMoveDurationMs = 0; // Duración total deseada
    unsigned long _linStepDurationMs = 10; // Duración de cada paso (50ms = 20Hz)
    unsigned long _lastStepTime = 0;       // Cuándo se ejecutó el último paso

    // Almacenamiento de la pose inicial (Punto A)
    float _pos_start[3], _v_tool_start[3];
    // Almacenamiento de la pose final (Punto B)
    float _pos_end[3], _v_tool_end[3];
    float _alignAxis_end, _desfase_end;
};

#endif