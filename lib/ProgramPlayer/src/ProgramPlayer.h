#ifndef PROGRAM_PLAYER_H
#define PROGRAM_PLAYER_H

#include "ProgramStep.h"
#include "RobotArm.h"
#include "Kinematics.h"
#include "MotionPlanner.h"

class ProgramPlayer {
public:
    /**
     * @brief Constructor.
     */
    ProgramPlayer(RobotArm& robot, Kinematics& kinematics, MotionPlanner& planner);

    /**
     * @brief Inicia la reproducción del programa.
     * @param program Puntero al buffer del programa.
     * @param size Número de pasos en el programa.
     */
    void start(ProgramStep* program, int size);

    /**
     * @brief Detiene la reproducción.
     */
    void stop();

    /**
     * @brief Función de actualización (debe llamarse en el loop() principal).
     * Revisa si el movimiento actual terminó y lanza el siguiente.
     */
    void update();

    bool isPlaying() const { return _isPlaying; }

private:
    // Referencias a los otros módulos
    RobotArm& _robot;
    Kinematics& _kinematics;
    MotionPlanner& _planner;

    // Estado del reproductor
    ProgramStep* _program;
    int _programSize = 0;
    int _currentPlayerStep = 0;
    bool _isPlaying = false;

 // --- ESTADO DEL REPRODUCTOR MODIFICADO ---
    // 'E' = Empty/Idle, 'A' = Angle Move, 'L' = Linear, 'W' = Wait
    // 'D' también se tratará como 'E' porque es instantáneo
    char _activeMoveType = 'E';

    // --- NUEVAS VARIABLES PARA LA PAUSA ---
    unsigned long _waitStartTime = 0;
    unsigned long _waitDurationMs = 0;

    /**
     * @brief Llama a la función correcta (A, G, L, W) para el paso actual.
     */
    void executeCurrentStep();

    /**
     * @brief Lógica para pasar al siguiente paso
     */
    void advanceToNextStep();
};

#endif