#ifndef PROGRAM_STEP_H
#define PROGRAM_STEP_H

// Numero de pasos max del programa
const int MAX_PROGRAM_STEPS = 50;

struct ProgramStep {
/**
     * @brief El tipo de movimiento:
     * 'A' = Movimiento de Ángulo (moveToAngles)
     * 'G' = Movimiento IK Global (calculateIK_Global)
     * 'L' = Movimiento Lineal (startLinearMove)
     * 'W' = Wait / Pausa (usa params[0] para la duración en seg)
     * 'D' = Digital Out (usa params[0] para Pin, params[1] para Estado (1/0))
     * 'E' = Vacío / Fin de programa
     */
    char moveType;

    /**
     * @brief Array de parámetros. 
     * Usamos 9 porque es el máximo requerido (por el comando 'L').
     * - 'A' usa params[0] a params[4] (5 floats)
     * - 'G' usa params[0] a params[7] (8 floats)
     * - 'L' usa params[0] a params[8] (9 floats)
     * - 'W' usa params[0] (1 float)
     * - 'D' usa params[0] y params[1] (2 floats)
     */
    float params[9];

    // Constructor para inicializarlo vacío
    ProgramStep() : moveType('E') {}
};

#endif