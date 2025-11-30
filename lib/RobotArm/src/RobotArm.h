#ifndef ROBOT_ARM_H
#define ROBOT_ARM_H

#include "ServoControl.h"

#define NUM_SERVOS 5

class RobotArm {
public:
    RobotArm();

    //---------------------------------------------------------
    // Inicialización y Ciclo de Vida
    //---------------------------------------------------------

    /**
     * @brief Configura pines, rangos de pulso, inversiones y posición inicial.
     */
    void begin();

    /**
     * @brief Mantiene vivos los movimientos. LLAMAR EN CADA loop().
     * Itera sobre todos los servos y llama a su update individual.
     */
    void update();


    //---------------------------------------------------------
    // Comandos de Movimiento (Lógica de Control)
    //---------------------------------------------------------

    /**
     * @brief Mueve el robot calculando la velocidad automáticamente.
     * Sincroniza todos los servos para que terminen al mismo tiempo
     * basándose en el servo que tiene el recorrido más largo.
     * * @param targetAngles Array[5] con los ángulos destino.
     * @param maxSpeedDeg Velocidad máxima permitida (grados/seg).
     */
    void moveToAngles(float targetAngles[NUM_SERVOS], float maxSpeedDeg);

    /**
     * @brief Mueve el robot especificando la DURACIÓN exacta.
     * Útil para movimientos lineales o grabados donde el tiempo es fijo.
     * * @param targetAngles Array[5] con los ángulos destino.
     * @param durationMs Tiempo total del movimiento en milisegundos.
     */
    void moveToAnglesSync(float targetAngles[NUM_SERVOS], unsigned long durationMs);


    //---------------------------------------------------------
    // Telemetría y Estado
    //---------------------------------------------------------

    /**
     * @brief Verifica si alguno de los servos sigue en movimiento.
     * @return true si al menos un servo se está moviendo.
     */
    bool isMoving() const;

    /**
     * @brief Obtiene el ángulo actual (el último comandado) de un servo específico.
     * @param servoIndex El índice del servo (0 a 4).
     */
    float getAngle(int servoIndex) const;

private:
    ServoControl _servos[NUM_SERVOS];
};

#endif