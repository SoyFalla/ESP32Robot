#ifndef KINEMATICS_H
#define KINEMATICS_H

#include "Mat.h"

#define NUM_SERVOS 5

class Kinematics {
public:
    Kinematics();

    //---------------------------------------------------------
    // Cinemática Directa (FK)
    //---------------------------------------------------------

    /**
     * @brief Calcula la posición (XYZ) y orientación de la herramienta
     * dada la configuración actual de los 5 ángulos.
     * @param angles Array[5] con los ángulos actuales en grados.
     * @param out_pos Salida: [X, Y, Z] en cm.
     * @param out_v_tool Salida: Vector unitario de dirección de la herramienta.
     * @param out_euler_ZYX Salida: Orientación en ángulos de Euler.
     */
    void getForwardKinematics(float angles[NUM_SERVOS], float* out_pos, float* out_v_tool, float* out_euler_ZYX);

    //---------------------------------------------------------
    // Cinemática Inversa (IK)
    //---------------------------------------------------------

    /**
     * @brief Calcula los ángulos necesarios para llegar a una posición y orientación.
     * Utiliza la estrategia de "Desacople Cinemático" (Muñeca Esférica).
     * * @param Px, Py, Pz  Coordenadas destino de la herramienta (punta).
     * @param Vx, Vy, Vz  Vector de dirección al que debe apuntar la herramienta.
     * @param AlignAxis   Eje de alineación para el roll (0=X, 1=Y).
     * @param DesfaseDeg  Rotación extra de la muñeca.
     * @param output_angles Array[5] donde se guardarán los resultados (grados).
     * @return true si existe solución, false si es inalcanzable.
     */
    bool calculateIK_Global(float Px, float Py, float Pz, 
                            float Vx, float Vy, float Vz, 
                            float AlignAxis, float DesfaseDeg, 
                            float* output_angles);

private:
    //---------------------------------------------------------
    // Métodos Privados (Cálculo Interno)
    //---------------------------------------------------------

    /**
     * @brief Resuelve la geometría del brazo (Base, Hombro, Codo) para posicionar la muñeca.
     */
    bool calculateIK_Wrist(float Px, float Py, float Pz, float* output_angles);

    /**
     * @brief Construye la matriz de transformación hasta la muñeca (H_0_3)
     * necesaria para calcular la orientación restante de la herramienta.
     */
    void build_H_0_3(float t1_m, float t2_m, float t3_m, Mat4& H_0_3);

    float clampAngle(float angle);

    // Dimensiones del robot (Longitudes de eslabones)
    const float L1, L2, L3, L4;
    
    // Ajustes de calibración (Offset de ángulos)
    const float HOME1_DEG, HOME2_DEG;
    const float HOME1_RAD, HOME2_RAD;
};

#endif