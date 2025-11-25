// lib/Kinematics/src/Kinematics.cpp

#include "Kinematics.h"
#include <math.h>
#include <Arduino.h> 

Kinematics::Kinematics() : 
    L1(10.01), 
    L2(10.0), 
    L3(5.7), 
    L4(12.92),
    HOME1_DEG(90.0),
    HOME2_DEG(45.0),
    HOME1_RAD(PI / 2.0),
    HOME2_RAD(PI / 4.0)
{
}

//---------------------------------------------------------
// Cinemática Directa (FK)
//---------------------------------------------------------

void Kinematics::getForwardKinematics(float angles_deg[5], float* out_pos, float* out_v_tool, float* out_euler_ZYX) {
    
    // 1. Convertir ángulos de Grados (Servo) a Radianes (Matemático)
    // Se restan los HOME_RAD para alinear el cero matemático con el cero físico
    // Nota: En este caso, el offset genera un pequeño desvio pero para nuestra aplicación
    // no afecta ya que el robot hará paletizado
    float t1 = PI * (angles_deg[0] / 180.0f) - HOME1_RAD; 
    float t2 = PI * (angles_deg[1] / 180.0f) - HOME1_RAD;
    float t3 = PI * (angles_deg[2] / 180.0f) - HOME1_RAD; 
    float t4 = PI * (angles_deg[3] / 180.0f) - HOME2_RAD;
    float t5 = PI * (angles_deg[4] / 180.0f) - HOME1_RAD;

    // 2. Calcular Matrices de Transformación en Cadena
    // H_final = H_base * H_hombro * H_codo * H_muñeca
    Mat4 H_final, H_temp1, H_temp2; 
    Mat4 R, T, R_pitch, R_roll;

    // Altura de la base L1
    rotZ(t1, R); trans(0, 0, L1, T); mat4Mult(R, T, H_final);

    // Eslabón 1
    rotY(t2, R); trans(0, 0, L2, T); mat4Mult(R, T, H_temp1);
    mat4Mult(H_final, H_temp1, H_temp2); memcpy(H_final, H_temp2, sizeof(Mat4));

    // Eslabón 2
    rotY(t3, R); trans(0, 0, L3, T); mat4Mult(R, T, H_temp1);
    mat4Mult(H_final, H_temp1, H_temp2); memcpy(H_final, H_temp2, sizeof(Mat4));

    // Eslabón 3 (Muñeca + Herramienta)
    rotY(t4, R_pitch); rotZ(t5, R_roll); trans(0, 0, L4, T);
    mat4Mult(R_pitch, T, H_temp1); 
    mat4Mult(H_temp1, R_roll, H_temp2);      
    mat4Mult(H_final, H_temp2, H_temp1); memcpy(H_final, H_temp1, sizeof(Mat4));

    
    // 3. Extraer Posición (Última columna de la matriz)
    out_pos[0] = H_final[0][3]; 
    out_pos[1] = H_final[1][3]; 
    out_pos[2] = H_final[2][3];

    // 4. Extraer Vector de Herramienta (Columna Z de rotación)
    out_v_tool[0] = H_final[0][2];
    out_v_tool[1] = H_final[1][2];
    out_v_tool[2] = H_final[2][2];

    // 5. Extraer Ángulos de Euler (Para visualización)
    out_euler_ZYX[0] = atan2(H_final[2][1], H_final[2][2]) * 180.0 / M_PI; // Rx
    out_euler_ZYX[1] = atan2(-H_final[2][0], sqrt(H_final[2][1]*H_final[2][1] + H_final[2][2]*H_final[2][2])) * 180.0 / M_PI; // Ry
    out_euler_ZYX[2] = atan2(H_final[1][0], H_final[0][0]) * 180.0 / M_PI; // Rz
}

//---------------------------------------------------------
// Cinemática Inversa (IK) - Lógica Global
//---------------------------------------------------------

bool Kinematics::calculateIK_Global(float Px_tool, float Py_tool, float Pz_tool, 
                                    float Vx, float Vy, float Vz, 
                                    float AlignAxis, float DesfaseDeg, 
                                    float* output_angles) {
    
    // 1. Normalizar vector dirección
    float v_mag = sqrt(Vx*Vx + Vy*Vy + Vz*Vz);
    if (v_mag < 0.001) return false; 
    float V_tool[3] = {Vx/v_mag, Vy/v_mag, Vz/v_mag};

    
    // 2. DESACOPLE CINEMÁTICO: Calcular Centro de la Muñeca
    // Retrocedemos desde la punta de la herramienta hacia atrás (L4) 
    // para encontrar dónde debe estar la muñeca.
    // Esto ya que la cinemática inversa se ingresa la posición de la herramienta final,
    // pero el cálculo se realiza hasta el eslabon de la muñeca
    float Px_wrist = Px_tool - (V_tool[0] * L4);
    float Py_wrist = Py_tool - (V_tool[1] * L4);
    float Pz_wrist = Pz_tool - (V_tool[2] * L4);

    
    // 3. Resolver Posición (Primeros 3 servos)
    if (!this->calculateIK_Wrist(Px_wrist, Py_wrist, Pz_wrist, output_angles)) {
        return false;
    }

    // 4. Resolver Orientación (Últimos 2 servos)
    // Calculamos cómo está orientada la muñeca actualmente
    float t1_m = (output_angles[0] - HOME1_DEG) * PI / 180.0;
    float t2_m = (output_angles[1] - HOME1_DEG) * PI / 180.0;
    float t3_m = (output_angles[2] - HOME1_DEG) * PI / 180.0;

    Mat4 H_0_3, R_0_3_inv;
    this->build_H_0_3(t1_m, t2_m, t3_m, H_0_3); 
    mat4Transpose(H_0_3, R_0_3_inv); // La inversa de rotación es la transpuesta

    // Proyectamos el vector global deseado al sistema local de la muñeca
    float V_wrist[3];
    applyRotation(R_0_3_inv, V_tool, V_wrist);

    // Calculamos Pitch (t4) y Roll (t5)
    float t4_m = atan2(V_wrist[0], V_wrist[2]);
    float target_world_angle_rad = (AlignAxis == 0.0) ? 0.0 : (PI / 2.0);
    target_world_angle_rad += (DesfaseDeg * PI / 180.0);
    float t5_m = target_world_angle_rad - t1_m;
    
    output_angles[3] = this->clampAngle(t4_m * (180.0 / PI) + HOME2_DEG);
    output_angles[4] = this->clampAngle(t5_m * (180.0 / PI) + HOME1_DEG);

    return true;
}

//---------------------------------------------------------
// Métodos Privados y Auxiliares
//---------------------------------------------------------

bool Kinematics::calculateIK_Wrist(float Px, float Py, float Pz, float* output_angles) {
    // Método Geométrico para brazo RRR
    float t1_math = atan2(Py, Px);
    
    float R = sqrt(Px*Px + Py*Py);
    float Z_rel = Pz - L1; 
    float D_sq = R*R + Z_rel*Z_rel;
    float D = sqrt(D_sq); // Distancia hombro-muñeca

    // Verificar alcance físico
    if (D > (L2 + L3) || D < abs(L2 - L3)) return false; 

    // Ley de Cosenos para el codo
    float cos_t3 = (D_sq - L2*L2 - L3*L3) / (2.0 * L2 * L3);
    if (cos_t3 > 1.0) cos_t3 = 1.0; 
    if (cos_t3 < -1.0) cos_t3 = -1.0;
    float t3_math = acos(cos_t3);

    // Cálculo del hombro
    float t2_math = atan2(R, Z_rel) - atan2(L3 * sin(t3_math), L2 + L3 * cos(t3_math));
    
    // Convertir a Grados Servo
    float t1_deg = t1_math * (180.0 / PI) + HOME1_DEG;
    float t2_deg = t2_math * (180.0 / PI) + HOME1_DEG;
    float t3_deg = t3_math * (180.0 / PI) + HOME1_DEG;

    // Validar rangos
    if (t1_deg < 0 || t1_deg > 180 || t2_deg < 0 || t2_deg > 180 || t3_deg < 0 || t3_deg > 180) 
        return false; 

    output_angles[0] = this->clampAngle(t1_deg);
    output_angles[1] = this->clampAngle(t2_deg);
    output_angles[2] = this->clampAngle(t3_deg);
    
    return true;
}

void Kinematics::build_H_0_3(float t1_m, float t2_m, float t3_m, Mat4& H_0_3) {
    Mat4 R1, T1, H1; // Base -> Hombro
    Mat4 R2, T2, H2; // Hombro -> Codo
    Mat4 R3, T3, H3; // Codo -> Muñeca
    Mat4 H_temp;

    rotZ(t1_m, R1); trans(0, 0, L1, T1); mat4Mult(R1, T1, H1);
    rotY(t2_m, R2); trans(0, 0, L2, T2); mat4Mult(R2, T2, H2);
    rotY(t3_m, R3); trans(0, 0, L3, T3); mat4Mult(R3, T3, H3);

    mat4Mult(H1, H2, H_temp); 
    mat4Mult(H_temp, H3, H_0_3); 
}

float Kinematics::clampAngle(float angle) {
    if (angle < 0.0) return 0.0;
    if (angle > 180.0) return 180.0;
    return angle;
}