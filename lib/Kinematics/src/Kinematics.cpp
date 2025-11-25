// lib/Kinematics/src/Kinematics.cpp

#include "Kinematics.h"
#include <math.h>
#include <Arduino.h> 

// --- Constructor ---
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
    // Constructor
}

// --- Definición de la función que faltaba ---
float Kinematics::clampAngle(float angle) {
    if (angle < 0.0) return 0.0;
    if (angle > 180.0) return 180.0;
    return angle;
}

void Kinematics::getForwardKinematics(float angles_deg[5], float* out_pos, float* out_v_tool, float* out_euler_ZYX) {
    
    // Convertir ángulos a radianes
    float t1 = PI * (angles_deg[0] / 180.0f) - HOME1_RAD; 
    float t2 = PI * (angles_deg[1] / 180.0f) - HOME1_RAD;
    float t3 = PI * (angles_deg[2] / 180.0f) - HOME1_RAD; 
    float t4 = PI * (angles_deg[3] / 180.0f) - HOME2_RAD;
    float t5 = PI * (angles_deg[4] / 180.0f) - HOME1_RAD;

    Mat4 H_final, H_temp1, H_temp2; Mat4 R, T, R_pitch, R_roll;

    rotZ(t1, R); trans(0, 0, L1, T); mat4Mult(R, T, H_final);

    rotY(t2, R); trans(0, 0, L2, T); mat4Mult(R, T, H_temp1);

    mat4Mult(H_final, H_temp1, H_temp2); memcpy(H_final, H_temp2, sizeof(Mat4));

    rotY(t3, R); trans(0, 0, L3, T); mat4Mult(R, T, H_temp1);

    mat4Mult(H_final, H_temp1, H_temp2); memcpy(H_final, H_temp2, sizeof(Mat4));

    rotY(t4, R_pitch); rotZ(t5, R_roll); trans(0, 0, L4, T);

    mat4Mult(R_pitch, T, H_temp1); mat4Mult(H_temp1, R_roll, H_temp2);      

    mat4Mult(H_final, H_temp2, H_temp1); memcpy(H_final, H_temp1, sizeof(Mat4));

    
    // Extracción de datos
    out_pos[0] = H_final[0][3]; 
    out_pos[1] = H_final[1][3]; 
    out_pos[2] = H_final[2][3];

    out_v_tool[0] = H_final[0][2];
    out_v_tool[1] = H_final[1][2];
    out_v_tool[2] = H_final[2][2];

    out_euler_ZYX[0] = atan2(H_final[2][1], H_final[2][2]) * 180.0 / M_PI; // Rx
    out_euler_ZYX[1] = atan2(-H_final[2][0], sqrt(H_final[2][1]*H_final[2][1] + H_final[2][2]*H_final[2][2])) * 180.0 / M_PI; // Ry
    out_euler_ZYX[2] = atan2(H_final[1][0], H_final[0][0]) * 180.0 / M_PI; // Rz
}

// --- Cinemática Inversa (IK) ---

bool Kinematics::calculateIK_Global(float Px_tool, float Py_tool, float Pz_tool, 
                                    float Vx, float Vy, float Vz, 
                                    float AlignAxis, float DesfaseDeg, 
                                    float* output_angles) {
    
    // --- 1. Normalizar vector V_tool ---
    // (Esto nos da la dirección de la herramienta)
    float v_mag = sqrt(Vx*Vx + Vy*Vy + Vz*Vz);
    if (v_mag < 0.001) { 
        Serial.println("Error IK-G: Vector V_tool es cero."); 
        return false; 
    }
    float V_tool[3] = {Vx/v_mag, Vy/v_mag, Vz/v_mag};

    
    // --- 2. CALCULAR POSICIÓN DE LA MUÑECA (P_wrist) ---
    // Retrocedemos L4 unidades desde la punta de la herramienta (P_tool)
    // a lo largo del vector de la herramienta (V_tool) para encontrar
    // la posición de la muñeca (P_wrist).
    float Px_wrist = Px_tool - (V_tool[0] * L4);
    float Py_wrist = Py_tool - (V_tool[1] * L4);
    float Pz_wrist = Pz_tool - (V_tool[2] * L4);

    
    // --- 3. Resolver t1, t2, t3 para la Muñeca ---
    // Ahora llamamos a IK_Wrist con la posición CORREGIDA de la muñeca.
    bool exito_ik3 = this->calculateIK_Wrist(Px_wrist, Py_wrist, Pz_wrist, output_angles);
    
    if (!exito_ik3) {
        Serial.println("Error IK-G: Posición de la muñeca inalcanzable.");
        return false;
    }

    // --- 4. Resolver t4 (Muñeca Pitch) ---
    // (El resto de la función (pasos 4 y 5) no cambia)
    float t1_m = (output_angles[0] - HOME1_DEG) * PI / 180.0;
    float t2_m = (output_angles[1] - HOME1_DEG) * PI / 180.0;
    float t3_m = (output_angles[2] - HOME1_DEG) * PI / 180.0;

    Mat4 H_0_3, R_0_3_inv;
    this->build_H_0_3(t1_m, t2_m, t3_m, H_0_3); 
    mat4Transpose(H_0_3, R_0_3_inv); 

    float V_wrist[3];
    applyRotation(R_0_3_inv, V_tool, V_wrist);

    if (abs(V_wrist[1]) > 0.15) { 
        Serial.printf("Error IK-G: Orientación V_tool inalcanzable (V_wrist[1]=%.2f)\n", V_wrist[1]);
    }
    float t4_m = atan2(V_wrist[0], V_wrist[2]);

    // --- 5. Resolver t5 (Muñeca Roll) ---
    float target_world_angle_rad = (AlignAxis == 0.0) ? 0.0 : (PI / 2.0); // 0=X, 90=Y
    target_world_angle_rad += (DesfaseDeg * PI / 180.0);
    
    float t5_m = target_world_angle_rad - t1_m;
    
    float t4_check_deg = t4_m * 180.0 / PI;
    /*
    if (abs(abs(t4_check_deg) - 90.0) > 10.0) { 
        Serial.println("ADVERTENCIA: La alineación de giro (t5) no será precisa");
    }
    */
    output_angles[3] = this->clampAngle(t4_m * (180.0 / PI) + HOME2_DEG);
    output_angles[4] = this->clampAngle(t5_m * (180.0 / PI) + HOME1_DEG);

    return true;
}


bool Kinematics::calculateIK_Wrist(float Px, float Py, float Pz, float* output_angles) {
    // ... (Lógica de IK de Muñeca idéntica) ...
    float t1_math = atan2(Py, Px);
    float R = sqrt(Px*Px + Py*Py);
    float Z_rel = Pz - L1; 
    float D_sq = R*R + Z_rel*Z_rel;
    float D = sqrt(D_sq);
    if (D > (L2 + L3) || D < abs(L2 - L3)) { Serial.println("Error IK: Objetivo fuera de alcance"); return false; }
    float cos_t3 = (D_sq - L2*L2 - L3*L3) / (2.0 * L2 * L3);
    if (cos_t3 > 1.0) cos_t3 = 1.0; if (cos_t3 < -1.0) cos_t3 = -1.0;
    float t3_math = acos(cos_t3);
    float t2_math = atan2(R, Z_rel) - atan2(L3 * sin(t3_math), L2 + L3 * cos(t3_math));
    
    float t1_deg_slider = t1_math * (180.0 / PI) + HOME1_DEG;
    float t2_deg_slider = t2_math * (180.0 / PI) + HOME1_DEG;
    float t3_deg_slider = t3_math * (180.0 / PI) + HOME1_DEG;

    if (t1_deg_slider < 0 || t1_deg_slider > 180 || t2_deg_slider < 0 || t2_deg_slider > 180 || t3_deg_slider < 0 || t3_deg_slider > 180) 
    { 
        Serial.printf("Error IK: Solución fuera del rango de servos\n"); 
        return false; 
    }

    // 'clampAngle' es una función miembro, debe llamarse con 'this->'
    output_angles[0] = this->clampAngle(t1_deg_slider);
    output_angles[1] = this->clampAngle(t2_deg_slider);
    output_angles[2] = this->clampAngle(t3_deg_slider);
    output_angles[3] = HOME2_DEG; 
    output_angles[4] = HOME1_DEG; 

    return true;
}

void Kinematics::build_H_0_3(float t1_m, float t2_m, float t3_m, Mat4& H_0_3) {
    
    Mat4 R1, T1, H1; // H_0_1
    Mat4 R2, T2, H2; // H_1_2
    Mat4 R3, T3, H3; // H_2_3
    Mat4 H_temp;

    // 1. Base -> Hombro: H_0_1 = Rz(t1) * Tz(L1)
    rotZ(t1_m, R1);
    trans(0, 0, L1, T1); 
    mat4Mult(R1, T1, H1);

    // 2. Hombro -> Codo: H_1_2 = Ry(t2) * Tz(L2)
    rotY(t2_m, R2);
    trans(0, 0, L2, T2); 
    mat4Mult(R2, T2, H2);
    
    // 3. Codo -> Muñeca: H_2_3 = Ry(t3) * Tz(L3)
    rotY(t3_m, R3);
    trans(0, 0, L3, T3); 
    mat4Mult(R3, T3, H3);

    // Calcular H_0_3 = H_0_1 * H_1_2 * H_2_3
    mat4Mult(H1, H2, H_temp); 
    mat4Mult(H_temp, H3, H_0_3); 
}