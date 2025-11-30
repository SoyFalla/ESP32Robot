#include "Mat.h"
#include <math.h>
#include <Arduino.h>

//---------------------------------------------------------
// Operaciones Básicas y Utilidades
//---------------------------------------------------------

void mat4Identity(Mat4 M) {
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            M[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }
}

void mat4Print(const Mat4 M) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            Serial.print(M[i][j], 3);
            Serial.print("\t");
        }
        Serial.println();
    }
    Serial.println();
}

void mat4Mult(const Mat4 A, const Mat4 B, Mat4 R) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            float s = 0.0f;
            for (int k = 0; k < 4; k++) {
                s += A[i][k] * B[k][j];
            }
            R[i][j] = s;
        }
    }
}

void mat4MultInPlace(Mat4 A_and_R, const Mat4 B) {
    Mat4 temp_result;
    // Matriz temporal porque no podemos leer y escribir 
    mat4Mult(A_and_R, B, temp_result);
    memcpy(A_and_R, temp_result, sizeof(Mat4));
}

void mat4Transpose(const Mat4 M, Mat4 R) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            R[i][j] = M[j][i];
        }
    }
}

//---------------------------------------------------------
// Generadores de Transformaciones (Básicas)
//---------------------------------------------------------

void rotX(float angle, Mat4 R) {
    float c = cosf(angle);
    float s = sinf(angle);
    mat4Identity(R);
    R[1][1] = c;  R[1][2] = -s;
    R[2][1] = s;  R[2][2] = c;
}

void rotY(float angle, Mat4 R) {
    float c = cosf(angle);
    float s = sinf(angle);
    mat4Identity(R);
    R[0][0] = c;  R[0][2] = s;
    R[2][0] = -s; R[2][2] = c;
}

void rotZ(float angle, Mat4 R) {
    float c = cosf(angle);
    float s = sinf(angle);
    mat4Identity(R);
    R[0][0] = c;  R[0][1] = -s;
    R[1][0] = s;  R[1][1] = c;
}

void trans(float tx, float ty, float tz, Mat4 T) {
    mat4Identity(T);
    T[0][3] = tx;
    T[1][3] = ty;
    T[2][3] = tz;
}

//---------------------------------------------------------
// Transformaciones Compuestas (Cinemática)
//---------------------------------------------------------

// Combina Rotación Z y Traslación Z manualmente
// para evitar el costo de multiplicar dos matrices completas.
void create_H_Rz_Tz(float angle, float d, Mat4 H) {
    float c = cosf(angle);
    float s = sinf(angle);
    mat4Identity(H);
    
    // Rotación Rz
    H[0][0] = c; H[0][1] = -s;
    H[1][0] = s; H[1][1] = c;
    
    // Traslación Tz (elemento [2][3])
    H[2][3] = d;
}

// Combina Rotación Y y Traslación Z manualmente.
void create_H_Ry_Tz(float angle, float d, Mat4 H) {
    float c = cosf(angle);
    float s = sinf(angle);
    mat4Identity(H);
    
    // Rotación Ry
    H[0][0] = c;  H[0][2] = s;
    H[2][0] = -s; H[2][2] = c;
    
    // Traslación Tz
    H[2][3] = d;
}

//---------------------------------------------------------
// Operaciones con Puntos y Vectores
//---------------------------------------------------------

void applyRotation(const Mat4 R, const float v[3], float out[3]) {
    out[0] = R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2];
    out[1] = R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2];
    out[2] = R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2];
}