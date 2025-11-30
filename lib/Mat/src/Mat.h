#ifndef MAT_H
#define MAT_H

// Tipo para matriz 4x4
typedef float Mat4[4][4];

//---------------------------------------------------------
// Operaciones Básicas y Utilidades
//---------------------------------------------------------

/// Inicializa la matriz identidad (1s en diagonal, 0s resto).
void mat4Identity(Mat4 M);

/// Imprime la matriz en consola.
void mat4Print(const Mat4 M);

/// Multiplica dos matrices: R = A * B.
void mat4Mult(const Mat4 A, const Mat4 B, Mat4 R);

/// Multiplica sobre la misma matriz: A = A * B.
void mat4MultInPlace(Mat4 A_and_R, const Mat4 B);

/// Transpone la matriz.
void mat4Transpose(const Mat4 M, Mat4 R);


//---------------------------------------------------------
// Generadores de Transformaciones (básicas)
//---------------------------------------------------------

/// Genera matriz de rotación en X (ángulo en RADIANES).
void rotX(float angle, Mat4 R);

/// Genera matriz de rotación en Y (ángulo en RADIANES).
void rotY(float angle, Mat4 R);

/// Genera matriz de rotación en Z (ángulo en RADIANES).
void rotZ(float angle, Mat4 R);

/// Genera matriz de traslación dada por (tx, ty, tz).
void trans(float tx, float ty, float tz, Mat4 T);


//-----------------------------------------------------------
// Transformaciones de matrices homogeneas o para cinemática
//-----------------------------------------------------------

/// Crea transformación homogénea combinada: Rz(angle) * Tz(d).
void create_H_Rz_Tz(float angle, float d, Mat4 H);

/// Crea transformación homogénea combinada: Ry(angle) * Tz(d).
void create_H_Ry_Tz(float angle, float d, Mat4 H);

/// Construye la matriz de rotación acumulada para los 3 primeros ejes (R_0_3).
void build_R123_matrix(float t1_m, float t2_m, float t3_m, Mat4& R123);


//---------------------------------------------------------
// Operaciones con Puntos y Vectores
//---------------------------------------------------------

/// Aplica transformación a un VECTOR (solo afectado por rotación).
void applyRotation(const Mat4 R, const float v[3], float out[3]);

#endif