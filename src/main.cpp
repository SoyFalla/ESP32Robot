/**
 * @file main.cpp
 * @author Alessandro Falla
 * @brief Proyecto de curso Robótica SENATI
 * @version 1.0.0
 * @date 18/11/2025
 * @copyright nan
 **
 * */
#include <Arduino.h>
#include <math.h>
#include <EEPROM.h>
#include "RobotArm.h"
#include "Kinematics.h"
#include "MotionPlanner.h" 
#include "ProgramStep.h"
#include "ProgramPlayer.h"

// --- OBJETOS GLOBALES ---
RobotArm robot;
Kinematics kinematics;
MotionPlanner planner(robot, kinematics);
ProgramPlayer player(robot, kinematics, planner);

// --- Buffer de Programa en RAM ---
ProgramStep programBuffer[MAX_PROGRAM_STEPS];
// Tamaño de programa actual cuando se está reproduciendo
int currentProgramSize = 0; 
// Tamaño total a reservar en EEPROM
const int EEPROM_SIZE = sizeof(int) + (sizeof(ProgramStep) * MAX_PROGRAM_STEPS);


// --- Telemetría ---
unsigned long previousMillis_telemetry = 0;
const long interval_telemetry = 150;
void enviarDatos(); // Envio de datos periórido a Serial app Python

// --- Prototipos de funciones generales de programa ---

void clearProgram(); // Limpia el programa de Buffer de la RAM
void saveProgramToEEPROM(); // Guarda el programa de Buffer en EEPROM
void loadProgramFromEEPROM(); // Carga el programa de EEPROM al Buffer
void parseRecordCommand(String mensaje); // Comando (R), realiza guardado de posición

//================================================
// SETUP
//================================================
void setup() {
    Serial.begin(115200);
    EEPROM.begin(EEPROM_SIZE);

    // Inicializa el objeto robot
    // Configuración y control de servos, mueve a la posicion incial 
    robot.begin();
    delay(1000);
    
    loadProgramFromEEPROM();
    Serial.println("Sistema de control de Robot listo.");
}


//================================================
// LOOP
//================================================
void loop() {
    // 1. Procesar Comandos Seriales (si hay)
    if (Serial.available()) {
        String mensaje = Serial.readStringUntil('\n');
        mensaje.trim();

        //------------------------------------------------
        // COMANDOS DE REPRODUCCIÓN DE PROGRAMA
        //------------------------------------------------
        if (mensaje.startsWith("C")) {
            clearProgram();
        } 
        else if (mensaje.startsWith("S")) {
            saveProgramToEEPROM();
        }
        else if (mensaje.startsWith("P")) {
            if (player.isPlaying()) {
                Serial.println("Error: El reproductor ya está en marcha.");
            } else if (robot.isMoving() || planner.isMoving()) {
                Serial.println("Error: El robot está ocupado.");
            } else {
                player.start(programBuffer, currentProgramSize);
            }
        }
        else if (mensaje.startsWith("X")) {
            player.stop();
        }
        else if (mensaje.startsWith("R,")) {
            parseRecordCommand(mensaje);
        }
        
        //------------------------------------------------
        // COMANDOS DE MOVIMIENTO DIRECTO (A, G, L)
        //------------------------------------------------
        else if (!player.isPlaying()) {}
            if (mensaje.startsWith("A,")) { 
                //------------------------------------------------
                // COMANDO CINEMÁTICA INVERSA
                // Movimiento hacia ángulos hacia servos, curva de velocidad
                //------------------------------------------------
                mensaje.remove(0, 2);
                float angulos[NUM_SERVOS];
                int index = 0;
                while (index < NUM_SERVOS) {
                    int commaIndex = mensaje.indexOf(',');
                    if (commaIndex == -1) {
                        if(index == NUM_SERVOS - 1) { angulos[index] = mensaje.toFloat(); }
                        index++; break;
                    }
                    angulos[index] = mensaje.substring(0, commaIndex).toFloat();
                    mensaje = mensaje.substring(commaIndex + 1);
                    index++;
                }

                if (index == NUM_SERVOS) { 
                    robot.moveToAngles(angulos, 65.0f);
                }
            
            } else if (mensaje.startsWith("G,")) { 
                //------------------------------------------------
                // COMANDO CINEMÁTICA INVERSA
                // Calcula cinemática inversa, curva de velocidad
                //------------------------------------------------
                mensaje.remove(0, 2);
                float params[8];
                int index = 0;
                while (index < 8) {
                    int commaIndex = mensaje.indexOf(',');
                    if (commaIndex == -1) {
                        if(index == 7) { params[index] = mensaje.toFloat(); }
                        index++; break;
                    }
                    params[index] = mensaje.substring(0, commaIndex).toFloat();
                    mensaje = mensaje.substring(commaIndex + 1);
                    index++;
                }

                if (index == 8) {
                    Serial.printf("IK-Global: Recibido. Calculando...\n");
                    float angulos_solucion[NUM_SERVOS];
                    
                    bool exito = kinematics.calculateIK_Global(
                        params[0], params[1], params[2],
                        params[3], params[4], params[5],
                        params[6], params[7],
                        angulos_solucion);

                    if (exito) {
                        Serial.printf("IK-Global: Solución (%.1f, %.1f, %.1f, %.1f, %.1f)\n", 
                                        angulos_solucion[0], angulos_solucion[1], angulos_solucion[2],
                                        angulos_solucion[3], angulos_solucion[4]);
                        robot.moveToAngles(angulos_solucion, 85.0f);
                    } else {
                        Serial.println("IK-Global: No se encontró solución alcanzable.");
                    }
                } else {
                    Serial.printf("Error: Comando G incompleto. Se esperaban 8 números.\n");
                }
            
            } else if (mensaje.startsWith("L,")) { // Movimiento lineal, 
                //------------------------------------------------
                // COMANDO CINEMÁTICA INVERSA - MOVIMIENTO LINEAL
                // Calcula cinemática inversa y realiza movimiento
                // durante un tiempo definido
                //------------------------------------------------
                mensaje.remove(0, 2);
                float params[9];
                int index = 0;
                while (index < 9) {
                    int commaIndex = mensaje.indexOf(',');
                    if (commaIndex == -1) {
                        if(index == 8) { params[index] = mensaje.toFloat(); }
                        index++; break;
                    }
                    params[index] = mensaje.substring(0, commaIndex).toFloat();
                    mensaje = mensaje.substring(commaIndex + 1);
                    index++;
                }

                if (index == 9) {
                    Serial.printf("IK-Lineal: Recibido. Iniciando movimiento...\n");

                    planner.startLinearMove(
                        params[0], params[1], params[2],
                        params[3], params[4], params[5],
                        params[6], params[7],
                        params[8]);

                } else {
                    Serial.printf("Error: Comando L incompleto. Se esperaban 9 números.\n");
                }
            }
        }
    }


    // 2. Enviar Telemetría (periódicamente)
    unsigned long currentMillis = millis();
    if (currentMillis - previousMillis_telemetry >= interval_telemetry) {
        previousMillis_telemetry = currentMillis;
        if (!planner.isMoving()) {
            enviarDatos();
        }
    }

    // 3. Actualizar los sistemas
    robot.update();
    planner.update();
    player.update();
}

//================================================
// Funciones de Gestión de Programa
//================================================

void clearProgram() {
    currentProgramSize = 0;
    for (int i = 0; i < MAX_PROGRAM_STEPS; i++) {
        programBuffer[i] = ProgramStep();
    }
    Serial.println("Buffer de programa limpiado.");
}

void saveProgramToEEPROM() {
    Serial.println("Guardando programa en EEPROM...");
    EEPROM.put(0, currentProgramSize);
    EEPROM.put(sizeof(int), programBuffer);
    
    if (EEPROM.commit()) {
        Serial.println("Programa guardado.");
    } else {
        Serial.println("Error al guardar en EEPROM.");
    }
}

void loadProgramFromEEPROM() {
    Serial.println("Cargando programa desde EEPROM...");
    EEPROM.get(0, currentProgramSize);

    if (currentProgramSize < 0 || currentProgramSize > MAX_PROGRAM_STEPS) {
        Serial.println("Datos de EEPROM inválidos. Limpiando programa.");
        clearProgram();
        saveProgramToEEPROM();
    } else {
        EEPROM.get(sizeof(int), programBuffer);
        Serial.printf("Programa de %d pasos cargado.\n", currentProgramSize);
    }
}

/**
 * @brief Parsea un comando de grabación (ej: "R,A,90,90...")
 */
void parseRecordCommand(String mensaje) {
    if (currentProgramSize >= MAX_PROGRAM_STEPS) {
        Serial.println("Error: Memoria de programa llena.");
        return;
    }

    mensaje.remove(0, 2); // Quitar "R,"

    ProgramStep& step = programBuffer[currentProgramSize];
    
    char moveType = mensaje.charAt(0);
    step.moveType = moveType;
    
    mensaje.remove(0, 2); // Quitar "A," o "G," o "L," o "W,"

    // Parsear los floats
    int paramIndex = 0;
    while (mensaje.length() > 0 && paramIndex < 9) {
        int commaIndex = mensaje.indexOf(',');
        if (commaIndex == -1) {
            step.params[paramIndex] = mensaje.toFloat();
            paramIndex++;
            break;
        }
        step.params[paramIndex] = mensaje.substring(0, commaIndex).toFloat();
        mensaje = mensaje.substring(commaIndex + 1);
        paramIndex++;
    }

    // --- LÓGICA DE VALIDACIÓN MODIFICADA ---
    if ((moveType == 'A' && paramIndex == 5) ||
        (moveType == 'G' && paramIndex == 8) ||
        (moveType == 'L' && paramIndex == 9) ||
        (moveType == 'W' && paramIndex == 1) ||
        (moveType == 'D' && paramIndex == 2)) 
    {
        currentProgramSize++;
        Serial.printf("Paso %d (Tipo %c) grabado.\n", currentProgramSize, moveType);
    } else {
        Serial.printf("Error: Comando 'R' inválido. Params: %d\n", paramIndex);
        step.moveType = 'E';
    }
}


/**
 * @brief Envía el estado actual del robot (telemetría).
 */
void enviarDatos() {
    
    // 1. Obtener ángulos actuales
    float current_angles[NUM_SERVOS];
    for(int i=0; i<NUM_SERVOS; i++) {
        current_angles[i] = robot.getAngle(i);
    }

    // 2. Calcular FK usando la clase Kinematics
    float pos[3];
    float v_tool[3];
    float euler[3];
    kinematics.getForwardKinematics(current_angles, pos, v_tool, euler);

    // 3. Enviar datos por serial
    Serial.print("A1:"); Serial.print(current_angles[0]);
    Serial.print(",A2:"); Serial.print(current_angles[1]);
    Serial.print(",A3:"); Serial.print(current_angles[2]);
    Serial.print(",A4:"); Serial.print(current_angles[3]);
    Serial.print(",A5:"); Serial.print(current_angles[4]);
    Serial.print(",X:");  Serial.print(pos[0]);
    Serial.print(",Y:");  Serial.print(pos[1]);
    Serial.print(",Z:");  Serial.print(pos[2]);
    Serial.print(",Rx:"); Serial.print(euler[0]);
    Serial.print(",Ry:"); Serial.print(euler[1]);
    Serial.print(",Rz:"); Serial.println(euler[2]);
}