# serial_manager.py
import serial
import serial.tools.list_ports
import threading
import time
from queue import Queue # Para comunicación segura entre hilos

class SerialManager:
    """
    Maneja la conexión, lectura y escritura del puerto serial
    en un hilo separado para no bloquear la UI.
    """
    
    def __init__(self, data_callback, log_callback):
        self.esp = None
        self.port = None
        self._stop_thread = False
        self._read_thread = None
        
        # Callbacks: Funciones que la app principal nos pasa
        # para que les notifiquemos de eventos.
        self._data_callback = data_callback # Para líneas de datos ("A1:...")
        self._log_callback = log_callback   # Para líneas de debug/log

    def list_ports(self):
        """Retorna una lista de los puertos COM disponibles."""
        ports = serial.tools.list_ports.comports()
        return [p.device for p in ports]

    def is_open(self):
        """Verifica si el puerto está conectado."""
        return self.esp and self.esp.is_open

    def connect(self, port, baudrate=115200):
        """Intenta conectarse al puerto especificado."""
        if not port or "No hay" in port:
            return False, "No se seleccionó un puerto."
        try:
            self.esp = serial.Serial(port, baudrate, timeout=1)
            self.port = port
            self._stop_thread = False
            
            # Iniciar el hilo de lectura
            self._read_thread = threading.Thread(target=self._read_loop, daemon=True)
            self._read_thread.start()
            return True, f"Conectado a {port}"
            
        except Exception as e:
            return False, f"No se pudo conectar: {e}"

    def disconnect(self):
        """Desconecta el puerto serial y detiene el hilo de lectura."""
        if self.is_open():
            self._stop_thread = True
            if self._read_thread:
                self._read_thread.join(timeout=1.0) # Espera a que el hilo termine
            self.esp.close()
            self.esp = None
            self.port = None

    def send(self, message):
        """Envía un mensaje (string) al ESP32."""
        if self.is_open():
            try:
                self.esp.write(message.encode())
            except Exception as e:
                self._log_callback(f"Error enviando: {e}")

    def _read_loop(self):
        """
        Bucle de lectura que se ejecuta en un hilo separado.
        Lee líneas del ESP32 y las envía a los callbacks.
        """
        while not self._stop_thread:
            try:
                if self.is_open():
                    linea = self.esp.readline().decode().strip()
                    if linea:
                        # Decide a quién notificar:
                        if "A1:" in linea and "X:" in linea:
                            # Es una línea de datos de telemetría
                            self._data_callback(linea)
                        else:
                            # Es un mensaje de log o debug del ESP32
                            self._log_callback(linea)
            except Exception as e:
                if not self._stop_thread:
                    self._log_callback(f"Error de lectura: {e}")
            time.sleep(0.01) # Pequeña pausa