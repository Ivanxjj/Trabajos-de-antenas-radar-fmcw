import serial
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.signal import windows
import struct
import sys

# -------------------------------------------------------------------------
# 1. CONFIGURACIÓN DEL SISTEMA (Debe coincidir con tu Hardware)
# -------------------------------------------------------------------------
SERIAL_PORT = 'COM7'      
BAUD_RATE = 115200
FS = 25000.0              # Frecuencia de Muestreo (20 kHz)
SAMPLES = 256             # Tamaño del buffer (256)

# --- FÍSICA DEL RADAR ---
C_LUZ = 3e8
F_CENTRAL = 24.125e9      
LAMBDA = C_LUZ / F_CENTRAL

# Ancho de banda (0.7V a 2.5V -> Delta 1.8V * 720MHz/V)
BW = 1.296e9              

# Tiempo de rampa (Onda triangular de 30 Hz -> Subida = 16.66 ms)
T_SWEEP = 0.01666         

# Configuración de Paquetes de Datos
DATA_SIZE = SAMPLES * 2 * 2 # 1024 bytes
HEADER_SIZE = 8 
SYNC_WORD = b'\xff\xff' * 4 

# Umbral de ruido (Ajustar según tu amplificador)
# Si ves distancias locas cuando no hay nada, SUBE este valor.
UMBRAL_MAGNITUD = 100 

# -------------------------------------------------------------------------
# 2. PREPARACIÓN SERIAL
# -------------------------------------------------------------------------
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
    ser.reset_input_buffer()
    print(f"Conectado a {SERIAL_PORT}. Buscando señal...")
except:
    sys.exit("Error: No se pudo abrir el puerto.")

# -------------------------------------------------------------------------
# 3. PREPARACIÓN GRÁFICA
# -------------------------------------------------------------------------
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8))
fig.canvas.manager.set_window_title('Radar FMCW - Dashboard')

# Gráfico 1: Tiempo (Osciloscopio)
x_time = np.arange(SAMPLES)
line_up, = ax1.plot(x_time, np.zeros(SAMPLES), 'g-', label='UP', alpha=0.8)
line_down, = ax1.plot(x_time, np.zeros(SAMPLES), 'r--', label='DOWN', alpha=0.8)
ax1.set_title("Señal Cruda (Tiempo Real)")
ax1.set_ylim(0, 4096)
ax1.set_xlim(0, SAMPLES)
ax1.legend(loc="upper right")
ax1.grid(True, alpha=0.3)

# Gráfico 2: FFT (Espectro)
freqs = np.fft.rfftfreq(SAMPLES, 1/FS)
# Convertir eje X de Hz a Metros directamente
dist_axis = (C_LUZ * T_SWEEP * freqs) / (2 * BW)

line_fft, = ax2.plot(dist_axis, np.zeros(len(dist_axis)), color='cyan', linewidth=2)
ax2.set_title("Espectro de Distancia")
ax2.set_xlabel("Distancia (Metros)")
ax2.set_ylabel("Magnitud FFT")
ax2.set_xlim(0, 2.0)      # Limitado a 2 metros (límite físico del filtro)
ax2.set_ylim(0, 2000)     # Auto-escala dinámica luego
ax2.grid(True, alpha=0.3)

# Textos de Información
txt_dist = ax2.text(0.02, 0.85, "DIST: ---", transform=ax2.transAxes, 
                    fontsize=14, color='lime', bbox=dict(facecolor='black', alpha=0.6))
txt_vel = ax2.text(0.02, 0.70, "VEL:  ---", transform=ax2.transAxes, 
                   fontsize=14, color='yellow', bbox=dict(facecolor='black', alpha=0.6))

# -------------------------------------------------------------------------
# 4. PROCESAMIENTO
# -------------------------------------------------------------------------
def calcular_fft_mag(data):
    # Quitar DC
    data = data - np.mean(data)
    # Ventana Hamming
    data = data * windows.hamming(len(data))
    # FFT y Magnitud
    return np.abs(np.fft.rfft(data))

def update(frame):
    # Limpieza de buffer si se acumula retraso
    if ser.in_waiting > 4000:
        ser.reset_input_buffer()

    # Lógica de Sincronización (Header Search)
    header_found = False
    buffer_scan = b''
    
    if ser.in_waiting > (DATA_SIZE + HEADER_SIZE):
        while ser.in_waiting >= HEADER_SIZE:
            chunk = ser.read(1)
            buffer_scan += chunk
            if len(buffer_scan) > HEADER_SIZE: buffer_scan = buffer_scan[-HEADER_SIZE:]
            
            if buffer_scan == SYNC_WORD:
                header_found = True
                break
        
        if header_found:
            raw_data = ser.read(DATA_SIZE)
            if len(raw_data) == DATA_SIZE:
                try:
                    # Desempaquetar
                    data_int = struct.unpack(f'<{SAMPLES*2}H', raw_data)
                    data_np = np.array(data_int)
                    
                    # Separar Buffers
                    buf_up = data_np[:SAMPLES]
                    buf_down = data_np[SAMPLES:]

                    # Actualizar Osciloscopio
                    line_up.set_ydata(buf_up)
                    line_down.set_ydata(buf_down)

                    # Calcular FFTs
                    mag_up = calcular_fft_mag(buf_up)
                    mag_down = calcular_fft_mag(buf_down)
                    
                    # Promedio para visualización
                    mag_avg = (mag_up + mag_down) / 2
                    line_fft.set_ydata(mag_avg)
                    
                    # Auto-escala Y
                    peak_val = np.max(mag_avg)
                    if peak_val > ax2.get_ylim()[1]: ax2.set_ylim(0, peak_val * 1.2)

                    # --- CÁLCULOS DE FÍSICA ---
                    # Ignoramos las frecuencias muy bajas (ruido cercano a 0m)
                    # Bin 0, 1 y 2 suelen ser ruido DC/Leakage. Empezamos desde el 3.
                    start_bin = 3 
                    
                    # Buscar pico máximo en la zona válida
                    valid_mags = mag_avg[start_bin:]
                    
                    if len(valid_mags) > 0:
                        idx_peak_rel = np.argmax(valid_mags)
                        idx_peak = idx_peak_rel + start_bin
                        
                        peak_magnitude = mag_avg[idx_peak]

                        # ¿Hay señal real o es solo ruido de fondo?
                        if peak_magnitude > UMBRAL_MAGNITUD:
                            # Frecuencias detectadas
                            f_up = freqs[np.argmax(mag_up[start_bin:]) + start_bin]
                            f_down = freqs[np.argmax(mag_down[start_bin:]) + start_bin]
                            
                            # Fórmulas FMCW
                            f_range = (f_up + f_down) / 2.0
                            f_doppler = (f_down - f_up) / 2.0 # Nota: signo depende dirección

                            # Distancia
                            dist = (C_LUZ * T_SWEEP * f_range) / (2.0 * BW)
                            
                            # Velocidad
                            vel = (LAMBDA * f_doppler) / 2.0

                            txt_dist.set_text(f"DIST: {dist:.3f} m")
                            txt_vel.set_text(f"VEL:  {vel:.3f} m/s")
                        else:
                            txt_dist.set_text("DIST: ---")
                            txt_vel.set_text("VEL:  ---")

                except Exception as e:
                    print(e)
                    pass
                    
    return line_up, line_down, line_fft, txt_dist, txt_vel

ani = FuncAnimation(fig, update, interval=1, blit=False)
plt.tight_layout()
plt.show()