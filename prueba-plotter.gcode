(Prueba del plotter - cuadrado de 20x20 mm, primera prueba de hardware)
(Para el puente ESP32 v2.4 + Arduino UNO con Grbl_Pen_Servo 1.1f)
(Uso: python3 enviar_gcode.py prueba-plotter.gcode --api-token TU_TOKEN)
(La pluma sube/baja con Z, no con M3: Z mayor que 0 = arriba, Z 0 = abajo.)
(Si tu servo hace lo contrario, intercambia PEN_SERVO_DOWN y PEN_SERVO_UP)
(en spindle_control.c y recompila. El G4 P0.5 deja que el servo termine.)
G21 G90
G0 Z5 F300
G0 X10 Y10 F800
G1 Z0 F300
G4 P0.5
G1 X30 Y10 F300
G1 X30 Y30 F300
G1 X10 Y30 F300
G1 X10 Y10 F300
G0 Z5 F300
G4 P0.5
G0 X0 Y0 F800
M2
