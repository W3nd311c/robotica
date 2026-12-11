#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Color, Direction 
from pybricks.tools import wait

ev3 = EV3Brick()

def conectar_s(porta, classe_sensor):
    try:
        return classe_sensor(porta)
    except:
        return None

def conectar_m(porta, direcao=Direction.CLOCKWISE):
    try:
        return Motor(porta, direcao)
    except:
        return None

MA = conectar_m(Port.A, Direction.CLOCKWISE)
MB = conectar_m(Port.B, Direction.CLOCKWISE) 
MC = conectar_m(Port.C)
MD = conectar_m(Port.D)

S1 = conectar_s(Port.S1, ColorSensor)
S2 = conectar_s(Port.S2, ColorSensor)
S3 = conectar_s(Port.S3, UltrasonicSensor)
S4 = conectar_s(Port.S4, UltrasonicSensor)

frente, tras = -200, 200
ROT_90, ROT_180 = 540, 1350
LIMIAR_PRETO = 15
DISTANCIA_SALTO = 70
tempo_display = 100
total_checagens = 3
contagem_vermelho = 0
contagem_verde = 0



# Parâmetros PID
Kp = 5.0
Ki = 0.01
Kd = 0.5
integral = 0
erro_anterior = 0
velocidade_base = 40  # Percentual de potência (0-100)
max_integral = 100

def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

def segue_linha()
    # Leitura dos sensores (0-100%)
    valor_esq = S1.reflection()
    valor_dir = S2.reflection()
    
    # Erro: diferença entre os sensores
    erro = valor_esq - valor_dir
    
    # Cálculos PID
    integral = clamp(integral + erro, -max_integral, max_integral)
    derivada = erro - erro_anterior
    correcao = (Kp * erro) + (Ki * integral) + (Kd * derivada)
    erro_anterior = erro
    
    # Aplicação de potência (dc usa valor de -100 a 100)
    potencia_esq = clamp(velocidade_base + correcao, -100, 100)
    potencia_dir = clamp(velocidade_base - correcao, -100, 100)
    
    MA.dc(potencia_esq)
    MB.dc(potencia_dir)
    
    wait(10) # Frequência de 100Hz para maior precisão






def led_vermelho():
    ev3.light.on(Color.RED)
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "VERMELHO")

def led_verde():
    ev3.light.on(Color.GREEN)
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "VERDE")

def led_desligado():
    ev3.light.off()
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "DESLIGADO")

ev3.screen.clear()

def beep():
    for i in range(5):
        ev3.speaker.beep()
        ev3.screen.draw_text(50, 50, "BIPE")
        wait(1000)

def parar():
    if MA and MB:
        MA.stop()
        MB.stop()

def mover_frente(rot=360, v=frente):
    if MA and MB:
        MA.run_angle(v, rot, wait=False)
        MB.run_angle(v, rot, wait=True)

def mover_tras(rot=360, v=tras):
    if MA and MB:
        MA.run_angle(v, rot, wait=False)
        MB.run_angle(v, rot, wait=True)

def giro_90_direita():
    if MA and MB:
        MA.run_angle(tras, ROT_90, wait=False)
        MB.run_angle(frente, ROT_90, wait=True)

def giro_90_esquerda():
    if MA and MB:
        MA.run_angle(frente, ROT_90, wait=False)
        MB.run_angle(tras, ROT_90, wait=True)

def giro_180():
    if MA and MB:
        MA.run_angle(frente, ROT_180, wait=False)
        MB.run_angle(tras, ROT_180, wait=True)      

def vermelho():
    global contagem_vermelho
    if S1 and S2 and S1.color() == Color.RED and S2.color() == Color.RED:
        ev3.light.on(Color.RED)
        
        for i in range(total_checagens):
            ev3.screen.clear()
            ev3.screen.draw_text(0, 0, "S1: " + str(S1.color()))
            ev3.screen.draw_text(0, 20, "S2: " + str(S2.color()))
            ev3.screen.draw_text(0, 65, "CHECAGEM: " + str(i + 1) + "/" + str(total_checagens))
            wait(100)

            if S1.color() != Color.RED or S2.color() != Color.RED:
                ev3.light.on(Color.GREEN)
                return False

            mover_tras()
            wait(150)
            mover_frente()
            wait(150)

        contagem_vermelho += 1
        ev3.light.on(Color.RED)
        ev3.speaker.beep(frequency=440, duration=500)
        return True
    return False

def verde():
    global contagem_verde
    if S1 and S2 and S1.color() == Color.GREEN and S2.color() == Color.GREEN:
        ev3.light.on(Color.GREEN)
        
        for i in range(total_checagens):
            ev3.screen.clear()
            ev3.screen.draw_text(0, 0, "S1: " + str(S1.color()))
            ev3.screen.draw_text(0, 20, "S2: " + str(S2.color()))
            ev3.screen.draw_text(0, 65, "CHECAGEM: " + str(i + 1) + "/" + str(total_checagens))
            wait(100)

            if S1.color() != Color.GREEN or S2.color() != Color.GREEN:
                ev3.light.on(Color.GREEN)
                return False

            mover_tras(rot=60)
            wait(150)
            mover_frente(rot=50)
            wait(150)
            
        contagem_verde += 1
        ev3.light.on(Color.GREEN)
        ev3.speaker.beep(frequency=440, duration=500)
        return True
    return False

cont_frames = 0 

def atualizar_display():
    global cont_frames
    cont_frames += 1
    
    if cont_frames >= tempo_display:
        ev3.screen.clear()
        
        s1_val = S1.reflection() if S1 else "OFF"
        s2_val = S2.reflection() if S2 else "OFF"
        
        s3_val = S3.distance() if S3 else "OFF"
        s4_val = S4.distance() if S4 else "OFF"
        
        m3_ang = MC.angle() if MC else "OFF"
        m4_ang = MD.angle() if MD else "OFF"

        ev3.screen.draw_text(0, 0,   "s1: " + str(s1_val))
        ev3.screen.draw_text(0, 20,  "s2: " + str(s2_val))
        ev3.screen.draw_text(0, 40,  "s3: " + str(s3_val))
        ev3.screen.draw_text(0, 60,  "s4: " + str(s4_val))
        ev3.screen.draw_text(0, 80,  "m3: " + str(m3_ang))
        ev3.screen.draw_text(0, 100, "m4: " + str(m4_ang))
        
        cont_frames = 0

while True:
    atualizar_display()
    if vermelho():
        parar()
        ev3.speaker.beep()
        break
    elif verde():
        giro_180()
    else:
        segue_linha()
        atualizar_display()
        
    wait(10)
