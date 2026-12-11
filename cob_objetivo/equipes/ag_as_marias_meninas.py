rom pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Color, Direction
fr/bin/env p#!/usybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.tools import wait
import sys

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

sentido_negativo = Direction.CLOCKWISE
sentido_positivo = Direction.COUNTERCLOCKWISE

MA = conectar_m(Port.A, sentido_negativo)
MB = conectar_m(Port.B, sentido_negativo)
MC = conectar_m(Port.C)
MD = conectar_m(Port.D)

S1 = conectar_s(Port.S1, ColorSensor)
S2 = conectar_s(Port.S2, ColorSensor)
S3 = conectar_s(Port.S3, UltrasonicSensor)
S4 = conectar_s(Port.S4, UltrasonicSensor)

Kp = 60
Ki = 0
Kd = 10
ajuste_velocidade = 30
velocidade_base = -300
max_integral = 20

integral = 0
erro_anterior = 0
cont_frames = 0
contagem_vermelho = 0
tempo_display = 100
total_checagens = 3
tela_esta_limpa = False

PRETO_S1, PRETO_S2 = 8, 9
frente, tras = -360, 360
ROT_90, ROT_180 = 90, 180

def clamp(valor, minimo, maximo):
    if valor < minimo: return minimo
    if valor > maximo: return maximo
    return valor

def segue_linha():
    global integral, erro_anterior, tela_esta_limpa
    if not tela_esta_limpa:
        ev3.screen.clear()
        tela_esta_limpa = True
    if S1 and S2:
        v_esq = S2.reflection()
        v_dir = S1.reflection()
        erro = v_esq - v_dir
        integral = clamp(integral + erro, -max_integral, max_integral)
        derivada = erro - erro_anterior
        correcao = (Kp * erro) + (Ki * integral) + (Kd * derivada)
        p_esq = clamp(velocidade_base - correcao, -ajuste_velocidade, ajuste_velocidade)
        p_dir = clamp(velocidade_base + correcao, -ajuste_velocidade, ajuste_velocidade)
        MA.dc(int(p_esq))
        MB.dc(int(p_dir))
        erro_anterior = erro
    wait(10)

def parar():
    if MA and MB:
        MA.stop()
        MB.stop()

def mover_frente(rot=3600, v=frente):
    if MA and MB:
        MA.run_angle(v, rot, wait=False)
        MB.run_angle(v, rot, wait=True)

def mover_tras(rot=3600, v=tras):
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

def verificador_de_verde(sensor):
    if not sensor: return False
    r, g, b = sensor.rgb()
    return g > 8 and g > r * 1.3 and g > b * 1.3

def atualizar_display():
    global cont_frames
    cont_frames += 1
    if cont_frames >= tempo_display:
        ev3.screen.clear()
        s1_val = S1.reflection() if S1 else "OFF"
        s2_val = S2.reflection() if S2 else "OFF"
        ev3.screen.draw_text(0, 0, "s1: " + str(s1_val))
        ev3.screen.draw_text(0, 20, "s2: " + str(s2_val))
        cont_frames = 0

def vermelho():
    global contagem_vermelho
    if S1 and S2 and S1.color() == Color.RED and S2.color() == Color.RED:
        for i in range(total_checagens):
            ev3.screen.clear()
            ev3.screen.draw_text(0, 0, "RED CHECK")
            wait(100)
            if S1.color() != Color.RED or S2.color() != Color.RED: return False
            mover_frente(rot=30)
            wait(150)
            mover_tras(rot=30)
            wait(150)
        contagem_vermelho += 3
        ev3.speaker.beep(frequency=440, duration=500)
        return True
    return False

def verde_verde():
    if S1 and S2 and verificador_de_verde(S1) and verificador_de_verde(S2):
        parar()
        for i in range(total_checagens):
            if not verificador_de_verde(S1) or not verificador_de_verde(S2): return False
            mover_frente(rot=25)
            wait(100)
            mover_tras(rot=25)
            wait(100)
        giro_180()
        return True
    return False

def verde_esquerda():
    if S2 and verificador_de_verde(S2):
        parar()
        for i in range(total_checagens):
            if not verificador_de_verde(S2): return False
            mover_frente(rot=30)
            wait(150)
            mover_tras(rot=30)
            wait(150)
        giro_90_esquerda()
        return True
    return False

def verde_direita():
    if S1 and verificador_de_verde(S1):
        parar()
        for i in range(total_checagens):
            if not verificador_de_verde(S1): return False
            mover_frente(rot=30)
            wait(150)
            mover_tras(rot=30)
            wait(150)
        giro_90_direita()
        return True
    return False

ev3.screen.clear()


while True:
    atualizar_display()
    if S1 and S2 and S1.color() == Color.RED and S2.color() == Color.RED:
        vermelho()
    else:
        segue_linha()
