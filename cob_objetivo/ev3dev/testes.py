#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Color, Direction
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

# ==========================================
# MAPEAMENTO DE MOTORES (Atualizado)
# ==========================================
MA = conectar_m(Port.A, sentido_negativo) # Motor Grande Esquerdo
MD = conectar_m(Port.D, sentido_negativo) # Motor Grande Direito
MB = conectar_m(Port.C)                   # Motor Médio 1
MC = conectar_m(Port.B)                   # Motor Médio 2 (Corrigido para Port.B)

# ==========================================
# MAPEAMENTO DE SENSORES
# ==========================================
S1 = conectar_s(Port.S1, ColorSensor)      # Cor - Esquerda
S2 = conectar_s(Port.S2, UltrasonicSensor) # Ultrassônico - Frente/Trás
S3 = conectar_s(Port.S3, UltrasonicSensor) # Ultrassônico - Frente/Trás
S4 = conectar_s(Port.S4, ColorSensor)      # Cor - Direita

Kp = 1.5
Ki = 0
Kd = 0.2
ajuste_velocidade = 10
velocidade_base = 20
max_integral = 20

integral = 0
erro_anterior = 0
cont_frames = 0
contagem_vermelho = 0
tempo_display = 100
total_checagens = 3
tela_esta_limpa = False

frente, tras = -100, 100
ROT_90, ROT_180 = 450, 980

def clamp(valor, minimo, maximo):
    if valor < minimo: return minimo
    if valor > maximo: return maximo
    return valor

def segue_linha():
    global integral, erro_anterior, tela_esta_limpa
    if not tela_esta_limpa:
        ev3.screen.clear()
        tela_esta_limpa = True
    
    # Agora usa S1 (Esquerda) e S4 (Direita) para a linha
    if S1 and S4:
        v_esq = S1.reflection()
        v_dir = S4.reflection()
        erro = v_esq - v_dir
        
        integral = clamp(integral + erro, -max_integral, max_integral)
        derivada = erro - erro_anterior
        correcao = (Kp * erro) + (Ki * integral) + (Kd * derivada)
        
        # SINAIS E CLAMP AJUSTADOS
        p_esq = clamp(velocidade_base + correcao, -100, 100)
        p_dir = clamp(velocidade_base - correcao, -100, 100)
        
        # Usa os novos nomes dos motores: MA (esq) e MD (dir)
        if MA and MD:
            MA.dc(int(p_esq))
            MD.dc(int(p_dir))
            
        erro_anterior = erro
    wait(10)

# Correção: Adicionado novamente o '=20' para evitar erro de execução
def preto_preto(limiar_preto=20):
    # Verifica se a reflexão de ambos os sensores é considerada preta
    if S1 and S4: # Garantia de que os sensores estão conectados
        if S1.reflection() < limiar_preto and S4.reflection() < limiar_preto:
            if MA and MD:
                MA.dc(velocidade_base)
                MD.dc(velocidade_base)
            return True # Retorna True para sabermos que a ação foi ativada
    return False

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
    
    # A lógica principal agora depende dos sensores de cor S1 e S4
    if S1 and S4:
        if verificador_de_verde(S1) and verificador_de_verde(S4):
            verde_verde()
        elif verificador_de_verde(S1):
            verde_esquerda()
        elif verificador_de_verde(S4):
            verde_direita()
        elif vermelho():
            if contagem_vermelho >= 3:
                parar()
                ev3.screen.clear()
                ev3.screen.draw_text(20, 50, "FIM")
                break
        # NOVA CONDIÇÃO ADICIONADA AQUI:
        elif preto_preto():
            # Não precisamos chamar outra função aqui dentro, 
            # pois a própria função preto_preto() já aciona os motores
            pass 
        else:
            segue_linha()
    else:
        ev3.screen.draw_text(0, 80, "ERRO SENSOR COR")
    wait(10)
