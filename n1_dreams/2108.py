# ==============================================================================
# 1. IMPORTACOES INICIAIS
# ==============================================================================
import hub
from hub import light_matrix, port, motion_sensor
from time import sleep, time
import runloop
import color_sensor
import color
import motor
import distance_sensor
import math

# ==============================================================================
# 2. DEFINICOES DE PORTAS (HARDWARE)
# ==============================================================================
motor_esquerda = port.A
motor_direita = port.B
#motor_garra = port.E# Motor para recolher as vitimas
sensor_esquerda = port.C
sensor_direita = port.D
sensor_frente = port.F

# ==============================================================================
# 3. VARIAVEIS GLOBAIS DE CONTROLE E SETUP DA MONTAGEM
# ==============================================================================
# Controle de Montagem (Altere aqui se trocar a posicao do Hub ou Motores)
SENTIDO_GLOBAL = 1        # 1 para normal, -1 se o robo andar para tras
LADO_DESVIO = "esquerda"    # "esquerda" ou "direita" (lado para iniciar o obstaculo)
SINAL_SUBIDA = 1        # 1 para normal, -1 se o pitch ler negativo ao subir
TOLERANCIA_INCLINACAO = 15.0 # Graus maximos de inclinacao para ler a cor prata
LIMITE_RAMPA = 10.0        # Acima de 10 graus entende que iniciou a rampa
# Definicao automatica de polaridade
POLARIDADE_ESQ = -1 * SENTIDO_GLOBAL
POLARIDADE_DIR = 1 * SENTIDO_GLOBAL
# Cores
preto = color.BLACK
branco = color.WHITE
verde = color.GREEN
vermelho = color.RED
prata_minimo = (995, 995, 995, 95)
prata_maximo = (1024, 1024, 1024, 100)
# Velocidades
vel_padrao = 150
vel_giro = 150    # Reduzido para evitar deslizamento (drift) nos giros
vel_branco = 200
vel_resgate = 500
# Velocidades Dinamicas (Rampas)
VELOCIDADE_SUBIDA = 250
VELOCIDADE_DESCIDA = 40
velocidade_base = 250
# Constantes do PID
Kp = 15
Ki = 0
Kd = 0.1
max_power = 1000
ganho_extra = 0.2
max_integral = 1000
# Distancias de Seguranca
DISTANCIA_LIMITE_RESGATE = 600# 60 mm (em mm)
DISTANCIA_PAREDE_PLANO_B = 1500 # 150 mm (espaco aberto)

# ==============================================================================
# 4. VARIAVEIS DE ODOMETRIA
# ==============================================================================
pos_x = 0.0
pos_y = 0.0
graus_por_cm = 20.0

# ==============================================================================
# 5. FUNCOES MATEMATICAS E SENSORES APRIMORADOS
# ==============================================================================
def obter_yaw():
    try:
        yaw, pitch, roll = motion_sensor.tilt_angles()
        return yaw / 10.0
    except Exception:
        return 0.0

def obter_pitch():
    # Multiplica pelo SINAL_SUBIDA: Positivo = Subindo | Negativo = Descendo
    try:
        yaw, pitch, roll = motion_sensor.tilt_angles()
        return (pitch / 10.0) * SINAL_SUBIDA
    except Exception:
        return 0.0

def robo_esta_plano():
    # Retorna True apenas se o robo nao estiver subindo/descendo ou tombado
    try:
        yaw, pitch, roll = motion_sensor.tilt_angles()
        pitch_graus = pitch / 10.0
        roll_graus = roll / 10.0
        return abs(pitch_graus) < TOLERANCIA_INCLINACAO and abs(roll_graus) < TOLERANCIA_INCLINACAO
    except Exception:
        return True

def verificar_prata():
    # Nao le prata se estiver na rampa (evita reflexo falso do tapete inclinado)
    if not robo_esta_plano():
        return False

    rgb_esq = color_sensor.rgbi(sensor_esquerda)
    rgb_dir = color_sensor.rgbi(sensor_direita)
    esq_prata = (prata_minimo <= rgb_esq <= prata_maximo)
    dir_prata = (prata_minimo <= rgb_dir <= prata_maximo)
    return esq_prata or dir_prata

def ler_ultrassonico():
    return distance_sensor.distance(sensor_frente)

def calcular_delta_yaw(yaw_atual, yaw_inicial):
    diff = yaw_atual - yaw_inicial
    while diff > 180: diff -= 360
    while diff < -180: diff += 360
    return diff

def calcular_distancia(x1, y1, x2, y2):
    return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)

def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

# ==============================================================================
# 6. FUNCOES DE MOVIMENTO
# ==============================================================================
def rodar_motores(vel_esq, vel_dir):
    motor.run(motor_esquerda, int(vel_esq * POLARIDADE_ESQ))
    motor.run(motor_direita, int(vel_dir * POLARIDADE_DIR))

def parar_motores():
    motor.stop(motor_direita)
    motor.stop(motor_esquerda)

async def mover_frente(graus, vel=vel_padrao):
    vel = abs(vel)
    motor.run_for_degrees(motor_direita, graus, int(vel * POLARIDADE_DIR))
    await motor.run_for_degrees(motor_esquerda, graus, int(vel * POLARIDADE_ESQ))

async def mover_tras(graus, vel=vel_padrao):
    vel = abs(vel)
    motor.run_for_degrees(motor_direita, graus, int(-vel * POLARIDADE_DIR))
    await motor.run_for_degrees(motor_esquerda, graus, int(-vel * POLARIDADE_ESQ))

async def girar_com_giroscopio(angulo_desejado, direcao):
    parar_motores()
    yaw_inicial = obter_yaw()
    await runloop.sleep_ms(50)
    vel = abs(vel_giro)
    vel_esq = -vel if direcao == "esquerda" else vel
    vel_dir = vel if direcao == "esquerda" else -vel
    rodar_motores(vel_esq, vel_dir)
    while abs(calcular_delta_yaw(obter_yaw(), yaw_inicial)) < angulo_desejado:
        await runloop.sleep_ms(10)
    parar_motores()
    await runloop.sleep_ms(100)

def atualizar_odometria(graus_andados):
    global pos_x, pos_y
    distancia_cm = graus_andados / graus_por_cm
    yaw_atual = obter_yaw()
    pos_x += distancia_cm * math.cos(math.radians(yaw_atual))
    pos_y += distancia_cm * math.sin(math.radians(yaw_atual))

# ==============================================================================
# 7. ROTINAS ESPECIAIS (OBSTACULO E SALA DE RESGATE)
# ==============================================================================
async def checagem(tipo_leitura):
    # Validacao em tripla checagem para evitar falsos positivos
    parar_motores()
    total_checagens = 3
    graus_wiggle = 15
    for i in range(total_checagens):
        cor_esq = color_sensor.color(sensor_esquerda)
        cor_dir = color_sensor.color(sensor_direita)

        if tipo_leitura == "verde_duplo" and (cor_esq != verde or cor_dir != verde): return False
        elif tipo_leitura == "verde_esquerda" and (cor_dir == verde or cor_esq != verde): return False
        elif tipo_leitura == "verde_direita" and (cor_esq == verde or cor_dir != verde): return False
        elif tipo_leitura == "preto_preto" and (cor_esq != preto and cor_dir != preto): return False
        elif tipo_leitura == "prata" and not verificar_prata(): return False

        await mover_frente(graus_wiggle, 200)
        await runloop.sleep_ms(80)
        await mover_tras(graus_wiggle, 200)
        await runloop.sleep_ms(80)

    return True

async def desviar_obstaculo():
    print("---> OBSTACULO! Iniciando desvio em C.")
    yaw_inicial = obter_yaw()

    dir_1 = LADO_DESVIO
    dir_oposta = "esquerda" if LADO_DESVIO == "direita" else "direita"

    # 1. Recuar 10 cm (Evita colidir a garra/roda ao girar)
    await mover_tras(int(10 * graus_por_cm), vel_padrao)

    # 2. Girar 90 para sair da pista
    await girar_com_giroscopio(90, dir_1)

    # 3. Andar 30 cm
    await mover_frente(int(30 * graus_por_cm), vel_padrao)

    # 4. Girar 90 paralelo a pista
    await girar_com_giroscopio(90, dir_oposta)

    # 5. Andar 40 cm (ultrapassa obstaculo de 40cm com folga)
    await mover_frente(int(40 * graus_por_cm), vel_padrao)

    # 6. Girar 90 voltando a direcao da pista
    await girar_com_giroscopio(90, dir_oposta)

    # 7. Andar 20 cm
    await mover_frente(int(20 * graus_por_cm), vel_padrao)

    # 8. Giro Final: Varredura procurando a linha
    print("---> Procurando a linha...")
    parar_motores()
    await runloop.sleep_ms(50)

    vel = abs(vel_giro)
    vel_esq = -vel if dir_1 == "esquerda" else vel
    vel_dir = vel if dir_1 == "esquerda" else -vel

    linha_encontrada = False
    yaw_giro_1 = obter_yaw()

    rodar_motores(vel_esq, vel_dir)

    # Tenta girar ate 90 graus procurando preto
    while abs(calcular_delta_yaw(obter_yaw(), yaw_giro_1)) < 90:
        if color_sensor.color(sensor_esquerda) == preto or color_sensor.color(sensor_direita) == preto:
            linha_encontrada = True
            break
        await runloop.sleep_ms(10)
    parar_motores()

    # 9. Fallback 1: Varre mais 30 graus na mesma direcao
    if not linha_encontrada:
        print("---> Fallback 1: Varrendo +30 graus...")
        yaw_giro_2 = obter_yaw()
        rodar_motores(vel_esq, vel_dir)
        while abs(calcular_delta_yaw(obter_yaw(), yaw_giro_2)) < 30:
            if color_sensor.color(sensor_esquerda) == preto or color_sensor.color(sensor_direita) == preto:
                linha_encontrada = True
                break
            await runloop.sleep_ms(10)
        parar_motores()

    # 10. Fallback 2: Varre direcao oposta indefinidamente
    if not linha_encontrada:
        print("---> Fallback 2: Procurando do outro lado...")
        vel_esq_op = vel if dir_1 == "esquerda" else -vel
        vel_dir_op = -vel if dir_1 == "esquerda" else vel
        rodar_motores(vel_esq_op, vel_dir_op)
        while True:
            if color_sensor.color(sensor_esquerda) == preto or color_sensor.color(sensor_direita) == preto:
                break
            await runloop.sleep_ms(10)
        parar_motores()

    # 11. Realinhamento Final (Trava no angulo exato que tinha antes do obstaculo)
    print("---> Realinhando yaw...")
    delta_final = calcular_delta_yaw(yaw_inicial, obter_yaw())
    if abs(delta_final) > 3:
        dir_correcao = "direita" if delta_final > 0 else "esquerda"
        await girar_com_giroscopio(abs(delta_final), dir_correcao)

async def plano_b_fuga():
    print("---> PLANO B: Procurando a saida...")
    parar_motores()

    await girar_com_giroscopio(90, "direita")
    dist_dir = ler_ultrassonico()
    yaw_dir = obter_yaw()

    await girar_com_giroscopio(180, "esquerda")
    dist_esq = ler_ultrassonico()
    yaw_esq = obter_yaw()

    await girar_com_giroscopio(90, "direita")

    angulo_fuga = None
    if dist_dir is not None and dist_dir > DISTANCIA_PAREDE_PLANO_B:
        angulo_fuga = yaw_dir
    elif dist_esq is not None and dist_esq > DISTANCIA_PAREDE_PLANO_B:
        angulo_fuga = yaw_esq

    if angulo_fuga is not None:
        print("---> ABERTURA DETECTADA. Direcionando para saida.")
        delta_giro = calcular_delta_yaw(angulo_fuga, obter_yaw())
        direcao = "direita" if delta_giro > 0 else "esquerda"
        await girar_com_giroscopio(abs(delta_giro), direcao)

        rodar_motores(vel_resgate, vel_resgate)
        while True:
            if color_sensor.color(sensor_esquerda) == preto or color_sensor.color(sensor_direita) == preto:
                break
            await runloop.sleep_ms(10)

    await mover_frente(150, vel_padrao)

async def resgate_estrategia():
    global pos_x, pos_y
    print("---> INICIANDO RESGATE: 60s")
    tempo_inicio = time()
    coord_entrada_x, coord_entrada_y = pos_x, pos_y
    coord_saida_x, coord_saida_y = None, None
    await mover_frente(150, vel_resgate)
    atualizar_odometria(150)

    while True:
        cor_esq = color_sensor.color(sensor_esquerda)
        cor_dir = color_sensor.color(sensor_direita)
        distancia = ler_ultrassonico()
        tempo_decorrido = time() - tempo_inicio

        # 1. TEMPO ESGOTADO - MODO FUGA
        if tempo_decorrido >= 60.0:
            print("---> TEMPO ESGOTADO! MODO FUGA.")
            await plano_b_fuga()
            return

        # 2. ZONA DE EXCLUSAO DA ENTRADA
        dist_entrada = calcular_distancia(pos_x, pos_y, coord_entrada_x, coord_entrada_y)
        if tempo_decorrido > 5.0 and dist_entrada < 10.0:
            print("---> ZONA DE EXCLUSAO. Desviando...")
            parar_motores()
            await mover_tras(80, vel_resgate)
            atualizar_odometria(-80)
            await girar_com_giroscopio(150, "direita")
            continue

        # 3. ENCONTROU A SAIDA PREMATURAMENTE
        if cor_esq == preto or cor_dir == preto:
            print("---> SAIDA MAPEADA!")
            coord_saida_x, coord_saida_y = pos_x, pos_y
            parar_motores()
            await mover_tras(100, vel_resgate)
            atualizar_odometria(-100)
            await girar_com_giroscopio(120, "direita")
            continue

        # 4. MAPEAMENTO DE CORES
        if cor_esq == verde or cor_dir == verde:
            print("---> ZONA VERDE!")
            await mover_tras(50, vel_resgate)
            await girar_com_giroscopio(90, "direita")
        elif cor_esq == vermelho or cor_dir == vermelho:
            print("---> ZONA VERMELHA!")
            await mover_tras(50, vel_resgate)
            await girar_com_giroscopio(90, "direita")
        elif verificar_prata():
            print("---> PRATA ACIDENTAL. Recuando.")
            await mover_tras(100, vel_resgate)
            atualizar_odometria(-100)
            await girar_com_giroscopio(180, "direita")
        elif distancia is not None and distancia < DISTANCIA_LIMITE_RESGATE:
            print("---> PAREDE DETECTADA.")
            await mover_tras(80, vel_resgate)
            atualizar_odometria(-80)
            await girar_com_giroscopio(120, "esquerda")
        else:
            rodar_motores(vel_resgate, vel_resgate)
            atualizar_odometria(5)

        await runloop.sleep_ms(10)

# ==============================================================================
# 8. LOOP PRINCIPAL (PID + VELOCIDADE DINAMICA)
# ==============================================================================
async def main():
    motion_sensor.reset_yaw(0)
    await runloop.sleep_ms(100)
    integral = 0
    erro_anterior = 0

    while True:
        distancia = ler_ultrassonico()
        cor_esq = color_sensor.color(sensor_esquerda)
        cor_dir = color_sensor.color(sensor_direita)

        # 1. OBSTACULO
        if distancia is not None and 0 < distancia < 50: # Ajuste para 6 cm
            await desviar_obstaculo()

        # 2. VERDE (Cruzamentos)
        elif cor_esq == verde or cor_dir == verde:
            if cor_esq == verde and cor_dir == verde:
                if await checagem("verde_duplo"):
                    await mover_frente(190)
                    await girar_com_giroscopio(460, "direita")

        # 3. VERDE_ESQUERDA
            elif cor_esq == verde:
                if await checagem("verde_esquerda"):
                    await mover_tras(160)
                    await girar_com_giroscopio(90, "esquerda")

        # 4. VERDE_DIREITA
            elif cor_dir == verde:
                if await checagem("verde_direita"):
                    await mover_frente(160)
                    await girar_com_giroscopio(90, "direita")

        # 5. SALA DE RESGATE (PRATA)
        elif verificar_prata():
            if await checagem("prata"):
                await resgate_estrategia()

        # 6. FIM DE PISTA (VERMELHO)
        elif cor_dir == vermelho or cor_esq == vermelho:
            parar_motores()
            break

        # 7. SEGUIDOR DE LINHA (PID DINAMICO)
        else:
            valor_esq = color_sensor.reflection(sensor_esquerda)
            valor_dir = color_sensor.reflection(sensor_direita)
            erro = valor_esq - valor_dir
            # Checa inclinacao para decidir forca do motor
            pitch_atual = obter_pitch()
            if pitch_atual > LIMITE_RAMPA:
                vel_dinamica = VELOCIDADE_SUBIDA
            elif pitch_atual < -LIMITE_RAMPA:
                vel_dinamica = VELOCIDADE_DESCIDA
            else:
                vel_dinamica = velocidade_base

            # Controle
            if -10 < erro < 10:
                rodar_motores(vel_dinamica + 50, vel_dinamica + 50)
            else:
                integral = clamp(integral + erro, -max_integral, max_integral)
                derivada = erro - erro_anterior
                correcao = ganho_extra * (Kp * erro + Ki * integral + Kd * derivada)
                erro_anterior = erro

                vel_esq = clamp(vel_dinamica + correcao, -max_power, max_power)
                vel_dir = clamp(vel_dinamica - correcao, -max_power, max_power)

                rodar_motores(vel_esq, vel_dir)

        await runloop.sleep_ms(10)

runloop.run(main())
