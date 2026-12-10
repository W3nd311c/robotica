# ==============================================================================
# SEÇÃO 1: IMPORTAÇÃO DE BIBLIOTECAS
# Modifique aqui se precisar adicionar novas funções de hardware, matemática ou tempo.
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
# SEÇÃO 2: CONFIGURAÇÃO DE HARDWARE E PORTAS
# Altere as letras das portas caso a montagem física dos motores/sensores mude.
motor_esquerda = port.B# Motor de tração esquerdo
motor_direita = port.A    # Motor de tração direito
motor_garra = port.E    # Motor atuador/mecanismo auxiliar
sensor_esquerda = port.C# Sensor de cor/reflexão esquerdo (pista/resgate)
sensor_direita = port.D# Sensor de cor/reflexão direito (pista/resgate)
sensor_frente = port.F    # Sensor ultrassônico frontal

# ==============================================================================
# SEÇÃO 3: VARIÁVEIS DE CONFIGURAÇÃO E PARÂMETROS AJUSTÁVEIS
# Esta é a seção principal para calibração rápida de desempenho, velocidades e PID.
# --- Inversão de Orientação e Polaridade ---
SENTIDO_GLOBAL = -1        # Alterna direção base (1 ou -1)
LADO_DESVIO = "direita"    # Lado preferencial para desviar de obstáculos na pista
SINAL_SUBIDA = 1        # Inverte a leitura de inclinação do giroscópio se necessário
POLARIDADE_ESQ = -1 * SENTIDO_GLOBAL
POLARIDADE_DIR = 1 * SENTIDO_GLOBAL
# --- Calibração da Cor Prata (Área de Resgate) ---
# Modifique estes valores de acordo com a leitura RGBI da sala de prova.
prata_minimo = (995, 995, 995, 95)
prata_maximo = (1024, 1024, 1024, 100)
# Constantes de Cores Padrão do Hub
preto = color.BLACK
branco = color.WHITE
verde = color.GREEN
vermelho = color.RED
# --- Velocidades Globais ---
vel_padrao = 200    # Velocidade geral para manobras simples
vel_giro = 100    # Velocidade dos giros por giroscópio (menor = mais preciso)
vel_resgate = 300# Velocidade de deslocamento na sala de resgate
vel_lenta = 150   # Velocidade de manobra delicada / recuo lento
# --- Velocidades Dinâmicas para Rampas ---
VELOCIDADE_SUBIDA = 250# Potência extra para subir rampas
VELOCIDADE_DESCIDA = 40# Velocidade reduzida para não disparar na descida
velocidade_base = 150    # Velocidade base do seguidor de linha em terreno plano
TOLERANCIA_INCLINACAO = 15.0 # Ângulo limite para considerar robô em aclive/declive
LIMITE_RAMPA = 10.0        # Ângulo a partir do qual ativa modo rampa
# --- Constantes do Controle PID (Seguidor de Linha) ---
# Kp: Resposta proporcional ao erro atual.
# Ki: Acúmulo de erro ao longo do tempo (corrige desvios sistemáticos).
# Kd: Previsão de tendência do erro (suaviza oscilações brustas).
Kp = 100
Ki = 1
Kd = 0.1
max_power = 1000    # Trava de segurança para potência dos motores
ganho_extra = 0.1   # Escalar global de correção
max_integral = 1000  # Anti-windup (evita saturação da parte Integrativa)

# ==============================================================================
# SEÇÃO 4: ODOMETRIA E LEITURA AUXILIAR DE SENSORES
# Funções de suporte para calcular inclinação, posição (X, Y) e leituras limpas.
pos_x = 0.0
pos_y = 0.0
graus_por_cm = 20.0    # Constante de conversão: graus do motor para cm rodados
mapa_coordenadas = []# Armazena registros de pontos [tipo, x, y]
def obter_yaw():
    """Retorna o ângulo de rotação (Yaw) normalizado em graus."""
    try:
        yaw, pitch, roll = motion_sensor.tilt_angles()
        return yaw / 10.0
    except Exception:
        return 0.0

def obter_pitch():
    """Retorna a inclinação vertical (Pitch) para detecção de rampas."""
    try:
        yaw, pitch, roll = motion_sensor.tilt_angles()
        return (pitch / 10.0) * SINAL_SUBIDA
    except Exception:
        return 0.0

def robo_esta_plano():
    """Verifica se o robô está em superfície plana para evitar falsas leituras de prata."""
    try:
        yaw, pitch, roll = motion_sensor.tilt_angles()
        return abs(pitch / 10.0) < TOLERANCIA_INCLINACAO and abs(roll / 10.0) < TOLERANCIA_INCLINACAO
    except Exception:
        return True

def verificar_prata():
    """Valida se os sensores de cor detectam reflexão compatível com alumínio/prata."""
    if not robo_esta_plano():
        return False
    rgb_esq = color_sensor.rgbi(sensor_esquerda)
    rgb_dir = color_sensor.rgbi(sensor_direita)
    esq_prata = (prata_minimo <= rgb_esq <= prata_maximo)
    dir_prata = (prata_minimo <= rgb_dir <= prata_maximo)
    return esq_prata or dir_prata

def ler_ultrassonico():
    """Lê a distância em milímetros do sensor frontal."""
    return distance_sensor.distance(sensor_frente)

def calcular_delta_yaw(yaw_atual, yaw_inicial):
    """Calcula a variação angular considerando a quebra do ciclo trigonométrico (-180 a 180)."""
    diff = yaw_atual - yaw_inicial
    while diff > 180: diff -= 360
    while diff < -180: diff += 360
    return diff

def clamp(val, min_val, max_val):
    """Restringe um valor dentro de um intervalo mínimo e máximo."""
    return max(min(val, max_val), min_val)

def atualizar_odometria(graus_andados):
    """Atualiza a posição estimada (X, Y) do robô na arena com base no movimento e ângulo."""
    global pos_x, pos_y
    distancia_cm = graus_andados / graus_por_cm
    yaw_atual = obter_yaw()
    pos_x += distancia_cm * math.cos(math.radians(yaw_atual))
    pos_y += distancia_cm * math.sin(math.radians(yaw_atual))

# ==============================================================================
# SEÇÃO 5: FUNÇÕES PRIMITIVAS DE MOVIMENTO
# Blocos básicos para acionamento individual, rotação com giroscópio e deslocamentos.
def rodar_motores(vel_esq, vel_dir):
    """Aplica potências aos motores considerando a polaridade de montagem."""
    motor.run(motor_esquerda, int(vel_esq * POLARIDADE_ESQ))
    motor.run(motor_direita, int(vel_dir * POLARIDADE_DIR))

def parar_motores():
    """Parada imediata de ambos os motores principais."""
    motor.stop(motor_direita)
    motor.stop(motor_esquerda)

async def mover_frente(graus, vel=vel_padrao):
    """Avança uma quantidade específica de graus de rotação do motor."""
    vel = abs(vel)
    motor.run_for_degrees(motor_direita, graus, int(vel * POLARIDADE_DIR))
    await motor.run_for_degrees(motor_esquerda, graus, int(vel * POLARIDADE_ESQ))

async def mover_tras(graus, vel=vel_padrao):
    """Recua uma quantidade específica de graus de rotação do motor."""
    vel = abs(vel)
    motor.run_for_degrees(motor_direita, graus, int(-vel * POLARIDADE_DIR))
    await motor.run_for_degrees(motor_esquerda, graus, int(-vel * POLARIDADE_ESQ))

async def girar_com_giroscopio(angulo_desejado, direcao):
    """Realiza giro no próprio eixo monitorado ativamente pelo giroscópio."""
    parar_motores()
    yaw_inicial = obter_yaw()
    await runloop.sleep_ms(50)
    vel = abs(vel_giro)
    vel_esq = -vel if direcao == "esquerda" else vel
    vel_dir = vel if direcao == "esquerda" else -vel
    rodar_motores(vel_esq, vel_dir)
    # Mantém o giro até atingir a margem do ângulo desejado
    while abs(calcular_delta_yaw(obter_yaw(), yaw_inicial)) < (angulo_desejado - 3):
        await runloop.sleep_ms(10)
    parar_motores()
    await runloop.sleep_ms(100)

# ==============================================================================
# SEÇÃO 6: SUB-ROTINAS E LÓGICAS ESPECIAIS DE NAVEGAÇÃO
# Rotinas para confirmações, desvio de obstáculos na pista e a Sala de Resgate.
async def checagem(tipo_leitura):
    """Confirmação com parada para evitar falsos positivos nos sensores de cor."""
    parar_motores()
    await runloop.sleep_ms(50)
    cor_esq = color_sensor.color(sensor_esquerda)
    cor_dir = color_sensor.color(sensor_direita)
    if tipo_leitura == "verde_duplo" and (cor_esq != verde or cor_dir != verde): return False
    elif tipo_leitura == "verde_esquerda" and (cor_dir == verde or cor_esq != verde): return False
    elif tipo_leitura == "verde_direita" and (cor_esq == verde or cor_dir != verde): return False
    elif tipo_leitura == "preto_preto" and (cor_esq != preto and cor_dir != preto): return False
    elif tipo_leitura == "prata" and not verificar_prata(): return False
    return True

async def desviar_obstaculo():
    """Manobra completa para contornar obstáculo físico no meio da pista e relocalizar a linha."""
    print("---> OBSTACULO! Iniciando desvio.")
    yaw_inicial = obter_yaw()
    dir_1 = LADO_DESVIO
    dir_oposta = "esquerda" if LADO_DESVIO == "direita" else "direita"
    # Trajetória retangular em volta do obstáculo
    await mover_tras(100, vel_padrao)
    await girar_com_giroscopio(90, dir_1)
    await mover_frente(400, vel_padrao)
    await girar_com_giroscopio(90, dir_oposta)
    await mover_frente(1000, vel_padrao)
    await girar_com_giroscopio(90, dir_oposta)
    await mover_frente(400, vel_padrao)
    parar_motores()
    await runloop.sleep_ms(50)
    # Busca pela linha preta na volta
    vel_busca = 70
    vel_esq = -vel_busca if dir_1 == "esquerda" else vel_busca
    vel_dir = vel_busca if dir_1 == "esquerda" else -vel_busca
    linha_encontrada = False
    yaw_giro_1 = obter_yaw()
    rodar_motores(vel_esq, vel_dir)
    def achou_linha():
        ref_esq = color_sensor.reflection(sensor_esquerda) < 40
        ref_dir = color_sensor.reflection(sensor_direita) < 40
        cor_preta = (color_sensor.color(sensor_esquerda) == preto or color_sensor.color(sensor_direita) == preto)
        return ref_esq or ref_dir or cor_preta
    # Varredura angular 1
    while abs(calcular_delta_yaw(obter_yaw(), yaw_giro_1)) < 90:
        if achou_linha():
            linha_encontrada = True
            break
        await runloop.sleep_ms(10)
    parar_motores()
    # Varredura angular 2 (caso falhe a primeira)
    if not linha_encontrada:
        yaw_giro_2 = obter_yaw()
        rodar_motores(vel_esq, vel_dir)
        while abs(calcular_delta_yaw(obter_yaw(), yaw_giro_2)) < 45:
            if achou_linha():
                linha_encontrada = True
                break
            await runloop.sleep_ms(10)
        parar_motores()
    # Retorno de segurança
    if not linha_encontrada:
        vel_esq_op = vel_busca if dir_1 == "esquerda" else -vel_busca
        vel_dir_op = -vel_busca if dir_1 == "esquerda" else vel_busca
        rodar_motores(vel_esq_op, vel_dir_op)
        while True:
            if achou_linha():
                break
            await runloop.sleep_ms(10)
        parar_motores()
    # Alinha novamente com o rumo inicial da pista
    delta_final = calcular_delta_yaw(yaw_inicial, obter_yaw())
    if abs(delta_final) > 3:
        dir_correcao = "direita" if delta_final > 0 else "esquerda"
        await girar_com_giroscopio(abs(delta_final), dir_correcao)

async def resgate_estrategIA():
    """Estratégia autônoma de navegação e varredura na Sala de Resgate."""
    global pos_x, pos_y, mapa_coordenadas
    print("---> INICIANDO ESTRATEGIA DE RESGATE")
    mapa_coordenadas.append(["entrada", pos_x, pos_y])
    # Avança para entrar totalmente na área
    await mover_frente(200, vel_resgate)
    atualizar_odometria(200)
    tempo_parado = time()
    pos_x_ant = pos_x
    pos_y_ant = pos_y
    while True:
        cor_esq = color_sensor.color(sensor_esquerda)
        cor_dir = color_sensor.color(sensor_direita)
        distancia = ler_ultrassonico()
        # --- SISTEMA ANTI-TRAVAMENTO ---
        # Recovers robot if stuck in the same position for > 1.5 seconds.
        dist_movida = math.sqrt((pos_x - pos_x_ant)**2 + (pos_y - pos_y_ant)**2)
        if dist_movida > 3.0:
            pos_x_ant = pos_x
            pos_y_ant = pos_y
            tempo_parado = time()
        if (time() - tempo_parado) > 1.5:
            print("---> ROBO PRESO (>1.5s)! Recuando e virando 150 graus.")
            parar_motores()
            await mover_tras(360, vel_resgate)
            atualizar_odometria(-360)
            await girar_com_giroscopio(150, "esquerda")
            tempo_parado = time()
            pos_x_ant = pos_x
            pos_y_ant = pos_y
            continue
        # --- CASO 1: PAREDE / CANTO / ÁREA VERDE OU VERMELHA ---
        if cor_esq == verde or cor_dir == verde or cor_esq == vermelho or cor_dir == vermelho:
            parar_motores()
            tipo_cor = "verde" if (cor_esq == verde or cor_dir == verde) else "vermelho"
            mapa_coordenadas.append([tipo_cor, pos_x, pos_y])
            await mover_frente(200, 150)
            atualizar_odometria(200)
            await runloop.sleep_ms(300)
            await mover_tras(360, vel_resgate)
            atualizar_odometria(-360)
            await runloop.sleep_ms(300)
            await girar_com_giroscopio(90, "esquerda")
            tempo_parado = time()
            pos_x_ant = pos_x
            pos_y_ant = pos_y
        # --- CASO 2: LINHA DE SAÍDA / LADOS DA PORTA ---
        elif verificar_prata() or cor_esq == preto or cor_dir == preto:
            parar_motores()
            mapa_coordenadas.append(["saida", pos_x, pos_y])
            await mover_tras(150, vel_resgate)
            atualizar_odometria(-150)
            await girar_com_giroscopio(180, "esquerda")
            tempo_parado = time()
            pos_x_ant = pos_x
            pos_y_ant = pos_y
        # --- CASO 3: INTERCEPTAÇÃO DE VÍTIMA / OBSTÁCULO A 8CM (80MM) ---
        elif distancia is not None and distancia < 80:
            parar_motores()
            print("---> OBSTACULO/VÍTIMA DETECTADA A 8CM!")
            # Sub-etapa A: Recuo curto para tomar impulso (45° de rotação do motor)
            await mover_tras(45, vel_resgate)
            atualizar_odometria(-45)
            await runloop.sleep_ms(50)
            # Sub-etapa B: Avança para empurrar o objeto até a área
            await mover_frente(500, vel_resgate)
            atualizar_odometria(500)
            await runloop.sleep_ms(50)
            # Sub-etapa C: Recuo curto e lento (45° de rotação) para desacoplar
            await mover_tras(45, vel_lenta)
            atualizar_odometria(-45)
            await runloop.sleep_ms(50)
            # Sub-etapa D: Giro de 120° para quebrar o ciclo e buscar em nova direção
            await girar_com_giroscopio(120, "esquerda")
            tempo_parado = time()
            pos_x_ant = pos_x
            pos_y_ant = pos_y
        # --- CASO 4: BUSCA ATIVA (Navegação livre) ---
        else:
            rodar_motores(vel_resgate, vel_resgate)
            atualizar_odometria(5)
            await runloop.sleep_ms(10)

# ==============================================================================
# SEÇÃO 7: LOOP PRINCIPAL (PID + MÁQUINA DE ESTADOS)
# Estrutura principal de execução do robô durante a prova.
async def main():
    # Inicialização do giroscópio
    motion_sensor.reset_yaw(0)
    await runloop.sleep_ms(100)
    # Variáveis do PID
    integral = 0
    erro_anterior = 0
    while True:
        distancia = ler_ultrassonico()
        cor_esq = color_sensor.color(sensor_esquerda)
        cor_dir = color_sensor.color(sensor_direita)
        # 1. Prioridade: Obstáculo na Pista
        if distancia is not None and 0 < distancia < 60:
            await desviar_obstaculo()
        # 2. Prioridade: Cruzamentos e Marcadores Verdes
        elif cor_esq == verde or cor_dir == verde:
            if cor_esq == verde and cor_dir == verde:
                if await checagem("verde_duplo"):
                    await mover_tras(100, vel_padrao)
                    await girar_com_giroscopio(180, "direita")
            elif cor_esq == verde:
                if await checagem("verde_esquerda"):
                    await mover_frente(180)
                    await girar_com_giroscopio(90, "esquerda")
            elif cor_dir == verde:
                if await checagem("verde_direita"):
                    await mover_frente(180)
                    await girar_com_giroscopio(90, "direita")
        # 3. Prioridade: Cruzamento de Linha Preta
        elif cor_dir == preto or cor_esq == preto:
            if await checagem("preto_preto"):
                await mover_frente(200, 250)
        # 4. Prioridade: Detecção de Entrada na Sala de Resgate
        elif verificar_prata():
            if await checagem("prata"):
                await resgate_estrategIA()
        # 5. Prioridade: Fim de Pista / Parada (Vermelho)
        elif cor_dir == vermelho or cor_esq == vermelho:
            parar_motores()
            break
        # 6. Padrão: Controle Seguidor de Linha (PID com Adaptação para Rampas)
        else:
            valor_esq = color_sensor.reflection(sensor_esquerda)
            valor_dir = color_sensor.reflection(sensor_direita)
            erro = valor_esq - valor_dir
            # Ajuste dinâmico da velocidade conforme inclinação (Rampa)
            pitch_atual = obter_pitch()
            if pitch_atual > LIMITE_RAMPA:
                vel_dinamica = VELOCIDADE_SUBIDA
            elif pitch_atual < -LIMITE_RAMPA:
                vel_dinamica = VELOCIDADE_DESCIDA
            else:
                vel_dinamica = velocidade_base
            # Linha Reta: Mantém velocidade constante
            if -10 < erro < 10:
                rodar_motores(vel_dinamica + 50, vel_dinamica + 50)
            # Curva: Executa cálculo PID
            else:
                integral = clamp(integral + erro, -max_integral, max_integral)
                derivada = erro - erro_anterior
                correcao = ganho_extra * (Kp * erro + Ki * integral + Kd * derivada)
                erro_anterior = erro
                vel_esq = clamp(vel_dinamica + correcao, -max_power, max_power)
                vel_dir = clamp(vel_dinamica - correcao, -max_power, max_power)
                rodar_motores(vel_esq, vel_dir)
        await runloop.sleep_ms(10)

# Disparo do loop assíncrono
runloop.run(main())
