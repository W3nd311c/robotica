# ==============================================================================
# 1. IMPORTAÇÕES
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
# 2. DICIONÁRIOS DE CONFIGURAÇÃO
# ==============================================================================

CFG_PORTAS = {
    "motor_esq": port.B,
    "motor_dir": port.A,
    # "motor_garra": port.E,
    "sensor_esq": port.D,
    "sensor_dir": port.C,
    "sensor_frente": port.F
}

CFG_GERAL = {
    "sentido_global": 1,
    "ganho_extra": 1,
    "vel_padrao": 250,
    "vel_giro": 150,
    "graus_por_cm": 20.4,
    "cor_cego": -1
}

CFG_CORES = {
    "preto": color.BLACK,
    "branco": color.WHITE,
    "verde": color.GREEN,
    "vermelho": color.RED,
    "prata_min": (995, 995, 995, 95),
    "prata_max": (1024, 1024, 1024, 100),
    "limite_reflexao_cruzamento": 85
}

# --- BIBLIOTECA DOS VERDES ---
CFG_VERDE = {
    "graus_confirmacao": 10,     # Reduzido para não mover o robô demais antes de decidir
    "graus_recuo_duplo": 180,
    "angulo_duplo": 180,
    "graus_avanco_simples": 180, # Ajustado para alinhar no centro do cruzamento
    "angulo_esq": -95,
    "angulo_dir": 95,
    "vel_avanco": 200,
    "vel_giro": 150
}

# --- BIBLIOTECA DO PID PRINCIPAL ---
CFG_PID = {
    "kp": 20.0,
    "ki": 0.0,
    "kd": 0.01,
    "max_power": 500,
    "max_integral": 1000,
    "vel_base": 180,
    "vel_branco": 180,
    "limiar_erro": 10
}

# --- BIBLIOTECA DO SEMI-PID (Após cruzamento) ---
CFG_SEMI_PID = {
    "kp": 20.0,
    "ki": 0.0,
    "kd": 0.001,
    "max_power": 250,
    "max_integral": 1000,
    "vel_base": 120,
    "vel_branco": 120,
    "limiar_erro": 15,
    "graus_correcao_verde": 50,
    "vel_correcao_verde": 75
}

# --- BIBLIOTECA DO OBSTÁCULO (Desvio Quadrado) ---
CFG_OBSTACULO = {
    "distancia_minima_mm": 100,  # Sensor a 10 cm
    "lado_desvio": "direita",    # "direita" ou "esquerda"
    "graus_recuo_inicial": 180,  # 1/2 rotação
    "graus_frente_1": 800,       # 1 rotação
    "graus_frente_2": 1800,      # 2 rotações
    "graus_recuo_final": 90,     # 1/4 de rotação
    "vel_giro": 150,
    "vel_avanco": 250,
}

# --- BIBLIOTECA DO RESGATE (Varredura na Sala) ---
CFG_RESGATE = {
    "tempo_maximo_s": 60,        # 1 minuto
    "distancia_pare_mm": 60,     # 6 cm de distância da parede
    "recuo_graus": 60,           # 1/6 de rotação
    "giro_cor_graus": 122,       # Giro ao ver vermelho/verde
    "giro_stuck_graus": 90,      # Giro ao ver parede ou ficar preso
    "tempo_preso_s": 1.5,        # Detecção de travamento (Stall)
    "vel_frente": 400,
    "vel_giro": 150
}

# --- BIBLIOTECA DA SAÍDA DA SALA ---
CFG_SAIDA = {
    "distancia_obstaculo_mm": 80, # 8 cm no ultrassônico
    "giro_obstaculo_graus": 135,  # Giro ao detectar obstáculo < 8cm
    "giro_cor_graus": 90,         # Giro ao ver vermelho ou verde
    "recuo_prata_graus": 60,      # Recuo ao ler fita prata (1/6 rotação)
    "giro_prata_graus": 180,      # Giro ao ler fita prata
    "vel_frente": 250,
    "vel_giro": 150
}

CFG_PRETO_PRETO = {
    "tempo_frente": 1000,
    "vel_frente_dir": 180,
    "vel_frente_esq": 120,
    "iteracoes_semi_pid": 25
}

# ==============================================================================
# 3. VARIÁVEIS DE ATRIBUIÇÃO FÁCIL
# ==============================================================================
m_esq = CFG_PORTAS["motor_esq"]
m_dir = CFG_PORTAS["motor_dir"]

s_esq = CFG_PORTAS["sensor_esq"]
s_dir = CFG_PORTAS["sensor_dir"]
s_frente = CFG_PORTAS["sensor_frente"]

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]

# ==============================================================================
# 4. FUNÇÕES AUXILIARES E GIROSCÓPIO
# ==============================================================================
def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

def verificar_prata():
    c_esq = color_sensor.rgbi(s_esq)
    c_dir = color_sensor.rgbi(s_dir)
    p_min = CFG_CORES["prata_min"]
    p_max = CFG_CORES["prata_max"]

    if p_min <= c_dir <= p_max and p_min <= c_esq <= p_max:
        return True
    return False

def obter_yaw():
    try:
        return motion_sensor.yaw_angle()
    except AttributeError:
        return motion_sensor.tilt_angles()[0] / 10.0

async def girar_giroscopio(angulo_alvo, velocidade):
    yaw_inicial = obter_yaw()
    angulo_viajado = 0

    print("--- Iniciando Giro ---")
    if angulo_alvo > 0: # Girar Direita
        motor.run(m_dir, -velocidade)
        motor.run(m_esq, -velocidade)
    else: # Girar Esquerda
        motor.run(m_dir, velocidade)
        motor.run(m_esq, velocidade)

    yaw_anterior = yaw_inicial

    while abs(angulo_viajado) < abs(angulo_alvo):
        yaw_atual = obter_yaw()
        delta = yaw_atual - yaw_anterior

        if delta > 180: delta -= 360
        elif delta < -180: delta += 360

        angulo_viajado += delta
        yaw_anterior = yaw_atual

        await runloop.sleep_ms(10)

    motor.run(m_dir, 0)
    motor.run(m_esq, 0)

# ==============================================================================
# 5. ROTINAS DE MOVIMENTO E SALA DE RESGATE
# ==============================================================================
async def semiseguelinha(integral=0, erro_anterior=0):
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):
        if color_sensor.color(s_esq) == CFG_CORES["verde"]:
            motor.run(m_dir, 0)
            await motor.run_for_degrees(m_esq, CFG_SEMI_PID["graus_correcao_verde"], -CFG_SEMI_PID["vel_correcao_verde"])
        elif color_sensor.color(s_dir) == CFG_CORES["verde"]:
            motor.run(m_esq, 0)
            await motor.run_for_degrees(m_dir, CFG_SEMI_PID["graus_correcao_verde"], CFG_SEMI_PID["vel_correcao_verde"])
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir

            if -CFG_SEMI_PID["limiar_erro"] < erro < CFG_SEMI_PID["limiar_erro"]:
                motor.run(m_esq, -CFG_SEMI_PID["vel_branco"])
                motor.run(m_dir, CFG_SEMI_PID["vel_branco"])
            else:
                integral = clamp(integral + erro, -CFG_SEMI_PID["max_integral"], CFG_SEMI_PID["max_integral"])
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (CFG_SEMI_PID["kp"] * erro + CFG_SEMI_PID["ki"] * integral + CFG_SEMI_PID["kd"] * derivada)
                erro_anterior = erro

                vel_esq = clamp(CFG_GERAL["sentido_global"] * CFG_SEMI_PID["vel_base"] + correcao, -CFG_SEMI_PID["max_power"], CFG_SEMI_PID["max_power"])
                vel_dir = clamp(CFG_GERAL["sentido_global"] * CFG_SEMI_PID["vel_base"] - correcao, -CFG_SEMI_PID["max_power"], CFG_SEMI_PID["max_power"])

                motor.run(m_esq, -int(vel_esq))
                motor.run(m_dir, int(vel_dir))

        await runloop.sleep_ms(50)

    motor.run(m_esq, 0)
    motor.run(m_dir, 0)

async def prata():
    print("=== INICIANDO SALA DE RESGATE (1 MINUTO) ===")
    cfg_r = CFG_RESGATE
    t_inicio = time()

    # Avança para entrar na sala e liberar os sensores da fita prata
    motor.run_for_degrees(m_dir, 360, cfg_r["vel_frente"])
    await motor.run_for_degrees(m_esq, 360, -cfg_r["vel_frente"])

    tempo_travado = 0
    t_ultima_checagem = time()

    # Loop da Sala de Resgate (1 minuto)
    while time() - t_inicio < cfg_r["tempo_maximo_s"]:
        dist = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        t_atual = time()
        dt = t_atual - t_ultima_checagem
        t_ultima_checagem = t_atual

        # Borda por Cor
        if c_esq in [CFG_CORES["vermelho"], CFG_CORES["verde"]] or c_dir in [CFG_CORES["vermelho"], CFG_CORES["verde"]]:
            motor.run(m_dir, 0)
            motor.run(m_esq, 0)
            motor.run_for_degrees(m_dir, cfg_r["recuo_graus"], -cfg_r["vel_frente"])
            await motor.run_for_degrees(m_esq, cfg_r["recuo_graus"], cfg_r["vel_frente"])
            await girar_giroscopio(cfg_r["giro_cor_graus"], cfg_r["vel_giro"])
            tempo_travado = 0
            continue

        # Parede a 12 cm
        if dist is not None and dist < cfg_r["distancia_pare_mm"]:
            motor.run(m_dir, 0)
            motor.run(m_esq, 0)
            motor.run_for_degrees(m_dir, cfg_r["recuo_graus"], -cfg_r["vel_frente"])
            await motor.run_for_degrees(m_esq, cfg_r["recuo_graus"], cfg_r["vel_frente"])
            await girar_giroscopio(cfg_r["giro_stuck_graus"], cfg_r["vel_giro"])
            tempo_travado = 0
            continue

        # Detecção de Robô Preso (Stall)
        try:
            v_dir = abs(motor.velocity(m_dir))
            v_esq = abs(motor.velocity(m_esq))
            if v_dir < 10 and v_esq < 10:
                tempo_travado += dt
            else:
                tempo_travado = 0
        except:
            tempo_travado = 0

        if tempo_travado >= cfg_r["tempo_preso_s"]:
            motor.run(m_dir, 0)
            motor.run(m_esq, 0)
            motor.run_for_degrees(m_dir, cfg_r["recuo_graus"], -cfg_r["vel_frente"])
            await motor.run_for_degrees(m_esq, cfg_r["recuo_graus"], cfg_r["vel_frente"])
            await girar_giroscopio(cfg_r["giro_stuck_graus"], cfg_r["vel_giro"])
            tempo_travado = 0
            continue

        motor.run(m_dir, cfg_r["vel_frente"])
        motor.run(m_esq, -cfg_r["vel_frente"])
        await runloop.sleep_ms(20)

    # Finaliza ao passar 1 minuto
    print("=== TEMPO DE RESGATE ESGOTADO (60s) ===")
    motor.run(m_dir, 0)
    motor.run(m_esq, 0)

# ==============================================================================
# 6. LOOP PRINCIPAL (PID E REGRAS DE PISTA)
# ==============================================================================
async def main(integral=0, erro_anterior=0, run_white=False):
    while True:
        dist_frente = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        # ---------------------------------------------------------
        # 1. Parada no Vermelho
        # ---------------------------------------------------------
        if c_dir == CFG_CORES["vermelho"] and c_esq == CFG_CORES["vermelho"]:
            motor.run(m_dir, 0)
            motor.run(m_esq, 0)
            break

        # ---------------------------------------------------------
        # 2. Obstáculo (Desvio Quadrado com Giroscópio)
        # ---------------------------------------------------------
        elif dist_frente is not None and 0 <= dist_frente < CFG_OBSTACULO["distancia_minima_mm"]:
            print("OBSTACULO DETECTADO. Iniciando Desvio Geométrico.")
            cfg_obs = CFG_OBSTACULO
            vel_a = cfg_obs["vel_avanco"]
            vel_g = cfg_obs["vel_giro"]

            # 1 se for direita (giros: 90, -90, -90, 90)
            # -1 se for esquerda (giros: -90, 90, 90, -90)
            mult = 1 if cfg_obs["lado_desvio"] == "direita" else -1

            # 1) Recuar 1/2 rotação
            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_inicial"], vel_a)

            # 2) Girar 90° para fora
            await girar_giroscopio(90 * mult, vel_g)

            # 3) Frente 1 rotação (largura)
            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_1"], -vel_a)

            # 4) Girar 90° voltando a apontar pra frente (-90°)
            await girar_giroscopio(-90 * mult, vel_g)

            # 5) Frente 2 rotações (comprimento)
            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_2"], vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_2"], -vel_a)

            # 6) Girar 90° fechando o C (-90°)
            await girar_giroscopio(-90 * mult, vel_g)

            # 7) Frente 1 rotação (voltando pra pista)
            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_1"], -vel_a)

            # 8) Girar 90° alinhando paralelo à pista (90°)
            await girar_giroscopio(90 * mult, vel_g)

            # 9) Recuar 1/4 de rotação para alinhamento fino
            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_final"], vel_a)

            # Reseta os fatores do PID para o robô não dar tranco ao voltar a ler a linha
            integral = 0
            erro_anterior = 0

        # ---------------------------------------------------------
        # 3. Lógica dos Marcadores Verdes (Com Trava de Falso Duplo)
        # ---------------------------------------------------------
        elif c_esq == CFG_CORES["verde"] or c_dir == CFG_CORES["verde"]:
            cfg_v = CFG_VERDE

            # Guarda quem viu verde no primeiro instante
            viu_esq_inicial = (c_esq == CFG_CORES["verde"])
            viu_dir_inicial = (c_dir == CFG_CORES["verde"])

            # Anda uma fração mínima para frente para validar
            motor.run_for_degrees(m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"])
            await motor.run_for_degrees(m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"])

            # Lê novamente após o pequeno avanço
            c_esq_confirma = color_sensor.color(s_esq)
            c_dir_confirma = color_sensor.color(s_dir)

            # Só é VERDE DUPLO se AMBOS já viam verde no início OU se ambos confirmarem juntos
            e_duplo = (viu_esq_inicial and viu_dir_inicial) or \
                      (c_esq_confirma == CFG_CORES["verde"] and c_dir_confirma == CFG_CORES["verde"] and viu_esq_inicial and viu_dir_inicial)

            if e_duplo:
                print("Verde Duplo Confirmado -> Meia Volta")
                motor.run_for_degrees(m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])

            elif viu_esq_inicial or c_esq_confirma == CFG_CORES["verde"]:
                print("Verde Simples Esquerda")
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])

            elif viu_dir_inicial or c_dir_confirma == CFG_CORES["verde"]:
                print("Verde Simples Direita")
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])

            # Reseta o PID após a execução do verde
            integral = 0
            erro_anterior = 0

        # ---------------------------------------------------------
        # 4. Preto / Preto (Cruzamento)
        # ---------------------------------------------------------
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:
            cfg_p = CFG_PRETO_PRETO
            motor.run_for_time(m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"])
            await motor.run_for_time(m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"])

            limite = CFG_CORES["limite_reflexao_cruzamento"]
            while color_sensor.reflection(s_dir) > limite and color_sensor.reflection(s_esq) > limite:
                motor.run(m_dir, -cfg_p["vel_frente_dir"])
                motor.run(m_esq, cfg_p["vel_frente_esq"])
            await semiseguelinha()

        # ---------------------------------------------------------
        # 5. Prata (Sala de Resgate)
        # ---------------------------------------------------------
        elif verificar_prata():
            await prata()

        # ---------------------------------------------------------
        # 6. Seguidor de Linha (PID com Pivot Inteligente para 90°)
        # ---------------------------------------------------------
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir
            cfg_pid = CFG_PID

            # Nos gaps (ambos branco) o erro é ~0, então ele entra aqui e vai reto pelo Gap.
            if -cfg_pid["limiar_erro"] < erro < cfg_pid["limiar_erro"]:
                motor.run(m_dir, cfg_pid["vel_branco"])
                motor.run(m_esq, -cfg_pid["vel_branco"])
                run_white = True
            else:
                run_white = False

                # --- PIVOT PARA CURVAS FECHADAS / 90 GRAUS ---
                if abs(erro) > 65:
                    vel_base_atual = 0    # Freia o avanço frontal. O robô gira no próprio eixo.
                elif abs(erro) > 35:
                    vel_base_atual = 100  # Desacelera para curvas médias.
                else:
                    vel_base_atual = cfg_pid["vel_base"] # Velocidade normal para correções de reta.

                integral = clamp(integral + erro, -cfg_pid["max_integral"], cfg_pid["max_integral"])
                derivada = erro - erro_anterior

                correcao = CFG_GERAL["ganho_extra"] * (cfg_pid["kp"] * erro + cfg_pid["ki"] * integral + cfg_pid["kd"] * derivada)
                erro_anterior = erro

                vel_esq = clamp(CFG_GERAL["sentido_global"] * vel_base_atual + correcao, -cfg_pid["max_power"], cfg_pid["max_power"])
                vel_dir = clamp(CFG_GERAL["sentido_global"] * vel_base_atual - correcao, -cfg_pid["max_power"], cfg_pid["max_power"])

                motor.run(m_esq, -int(vel_esq))
                motor.run(m_dir, int(vel_dir))

runloop.run(main())
