# ==============================================================================
# ROBÔ SEGUELINHA + SALA DE RESGATE AVANÇADA (VERSÃO INTEGRADA COM RETORNO)
# ==============================================================================
import color
import color_sensor
import distance_sensor
import hub
import math
import motor
import runloop
from hub import motion_sensor, port, light_matrix
from time import sleep, ticks_diff, ticks_ms, time

# ==============================================================================
# FUNÇÃO DE SOM (BEEP NO INÍCIO)
# ==============================================================================
def beep_inicializacao():
    try:
        hub.sound.beep(880, 200)
        runloop.sleep_ms(100)
        hub.sound.beep(1100, 300)
    except:
        pass
    print("[SISTEMA] Robô Inicializado. Aguardando sensores...")

# ==============================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS
# ==============================================================================
CFG_PORTAS = {
    "motor_esq": port.B,
    "motor_dir": port.A,
    "sensor_esq": port.D,
    "sensor_dir": port.C,
    "sensor_frente": port.F,
}

CFG_GERAL = {
    "sentido_global": 1,
    "ganho_extra": 1,
    "vel_padrao": 250,
    "vel_giro": 150,
    "graus_por_cm": 20.4,
    "cor_cego": -1,
}

# --- BIBLIOTECA DO PID PRINCIPAL ---
CFG_PID = {
    "kp": 22.0,
    "ki": 0.0,
    "kd": 0.01,
    "max_power": 500,
    "max_integral": 1000,
    "vel_base": 220,
    "vel_branco": 220,
    "limiar_erro": 10,
}

# --- BIBLIOTECA DO SEMI-PID (Após cruzamento) ---
CFG_SEMI_PID = {
    "kp": 10.0,
    "ki": 0.0,
    "kd": 0.001,
    "max_power": 250,
    "max_integral": 1000,
    "vel_base": 120,
    "vel_branco": 120,
    "limiar_erro": 15,
    "graus_correcao_verde": 50,
    "vel_correcao_verde": 75,
}

# --- BIBLIOTECA DOS VERDES ---
CFG_VERDE = {
    "graus_confirmacao": 20,
    "graus_recuo_duplo": 180,
    "angulo_duplo": 720,
    "graus_avanco_simples": 260,
    "angulo_esq": -80,
    "angulo_dir": 80,
    "vel_avanco": 250,
    "vel_giro": 200,
}

# --- BIBLIOTECA DO PRETO/PRETO ---
CFG_PRETO_PRETO = {
    "tempo_frente": 1000,
    "vel_frente_dir": 180,
    "vel_frente_esq": 120,
    "iteracoes_semi_pid": 25,
}

# --- BIBLIOTECA DO OBSTÁCULO (Desvio Quadrado com Frente 3) ---
CFG_OBSTACULO = {
    "distancia_minima_mm": 50,
    "lado_desvio": "direita",
    "graus_recuo_inicial": 180,
    "graus_frente_1": 790,
    "graus_frente_2": 1440,
    "graus_frente_3": 850,
    "graus_recuo_final": 90,
    "vel_giro": 150,
    "vel_avanco": 250,
}

# --- BIBLIOTECA DO RESGATE AVANÇADO ---
CFG_RESGATE = {
    "tempo_maximo_s": 60,
    "graus_entrada_sala": 900,
    "vel_frente_busca": 300,
    "distancia_ultrassonico_mm": 90,
    "area_resgate": {
        "vel_frente": 120,
        "tempo_frente_ms": 1000,
        "tempo_pausa_ms": 1000,
        "graus_recuo": 1440,
        "vel_recuo": 250,
        "lado_giro": "direita",
        "vel_giro": 150,
    },
    "parede": {
        "vel_frente": 150,
        "tempo_frente_ms": 500,
        "tempo_pausa_ms": 1000,
        "graus_recuo": 90,
        "vel_recuo": 250,
        "angulo_base": 90,
        "incremento": 15,
        "lado_giro": "direita",
        "vel_giro": 150,
    },
    "saida": {
        "vel_maxima": 300,
        "vel_giro": 150,
        "distancia_obstaculo_mm": 120,
        "graus_recuo_obstaculo": 180,
        "angulo_giro_obstaculo": 45,
        "lado_giro_obstaculo": "direita",
    },
}

# ==============================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO
# ==============================================================================
m_esq = CFG_PORTAS["motor_esq"]
m_dir = CFG_PORTAS["motor_dir"]
s_esq = CFG_PORTAS["sensor_esq"]
s_dir = CFG_PORTAS["sensor_dir"]
s_frente = CFG_PORTAS["sensor_frente"]

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]

# ==============================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MOVIMENTO
# ==============================================================================
def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

CFG_CORES = {
    "preto": color.BLACK,
    "branco": color.WHITE,
    "verde": color.GREEN,
    "vermelho": color.RED,
    "prata_reflexao_min": 82,
    "prata_rgbi_min": 750,
    "limite_reflexao_cruzamento": 85,
}

def verificar_prata():
    ref_esq = color_sensor.reflection(s_esq)
    ref_dir = color_sensor.reflection(s_dir)
    limite_ref = CFG_CORES["prata_reflexao_min"]

    if ref_esq >= limite_ref or ref_dir >= limite_ref:
        c_esq = color_sensor.rgbi(s_esq)
        c_dir = color_sensor.rgbi(s_dir)
        min_rgbi = CFG_CORES["prata_rgbi_min"]

        def eh_prata(cor):
            if cor is None:
                return False
            return cor[0] >= min_rgbi and cor[1] >= min_rgbi and cor[2] >= min_rgbi

        if (ref_esq >= limite_ref and eh_prata(c_esq)) or (
            ref_dir >= limite_ref and eh_prata(c_dir)
        ):
            print("[PRATA CONFIRMADO VIA REFLEXAO + RGBI]")
            return True

    return False

def obter_yaw():
    try:
        return float(motion_sensor.yaw_angle())
    except AttributeError:
        return float(motion_sensor.tilt_angles()[0]) / 10.0

async def girar_giroscopio(angulo_alvo, velocidade):
    if angulo_alvo == 0:
        return

    try:
        motion_sensor.reset_yaw(0)
    except AttributeError:
        pass
    await runloop.sleep_ms(50)

    print("--- Iniciando Giro ---")
    yaw_inicial = obter_yaw()
    angulo_viajado = 0

    if angulo_alvo > 0:
        motor.run(m_esq, velocidade * POLARIDADE_ESQ)
        motor.run(m_dir, -velocidade * POLARIDADE_DIR)
    else:
        motor.run(m_esq, -velocidade * POLARIDADE_ESQ)
        motor.run(m_dir, velocidade * POLARIDADE_DIR)

    yaw_anterior = yaw_inicial
    t_timeout = ticks_ms()

    while abs(angulo_viajado) < abs(angulo_alvo):
        if ticks_diff(ticks_ms(), t_timeout) > 4000:
            print("[AVISO] Giro travado! Abortando.")
            break

        yaw_atual = obter_yaw()
        delta = yaw_atual - yaw_anterior

        if delta > 180:
            delta -= 360
        elif delta < -180:
            delta += 360

        angulo_viajado += delta
        yaw_anterior = yaw_atual
        await runloop.sleep_ms(10)

    motor.run(m_esq, 0)
    motor.run(m_dir, 0)
    await runloop.sleep_ms(50)

async def mover_frente_por_tempo(tempo_ms, velocidade):
    motor.run(m_esq, velocidade * POLARIDADE_ESQ)
    motor.run(m_dir, velocidade * POLARIDADE_DIR)
    await runloop.sleep_ms(tempo_ms)

async def parar_motores(tempo_ms=0):
    motor.run(m_esq, 0)
    motor.run(m_dir, 0)
    if tempo_ms > 0:
        await runloop.sleep_ms(tempo_ms)

async def recuar_motores(graus, velocidade):
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ)
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR)

async def avancar_motores(graus, velocidade):
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ)
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR)

# ==============================================================================
# 4. SUB-AÇÕES DA SALA DE RESGATE
# ==============================================================================
async def acao_area_resgate(cfg, cor_nome):
    print("[RESGATE] Area de resgate:", cor_nome)
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])
    await parar_motores(cfg["tempo_pausa_ms"])
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])
    mult = 1 if cfg["lado_giro"] == "direita" else -1
    await girar_giroscopio(90 * mult, cfg["vel_giro"])

async def acao_parede(cfg, incrementacao_parede):
    angulo_giro = cfg["angulo_base"] + (
        cfg["incremento"] * incrementacao_parede
    )
    print(
        "[RESGATE] Parede detectada! Incremento:",
        incrementacao_parede,
        "Angulo:",
        angulo_giro,
    )

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])
    await parar_motores(cfg["tempo_pausa_ms"])
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])
    mult = 1 if cfg["lado_giro"] == "direita" else -1
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])
    return incrementacao_parede + 1

async def acao_saida(cfg_saida):
    print("[RESGATE] Buscando linha de saida...")
    while True:
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            await parar_motores()
            await avancar_motores(90, cfg_saida["vel_maxima"])
            print("[RESGATE] Saida encontrada!")
            break

        dist = distance_sensor.distance(s_frente)
        if dist is not None and 0 <= dist < cfg_saida["distancia_obstaculo_mm"]:
            await parar_motores()
            await recuar_motores(
                cfg_saida["graus_recuo_obstaculo"], cfg_saida["vel_maxima"]
            )
            mult = 1 if cfg_saida["lado_giro_obstaculo"] == "direita" else -1
            await girar_giroscopio(
                cfg_saida["angulo_giro_obstaculo"] * mult, cfg_saida["vel_giro"]
            )
            continue

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)
        await runloop.sleep_ms(20)

# ==============================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE RESGATE
# ==============================================================================
async def prata():
    cfg = CFG_RESGATE
    incrementacao_parede = 0

    print("[RESGATE] Entrando na sala...")
    light_matrix.show_image(light_matrix.IMAGE_ARROW_SW)

    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"])
    print("[RESGATE] Navegacao iniciada...")

    t_inicio = ticks_ms()
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000

    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms:
        dist_frente = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        if (
            dist_frente is not None
            and 0 <= dist_frente < cfg["distancia_ultrassonico_mm"]
        ):
            if c_esq == CFG_CORES["verde"] or c_dir == CFG_CORES["verde"]:
                await acao_area_resgate(cfg["area_resgate"], "Verde")
                continue
            elif c_esq == CFG_CORES["vermelho"] or c_dir == CFG_CORES["vermelho"]:
                await acao_area_resgate(cfg["area_resgate"], "Vermelho")
                continue
            elif c_esq == CFG_CORES["branco"] and c_dir == CFG_CORES["branco"]:
                incrementacao_parede = await acao_parede(
                    cfg["parede"], incrementacao_parede
                )
                continue

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            print("[RESGATE] Linha preta encontrada! Retornando ao segue-linha...")
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E)

            await parar_motores(100)

            # --- AJUSTE DE ROTAÇÃO APÓS ACHAR O PRETO ---
            # Altere o valor 30 para o ângulo desejado (positivo para direita, negativo para esquerda)
            await girar_giroscopio(30, 150)
            # -------------------------------------------

            await avancar_motores(80, 200)
            return

        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)
        await runloop.sleep_ms(20)

    print("[RESGATE] Tempo limite atingido! Buscando saida...")
    await acao_saida(cfg["saida"])

# ==============================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA (PISTA)
# ==============================================================================
async def semiseguelinha(integral=0, erro_anterior=0):
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):
        if color_sensor.color(s_esq) == CFG_CORES["verde"]:
            motor.run(m_dir, 0)
            await motor.run_for_degrees(
                m_esq,
                CFG_SEMI_PID["graus_correcao_verde"],
                -CFG_SEMI_PID["vel_correcao_verde"],
            )
        elif color_sensor.color(s_dir) == CFG_CORES["verde"]:
            motor.run(m_esq, 0)
            await motor.run_for_degrees(
                m_dir,
                CFG_SEMI_PID["graus_correcao_verde"],
                CFG_SEMI_PID["vel_correcao_verde"],
            )
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir

            if -CFG_SEMI_PID["limiar_erro"] < erro < CFG_SEMI_PID["limiar_erro"]:
                motor.run(m_esq, -CFG_SEMI_PID["vel_branco"])
                motor.run(m_dir, CFG_SEMI_PID["vel_branco"])
            else:
                integral = clamp(
                    integral + erro,
                    -CFG_SEMI_PID["max_integral"],
                    CFG_SEMI_PID["max_integral"],
                )
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (
                    CFG_SEMI_PID["kp"] * erro
                    + CFG_SEMI_PID["ki"] * integral
                    + CFG_SEMI_PID["kd"] * derivada
                )
                erro_anterior = erro

                vel_esq = clamp(
                    CFG_GERAL["sentido_global"] * CFG_SEMI_PID["vel_base"] + correcao,
                    -CFG_SEMI_PID["max_power"],
                    CFG_SEMI_PID["max_power"],
                )
                vel_dir = clamp(
                    CFG_GERAL["sentido_global"] * CFG_SEMI_PID["vel_base"] - correcao,
                    -CFG_SEMI_PID["max_power"],
                    CFG_SEMI_PID["max_power"],
                )

                motor.run(m_esq, -int(vel_esq))
                motor.run(m_dir, int(vel_dir))

        await runloop.sleep_ms(50)
    await parar_motores()


async def main(integral=0, erro_anterior=0, run_white=False):
    light_matrix.clear()
    beep_inicializacao()

    while True:
        dist_frente = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        # 1. Parada no Vermelho
        if c_dir == CFG_CORES["vermelho"] and c_esq == CFG_CORES["vermelho"]:
            light_matrix.show_image(light_matrix.IMAGE_HEART)
            await parar_motores()
            break

        # 2. Fita Prata
        elif verificar_prata():
            await prata()

        # 3. Obstáculo (Com Frente 1, Frente 2 e Frente 3)
        elif (
            dist_frente is not None
            and 0 <= dist_frente < CFG_OBSTACULO["distancia_minima_mm"]
        ):
            print("OBSTACULO DETECTADO. Iniciando Desvio Geometrico.")
            light_matrix.show_image(light_matrix.IMAGE_SMILE)

            cfg_obs = CFG_OBSTACULO
            vel_a = cfg_obs["vel_avanco"]
            vel_g = cfg_obs["vel_giro"]
            mult = 1 if cfg_obs["lado_desvio"] == "direita" else -1

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_recuo_inicial"], vel_a
            )
            await girar_giroscopio(90 * mult, vel_g)

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_frente_1"], -vel_a
            )
            await girar_giroscopio(-90 * mult, vel_g)

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_2"], vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_frente_2"], -vel_a
            )
            await girar_giroscopio(-90 * mult, vel_g)

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_3"], vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_frente_3"], -vel_a
            )
            await girar_giroscopio(90 * mult, vel_g)

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_recuo_final"], vel_a
            )

            integral = 0
            erro_anterior = 0
            light_matrix.clear()

        # 4. Marcadores Verdes
        elif c_esq == CFG_CORES["verde"] or c_dir == CFG_CORES["verde"]:
            cfg_v = CFG_VERDE
            motor.run_for_degrees(
                m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"]
            )
            await motor.run_for_degrees(
                m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"]
            )

            c_esq_confirma = color_sensor.color(s_esq)
            c_dir_confirma = color_sensor.color(s_dir)

            if (
                c_esq_confirma == CFG_CORES["verde"]
                and c_dir_confirma == CFG_CORES["verde"]
            ) or (c_esq == CFG_CORES["verde"] and c_dir == CFG_CORES["verde"]):
                light_matrix.show_image(light_matrix.IMAGE_SURPRISED)

                motor.run_for_degrees(
                    m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])
                light_matrix.clear()

            elif (
                c_esq_confirma == CFG_CORES["verde"]
                or c_esq == CFG_CORES["verde"]
            ):
                light_matrix.show_image(light_matrix.IMAGE_ARROW_S)

                motor.run_for_degrees(
                    m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])
                light_matrix.clear()

            elif (
                c_dir_confirma == CFG_CORES["verde"]
                or c_dir == CFG_CORES["verde"]
            ):
                light_matrix.show_image(light_matrix.IMAGE_ARROW_N)

                motor.run_for_degrees(
                    m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])
                light_matrix.clear()

        # 5. Preto / Preto (Cruzamento)
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:
            cfg_p = CFG_PRETO_PRETO
            motor.run_for_time(
                m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"]
            )
            await motor.run_for_time(
                m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"]
            )

            limite = CFG_CORES["limite_reflexao_cruzamento"]
            while (
                color_sensor.reflection(s_dir) > limite
                and color_sensor.reflection(s_esq) > limite
            ):
                motor.run(m_dir, -cfg_p["vel_frente_dir"])
                motor.run(m_esq, cfg_p["vel_frente_esq"])
            await semiseguelinha()

        # 6. Seguidor de Linha (PID)
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir
            cfg_pid = CFG_PID

            if -cfg_pid["limiar_erro"] < erro < cfg_pid["limiar_erro"]:
                motor.run(m_dir, cfg_pid["vel_branco"])
                motor.run(m_esq, -cfg_pid["vel_branco"])
                run_white = True
            else:
                run_white = False
                if abs(erro) > 65:
                    vel_base_atual = 0
                elif abs(erro) > 35:
                    vel_base_atual = 100
                else:
                    vel_base_atual = cfg_pid["vel_base"]

                integral = clamp(
                    integral + erro,
                    -cfg_pid["max_integral"],
                    cfg_pid["max_integral"],
                )
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (
                    cfg_pid["kp"] * erro
                    + cfg_pid["ki"] * integral
                    + cfg_pid["kd"] * derivada
                )
                erro_anterior = erro

                vel_esq = clamp(
                    CFG_GERAL["sentido_global"] * vel_base_atual + correcao,
                    -cfg_pid["max_power"],
                    cfg_pid["max_power"],
                )
                vel_dir = clamp(
                    CFG_GERAL["sentido_global"] * vel_base_atual - correcao,
                    -cfg_pid["max_power"],
                    cfg_pid["max_power"],
                )

                motor.run(m_esq, -int(vel_esq))
                motor.run(m_dir, int(vel_dir))

# ==============================================================================
# EXECUÇÃO DO PROGRAMA
# ==============================================================================
runloop.run(main())
