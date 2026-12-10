# ==============================================================================
# 1. IMPORTAÇÕES
# ==============================================================================
import color
import color_sensor
import distance_sensor
import hub
import math
import motor
import runloop
from hub import light_matrix, motion_sensor, port
from time import sleep, time

# ==============================================================================
# 2. DICIONÁRIOS DE CONFIGURAÇÃO
# ==============================================================================

CFG_PORTAS = {
    "motor_esq": port.A,
    "motor_dir": port.B,
    # "motor_garra": port.E,
    "sensor_esq": port.C,
    "sensor_dir": port.D,
    "sensor_frente": port.F,
}

CFG_GERAL = {
    "sentido_global": 1,
    "ganho_extra": 1,
    "vel_padrao": 450,
    "vel_giro": 150,
    "graus_por_cm": 20.4,
    "cor_cego": -1,
}

CFG_CORES = {
    "preto": color.BLACK,
    "branco": color.WHITE,
    "verde": color.GREEN,
    "vermelho": color.RED,
    "prata_min": (995, 995, 995, 95),
    "prata_max": (1024, 1024, 1024, 100),
    "limite_reflexao_cruzamento": 85,
}

# --- BIBLIOTECA DOS VERDES ---
CFG_VERDE = {
    "graus_confirmacao": 20,
    "graus_recuo_duplo": 180,
    "angulo_duplo": 190,
    "graus_avanco_simples": 145,
    "angulo_esq": -72,
    "angulo_dir": 72,
    "vel_avanco": 250,
    "vel_giro": 150,
}

# --- BIBLIOTECA DO PID PRINCIPAL (AJUSTADA) ---
CFG_PID = {
    "kp": 10.5,# Reduzido para eliminar giros descontrolados
    "ki": 0.0,
    "kd": 0.001,# Estabiliza o movimento nas bordas da linha
    "max_power": 300,
    "max_integral": 1000,
    "vel_base": 700,
    "vel_branco": 350,
    "limiar_erro": 8,
}

# --- BIBLIOTECA DO SEMI-PID (Após cruzamento) ---
CFG_SEMI_PID = {
    "kp": 5.5,
    "ki": 0.0,
    "kd": 0.01,
    "max_power": 250,
    "max_integral": 1000,
    "vel_base": 120,
    "vel_branco": 120,
    "limiar_erro": 15,
    "graus_correcao_verde": 50,
    "vel_correcao_verde": 75,
}

# --- BIBLIOTECA DO OBSTÁCULO (Desvio Quadrado) ---
CFG_OBSTACULO = {
    "distancia_minima_mm": 100,# Sensor a 10 cm
    "lado_desvio": "direita",# "direita" ou "esquerda"
    "graus_recuo_inicial": 180,# 1/2 rotação
    "graus_frente_1": 800,# 1 rotação
    "graus_frente_2": 1800,# 2 rotações
    "graus_recuo_final": 95,# 1/4 de rotação
    "vel_giro": 150,
    "vel_avanco": 250,
}

# --- BIBLIOTECA DO RESGATE (Sala Prata) ---
CFG_RESGATE = {
    "tempo_maximo_s": 60,# 1 minuto
    "distancia_pare_mm": 110,# 12 cm de distância da parede
    "recuo_graus": 250,# 1/6 de rotação
    "giro_cor_graus": 122,# Giro ao ver vermelho/verde
    "giro_stuck_graus": 90,# Giro ao ver distância/ficar preso
    "tempo_preso_s": 1.5,# Tempo parado no mesmo lugar para agir (Stall)
    "vel_frente": 1000,
    "vel_giro": 130,
}

CFG_PRETO_PRETO = {
    "tempo_frente": 1000,
    "vel_frente_dir": 180,
    "vel_frente_esq": 120,
    "iteracoes_semi_pid": 25,
}

# ==============================================================================
# 3. VARIÁVEIS DE ATRIBUIÇÃO FÁCIL
# ==============================================================================
m_esq = CFG_PORTAS["motor_esq"]
m_dir = CFG_PORTAS["motor_dir"]

s_esq = CFG_PORTAS["sensor_esq"]
s_dir = CFG_PORTAS["sensor_dir"]
s_frente = CFG_PORTAS["sensor_frente"]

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
    if angulo_alvo > 0:# Girar Direita
        motor.run(m_dir, velocidade)
        motor.run(m_esq, velocidade)
    else:# Girar Esquerda
        motor.run(m_dir, -velocidade)
        motor.run(m_esq, -velocidade)

    yaw_anterior = yaw_inicial

    while abs(angulo_viajado) < abs(angulo_alvo):
        yaw_atual = obter_yaw()
        delta = yaw_atual - yaw_anterior

        if delta > 180:
            delta -= 360
        elif delta < -180:
            delta += 360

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
            await motor.run_for_degrees(
                m_esq,
                CFG_SEMI_PID["graus_correcao_verde"],
                CFG_SEMI_PID["vel_correcao_verde"],
            )
        elif color_sensor.color(s_dir) == CFG_CORES["verde"]:
            motor.run(m_esq, 0)
            await motor.run_for_degrees(
                m_dir,
                CFG_SEMI_PID["graus_correcao_verde"],
                -CFG_SEMI_PID["vel_correcao_verde"],
            )
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir

            if (
                -CFG_SEMI_PID["limiar_erro"]
                < erro
                < CFG_SEMI_PID["limiar_erro"]
            ):
                motor.run(m_esq, CFG_SEMI_PID["vel_branco"])
                motor.run(m_dir, -CFG_SEMI_PID["vel_branco"])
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
                    CFG_SEMI_PID["vel_base"] + correcao,
                    -CFG_SEMI_PID["max_power"],
                    CFG_SEMI_PID["max_power"],
                )
                vel_dir = clamp(
                    CFG_SEMI_PID["vel_base"] - correcao,
                    -CFG_SEMI_PID["max_power"],
                    CFG_SEMI_PID["max_power"],
                )

                motor.run(m_esq, int(vel_esq))
                motor.run(m_dir, -int(vel_dir))

        await runloop.sleep_ms(50)

    motor.run(m_esq, 0)
    motor.run(m_dir, 0)


async def prata():
    print("=== INICIANDO SALA DE RESGATE (1 MINUTO) ===")
    cfg_r = CFG_RESGATE
    t_inicio = time()

    # Avança para entrar na sala
    motor.run_for_degrees(m_dir, 360, -cfg_r["vel_frente"])
    await motor.run_for_degrees(m_esq, 360, cfg_r["vel_frente"])

    tempo_travado = 0
    t_ultima_checagem = time()

    while time() - t_inicio < cfg_r["tempo_maximo_s"]:
        dist = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        t_atual = time()
        dt = t_atual - t_ultima_checagem
        t_ultima_checagem = t_atual

        # CONDIÇÃO 1: Borda da sala
        if c_esq in [
            CFG_CORES["vermelho"],
            CFG_CORES["verde"],
        ] or c_dir in [CFG_CORES["vermelho"], CFG_CORES["verde"]]:
            motor.run(m_dir, 0)
            motor.run(m_esq, 0)

            motor.run_for_degrees(
                m_dir, cfg_r["recuo_graus"], cfg_r["vel_frente"]
            )
            await motor.run_for_degrees(
                m_esq, cfg_r["recuo_graus"], -cfg_r["vel_frente"]
            )
            await girar_giroscopio(cfg_r["giro_cor_graus"], cfg_r["vel_giro"])
            tempo_travado = 0
            continue

        # CONDIÇÃO 2: Parede / Obstáculo
        if dist is not None and dist < cfg_r["distancia_pare_mm"]:
            motor.run(m_dir, 0)
            motor.run(m_esq, 0)

            motor.run_for_degrees(
                m_dir, cfg_r["recuo_graus"], cfg_r["vel_frente"]
            )
            await motor.run_for_degrees(
                m_esq, cfg_r["recuo_graus"], -cfg_r["vel_frente"]
            )
            await girar_giroscopio(cfg_r["giro_stuck_graus"], cfg_r["vel_giro"])
            tempo_travado = 0
            continue

        # CONDIÇÃO 3: Robô preso (Stall)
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

            motor.run_for_degrees(
                m_dir, cfg_r["recuo_graus"], cfg_r["vel_frente"]
            )
            await motor.run_for_degrees(
                m_esq, cfg_r["recuo_graus"], -cfg_r["vel_frente"]
            )
            await girar_giroscopio(cfg_r["giro_stuck_graus"], cfg_r["vel_giro"])
            tempo_travado = 0
            continue

        # Avançar varrendo a sala
        motor.run(m_esq, cfg_r["vel_frente"])
        motor.run(m_dir, -cfg_r["vel_frente"])

        await runloop.sleep_ms(20)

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
        # 2. Obstáculo (Desvio Quadrado)
        # ---------------------------------------------------------
        elif (
            dist_frente is not None
            and 0 <= dist_frente < CFG_OBSTACULO["distancia_minima_mm"]
        ):
            print("OBSTACULO DETECTADO. Iniciando Desvio Geométrico.")
            cfg_obs = CFG_OBSTACULO
            vel_a = cfg_obs["vel_avanco"]
            vel_g = cfg_obs["vel_giro"]
            mult = 1 if cfg_obs["lado_desvio"] == "direita" else -1

            # Recuar 1/2 rotação
            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_recuo_inicial"], -vel_a
            )

            # Contorno
            await girar_giroscopio(90 * mult, vel_g)

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], -vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_frente_1"], vel_a
            )

            await girar_giroscopio(-90 * mult, vel_g)

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_2"], -vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_frente_2"], vel_a
            )

            await girar_giroscopio(-90 * mult, vel_g)

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], -vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_frente_1"], vel_a
            )

            await girar_giroscopio(90 * mult, vel_g)

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], vel_a)
            await motor.run_for_degrees(
                m_esq, cfg_obs["graus_recuo_final"], -vel_a
            )

            integral = 0
            erro_anterior = 0

        # ---------------------------------------------------------
        # 3. Marcadores Verdes
        # ---------------------------------------------------------
        elif c_esq == CFG_CORES["verde"] or c_dir == CFG_CORES["verde"]:
            cfg_v = CFG_VERDE
            motor.run_for_degrees(
                m_dir, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"]
            )
            await motor.run_for_degrees(
                m_esq, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"]
            )

            c_esq_confirma = color_sensor.color(s_esq)
            c_dir_confirma = color_sensor.color(s_dir)

            if (
                c_esq_confirma == CFG_CORES["verde"]
                and c_dir_confirma == CFG_CORES["verde"]
            ) or (c_esq == CFG_CORES["verde"] and c_dir == CFG_CORES["verde"]):
                motor.run_for_degrees(
                    m_dir, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])
            elif (
                c_esq_confirma == CFG_CORES["verde"]
                or c_esq == CFG_CORES["verde"]
            ):
                motor.run_for_degrees(
                    m_dir, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])
            elif (
                c_dir_confirma == CFG_CORES["verde"]
                or c_dir == CFG_CORES["verde"]
            ):
                motor.run_for_degrees(
                    m_dir, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])

        # ---------------------------------------------------------
        # 4. Preto / Preto (Cruzamento)
        # ---------------------------------------------------------
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:
            cfg_p = CFG_PRETO_PRETO
            motor.run_for_time(
                m_dir, cfg_p["tempo_frente"], -cfg_p["vel_frente_dir"]
            )
            await motor.run_for_time(
                m_esq, cfg_p["tempo_frente"], cfg_p["vel_frente_esq"]
            )

            limite = CFG_CORES["limite_reflexao_cruzamento"]
            while (
                color_sensor.reflection(s_dir) > limite
                and color_sensor.reflection(s_esq) > limite
            ):
                motor.run(m_dir, cfg_p["tempo_frente"])
                motor.run(m_esq, -cfg_p["vel_frente_esq"])
            await semiseguelinha()

        # ---------------------------------------------------------
        # 5. Prata (Sala de Resgate)
        # ---------------------------------------------------------
        elif verificar_prata():
            await prata()

        # ---------------------------------------------------------
        # 6. Seguidor de Linha (PID Ajustado)
        # ---------------------------------------------------------
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir
            cfg_pid = CFG_PID

            # Ambos no branco (Gap da linha)
            if -cfg_pid["limiar_erro"] < erro < cfg_pid["limiar_erro"]:
                motor.run(m_esq, cfg_pid["vel_branco"])
                motor.run(m_dir, -cfg_pid["vel_branco"])
                run_white = True
            else:
                run_white = False

                # Curvas acentuadas: Desacelera suavemente mantendo avanço
                if abs(erro) > 50:
                    vel_base_atual = cfg_pid["vel_base"] * 0.4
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

                # Cálculo de força
                vel_esq = clamp(
                    vel_base_atual + correcao,
                    -cfg_pid["max_power"],
                    cfg_pid["max_power"],
                )
                vel_dir = clamp(
                    vel_base_atual - correcao,
                    -cfg_pid["max_power"],
                    cfg_pid["max_power"],
                )

                motor.run(m_esq, int(vel_esq))
                motor.run(m_dir, -int(vel_dir))

        await runloop.sleep_ms(10)


runloop.run(main())
