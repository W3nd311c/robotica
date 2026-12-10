# ==============================================================================
# 1. IMPORTAÇÕES
#
import hub
from hub import port, motion_sensor
import time
import runloop
import color_sensor
import color
import motor
import distance_sensor
import math
import sys
# 2. DICIONÁRIOS DE CONFIGURAÇÃO (VARIÁVEIS GLOBAIS DE CALIBRAÇÃO)
CFG_PORTAS = {
    "motor_esq": port.B,
    "motor_dir": port.A,
    "sensor_esq": port.D,
    "sensor_dir": port.C,
    "sensor_frente": port.F,
    "sensor_garra": port.E
}
CFG_GERAL = {
    "sentido_global": 1,
    "ganho_extra": 0.5,
    "limiar_branco_gap": 85,
    "limiar_pitch_rampa": 5
}
CFG_CORES = {
    "preto": color.BLACK,
    "branco": color.WHITE,
    "verde": color.GREEN,
    "vermelho": color.RED,
    "prata_min": (990, 990, 990, 90),
    "prata_max": (1024, 1024, 1024, 100),
    "limite_reflexao_cruzamento": 10
}
CFG_VERDE = {
    "tempo_confirmacao_ms": 150,
    "tempo_recuo_duplo_ms": 500,
    "angulo_duplo": 180,
    "tempo_avanco_simples_ms": 700,
    "angulo_esq": -90,
    "angulo_dir": 90,
    "vel_avanco": 250,
    "vel_giro": 150
}
# Distância ajustada para 70mm (7 cm) e tempos para o formato em C
CFG_OBSTACULO = {
    "distancia_minima_mm": 100,
    "lado_desvio": "direita",
    "tempo_recuo_inicial_ms": 300,
    "tempo_frente_1_ms": 1200,# Lado 1 do C (Saindo da linha)
    "tempo_frente_2_ms": 2000,# Lado 2 do C (Paralelo à linha)
    "tempo_frente_3_ms": 1200,# Lado 3 do C (Voltando para a linha)
    "vel_giro": 150,
    "vel_avanco": 250
}
CFG_PID = {
    "kp": 15.0,
    "ki": 0.3,
    "kd": 8.0,
    "max_power": 500,
    "max_integral": 1000,
    "vel_base": 150,
    "vel_branco": 200,
    "limiar_erro_pivot": 65,
    "limiar_erro": 10
}
CFG_RESGATE_ENTRADA = {
    "tempo_limite_s": 60,
    "vel_avanco": 300,
    "tempo_bloco_10cm_ms": 50,
    "vel_creep": 100,
    "vel_giro_danca": 150,
    "vel_giro_busca": 150,
    "tempo_recuo_1_rot_ms": 1000,
    "tempo_recuo_1_4_rot_ms": 250
}
CFG_RESGATE_SAIDA = {
    "vel_giro_radar": 120,
    "vel_tiro_fuga": 450,
    "dist_vazio_mm": 600,
    "dist_parede_mm": 100,
    "tempo_freio_motor_ms": 150,
    "angulo_radar_sweep": 45,
    "sleep_tiro_ms": 5
}
# 3. ATRIBUIÇÃO DE HARDWARE
m_esq = CFG_PORTAS["motor_esq"]
m_dir = CFG_PORTAS["motor_dir"]
s_esq = CFG_PORTAS["sensor_esq"]
s_dir = CFG_PORTAS["sensor_dir"]
s_frente = CFG_PORTAS["sensor_frente"]
s_garra = CFG_PORTAS["sensor_garra"]
# 4. FUNÇÕES MATEMÁTICAS E GIROSCÓPIO
def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)
def obter_yaw():
    try:
        return motion_sensor.yaw_angle()
    except:
        return motion_sensor.tilt_angles()[0] / 10.0
def obter_pitch():
    try:
        return motion_sensor.tilt_angles()[1] / 10.0
    except:
        return 0.0
def delta_yaw_normalizado(yaw_atual, yaw_anterior):
    delta = yaw_atual - yaw_anterior
    while delta > 180:
        delta -= 360
    while delta < -180:
        delta += 360
    return delta
def verificar_prata():
    c_esq = color_sensor.rgbi(s_esq)
    c_dir = color_sensor.rgbi(s_dir)
    ref_esq = color_sensor.reflection(s_esq)
    ref_dir = color_sensor.reflection(s_dir)
    p_min = CFG_CORES["prata_min"]
    p_max = CFG_CORES["prata_max"]
    def cor_valida(cor):
        return all(p_min[i] <= cor[i] <= p_max[i] for i in range(4))
    if cor_valida(c_dir) and cor_valida(c_esq) and ref_esq >= 98 and ref_dir >= 98:
        pitch = obter_pitch()
        if abs(pitch) > CFG_GERAL["limiar_pitch_rampa"]:
            return False
        return True
    return False
def detectar_preto_rapido():
    ref_esq = color_sensor.reflection(s_esq)
    ref_dir = color_sensor.reflection(s_dir)
    return ref_esq < 25 or ref_dir < 25
async def freio_motor(tempo_ms):
    motor.run(m_dir, -150)
    motor.run(m_esq, 150)
    await runloop.sleep_ms(tempo_ms)
    motor.run(m_dir, 0)
    motor.run(m_esq, 0)
async def girar_giroscopio(angulo_alvo, velocidade):
    yaw_inicial = obter_yaw()
    angulo_viajado = 0
    if angulo_alvo > 0:
        motor.run(m_dir, -velocidade)
        motor.run(m_esq, -velocidade)
    else:
        motor.run(m_dir, velocidade)
        motor.run(m_esq, velocidade)
    yaw_anterior = yaw_inicial
    while abs(angulo_viajado) < abs(angulo_alvo):
        yaw_atual = obter_yaw()
        delta = delta_yaw_normalizado(yaw_atual, yaw_anterior)
        angulo_viajado += delta
        yaw_anterior = yaw_atual
        await runloop.sleep_ms(10)
    motor.run(m_dir, 0)
    motor.run(m_esq, 0)
# 5. A SALA DE RESGATE (MÁQUINA DE ESTADOS)
async def resgate():
    print("[RESGATE - ENTRADA] === INICIANDO PROTOCOLO DA SALA DE RESGATE ===")
    t_inicio = time.ticks_ms()
    cfg_e = CFG_RESGATE_ENTRADA
    cfg_s = CFG_RESGATE_SAIDA
    batidas_parede = 0
    motor.run(m_dir, cfg_e["vel_avanco"])
    motor.run(m_esq, -cfg_e["vel_avanco"])
    await runloop.sleep_ms(1500)
    motor.run(m_dir, 0); motor.run(m_esq, 0)
    while time.ticks_diff(time.ticks_ms(), t_inicio) < cfg_e["tempo_limite_s"] * 1000:
        c_chao_e = color_sensor.color(s_esq)
        c_chao_d = color_sensor.color(s_dir)
        if c_chao_e in [CFG_CORES["verde"], CFG_CORES["vermelho"]] or c_chao_d in [CFG_CORES["verde"], CFG_CORES["vermelho"]]:
            motor.run(m_dir, -cfg_e["vel_avanco"])
            motor.run(m_esq, cfg_e["vel_avanco"])
            await runloop.sleep_ms(cfg_e["tempo_recuo_1_rot_ms"])
            await girar_giroscopio(-90, cfg_e["vel_giro_busca"])
            batidas_parede = 0
            continue
        if verificar_prata() or c_chao_e == CFG_CORES["preto"] or c_chao_d == CFG_CORES["preto"]:
            motor.run(m_dir, -cfg_e["vel_avanco"])
            motor.run(m_esq, cfg_e["vel_avanco"])
            await runloop.sleep_ms(cfg_e["tempo_recuo_1_rot_ms"])
            await girar_giroscopio(-90, cfg_e["vel_giro_busca"])
            batidas_parede = 0
            continue
        dist = distance_sensor.distance(s_frente)
        c_garra_atual = color_sensor.color(s_garra)
        if c_garra_atual == CFG_CORES["branco"]:
            motor.run(m_dir, -cfg_e["vel_avanco"])
            motor.run(m_esq, cfg_e["vel_avanco"])
            await runloop.sleep_ms(cfg_e["tempo_recuo_1_4_rot_ms"])
            batidas_parede += 1
            if batidas_parede >= 3:
                await girar_giroscopio(180, cfg_e["vel_giro_busca"])
                batidas_parede = 0
            else:
                await girar_giroscopio(90, cfg_e["vel_giro_busca"])
            continue
        if dist is not None and dist <= 200:
            if dist > 100:
                motor.run(m_dir, cfg_e["vel_avanco"])
                motor.run(m_esq, -cfg_e["vel_avanco"])
                await runloop.sleep_ms(200)
            else:
                motor.run(m_dir, cfg_e["vel_creep"])
                motor.run(m_esq, -cfg_e["vel_creep"])
                await runloop.sleep_ms(400)
            motor.run(m_dir, 0); motor.run(m_esq, 0)
            c_garra_creep = color_sensor.color(s_garra)
            if c_garra_creep == CFG_CORES["preto"] or (c_garra_creep != CFG_CORES["branco"] and c_garra_creep is not None):
                await girar_giroscopio(-10, cfg_e["vel_giro_danca"])
                await girar_giroscopio(10, cfg_e["vel_giro_danca"])
                batidas_parede = 0
            elif c_garra_creep == CFG_CORES["branco"]:
                motor.run(m_dir, -cfg_e["vel_avanco"])
                motor.run(m_esq, cfg_e["vel_avanco"])
                await runloop.sleep_ms(cfg_e["tempo_recuo_1_4_rot_ms"])
                await girar_giroscopio(90, cfg_e["vel_giro_busca"])
            else:
                motor.run(m_dir, cfg_e["vel_avanco"])
                motor.run(m_esq, -cfg_e["vel_avanco"])
                await runloop.sleep_ms(cfg_e["tempo_bloco_10cm_ms"])
                motor.run(m_dir, 0); motor.run(m_esq, 0)
        await runloop.sleep_ms(10)
    print("[RESGATE - SAÍDA] === TEMPO ESGOTADO. INICIANDO MODO DE FUGA ===")
    while True:
        caminho_livre = False
        yaw_inicial_radar = obter_yaw()
        direcao_sweep = 1
        angulo_acumulado = 0
        while not caminho_livre:
            motor.run(m_dir, -cfg_s["vel_giro_radar"] * direcao_sweep)
            motor.run(m_esq, -cfg_s["vel_giro_radar"] * direcao_sweep)
            await runloop.sleep_ms(100)
            motor.run(m_dir, 0); motor.run(m_esq, 0)
            await runloop.sleep_ms(50)
            dist_radar = distance_sensor.distance(s_frente)
            if dist_radar is None or dist_radar > cfg_s["dist_vazio_mm"]:
                caminho_livre = True
                break
            delta = delta_yaw_normalizado(obter_yaw(), yaw_inicial_radar)
            angulo_acumulado = abs(delta)
            if angulo_acumulado >= cfg_s["angulo_radar_sweep"]:
                direcao_sweep *= -1
                yaw_inicial_radar = obter_yaw()
                angulo_acumulado = 0
        motor.run(m_dir, 0); motor.run(m_esq, 0)
        motor.run(m_dir, cfg_s["vel_tiro_fuga"])
        motor.run(m_esq, -cfg_s["vel_tiro_fuga"])
        tiro_abortado = False
        while not tiro_abortado:
            if detectar_preto_rapido():
                await freio_motor(cfg_s["tempo_freio_motor_ms"])
                return
            ce = color_sensor.color(s_esq)
            cd = color_sensor.color(s_dir)
            if ce == CFG_CORES["preto"] or cd == CFG_CORES["preto"]:
                await freio_motor(cfg_s["tempo_freio_motor_ms"])
                return
            if verificar_prata():
                motor.run(m_dir, -cfg_s["vel_tiro_fuga"])
                motor.run(m_esq, cfg_s["vel_tiro_fuga"])
                await runloop.sleep_ms(400)
                tiro_abortado = True
                break
            dist_tiro = distance_sensor.distance(s_frente)
            c_frente_tiro = color_sensor.color(s_garra)
            if (dist_tiro is not None and dist_tiro < cfg_s["dist_parede_mm"]) or c_frente_tiro == CFG_CORES["branco"]:
                motor.run(m_dir, -cfg_s["vel_tiro_fuga"])
                motor.run(m_esq, cfg_s["vel_tiro_fuga"])
                await runloop.sleep_ms(300)
                await girar_giroscopio(90, cfg_s["vel_giro_radar"])
                tiro_abortado = True
                break
            await runloop.sleep_ms(cfg_s["sleep_tiro_ms"])
# 6. LOOP PRINCIPAL (MODO RETA, OBSTÁCULOS E GAPS)
async def main():
    print("[SISTEMA] Robô Inicializado. Aguardando sensores...")
    integral = 0
    erro_anterior = 0
    while True:
        dist_frente = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)
        valor_esq = color_sensor.reflection(s_esq)
        valor_dir = color_sensor.reflection(s_dir)
        # 1. Parada no Vermelho
        if c_dir == CFG_CORES["vermelho"] and c_esq == CFG_CORES["vermelho"]:
            print("\n[VERMELHO] Marcador duplo vermelho detectado. FINALIZANDO PROVA!")
            motor.run(m_dir, 0); motor.run(m_esq, 0)
            sys.exit()
        # 2. Obstáculo (Confirmando leitura e desvio em C)
        elif dist_frente is not None and 0 < dist_frente <= CFG_OBSTACULO["distancia_minima_mm"]:
            # Pequeno delay e segunda leitura para confirmar que não foi erro do sensor
            await runloop.sleep_ms(50)
            dist_confirma = distance_sensor.distance(s_frente)
            if dist_confirma is not None and 0 < dist_confirma <= CFG_OBSTACULO["distancia_minima_mm"]:
                print("\n[OBSTÁCULO] Objeto detectado a", dist_confirma, "mm! Verificando...")
                c_garra_obs = color_sensor.color(s_garra)
                # Verifica se não é verde ou vermelho (marcadores do chão ou falsos)
                eh_obstaculo = (c_garra_obs != CFG_CORES["verde"] and c_garra_obs != CFG_CORES["vermelho"])
                if eh_obstaculo:
                    print("[OBSTÁCULO] Confirmado! Iniciando desvio em C pela", CFG_OBSTACULO["lado_desvio"])
                    cfg_obs = CFG_OBSTACULO
                    vel_a = cfg_obs["vel_avanco"]
                    vel_g = cfg_obs["vel_giro"]
                    mult = 1 if cfg_obs["lado_desvio"] == "direita" else -1
                    # 1. Recuo Inicial
                    motor.run(m_dir, -vel_a)
                    motor.run(m_esq, vel_a)
                    await runloop.sleep_ms(cfg_obs["tempo_recuo_inicial_ms"])
                    motor.run(m_dir, 0); motor.run(m_esq, 0)
                    # 2. Vira 90 graus para fora
                    await girar_giroscopio(90 * mult, vel_g)
                    # 3. Lado 1 (Saindo da linha)
                    print("[OBSTÁCULO] Lado 1 (Saindo)...")
                    motor.run(m_dir, vel_a)
                    motor.run(m_esq, -vel_a)
                    await runloop.sleep_ms(cfg_obs["tempo_frente_1_ms"])
                    motor.run(m_dir, 0); motor.run(m_esq, 0)
                    # 4. Vira para frente (-90)
                    await girar_giroscopio(-90 * mult, vel_g)
                    # 5. Lado 2 (Andando paralelo ao obstáculo)
                    print("[OBSTÁCULO] Lado 2 (Paralelo)...")
                    motor.run(m_dir, vel_a)
                    motor.run(m_esq, -vel_a)
                    await runloop.sleep_ms(cfg_obs["tempo_frente_2_ms"])
                    motor.run(m_dir, 0); motor.run(m_esq, 0)
                    # 6. Vira de volta para a linha (-90)
                    await girar_giroscopio(-90 * mult, vel_g)
                    # 7. Lado 3 (Voltando em direção à linha)
                    print("[OBSTÁCULO] Lado 3 (Retornando)...")
                    motor.run(m_dir, vel_a)
                    motor.run(m_esq, -vel_a)
                    await runloop.sleep_ms(cfg_obs["tempo_frente_3_ms"])
                    motor.run(m_dir, 0); motor.run(m_esq, 0)
                    # 8. Realinha com a pista (90)
                    await girar_giroscopio(90 * mult, vel_g)
                    print("[OBSTÁCULO] Desvio em C finalizado. Retomando PID.")
                    integral = 0
                    erro_anterior = 0
        # 3. Marcadores Verdes
        elif c_esq == CFG_CORES["verde"] or c_dir == CFG_CORES["verde"]:
            print("\n[VERDE] Cor verde identificada. Verificando alinhamento...")
            cfg_v = CFG_VERDE
            motor.run(m_dir, cfg_v["vel_avanco"])
            motor.run(m_esq, -cfg_v["vel_avanco"])
            await runloop.sleep_ms(cfg_v["tempo_confirmacao_ms"])
            motor.run(m_dir, 0); motor.run(m_esq, 0)
            c_esq_conf = color_sensor.color(s_esq)
            c_dir_conf = color_sensor.color(s_dir)
            if (c_esq_conf == CFG_CORES["verde"] and c_dir_conf == CFG_CORES["verde"]) or (c_esq == CFG_CORES["verde"] and c_dir == CFG_CORES["verde"]):
                print("[VERDE] DECISÃO: Verde DUPLO -> Girando 180 graus")
                motor.run(m_dir, -cfg_v["vel_avanco"])
                motor.run(m_esq, cfg_v["vel_avanco"])
                await runloop.sleep_ms(cfg_v["tempo_recuo_duplo_ms"])
                motor.run(m_dir, 0); motor.run(m_esq, 0)
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])
            elif c_esq_conf == CFG_CORES["verde"] or c_esq == CFG_CORES["verde"]:
                print("[VERDE] DECISÃO: Verde ESQUERDO -> Girando -90 graus")
                motor.run(m_dir, cfg_v["vel_avanco"])
                motor.run(m_esq, -cfg_v["vel_avanco"])
                await runloop.sleep_ms(cfg_v["tempo_avanco_simples_ms"])
                motor.run(m_dir, 0); motor.run(m_esq, 0)
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])
            elif c_dir_conf == CFG_CORES["verde"] or c_dir == CFG_CORES["verde"]:
                print("[VERDE] DECISÃO: Verde DIREITO -> Girando 90 graus")
                motor.run(m_dir, cfg_v["vel_avanco"])
                motor.run(m_esq, -cfg_v["vel_avanco"])
                await runloop.sleep_ms(cfg_v["tempo_avanco_simples_ms"])
                motor.run(m_dir, 0); motor.run(m_esq, 0)
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])
            integral = 0
            erro_anterior = 0
        # 4. Prata (Sala de Resgate)
        elif verificar_prata():
            print("\n[PRATA] Fita Prata confirmada! Acionando sub-rotina de Resgate.")
            await resgate()
            print("[SISTEMA] Retornando ao modo Seguidor de Linha (Pós-Resgate).")
            integral = 0
            erro_anterior = 0
        # 5. GAP
        elif valor_esq > CFG_GERAL["limiar_branco_gap"] and valor_dir > CFG_GERAL["limiar_branco_gap"] and abs(valor_esq - valor_dir) < CFG_CORES["limite_reflexao_cruzamento"]:
            print("\n[GAP] Sensores lendo branco duplo. Andando para frente...")
            while color_sensor.reflection(s_dir) > CFG_GERAL["limiar_branco_gap"] and color_sensor.reflection(s_esq) > CFG_GERAL["limiar_branco_gap"]:
                motor.run(m_dir, CFG_PID["vel_branco"])
                motor.run(m_esq, -CFG_PID["vel_branco"])
                await runloop.sleep_ms(10)
            print("[GAP] Linha reencontrada! Retomando PID.")
            integral = 0
            erro_anterior = 0
        # 6. Seguidor de Linha PID
        else:
            erro = valor_esq - valor_dir
            cfg_pid = CFG_PID

            vel_base_atual = 0 if abs(erro) > cfg_pid["limiar_erro_pivot"] else cfg_pid["vel_base"]

            integral = clamp(integral + erro, -cfg_pid["max_integral"], cfg_pid["max_integral"])
            derivada = erro - erro_anterior
            correcao = CFG_GERAL["ganho_extra"] * (cfg_pid["kp"] * erro + cfg_pid["ki"] * integral + cfg_pid["kd"] * derivada)
            erro_anterior = erro
            vel_esq = clamp(CFG_GERAL["sentido_global"] * vel_base_atual + correcao, -cfg_pid["max_power"], cfg_pid["max_power"])
            vel_dir = clamp(CFG_GERAL["sentido_global"] * vel_base_atual - correcao, -cfg_pid["max_power"], cfg_pid["max_power"])
            motor.run(m_esq, -int(vel_esq))
            motor.run(m_dir, int(vel_dir))
            await runloop.sleep_ms(10)
runloop.run(main())
