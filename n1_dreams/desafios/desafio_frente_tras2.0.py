# ==============================================================================
# ROBÔ SEGUELINHA + SALA DE MISSÃO AVANÇADA (LEGO SPIKE / Pybricks Async)
# ==============================================================================
import color
import color_sensor
import distance_sensor
import hub
import math
import motor
import runloop
from hub import light_matrix, motion_sensor, port
from time import sleep, ticks_diff, ticks_ms, time

# ==============================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS DE PARÂMETROS
# ==============================================================================
CFG_PORTAS = {
    "motor_esq": port.B,
    "motor_dir": port.A,
    "sensor_esq": port.D,
    "sensor_dir": port.C,
    "sensor_frente": port.F,# Sensor ultrassónico U1 (Frente)
    "sensor_tras": port.E,    # Sensor ultrassónico U2 (Trás/Lateral)
}

CFG_GERAL = {
    "sentido_global": 1,
    "ganho_extra": 1,
    "vel_padrao": 1000,
    "vel_giro": 150,
    "graus_por_cm": 20.4,
    "cor_cego": -1,
}

# --- MAPEAMENTO DA ARENA EM GRID (SALA DE RESGATE) ---
CFG_GRID = {
    "tamanho_celula_cm": 30.0,
    "coord_min": -2.0,
    "coord_max": 2.0,
}

# --- LÓGICA DE SENSORES DENTRO DA SALA DE RESGATE ---
CFG_DECISAO_SENSORES = {
    "u1_limite_parede_cm": 10.0,
    "u2_limite_parede_cm": 15.0,
    "u2_limite_abertura_cm": 100.0,
}

CFG_SEGUE_LINHA = {
    "controle_brusco": 5.0,
    "ajuste_fino": 0.0,
    "freio": 0.1,
    "max_power": 500,
    "max_integral": 1000,
    "vel_base": 220,
    "vel_branco": 300,
    "limiar_erro": 0,
}

CFG_SEMI_SEGUE_LINHA = {
    "controle_brusco": 5.0,
    "ajuste_fino": 0.0,
    "freio": 0.1,
    "max_power": 250,
    "max_integral": 1000,
    "vel_base": 120,
    "vel_branco": 120,
    "limiar_erro": 15,
    "graus_correcao_limao": 50,
    "vel_correcao_limao": 75,
}

CFG_LIMAO = {
    "graus_confirmacao": 20,
    "graus_recuo_duplo": 180,
    "angulo_duplo": 180,
    "graus_avanco_simples": 300,
    "angulo_esq": -85,
    "angulo_dir": 85,
    "vel_avanco": 250,
    "vel_giro": 300,
}

CFG_PRETO_PRETO = {
    "tempo_frente": 1000,
    "vel_frente_dir": -180,
    "vel_frente_esq": -120,
    "iteracoes_semi_pid": 25,
}

CFG_OBJETO = {
    "distancia_minima_mm": 100,
    "lado_desvio": "direita",
    "graus_recuo_inicial": 180,
    "graus_frente_1": 790,
    "graus_frente_2": 1800,
    "graus_frente_3": 700,
    "graus_recuo_final": 180,
    "vel_giro": 150,
    "vel_avanco": 250,
}

CFG_MISSAO = {
    "tempo_maximo_s": 60,
    "graus_entrada_sala": 900,
    "vel_frente_busca": 300,
    "area_missao": {
        "vel_frente": 150,
        "tempo_frente_ms": 1000,
        "tempo_pausa_ms": 1000,
        "graus_recuo": 1000,
        "vel_recuo": 250,
        "lado_giro": "direita",
        "vel_giro": 100,
    },
    "muro": {
        "vel_frente": 100,
        "tempo_frente_ms": 1000,
        "tempo_pausa_ms": 1000,
        "graus_recuo": 90,
        "vel_recuo": 100,
        "angulo_base": 90,
        "incremento": 30,
        "lado_giro": "esquerda",
        "vel_giro": 80,
    },
    "saida": {
        "vel_maxima": 300,
        "vel_giro": 150,
        "distancia_objeto_mm": 100,
        "graus_recuo_objeto": 300,
        "angulo_giro_objeto": 45,
        "lado_giro_objeto": "direita",
    },
}

CFG_CORES = {
    "preto": color.BLACK,
    "branco": color.WHITE,
    "limao": color.GREEN,
    "fogo": color.RED,
    "prata_reflexao_min": 85,
    "prata_rgbi_min": 850,
    "limite_reflexao_cruzamento": 85,
}

# ==============================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO E ESTADO
# ==============================================================================
m_esq = CFG_PORTAS["motor_esq"]
m_dir = CFG_PORTAS["motor_dir"]
s_esq = CFG_PORTAS["sensor_esq"]
s_dir = CFG_PORTAS["sensor_dir"]
s_frente = CFG_PORTAS["sensor_frente"]
s_tras = CFG_PORTAS["sensor_tras"]

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]

grid_x = 0.0
grid_y = 0.0
mapa_paredes = []
aberturas_encontradas = []
coordenada_entrada = None
coordenada_saida = None

# ==============================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MAPEAMENTO
# ==============================================================================
def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

def obter_mult_lado(lado_str):
    if isinstance(lado_str, str) and lado_str.strip().lower() == "esquerda":
        return -1
    return 1

def atualizar_grid(deslocamento_cm_x, deslocamento_cm_y):
    global grid_x, grid_y
    fator = CFG_GRID["tamanho_celula_cm"]
    grid_x = clamp(
        grid_x + (deslocamento_cm_x / fator),
        CFG_GRID["coord_min"],
        CFG_GRID["coord_max"],
    )
    grid_y = clamp(
        grid_y + (deslocamento_cm_y / fator),
        CFG_GRID["coord_min"],
        CFG_GRID["coord_max"],
    )

def mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm):
    global mapa_paredes, aberturas_encontradas, coordenada_entrada, coordenada_saida

    if (
        dist_u1_cm is None
        or dist_u2_cm is None
        or dist_u1_cm <= 0
        or dist_u2_cm <= 0
    ):
        return

    tem_parede_frente = dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
    tem_parede_lateral = dist_u2_cm < CFG_DECISAO_SENSORES["u2_limite_parede_cm"]
    tem_abertura_lateral = dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]

    pos_atual = (round(grid_x, 1), round(grid_y, 1))

    if tem_parede_frente or tem_parede_lateral:
        if pos_atual not in mapa_paredes:
            mapa_paredes.append(pos_atual)
            print("[MAPA RESGATE] Parede registrada na coordenada:", pos_atual)

    if tem_abertura_lateral:
        if pos_atual not in aberturas_encontradas:
            aberturas_encontradas.append(pos_atual)
            if len(aberturas_encontradas) == 1:
                coordenada_entrada = pos_atual
                print(
                    "[MAPA RESGATE] 1ª MARCAÇÃO (ENTRADA) MAPEADA EM:",
                    coordenada_entrada,
                )
            elif len(aberturas_encontradas) == 2:
                coordenada_saida = pos_atual
                print(
                    "[MAPA RESGATE] 2ª MARCAÇÃO (SAÍDA) MAPEADA EM:",
                    coordenada_saida,
                )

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
            return (
                cor[0] >= min_rgbi and cor[1] >= min_rgbi and cor[2] >= min_rgbi
            )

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
    limite_ms = max(10000, int(abs(angulo_alvo) * 30))

    while abs(angulo_viajado) < abs(angulo_alvo):
        if ticks_diff(ticks_ms(), t_timeout) > limite_ms:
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
# 4. SUB-AÇÕES DA SALA DE MISSÃO
# ==============================================================================
async def acao_area_missao(cfg, cor_nome):
    print("[MISSAO] Area de missao:", cor_nome)
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])
    await parar_motores(cfg["tempo_pausa_ms"])
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])

    mult = obter_mult_lado(cfg.get("lado_giro", "direita"))
    await girar_giroscopio(90 * mult, cfg["vel_giro"])

async def acao_muro(cfg, incrementacao_muro):
    angulo_giro = cfg["angulo_base"] + (cfg["incremento"] * incrementacao_muro)
    mult = obter_mult_lado(cfg.get("lado_giro", "direita"))

    print(
        "[MISSAO] Muro detectado! Incremento:",
        incrementacao_muro,
        "Angulo:",
        angulo_giro * mult,
    )

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])
    await parar_motores(cfg["tempo_pausa_ms"])
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])
    return incrementacao_muro + 1

async def acao_saida(cfg_saida):
    global coordenada_saida
    print("[RESGATE] INICIANDO ROTA DE SAÍDA RÁPIDA (2ª MARCAÇÃO)...")

    if coordenada_saida is not None:
        print("[RESGATE] Saída localizada no mapa em:", coordenada_saida)

    while True:
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            await parar_motores()
            print("[RESGATE] Linha de saída alcançada com sucesso!")
            break

        dist_frente_mm = distance_sensor.distance(s_frente)
        dist_tras_mm = distance_sensor.distance(s_tras)

        dist_u1_cm = (
            (dist_frente_mm / 10.0)
            if (dist_frente_mm is not None and dist_frente_mm > 0)
            else None
        )
        dist_u2_cm = (
            (dist_tras_mm / 10.0)
            if (dist_tras_mm is not None and dist_tras_mm > 0)
            else None
        )

        mult = obter_mult_lado(cfg_saida.get("lado_giro_objeto", "direita"))

        if (
            dist_u1_cm is not None
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
        ):
            await parar_motores()
            await recuar_motores(
                cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"]
            )

            if (
                dist_u2_cm is not None
                and dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]
            ):
                print("[RESGATE U1+U2] Girando para a abertura detectada!")
                await girar_giroscopio(90 * mult, cfg_saida["vel_giro"])
            else:
                await girar_giroscopio(
                    cfg_saida["angulo_giro_objeto"] * mult,
                    cfg_saida["vel_giro"],
                )
            continue

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)
        await runloop.sleep_ms(20)

# ==============================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE MISSÃO / RESGATE
# ==============================================================================
async def missao():
    global coordenada_entrada, coordenada_saida, aberturas_encontradas

    coordenada_entrada = None
    coordenada_saida = None
    aberturas_encontradas = []
    cfg = CFG_MISSAO
    incrementacao_muro = 0
    paredes_encontradas = 0

    print("[SALA DE RESGATE] Iniciando busca...")

    try:
        light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)
    except AttributeError:
        pass

    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"])
    atualizar_grid(30, 0)

    t_inicio = ticks_ms()
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000

    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms:
        dist_frente_mm = distance_sensor.distance(s_frente)
        dist_tras_mm = distance_sensor.distance(s_tras)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        dist_u1_cm = (
            (dist_frente_mm / 10.0)
            if (dist_frente_mm is not None and dist_frente_mm > 0)
            else None
        )
        dist_u2_cm = (
            (dist_tras_mm / 10.0)
            if (dist_tras_mm is not None and dist_tras_mm > 0)
            else None
        )

        # ----------------------------------------------------------------------
        # A. MAPEAMENTO DA SALA: U1 + U2
        # ----------------------------------------------------------------------
        mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm)

        # ----------------------------------------------------------------------
        # A1. SE A 2ª MARCAÇÃO (SAÍDA) FOR ENCONTRADA, VAI DIRETO A ELA
        # ----------------------------------------------------------------------
        if coordenada_saida is not None:
            print(
                "[RESGATE] 2ª marcação (SAÍDA) localizada! Dirigindo-se"
                " imediatamente..."
            )
            await parar_motores(100)
            await acao_saida(cfg["saida"])
            light_matrix.clear()
            return

        # ----------------------------------------------------------------------
        # B. RETORNO CASO ENCONTRE A LINHA DE SAÍDA ANTES DOS 60s
        # ----------------------------------------------------------------------
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            print(
                "[RESGATE] Linha de saída encontrada! Retornando ao"
                " segue-linha..."
            )
            try:
                light_matrix.show_image(light_matrix.IMAGE_ARROW_E)
            except AttributeError:
                pass
            await parar_motores(100)
            await avancar_motores(300, cfg["vel_frente_busca"])
            light_matrix.clear()
            return

        # ----------------------------------------------------------------------
        # C. VERIFICAÇÃO DE FITA PRATA
        # ----------------------------------------------------------------------
        if verificar_prata():
            print("[RESGATE] Prata detectado! Meia-volta...")
            try:
                light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)
            except AttributeError:
                pass
            await recuar_motores(360, 250)
            await girar_giroscopio(180, cfg["area_missao"]["vel_giro"])
            continue

        # ----------------------------------------------------------------------
        # D. DECISÃO DE GIRO NA PAREDE: U1 ISOLADO
        # ----------------------------------------------------------------------
        tem_parede_frente_u1 = (
            dist_u1_cm is not None
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
        )

        if tem_parede_frente_u1:
            print("[RESGATE] Parede à frente detectada via U1 isolado!")

            if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
                await acao_area_missao(cfg["area_missao"], "Limão")
                continue
            elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]:
                await acao_area_missao(cfg["area_missao"], "Fogo")
                continue
            else:
                paredes_encontradas += 1
                print("[RESGATE] Parede acionada por U1! Total:", paredes_encontradas)

                mult = obter_mult_lado(cfg["muro"].get("lado_giro", "direita"))

                if paredes_encontradas == 1:
                    print("[RESGATE] Parede 1! Efetuando giro de 90° para " + str(cfg["muro"]["lado_giro"]) + "...")
                    await mover_frente_por_tempo(
                        cfg["muro"]["tempo_frente_ms"], cfg["muro"]["vel_frente"]
                    )
                    await parar_motores(cfg["muro"]["tempo_pausa_ms"])
                    await recuar_motores(
                        cfg["muro"]["graus_recuo"], cfg["muro"]["vel_recuo"]
                    )
                    await girar_giroscopio(90 * mult, cfg["muro"]["vel_giro"])
                    atualizar_grid(0, 30)
                    continue
                else:
                    incrementacao_muro = await acao_muro(
                        cfg["muro"], incrementacao_muro
                    )
                    continue

        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)
        await runloop.sleep_ms(20)

    # --------------------------------------------------------------------------
    # E. FIM DOS 60s: EXECUTA SAÍDA RÁPIDA
    # --------------------------------------------------------------------------
    print("[RESGATE] 60 segundos esgotados! Executando saída rápida...")
    await acao_saida(cfg["saida"])

# ==============================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA
# ==============================================================================
async def semiseguelinha(integral=0, erro_anterior=0):
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):
        if color_sensor.color(s_esq) == CFG_CORES["limao"]:
            motor.run(m_dir, 0)
            await motor.run_for_degrees(
                m_esq,
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],
                -CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],
            )
        elif color_sensor.color(s_dir) == CFG_CORES["limao"]:
            motor.run(m_esq, 0)
            await motor.run_for_degrees(
                m_dir,
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],
                CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],
            )
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir

            if (
                -CFG_SEMI_SEGUE_LINHA["limiar_erro"]
                < erro
                < CFG_SEMI_SEGUE_LINHA["limiar_erro"]
            ):
                motor.run(m_esq, -CFG_SEMI_SEGUE_LINHA["vel_branco"])
                motor.run(m_dir, CFG_SEMI_SEGUE_LINHA["vel_branco"])
            else:
                integral = clamp(
                    integral + erro,
                    -CFG_SEMI_SEGUE_LINHA["max_integral"],
                    CFG_SEMI_SEGUE_LINHA["max_integral"],
                )
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (
                    CFG_SEMI_SEGUE_LINHA["controle_brusco"] * erro
                    + CFG_SEMI_SEGUE_LINHA["ajuste_fino"] * integral
                    + CFG_SEMI_SEGUE_LINHA["freio"] * derivada
                )
                erro_anterior = erro

                vel_esq = clamp(
                    CFG_GERAL["sentido_global"]
                    * CFG_SEMI_SEGUE_LINHA["vel_base"]
                    + correcao,
                    -CFG_SEMI_SEGUE_LINHA["max_power"],
                    CFG_SEMI_SEGUE_LINHA["max_power"],
                )
                vel_dir = clamp(
                    CFG_GERAL["sentido_global"]
                    * CFG_SEMI_SEGUE_LINHA["vel_base"]
                    - correcao,
                    -CFG_SEMI_SEGUE_LINHA["max_power"],
                    CFG_SEMI_SEGUE_LINHA["max_power"],
                )

                motor.run(m_esq, -int(vel_esq))
                motor.run(m_dir, int(vel_dir))

            await runloop.sleep_ms(50)
    await parar_motores()

def beep_inicializacao():
    try:
        hub.sound.beep(8, 2)
        runloop.sleep_ms(100)
        hub.sound.beep(1, 3)
    except:
        pass
    print("[SISTEMA] Robô Inicializado.")

# ==============================================================================
# 7. FUNÇÃO PRINCIPAL (LOOP CONTÍNUO E MÁQUINA DE ESTADOS)
# ==============================================================================
async def main(integral=0, erro_anterior=0, run_white=False):
    light_matrix.clear()
    beep_inicializacao()

    # --- MOVIMENTO INICIAL: FRENTE E TRÁS (13 VEZES) ---
    print("[SISTEMA] Executando movimento de inicialização (13x)...")
    vel_init = CFG_OBJETO["vel_avanco"]

    for _ in range(2):
        await avancar_motores(150, vel_init)
        await recuar_motores(150, vel_init)

    while True:
        dist_frente_mm = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        dist_u1_cm = (
            (dist_frente_mm / 10.0)
            if (dist_frente_mm is not None and dist_frente_mm > 0)
            else None
        )

        # ----------------------------------------------------------------------
        # ESTADO 1: PARAGEM NO FOGO (FIM DE PERCURSO)
        # ----------------------------------------------------------------------
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]:
            try:
                light_matrix.show_image(light_matrix.IMAGE_HEART)
            except AttributeError:
                pass
            await parar_motores()
            break

        # ----------------------------------------------------------------------
        # ESTADO 2: FITA PRATA (ENTRADA NA SALA DE RESGATE)
        # ----------------------------------------------------------------------
        elif verificar_prata():
            try:
                light_matrix.show_image(light_matrix.IMAGE_ARROW_NE)
            except AttributeError:
                pass
            await missao()
            light_matrix.clear()

        # ----------------------------------------------------------------------
        # ESTADO 3: OBJETO / OBSTÁCULO NA PISTA
        # ----------------------------------------------------------------------
        elif (
            dist_u1_cm is not None
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
        ) or (
            dist_frente_mm is not None
            and 0 < dist_frente_mm < CFG_OBJETO["distancia_minima_mm"]
        ):
            print("[PISTA] Objeto detectado por U1. Efetuando desvio...")

            try:
                light_matrix.show_image(light_matrix.IMAGE_SURPRISED)
            except AttributeError:
                pass

            cfg_obs = CFG_OBJETO
            vel_a = cfg_obs["vel_avanco"]
            vel_g = cfg_obs["vel_giro"]
            mult = obter_mult_lado(cfg_obs.get("lado_desvio", "direita"))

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

        # ----------------------------------------------------------------------
        # ESTADO 4: MARCADORES LIMÃO / VERDE (CRUZAMENTOS E MANOBRAS)
        # ----------------------------------------------------------------------
        elif c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
            cfg_v = CFG_LIMAO

            motor.run_for_degrees(
                m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"]
            )
            await motor.run_for_degrees(
                m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"]
            )

            c_esq_confirma = color_sensor.color(s_esq)
            c_dir_confirma = color_sensor.color(s_dir)

            if (
                c_esq_confirma == CFG_CORES["limao"]
                and c_dir_confirma == CFG_CORES["limao"]
            ) or (c_esq == CFG_CORES["limao"] and c_dir == CFG_CORES["limao"]):
                try:
                    light_matrix.show_image(light_matrix.IMAGE_ARROW_N)
                except AttributeError:
                    pass

                motor.run_for_degrees(
                    m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"]
                )

                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])
                light_matrix.clear()

            elif c_esq == CFG_CORES["limao"] or c_esq_confirma == CFG_CORES["limao"]:
                try:
                    light_matrix.show_image(light_matrix.IMAGE_ARROW_E)
                except AttributeError:
                    pass

                motor.run_for_degrees(
                    m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]
                )

                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])
                light_matrix.clear()

            elif c_dir == CFG_CORES["limao"] or c_dir_confirma == CFG_CORES["limao"]:
                try:
                    light_matrix.show_image(light_matrix.IMAGE_ARROW_W)
                except AttributeError:
                    pass

                motor.run_for_degrees(
                    m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(
                    m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]
                )

                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])
                light_matrix.clear()

        # ----------------------------------------------------------------------
        # ESTADO 5: PRETO / PRETO (CRUZAMENTO EM T OU CRUZ)
        # ----------------------------------------------------------------------
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:
            try:
                light_matrix.show_image(light_matrix.IMAGE_YES)
            except AttributeError:
                pass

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
            light_matrix.clear()

        # ----------------------------------------------------------------------
        # ESTADO 6: SEGUIDOR DE LINHA PRINCIPAL (CONTROLO PID)
        # ----------------------------------------------------------------------
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir
            cfg_segue_linha = CFG_SEGUE_LINHA

            if (
                -cfg_segue_linha["limiar_erro"]
                < erro
                < cfg_segue_linha["limiar_erro"]
            ):
                motor.run(m_dir, cfg_segue_linha["vel_branco"])
                motor.run(m_esq, -cfg_segue_linha["vel_branco"])
                run_white = True
            else:
                run_white = False

                if abs(erro) > 65:
                    vel_base_atual = 0
                elif abs(erro) > 35:
                    vel_base_atual = 100
                else:
                    vel_base_atual = cfg_segue_linha["vel_base"]

                integral = clamp(
                    integral + erro,
                    -cfg_segue_linha["max_integral"],
                    cfg_segue_linha["max_integral"],
                )
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (
                    cfg_segue_linha["controle_brusco"] * erro
                    + cfg_segue_linha["ajuste_fino"] * integral
                    + cfg_segue_linha["freio"] * derivada
                )
                erro_anterior = erro

                vel_esq = clamp(
                    CFG_GERAL["sentido_global"] * vel_base_atual + correcao,
                    -cfg_segue_linha["max_power"],
                    cfg_segue_linha["max_power"],
                )
                vel_dir = clamp(
                    CFG_GERAL["sentido_global"] * vel_base_atual - correcao,
                    -cfg_segue_linha["max_power"],
                    cfg_segue_linha["max_power"],
                )

                motor.run(m_esq, -int(vel_esq))
                motor.run(m_dir, int(vel_dir))

    await runloop.sleep_ms(10)

# ==============================================================================
# EXECUÇÃO DO PROGRAMA
# ==============================================================================
runloop.run(main())
