# ==============================================================================
# ROBÔ SEGUELINHA
# ==============================================================================
import color# Importa o módulo de cores pré-definidas (BLACK, WHITE, GREEN, RED, etc.)
import color_sensor# Importa o módulo de controlo e leitura dos sensores de cor
import distance_sensor# Importa o módulo de leitura dos sensores ultrassónicos de distância
import hub# Importa o módulo de recursos de hardware do Hub LEGO SPIKE (ecrã, som, etc.)
import math# Importa a biblioteca matemática padrão para operações numéricas (sen/cos)
import motor# Importa o módulo de controlo de rotação e velocidade dos motores
import runloop# Importa o gerenciador de tarefas assíncronas (loop de execução)
from hub import light_matrix, motion_sensor, port# Importa matriz de LED, giroscópio e portas do Hub
from time import sleep, ticks_diff, ticks_ms, time# Importa funções de medição de tempo e temporizadores

# ==============================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS DE PARÂMETROS 
# ==============================================================================

# Dicionário que mapeia as portas físicas do Hub aos respetivos motores e sensores
CFG_PORTAS = {
    "motor_esq": port.B,    # Define a porta B para o motor esquerdo
    "motor_dir": port.A,    # Define a porta A para o motor direito
    "sensor_esq": port.D,    # Define a porta D para o sensor de cor esquerdo
    "sensor_dir": port.C,    # Define a porta C para o sensor de cor direito
    "sensor_frente": port.F, # Define a porta F para o sensor ultrassónico frontal (U1)
    "sensor_tras": port.E,# Define a porta E para o sensor ultrassónico traseiro/lateral (U2)
}

# Dicionário com as configurações gerais de mobilidade e cinemática do robô
CFG_GERAL = {
    "sentido_global": 1,    # Define a orientação global de avanço (1 para normal, -1 para invertido)
    "ganho_extra": 1,        # Fator multiplicador do ganho do algoritmo PID de navegação
    "vel_padrao": 1000,    # Velocidade nominal máxima padrão dos motores
    "vel_giro": 150,        # Velocidade padrão para manobras de rotação com o giroscópio
    "graus_por_cm": 20.4,    # Fator de conversão entre graus de rotação do motor e centímetros percorridos
    "cor_cego": -1,        # Valor numérico atribuído quando nenhuma cor válida é identificada
}

# --- MAPEAMENTO DA ARENA EM GRID (SALA DE RESGATE) ---
CFG_GRID = {
    "tamanho_celula_cm": 30.0, # Define o tamanho de cada bloco da grelha cartesiana em cm
    "coord_min": -2,        # Limite mínimo inteiro da coordenada cartesiana (eixos X e Y)
    "coord_max": 2,            # Limite máximo inteiro da coordenada cartesiana (eixos X e Y)
}

# --- LÓGICA DE SENSORES DENTRO DA SALA DE RESGATE ---
CFG_DECISAO_SENSORES = {
    "u1_limite_parede_cm": 10.0,    # Distância limite em cm do sensor U1 (Frente) para detetar parede
    "u2_limite_parede_cm": 15.0,    # Distância limite em cm do sensor U2 (Lateral) para mapear parede
    "u2_limite_abertura_cm": 100.0, # Distância limite em cm do sensor U2 para identificar portas/vãos
}

# Configurações do algoritmo de Controlo PID para o Seguidor de Linha Principal
CFG_SEGUE_LINHA = {
    "controle_brusco": 5.0,# Ganho Proporcional (Kp) do PID
    "ajuste_fino": 0.0,    # Ganho Integral (Ki) do PID
    "freio": 0.1,            # Ganho Derivativo (Kd) do PID
    "max_power": 500,        # Limite máximo de correção de potência aplicada aos motores
    "max_integral": 1000,    # Limite de saturação do termo integral para evitar windup
    "vel_base": 500,        # Velocidade de cruzeiro do robô durante o seguimento de linha
    "vel_branco": 300,    # Velocidade aplicada quando ambos os sensores detetam fundo branco
    "limiar_erro": 0,        # Margem de tolerância do erro de alinhamento antes de iniciar correção
}

# Configurações do algoritmo de PID simplificado (Semi-Segue-Linha) para pós-cruzamentos
CFG_SEMI_SEGUE_LINHA = {
    "controle_brusco": 5.0,    # Ganho Proporcional (Kp) do PID reduzido
    "ajuste_fino": 0.0,        # Ganho Integral (Ki) do PID reduzido
    "freio": 0.1,                # Ganho Derivativo (Kd) do PID reduzido
    "max_power": 250,            # Limite máximo de potência para correções de baixa velocidade
    "max_integral": 1000,        # Limite de saturação do termo integral do semi-PID
    "vel_base": 120,            # Velocidade base reduzida para estabilização
    "vel_branco": 120,            # Velocidade constante no branco no modo de estabilização
    "limiar_erro": 15,            # Limiar de tolerância aumentado para evitar oscilações bruscas
    "graus_correcao_limao": 50,# Rotação do motor em graus para atenuar leituras falsas de verde
    "vel_correcao_limao": 75,    # Velocidade do motor durante a correção de leitura do verde
}

# Configurações para tratamento de cruzamentos com marcas verdes (Limão)
CFG_LIMAO = {
    "graus_confirmacao": 20,    # Avanço em graus para confirmar se a leitura do verde é real
    "graus_recuo_duplo": 180,    # Recuo em graus no caso de verde duplo (meia-volta)
    "angulo_duplo": -180,        # Ângulo de rotação completa para inversão de sentido (180°)
    "graus_avanco_simples": 300,# Avanço em graus necessário antes de girar 90°
    "angulo_esq": -85,            # Ângulo de rotação em graus para curva à esquerda
    "angulo_dir": 85,            # Ângulo de rotação em graus para curva à direita
    "vel_avanco": 250,            # Velocidade de translação durante o alinhamento no verde
    "vel_giro": 300,            # Velocidade de rotação dos motores na manobra do verde
}

# Configurações para tratamento de cruzamentos perpendiculares (Preto / Preto)
CFG_PRETO_PRETO = {
    "tempo_frente": 1000,        # Tempo em ms para avançar e ultrapassar o cruzamento
    "vel_frente_dir": -180,    # Velocidade do motor direito no avanço sobre o cruzamento
    "vel_frente_esq": -120,    # Velocidade do motor esquerdo no avanço sobre o cruzamento
    "iteracoes_semi_pid": 25,    # Ciclos de execução do semi-PID para realinhar após o cruzamento
}

# Configurações para desvio de obstáculos (caixas/blocos) na pista
CFG_OBJETO = {
    "distancia_minima_mm": 100,    # Distância mínima em mm para acionar o desvio de obstáculo
    "lado_desvio": "direita",    # Lado padrão para contorno do obstáculo ("direita" ou "esquerda")
    "lado_giro_curva": "direita",# Lado do giro ao ler PRETO/PRETO na curva ("esquerda" ou "direita")
    "graus_frente_pos_preto": 150, # Graus para avançar para a frente SEMPRE após ler PRETO/PRETO
    "graus_recuo_inicial": 180,    # Grau de recuo inicial ao detetar o obstáculo frontal
    "graus_frente_1": 790,        # Rotação para afastar o robô lateralmente da linha
    "graus_frente_2": 1800,        # Rotação limite máxima para avançar paralelamente ao obstáculo
    "graus_recuo_final": 180,    # Rotação de recuo final para alinhar perfeitamente com a linha
    "vel_giro": 150,            # Velocidade de rotação durante as curvas do desvio
    "vel_avanco": 250,            # Velocidade de translação durante os segmentos do desvio
}

# Configurações de navegação da Sala de Resgate / Sala de Missão
CFG_MISSAO = {
    "tempo_maximo_s": 60,        # Tempo máximo em segundos permitido para explorar a sala de resgate
    "graus_entrada_sala": 900,    # Avanço dos motores em graus ao cruzar a fita prata de entrada
    "vel_frente_busca": 300,    # Velocidade de deslocação durante a varredura da sala
    "area_missao": {
        "vel_frente": 150,        # Velocidade de aproximação de zonas de resgate
        "tempo_frente_ms": 1000,# Tempo de avanço em ms ao interagir com uma área de missão
        "tempo_pausa_ms": 1000,    # Tempo de permanência estática para operações da missão
        "graus_recuo": 1000,    # Graus de recuo após concluir a interação na zona
        "vel_recuo": 250,        # Velocidade de recuo após a missão
        "lado_giro": "direita",# Lado de rotação padrão após interagir na área ("direita"/"esquerda")
        "vel_giro": 100,        # Velocidade de rotação ao sair da área de missão
    },
    "muro": {
        "vel_frente": 100,        # Velocidade de toque/aproximação de muros na sala
        "tempo_frente_ms": 1000,# Tempo de avanço ao detetar um muro em ms
        "tempo_pausa_ms": 1000,    # Tempo de espera em ms encostado ao muro
        "graus_recuo": 90,        # Graus de recuo antes de girar ao encontrar muro
        "vel_recuo": 100,        # Velocidade de recuo ao afastar-se do muro
        "angulo_base": 90,        # Ângulo base de rotação em graus para escapar de muros
        "incremento": 30,        # Incremento angular em graus a cada colisão sequencial com muro
        "lado_giro": "direito",# Lado padrão do giro ao colidir com muro ("direita"/"esquerda")
        "vel_giro": 80,            # Velocidade de rotação da manobra de escape do muro
    },
    "saida": {
        "vel_maxima": 300,            # Velocidade máxima na rotina de busca rápida da saída
        "vel_giro": 150,                # Velocidade de rotação durante a busca da saída
        "distancia_objeto_mm": 100,    # Distância de segurança para obstáculos na rota de saída
        "graus_recuo_objeto": 300,    # Recuo ao encontrar um bloqueio no caminho da saída
        "angulo_giro_objeto": 45,    # Ângulo de desvio angular ao encontrar bloqueio comum
        "angulo_giro_cor": 80,        # Ângulo de giro ao encontrar parede + verde ou vermelho (pode diminuir)
        "lado_giro_objeto": "direita", # Lado de rotação de fuga preferencial para a saída
    },
}

# Tabela de calibração e identificação de cores/refletividade
CFG_CORES = {
    "preto": color.BLACK,            # Referência do objeto de cor preta
    "branco": color.WHITE,            # Referência do objeto de cor branca
    "limao": color.GREEN,            # Referência do objeto de cor verde (Limão)
    "fogo": color.RED,                # Referência do objeto de cor vermelha (Fogo)
    "prata_reflexao_min": 85,        # Limiar mínimo de luz refletida para classificar como prata
    "prata_rgbi_min": 850,            # Limiar de intensidade nos canais RGBI para validar a fita prata
    "limite_reflexao_cruzamento": 85, # Limiar de refletividade para sair da zona de cruzamento
}

# ==============================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO E ESTADO
# ==============================================================================
m_esq = CFG_PORTAS["motor_esq"]        # Atribui o identificador da porta B à variável do motor esquerdo
m_dir = CFG_PORTAS["motor_dir"]        # Atribui o identificador da porta A à variável do motor direito
s_esq = CFG_PORTAS["sensor_esq"]    # Atribui a porta D ao sensor de cor esquerdo
s_dir = CFG_PORTAS["sensor_dir"]    # Atribui a porta C ao sensor de cor direito
s_frente = CFG_PORTAS["sensor_frente"] # Atribui a porta F ao sensor ultrassónico frontal U1
s_tras = CFG_PORTAS["sensor_tras"]    # Atribui a porta E ao sensor ultrassónico traseiro/lateral U2

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"] # Ajusta o sentido de rotação lógico do motor esquerdo
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação lógico do motor direito

# --- VARIÁVEIS DE ESTADO DO MAPEAMENTO GEOMÉTRICO DIRECIONAL ---
grid_x = 0.0                    # Posição X real estimada em unidades de grelha
grid_y = 0.0                    # Posição Y real estimada em unidades de grelha
heading_atual_deg = 0.0        # Orientação atual do robô em graus (0 = Norte, 90 = Este, etc.)
mapa_paredes = set()            # Conjunto (Set) otimizado para evitar coordenadas duplicadas de paredes
aberturas_encontradas = []    # Lista para armazenar as aberturas identificadas
coordenada_entrada = None    # Coordenada da porta de entrada detetada
coordenada_saida = None        # Coordenada da porta de saída detetada

# ==============================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MAPEAMENTO INTELIGENTE
# ==============================================================================
def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

def obter_mult_lado(lado_str):
    if isinstance(lado_str, str) and lado_str.strip().lower() == "esquerda":
        return -1
    return 1

def atualizar_grid_por_deslocamento(deslocamento_cm):
    """
    Atualiza as coordenadas cartesianas no grid com base na distância percorrida
    e no vetor de orientação (heading) atual do robô.
    """
    global grid_x, grid_y, heading_atual_deg
    fator = CFG_GRID["tamanho_celula_cm"]

    rad = math.radians(heading_atual_deg)

    delta_x = (deslocamento_cm * math.sin(rad)) / fator
    delta_y = (deslocamento_cm * math.cos(rad)) / fator

    grid_x = clamp(
        grid_x + delta_x,
        float(CFG_GRID["coord_min"]),
        float(CFG_GRID["coord_max"]),
    )
    grid_y = clamp(
        grid_y + delta_y,
        float(CFG_GRID["coord_min"]),
        float(CFG_GRID["coord_max"]),
    )

def mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm):
    """
    Regista paredes e aberturas na grelha utilizando células discretizadas (inteiras)
    para garantir alta robustez contra ruídos de sensores e odometria.
    """
    global mapa_paredes, aberturas_encontradas, coordenada_entrada, coordenada_saida

    if dist_u1_cm is None or dist_u2_cm is None or dist_u1_cm <= 0 or dist_u2_cm <= 0:
        return

    tem_parede_frente = dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
    tem_parede_lateral = dist_u2_cm < CFG_DECISAO_SENSORES["u2_limite_parede_cm"]
    tem_abertura_lateral = dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]

    celula_atual = (int(round(grid_x)), int(round(grid_y)))

    if tem_parede_frente or tem_parede_lateral:
        if celula_atual not in mapa_paredes:
            mapa_paredes.add(celula_atual)
            print("[MAPA DIRECIONAL] Parede detetada na célula discreta:", celula_atual)

    if tem_abertura_lateral:
        if celula_atual not in aberturas_encontradas:
            aberturas_encontradas.append(celula_atual)
            if len(aberturas_encontradas) == 1:
                coordenada_entrada = celula_atual
                print("[MAPA DIRECIONAL] 1ª MARCAÇÃO (ENTRADA) MAPEADA EM:", coordenada_entrada)
            elif len(aberturas_encontradas) >= 2:
                coordenada_saida = celula_atual
                print("[MAPA DIRECIONAL] 2ª MARCAÇÃO (SAÍDA) MAPEADA EM:", coordenada_saida)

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

        if (ref_esq >= limite_ref and eh_prata(c_esq)) or (ref_dir >= limite_ref and eh_prata(c_dir)):
            print("[PRATA CONFIRMADO VIA REFLEXAO + RGBI]")
            return True

    return False

def obter_yaw():
    try:
        return float(motion_sensor.yaw_angle())
    except AttributeError:
        return float(motion_sensor.tilt_angles()[0]) / 10.0

async def girar_giroscopio(angulo_alvo, velocidade):
    global heading_atual_deg
    if angulo_alvo == 0:
        return

    # Estabiliza os motores antes de ler o ângulo inicial (sem reset_yaw assíncrono)
    await parar_motores(50)
    yaw_anterior = obter_yaw()
    angulo_viajado = 0.0

    if angulo_alvo > 0:
        motor.run(m_esq, velocidade * POLARIDADE_ESQ)
        motor.run(m_dir, -velocidade * POLARIDADE_DIR)
    else:
        motor.run(m_esq, -velocidade * POLARIDADE_ESQ)
        motor.run(m_dir, velocidade * POLARIDADE_DIR)

    t_timeout = ticks_ms()

    while abs(angulo_viajado) < abs(angulo_alvo):
        if ticks_diff(ticks_ms(), t_timeout) > 7000:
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

    await parar_motores(50)
    heading_atual_deg = (heading_atual_deg + angulo_alvo) % 360

async def mover_frente_por_tempo(tempo_ms, velocidade):
    cm_estimados = (velocidade / 100.0) * (tempo_ms / 1000.0) * 20.0
    motor.run(m_esq, velocidade * POLARIDADE_ESQ)
    motor.run(m_dir, velocidade * POLARIDADE_DIR)
    await runloop.sleep_ms(tempo_ms)
    atualizar_grid_por_deslocamento(cm_estimados)

async def parar_motores(tempo_ms=0):
    motor.run(m_esq, 0)
    motor.run(m_dir, 0)
    if tempo_ms > 0:
        await runloop.sleep_ms(tempo_ms)

async def recuar_motores(graus, velocidade):
    cm_mov = graus / CFG_GERAL["graus_por_cm"]
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ)
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR)
    atualizar_grid_por_deslocamento(-cm_mov)

async def avancar_motores(graus, velocidade):
    cm_mov = graus / CFG_GERAL["graus_por_cm"]
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ)
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR)
    atualizar_grid_por_deslocamento(cm_mov)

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

    print("[MISSAO] Muro detetado! Incremento:", incrementacao_muro, "Angulo:", angulo_giro * mult)

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])
    await parar_motores(cfg["tempo_pausa_ms"])
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])
    return incrementacao_muro + 1

async def acao_saida(cfg_saida):
    global coordenada_saida
    print("[RESGATE] INICIANDO ROTA DE SAÍDA RÁPIDA (2ª MARCAÇÃO)...")

    if coordenada_saida is not None:
        print("[RESGATE] Saída localizada nas coordenadas mapeadas:", coordenada_saida)

    while True:
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            await parar_motores()
            print("[RESGATE] Linha de saída alcançada com sucesso!")
            break

        dist_frente_mm = distance_sensor.distance(s_frente)
        dist_tras_mm = distance_sensor.distance(s_tras)

        dist_u1_cm = (dist_frente_mm / 10.0) if (dist_frente_mm is not None and dist_frente_mm > 0) else None
        dist_u2_cm = (dist_tras_mm / 10.0) if (dist_tras_mm is not None and dist_tras_mm > 0) else None

        mult = obter_mult_lado(cfg_saida.get("lado_giro_objeto", "direita"))

        if dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]:
            await parar_motores(50)
            # Lê as cores antes e depois de recuar para garantir que não perca a zona verde/vermelha
            c_esq_antes = color_sensor.color(s_esq)
            c_dir_antes = color_sensor.color(s_dir)
            await recuar_motores(cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"])
            c_esq_depois = color_sensor.color(s_esq)
            c_dir_depois = color_sensor.color(s_dir)
            cores_lidas = (c_esq_antes, c_dir_antes, c_esq_depois, c_dir_depois)
            leu_verde_ou_vermelho = (
                CFG_CORES["limao"] in cores_lidas or CFG_CORES["fogo"] in cores_lidas
            )

            if leu_verde_ou_vermelho:
                angulo_cor = cfg_saida.get("angulo_giro_cor", 90)
                print("[RESGATE SAIDA] Parede + Verde/Vermelho detetado! Girando:", angulo_cor * mult)
                await girar_giroscopio(angulo_cor * mult, cfg_saida["vel_giro"])
            elif dist_u2_cm is not None and dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]:
                print("[RESGATE U1+U2] Abertura lateral livre detetada na fuga! A girar...")
                await girar_giroscopio(90 * mult, cfg_saida["vel_giro"])
            else:
                await girar_giroscopio(cfg_saida["angulo_giro_objeto"] * mult, cfg_saida["vel_giro"])
            continue

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)
        await runloop.sleep_ms(20)

# ==============================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE MISSÃO / RESGATE
# ==============================================================================
async def missao():
    global coordenada_entrada, coordenada_saida, aberturas_encontradas, grid_x, grid_y, heading_atual_deg
    coordenada_entrada = None
    coordenada_saida = None
    aberturas_encontradas = []
    grid_x = 0.0
    grid_y = 0.0
    heading_atual_deg = 0.0

    cfg = CFG_MISSAO
    incrementacao_muro = 0
    paredes_encontradas = 0

    print("[SALA DE RESGATE] Iniciando busca direcional inteligente...")
    light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)

    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"])

    t_inicio = ticks_ms()
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000

    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms:
        dist_frente_mm = distance_sensor.distance(s_frente)
        dist_tras_mm = distance_sensor.distance(s_tras)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        dist_u1_cm = (dist_frente_mm / 10.0) if (dist_frente_mm is not None and dist_frente_mm > 0) else None
        dist_u2_cm = (dist_tras_mm / 10.0) if (dist_tras_mm is not None and dist_tras_mm > 0) else None

        # ----------------------------------------------------------------------
        # A. MAPEAMENTO INTELIGENTE DO AMBIENTE
        # ----------------------------------------------------------------------
        mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm)

        # ----------------------------------------------------------------------
        # A1. SE A 2ª MARCAÇÃO (SAÍDA) FOR ENCONTRADA, DIRECIONA-SE A ELA
        # ----------------------------------------------------------------------
        if coordenada_saida is not None:
            print("[RESGATE] 2ª marcação (SAÍDA) validada no mapa! A acionar rota de saída...")
            await parar_motores(100)
            await acao_saida(cfg["saida"])
            light_matrix.clear()
            return

        # ----------------------------------------------------------------------
        # B. RETORNO CASO ENCONTRE A LINHA DE SAÍDA ANTES DOS 60s
        # ----------------------------------------------------------------------
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            print("[RESGATE] Linha de saída encontrada! Retornando ao segue-linha...")
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E)
            await parar_motores(100)
            await avancar_motores(300, cfg["vel_frente_busca"])
            light_matrix.clear()
            return

        # ----------------------------------------------------------------------
        # C. VERIFICAÇÃO DE FITA PRATA
        # ----------------------------------------------------------------------
        if verificar_prata():
            print("[RESGATE] Prata detetado! Meia-volta...")
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)
            await recuar_motores(360, 250)
            await girar_giroscopio(180, cfg["area_missao"]["vel_giro"])
            continue

        # ----------------------------------------------------------------------
        # D. DECISÃO DE GIRO NA PAREDE: U1 ISOLADO
        # ----------------------------------------------------------------------
        tem_parede_frente_u1 = dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]

        if tem_parede_frente_u1:
            print("[RESGATE] Parede à frente detetada via U1!")

            if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
                await acao_area_missao(cfg["area_missao"], "Limão")
                continue
            elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]:
                await acao_area_missao(cfg["area_missao"], "Fogo")
                continue
            else:
                paredes_encontradas += 1
                print("[RESGATE] Muro detetado. Contagem total:", paredes_encontradas)

                mult = obter_mult_lado(cfg["muro"].get("lado_giro", "direita"))

                if paredes_encontradas == 1:
                    await mover_frente_por_tempo(cfg["muro"]["tempo_frente_ms"], cfg["muro"]["vel_frente"])
                    await parar_motores(cfg["muro"]["tempo_pausa_ms"])
                    await recuar_motores(cfg["muro"]["graus_recuo"], cfg["muro"]["vel_recuo"])
                    await girar_giroscopio(90 * mult, cfg["muro"]["vel_giro"])
                    continue
                else:
                    incrementacao_muro = await acao_muro(cfg["muro"], incrementacao_muro)
                    continue

        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)
        atualizar_grid_por_deslocamento(0.2)
        await runloop.sleep_ms(20)

    print("[RESGATE] 60 segundos esgotados! Executando saída rápida...")
    await acao_saida(cfg["saida"])

# ==============================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA
# ==============================================================================
async def semiseguelinha(integral=0, erro_anterior=0):
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):
        if color_sensor.color(s_esq) == CFG_CORES["limao"]:
            motor.run(m_dir, 0)
            await motor.run_for_degrees(m_esq, CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"], -CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"])
        elif color_sensor.color(s_dir) == CFG_CORES["limao"]:
            motor.run(m_esq, 0)
            await motor.run_for_degrees(m_dir, CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"], CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"])
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir

            if -CFG_SEMI_SEGUE_LINHA["limiar_erro"] < erro < CFG_SEMI_SEGUE_LINHA["limiar_erro"]:
                motor.run(m_esq, -CFG_SEMI_SEGUE_LINHA["vel_branco"])
                motor.run(m_dir, CFG_SEMI_SEGUE_LINHA["vel_branco"])
            else:
                integral = clamp(integral + erro, -CFG_SEMI_SEGUE_LINHA["max_integral"], CFG_SEMI_SEGUE_LINHA["max_integral"])
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (
                    CFG_SEMI_SEGUE_LINHA["controle_brusco"] * erro
                    + CFG_SEMI_SEGUE_LINHA["ajuste_fino"] * integral
                    + CFG_SEMI_SEGUE_LINHA["freio"] * derivada
                )
                erro_anterior = erro

                vel_esq = clamp(CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] + correcao, -CFG_SEMI_SEGUE_LINHA["max_power"], CFG_SEMI_SEGUE_LINHA["max_power"])
                vel_dir = clamp(CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] - correcao, -CFG_SEMI_SEGUE_LINHA["max_power"], CFG_SEMI_SEGUE_LINHA["max_power"])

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
    print("[SISTEMA] Robô Inicializado com Mapeamento Direcional.")

# ==============================================================================
# 7. FUNÇÃO PRINCIPAL (LOOP CONTÍNUO E MÁQUINA DE ESTADOS)
# ==============================================================================
async def main(integral=0, erro_anterior=0, run_white=False):
    light_matrix.clear()
    beep_inicializacao()

    while True:
        dist_frente_mm = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        dist_u1_cm = (dist_frente_mm / 10.0) if (dist_frente_mm is not None and dist_frente_mm > 0) else None

        # ESTADO 1: PARAGEM NO FOGO (FIM DE PERCURSO)
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]:
            light_matrix.show_image(light_matrix.IMAGE_HEART)
            await parar_motores()
            break

        # ESTADO 2: FITA PRATA (ENTRADA NA SALA DE RESGATE)
        elif verificar_prata():
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NE)
            await missao()
            light_matrix.clear()

        # ESTADO 3: OBJETO / OBSTÁCULO NA PISTA
        elif (dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]) or \
            (dist_frente_mm is not None and 0 < dist_frente_mm < CFG_OBJETO["distancia_minima_mm"]):
            print("[PISTA] Objeto detetado. A desviar...")
            light_matrix.show_image(light_matrix.IMAGE_SURPRISED)

            cfg_obs = CFG_OBJETO
            vel_a = cfg_obs["vel_avanco"]
            vel_g = cfg_obs["vel_giro"]
            mult = obter_mult_lado(cfg_obs.get("lado_desvio", "direita"))
            mult_curva = obter_mult_lado(cfg_obs.get("lado_giro_curva", "esquerda"))
            graus_pos_preto = cfg_obs.get("graus_frente_pos_preto", 150)

            # Step 1: Recuo inicial
            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_inicial"], vel_a)

            # Step 2: Giro de 90° para fora da linha
            await girar_giroscopio(90 * mult, vel_g)

            # Step 3: Avanço lateral 1 (afasta da linha)
            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_1"], -vel_a)

            # Step 4: Giro de -90° (alinha paralelo ao obstáculo)
            await girar_giroscopio(-90 * mult, vel_g)

            # Step 5: Avanço lateral 2 com verificação de PRETO PRETO na curva
            print("[PISTA] Avancando paralelamente ao obstaculo (graus_frente_2)...")
            motor.reset_relative_position(m_dir, 0)
            motor.reset_relative_position(m_esq, 0)

            encontrou_preto_frente2 = False

            while abs(motor.relative_position(m_dir)) < cfg_obs["graus_frente_2"]:
                motor.run(m_esq, vel_a * POLARIDADE_ESQ)
                motor.run(m_dir, vel_a * POLARIDADE_DIR)

                c_esq_obs = color_sensor.color(s_esq)
                c_dir_obs = color_sensor.color(s_dir)

                if c_esq_obs == CFG_CORES["preto"] and c_dir_obs == CFG_CORES["preto"]:
                    print("[PISTA] Preto/Preto detectado na curva durante graus_frente_2!")
                    await parar_motores(100)

                    # 1. Avança os graus configurados para a frente
                    print("[PISTA] Avancando " + str(graus_pos_preto) + " graus para a frente...")
                    motor.run_for_degrees(m_dir, graus_pos_preto, vel_a)
                    await motor.run_for_degrees(m_esq, graus_pos_preto, -vel_a)

                    # 2. Gira para o lado configurado na variável
                    print("[PISTA] Girando para o lado configurado (" + str(cfg_obs["lado_giro_curva"]) + ")...")
                    await girar_giroscopio(90 * mult_curva, vel_g)

                    encontrou_preto_frente2 = True
                    break

                await runloop.sleep_ms(10)

            # Caso não tenha encontrado preto durante o avanço paralelo (reta normal)
            if not encontrou_preto_frente2:
                # Giro para apontar de volta para a pista
                await girar_giroscopio(-90 * mult, vel_g)

                # Avança em direção à linha até ler PRETO/PRETO
                print("[PISTA] Retornando a pista: avancando ate identificar PRETO/PRETO...")
                while True:
                    motor.run(m_esq, vel_a * POLARIDADE_ESQ)
                    motor.run(m_dir, vel_a * POLARIDADE_DIR)

                    c_esq_obs = color_sensor.color(s_esq)
                    c_dir_obs = color_sensor.color(s_dir)

                    if c_esq_obs == CFG_CORES["preto"] and c_dir_obs == CFG_CORES["preto"]:
                        print("[PISTA] Preto/Preto lido no final! Avançando e alinhando com a pista...")
                        await parar_motores(100)

                        # Avança para a frente ao encontrar a linha preta no final
                        print("[PISTA] Avancando " + str(graus_pos_preto) + " graus para a frente no final...")
                        motor.run_for_degrees(m_dir, graus_pos_preto, vel_a)
                        await motor.run_for_degrees(m_esq, graus_pos_preto, -vel_a)
                        break

                    await runloop.sleep_ms(10)

                # Giro para alinhar com o sentido da pista
                await girar_giroscopio(90 * mult, vel_g)

                # Recuo de ajuste final
                motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)
                await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_final"], vel_a)

            integral = 0
            erro_anterior = 0
            light_matrix.clear()

        # ESTADO 4: MARCADORES LIMÃO / VERDE
        elif c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
            cfg_v = CFG_LIMAO
            motor.run_for_degrees(m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"])
            await motor.run_for_degrees(m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"])

            c_esq_confirma = color_sensor.color(s_esq)
            c_dir_confirma = color_sensor.color(s_dir)

            if (c_esq_confirma == CFG_CORES["limao"] and c_dir_confirma == CFG_CORES["limao"]) or \
            (c_esq == CFG_CORES["limao"] and c_dir == CFG_CORES["limao"]):
                light_matrix.show_image(light_matrix.IMAGE_ARROW_N)
                motor.run_for_degrees(m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])
                light_matrix.clear()
            elif c_esq == CFG_CORES["limao"] or c_esq_confirma == CFG_CORES["limao"]:
                light_matrix.show_image(light_matrix.IMAGE_ARROW_E)
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])
                light_matrix.clear()
            elif c_dir == CFG_CORES["limao"] or c_dir_confirma == CFG_CORES["limao"]:
                light_matrix.show_image(light_matrix.IMAGE_ARROW_W)
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])
                light_matrix.clear()

        # ESTADO 5: PRETO / PRETO (CRUZAMENTO)
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:
            light_matrix.show_image(light_matrix.IMAGE_YES)
            cfg_p = CFG_PRETO_PRETO
            motor.run_for_time(m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"])
            await motor.run_for_time(m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"])

            limite = CFG_CORES["limite_reflexao_cruzamento"]
            while color_sensor.reflection(s_dir) > limite and color_sensor.reflection(s_esq) > limite:
                motor.run(m_dir, -cfg_p["vel_frente_dir"])
                motor.run(m_esq, cfg_p["vel_frente_esq"])
            await semiseguelinha()
            light_matrix.clear()

        # ESTADO 6: SEGUIDOR DE LINHA PRINCIPAL (PID)
        else:
            valor_esq = color_sensor.reflection(s_esq)
            valor_dir = color_sensor.reflection(s_dir)
            erro = valor_esq - valor_dir
            cfg_segue_linha = CFG_SEGUE_LINHA

            if -cfg_segue_linha["limiar_erro"] < erro < cfg_segue_linha["limiar_erro"]:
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

                integral = clamp(integral + erro, -cfg_segue_linha["max_integral"], cfg_segue_linha["max_integral"])
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (
                    cfg_segue_linha["controle_brusco"] * erro
                    + cfg_segue_linha["ajuste_fino"] * integral
                    + cfg_segue_linha["freio"] * derivada
                )
                erro_anterior = erro

                vel_esq = clamp(CFG_GERAL["sentido_global"] * vel_base_atual + correcao, -cfg_segue_linha["max_power"], cfg_segue_linha["max_power"])
                vel_dir = clamp(CFG_GERAL["sentido_global"] * vel_base_atual - correcao, -cfg_segue_linha["max_power"], cfg_segue_linha["max_power"])

                motor.run(m_esq, -int(vel_esq))
                motor.run(m_dir, int(vel_dir))

        await runloop.sleep_ms(10)

# ==============================================================================
# EXECUÇÃO DO PROGRAMA
# ==============================================================================
runloop.run(main())
