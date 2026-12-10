# ==============================================================================
# ROBÔ SEGUELINHA
# ==============================================================================
import color# Importa o módulo de cores pré-definidas (BLACK, WHITE, GREEN, RED, etc.)[cite: 2]
import color_sensor# Importa o módulo de controlo e leitura dos sensores de cor[cite: 2]
import distance_sensor# Importa o módulo de leitura dos sensores ultrassónicos de distância[cite: 2]
import hub# Importa o módulo de recursos de hardware do Hub LEGO SPIKE (ecrã, som, etc.)[cite: 2]
import math# Importa a biblioteca matemática padrão para operações numéricas (sen/cos)[cite: 2]
import motor# Importa o módulo de controlo de rotação e velocidade dos motores[cite: 2]
import runloop# Importa o gerenciador de tarefas assíncronas (loop de execução)[cite: 2]
from hub import light_matrix, motion_sensor, port# Importa matriz de LED, giroscópio e portas do Hub[cite: 2]
from time import sleep, ticks_diff, ticks_ms, time# Importa funções de medição de tempo e temporizadores[cite: 2]

# ==============================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS DE PARÂMETROS
# ==============================================================================

# Dicionário que mapeia as portas físicas do Hub aos respetivos motores e sensores[cite: 2]
CFG_PORTAS = {
    "motor_esq": port.B,# Define a porta B para o motor esquerdo[cite: 2]
    "motor_dir": port.A,# Define a porta A para o motor direito[cite: 2]
    "sensor_esq": port.D,# Define a porta D para o sensor de cor esquerdo[cite: 2]
    "sensor_dir": port.C,# Define a porta C para o sensor de cor direito[cite: 2]
    "sensor_frente": port.F,# Define a porta F para o sensor ultrassónico frontal (U1)[cite: 2]
    "sensor_tras": port.E,# Define a porta E para o sensor ultrassónico traseiro/lateral (U2)[cite: 2]
}

# Dicionário com as configurações gerais de mobilidade e cinemática do robô[cite: 2]
CFG_GERAL = {
    "sentido_global": 1,# Define a orientação global de avanço (1 para normal, -1 para invertido)[cite: 2]
    "ganho_extra": 1,# Fator multiplicador do ganho do algoritmo PID de navegação[cite: 2]
    "vel_padrao": 1000,# Velocidade nominal máxima padrão dos motores[cite: 2]
    "vel_giro": 150,# Velocidade padrão para manobras de rotação com o giroscópio[cite: 2]
    "graus_por_cm": 20.4,# Fator de conversão entre graus de rotação do motor e centímetros percorridos[cite: 2]
    "cor_cego": -1,# Valor numérico atribuído quando nenhuma cor válida é identificada[cite: 2]
}

# --- MAPEAMENTO DA ARENA EM GRID (SALA DE RESGATE) ---[cite: 2]
CFG_GRID = {
    "tamanho_celula_cm": 30.0,# Define o tamanho de cada bloco da grelha cartesiana em cm[cite: 2]
    "coord_min": -2,# Limite mínimo inteiro da coordenada cartesiana (eixos X e Y)[cite: 2]
    "coord_max": 2,# Limite máximo inteiro da coordenada cartesiana (eixos X e Y)[cite: 2]
}

# --- LÓGICA DE SENSORES DENTRO DA SALA DE RESGATE ---[cite: 2]
CFG_DECISAO_SENSORES = {
    "u1_limite_parede_cm": 10.0,# Distância limite em cm do sensor U1 (Frente) para detetar parede[cite: 2]
    "u2_limite_parede_cm": 15.0,# Distância limite em cm do sensor U2 (Lateral) para mapear parede[cite: 2]
    "u2_limite_abertura_cm": 100.0,# Distância limite em cm do sensor U2 para identificar portas/vãos[cite: 1, 2]
}

# Configurações do algoritmo de Controlo PID para o Seguidor de Linha Principal[cite: 2]
CFG_SEGUE_LINHA = {
    "controle_brusco": 5.0,# Ganho Proporcional (Kp) do PID[cite: 2]
    "ajuste_fino": 0.0,# Ganho Integral (Ki) do PID[cite: 2]
    "freio": 0.1,# Ganho Derivativo (Kd) do PID[cite: 2]
    "max_power": 500,# Limite máximo de correção de potência aplicada aos motores[cite: 2]
    "max_integral": 1000,# Limite de saturação do termo integral para evitar windup[cite: 2]
    "vel_base": 220,# Velocidade de cruzeiro do robô durante o seguimento de linha[cite: 2]
    "vel_branco": 300,# Velocidade aplicada quando ambos os sensores detetam fundo branco[cite: 2]
    "limiar_erro": 0,# Margem de tolerância do erro de alinhamento antes de iniciar correção[cite: 2]
}

# Configurações do algoritmo de PID simplificado (Semi-Segue-Linha) para pós-cruzamentos[cite: 2]
CFG_SEMI_SEGUE_LINHA = {
    "controle_brusco": 5.0,# Ganho Proporcional (Kp) do PID reduzido[cite: 2]
    "ajuste_fino": 0.0,# Ganho Integral (Ki) do PID reduzido[cite: 2]
    "freio": 0.1,# Ganho Derivativo (Kd) do PID reduzido[cite: 2]
    "max_power": 250,# Limite máximo de potência para correções de baixa velocidade[cite: 2]
    "max_integral": 1000,# Limite de saturação do termo integral do semi-PID[cite: 2]
    "vel_base": 120,# Velocidade base reduzida para estabilização[cite: 2]
    "vel_branco": 120,# Velocidade constante no branco no modo de estabilização[cite: 2]
    "limiar_erro": 15,# Limiar de tolerância aumentado para evitar oscilações bruscas[cite: 2]
    "graus_correcao_limao": 50,# Rotação do motor em graus para atenuar leituras falsas de verde[cite: 2]
    "vel_correcao_limao": 75,# Velocidade do motor durante a correção de leitura do verde[cite: 2]
}

# Configurações para tratamento de cruzamentos com marcas verdes (Limão)[cite: 2]
CFG_LIMAO = {
    "graus_confirmacao": 20,# Avanço em graus para confirmar se a leitura do verde é real[cite: 2]
    "graus_recuo_duplo": 180,# Recuo em graus no caso de verde duplo (meia-volta)[cite: 2]
    "angulo_duplo": -180,# Ângulo de rotação completa para inversão de sentido (180°)[cite: 2]
    "graus_avanco_simples": 300,# Avanço em graus necessário antes de girar 90°[cite: 2]
    "angulo_esq": -85,# Ângulo de rotação em graus para curva à esquerda[cite: 2]
    "angulo_dir": 85,# Ângulo de rotação em graus para curva à direita[cite: 2]
    "vel_avanco": 250,# Velocidade de translação durante o alinhamento no verde[cite: 2]
    "vel_giro": 300,# Velocidade de rotação dos motores na manobra do verde[cite: 2]
}

# Configurações para tratamento de cruzamentos perpendiculares (Preto / Preto)[cite: 2]
CFG_PRETO_PRETO = {
    "tempo_frente": 1000,# Tempo em ms para avançar e ultrapassar o cruzamento[cite: 2]
    "vel_frente_dir": -180,# Velocidade do motor direito no avanço sobre o cruzamento[cite: 2]
    "vel_frente_esq": -120,# Velocidade do motor esquerdo no avanço sobre o cruzamento[cite: 2]
    "iteracoes_semi_pid": 25,# Ciclos de execução do semi-PID para realinhar após o cruzamento[cite: 2]
}

# Configurações para desvio de obstáculos (caixas/blocos) na pista[cite: 2]
CFG_OBJETO = {
    "distancia_minima_mm": 100,# Distância mínima em mm para acionar o desvio de obstáculo[cite: 2]
    "lado_desvio": "direita",# Lado padrão para contorno do obstáculo ("direita" ou "esquerda")[cite: 2]
    "lado_giro_curva": "direita",# Lado do giro ao ler PRETO/PRETO na curva ("esquerda" ou "direita")
    "graus_frente_pos_preto": 150,# Graus para avançar para a frente SEMPRE após ler PRETO/PRETO
    "graus_recuo_inicial": 180,# Grau de recuo inicial ao detetar o obstáculo frontal[cite: 2]
    "graus_frente_1": 600,# Rotação para afastar o robô lateralmente da linha[cite: 2]
    "graus_frente_2": 1800,# Rotação limite máxima para avançar paralelamente ao obstáculo[cite: 2]
    "graus_recuo_final": 180,# Rotação de recuo final para alinhar perfeitamente com a linha[cite: 2]
    "vel_giro": 150,# Velocidade de rotação durante as curvas do desvio[cite: 2]
    "vel_avanco": 250,# Velocidade de translação durante os segmentos do desvio[cite: 2]
}

# Configurações de navegação da Sala de Resgate / Sala de Missão[cite: 2]
CFG_MISSAO = {
    "tempo_maximo_s": 60,# Tempo máximo em segundos permitido para explorar a sala de resgate[cite: 2]
    "graus_entrada_sala": 900,# Avanço dos motores em graus ao cruzar a fita prata de entrada[cite: 2]
    "vel_frente_busca": 300,# Velocidade de deslocação durante a varredura da sala[cite: 2]
    "area_missao": {
        "vel_frente": 150,# Velocidade de aproximação de zonas de resgate[cite: 2]
        "tempo_frente_ms": 1000,# Tempo de avanço em ms ao interagir com uma área de missão[cite: 2]
        "tempo_pausa_ms": 1000,# Tempo de permanência estática para operações da missão[cite: 2]
        "graus_recuo": 1000,# Graus de recuo após concluir a interação na zona[cite: 2]
        "vel_recuo": 250,# Velocidade de recuo após a missão[cite: 2]
        "lado_giro": "esquerda",# Lado de rotação padrão após interagir na área ("direita"/"esquerda")[cite: 2]
        "vel_giro": 100,# Velocidade de rotação ao sair da área de missão[cite: 2]
    },
    "muro": {
        "vel_frente": 100,# Velocidade de toque/aproximação de muros na sala[cite: 2]
        "tempo_frente_ms": 1000,# Tempo de avanço ao detetar um muro em ms[cite: 2]
        "tempo_pausa_ms": 1000,# Tempo de espera em ms encostado ao muro[cite: 2]
        "graus_recuo": 90,# Graus de recuo antes de girar ao encontrar muro[cite: 2]
        "vel_recuo": 100,# Velocidade de recuo ao afastar-se do muro[cite: 2]
        "angulo_base": 90,# Ângulo base de rotação em graus para escapar de muros[cite: 2]
        "incremento": 30,# Incremento angular em graus a cada colisão sequencial com muro[cite: 2]
        "lado_giro": "esquerda",# Lado padrão do giro ao colidir com muro ("direita"/"esquerda")[cite: 2]
        "vel_giro": 80,# Velocidade de rotação da manobra de escape do muro[cite: 2]
    },
    "saida": {
        "vel_maxima": 300,# Velocidade máxima na rotina de busca rápida da saída[cite: 2]
        "vel_giro": 150,# Velocidade de rotação durante a busca da saída[cite: 2]
        "distancia_objeto_mm": 100,# Distância de segurança para obstáculos na rota de saída[cite: 2]
        "graus_recuo_objeto": 300,# Recuo ao encontrar um bloqueio no caminho da saída[cite: 2]
        "angulo_giro_objeto": 45,# Ângulo de desvio angular ao encontrar bloqueio[cite: 2]
        "lado_giro_objeto": "esquerda",# Lado de rotação de fuga preferencial para a saída[cite: 2]
    },
}

# Tabela de calibração e identificação de cores/refletividade[cite: 2]
CFG_CORES = {
    "preto": color.BLACK,# Referência do objeto de cor preta[cite: 2]
    "branco": color.WHITE,# Referência do objeto de cor branca[cite: 2]
    "limao": color.GREEN,# Referência do objeto de cor verde (Limão)[cite: 2]
    "fogo": color.RED,# Referência do objeto de cor vermelha (Fogo)[cite: 2]
    "prata_reflexao_min": 85,# Limiar mínimo de luz refletida para classificar como prata[cite: 2]
    "prata_rgbi_min": 850,# Limiar de intensidade nos canais RGBI para validar a fita prata[cite: 2]
    "limite_reflexao_cruzamento": 85,# Limiar de refletividade para sair da zona de cruzamento[cite: 2]
}

# ==============================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO E ESTADO[cite: 2]
# ==============================================================================
m_esq = CFG_PORTAS["motor_esq"]# Atribui o identificador da porta B à variável do motor esquerdo[cite: 2]
m_dir = CFG_PORTAS["motor_dir"]# Atribui o identificador da porta A à variável do motor direito[cite: 2]
s_esq = CFG_PORTAS["sensor_esq"]# Atribui a porta D ao sensor de cor esquerdo[cite: 2]
s_dir = CFG_PORTAS["sensor_dir"]# Atribui a porta C ao sensor de cor direito[cite: 2]
s_frente = CFG_PORTAS["sensor_frente"]# Atribui a porta F ao sensor ultrassónico frontal U1[cite: 2]
s_tras = CFG_PORTAS["sensor_tras"]# Atribui a porta E ao sensor ultrassónico traseiro/lateral U2[cite: 2]

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação lógico do motor esquerdo[cite: 2]
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação lógico do motor direito[cite: 2]

# --- VARIÁVEIS DE ESTADO DO MAPEAMENTO GEOMÉTRICO DIRECIONAL ---[cite: 2]
grid_x = 0.0# Posição X real estimada em unidades de grelha[cite: 2]
grid_y = 0.0# Posição Y real estimada em unidades de grelha[cite: 2]
heading_atual_deg = 0.0# Orientação atual do robô em graus (0 = Norte, 90 = Este, etc.)[cite: 2]
mapa_paredes = set()# Conjunto (Set) otimizado para evitar coordenadas duplicadas de paredes[cite: 2]
aberturas_encontradas = []# Lista para armazenar as aberturas identificadas[cite: 2]
coordenada_entrada = None# Coordenada da porta de entrada detetada[cite: 2]
coordenada_saida = None# Coordenada da porta de saída detetada[cite: 2]

# ==============================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MAPEAMENTO INTELIGENTE[cite: 2]
# ==============================================================================
def clamp(val, min_val, max_val):
    # Função auxiliar para restringir um valor entre um limite mínimo e máximo
    return max(min(val, max_val), min_val)

def obter_mult_lado(lado_str):
    # Retorna -1 se o lado for "esquerda" e 1 para qualquer outro valor
    if isinstance(lado_str, str) and lado_str.strip().lower() == "esquerda":
        return -1
    return 1

def atualizar_grid_por_deslocamento(deslocamento_cm):
    """
    Atualiza as coordenadas cartesianas no grid com base na distância percorrida
    e no vetor de orientação (heading) atual do robô.
    """
    global grid_x, grid_y, heading_atual_deg# Declara uso das variáveis globais de posição e orientação
    fator = CFG_GRID["tamanho_celula_cm"]# Obtém a dimensão de cada célula da grelha

    rad = math.radians(heading_atual_deg)# Converte o ângulo de orientação atual para radianos

    delta_x = (deslocamento_cm * math.sin(rad)) / fator# Calcula a variação na coordenada X
    delta_y = (deslocamento_cm * math.cos(rad)) / fator# Calcula a variação na coordenada Y

    # Atualiza a posição X no grid mantendo-a dentro dos limites configurados
    grid_x = clamp(
        grid_x + delta_x,
        float(CFG_GRID["coord_min"]),
        float(CFG_GRID["coord_max"]),
    )
    # Atualiza a posição Y no grid mantendo-a dentro dos limites configurados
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
    global mapa_paredes, aberturas_encontradas, coordenada_entrada, coordenada_saida# Acede às variáveis do mapa

    # Aborta o mapeamento se as leituras ultrassónicas forem nulas ou inválidas
    if dist_u1_cm is None or dist_u2_cm is None or dist_u1_cm <= 0 or dist_u2_cm <= 0:
        return

    tem_parede_frente = dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]# Verifica se há parede à frente
    tem_parede_lateral = dist_u2_cm < CFG_DECISAO_SENSORES["u2_limite_parede_cm"]# Verifica se há parede lateral
    tem_abertura_lateral = dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]# Verifica abertura lateral[cite: 1, 2]

    celula_atual = (int(round(grid_x)), int(round(grid_y)))# Discretiza a posição atual em coordenadas inteiras de célula

    # Guarda a posição de paredes encontradas
    if tem_parede_frente or tem_parede_lateral:
        if celula_atual not in mapa_paredes:
            mapa_paredes.add(celula_atual)# Adiciona a célula ao conjunto de paredes
            print("[MAPA DIRECIONAL] Parede detetada na célula discreta:", celula_atual)

    # Guarda as posições de entrada e saída encontradas
    if tem_abertura_lateral:
        if celula_atual not in aberturas_encontradas:
            aberturas_encontradas.append(celula_atual)# Adiciona abertura encontrada
            if len(aberturas_encontradas) == 1:
                coordenada_entrada = celula_atual# Mapeia 1ª abertura como entrada
                print("[MAPA DIRECIONAL] 1ª MARCAÇÃO (ENTRADA) MAPEADA EM:", coordenada_entrada)
            elif len(aberturas_encontradas) >= 2:
                coordenada_saida = celula_atual# Mapeia 2ª abertura como saída
                print("[MAPA DIRECIONAL] 2ª MARCAÇÃO (SAÍDA) MAPEADA EM:", coordenada_saida)

def verificar_prata():
    # Executa verificação combinada de refletividade e canais RGBI para identificar fita prata
    ref_esq = color_sensor.reflection(s_esq)# Lê refletividade do sensor esquerdo
    ref_dir = color_sensor.reflection(s_dir)# Lê refletividade do sensor direito
    limite_ref = CFG_CORES["prata_reflexao_min"]# Obtém o limiar de refletividade do prata

    if ref_esq >= limite_ref or ref_dir >= limite_ref:
        c_esq = color_sensor.rgbi(s_esq)# Lê dados RGBI do sensor esquerdo
        c_dir = color_sensor.rgbi(s_dir)# Lê dados RGBI do sensor direito
        min_rgbi = CFG_CORES["prata_rgbi_min"]# Obtém o limiar RGBI do prata

        # Função auxiliar de validação dos canais de cor RGB
        def eh_prata(cor):
            if cor is None:
                return False
            return cor[0] >= min_rgbi and cor[1] >= min_rgbi and cor[2] >= min_rgbi

        if (ref_esq >= limite_ref and eh_prata(c_esq)) or (ref_dir >= limite_ref and eh_prata(c_dir)):
            print("[PRATA CONFIRMADO VIA REFLEXAO + RGBI]")
            return True# Retorna verdadeiro confirmando a fita prata

    return False# Retorna falso caso não atenda aos critérios

def obter_yaw():
    # Lê a rotação do giroscópio (eixo yaw) do Hub SPIKE
    try:
        return float(motion_sensor.yaw_angle())# Tenta método da API recente
    except AttributeError:
        return float(motion_sensor.tilt_angles()[0]) / 10.0# Tenta método de versão anterior

async def girar_giroscopio(angulo_alvo, velocidade):
    # Realiza rotação do robô controlada por giroscópio até o ângulo desejado
    global heading_atual_deg# Declara o uso da variável global da direção
    if angulo_alvo == 0:
        return

    try:
        motion_sensor.reset_yaw(0)# Tenta zerar o eixo yaw
    except AttributeError:
        pass# Ignora se a função não estiver presente
    await runloop.sleep_ms(50)# Pausa para estabilização do sensor

    yaw_inicial = obter_yaw()# Guarda o yaw inicial
    angulo_viajado = 0# Inicializa acumulador angular

    # Ativa os motores em sentidos opostos conforme a direção da curva
    if angulo_alvo > 0:
        motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Gira para a direita
        motor.run(m_dir, -velocidade * POLARIDADE_DIR)
    else:
        motor.run(m_esq, -velocidade * POLARIDADE_ESQ)# Gira para a esquerda
        motor.run(m_dir, velocidade * POLARIDADE_DIR)

    yaw_anterior = yaw_inicial# Regista o último yaw lido
    t_timeout = ticks_ms()# Marca o tempo inicial para timeout de segurança

    while abs(angulo_viajado) < abs(angulo_alvo):
        # Aborta manobra se travar por mais de 7 segundos
        if ticks_diff(ticks_ms(), t_timeout) > 7000:
            print("[AVISO] Giro travado! Abortando.")
            break

        yaw_atual = obter_yaw()# Lê o yaw atual
        delta = yaw_atual - yaw_anterior# Calcula variação angular

        # Corrige descontinuidade no limite de translação de -180 a 180 graus
        if delta > 180:
            delta -= 360
        elif delta < -180:
            delta += 360

        angulo_viajado += delta# Soma a variação ao ângulo total viajado
        yaw_anterior = yaw_atual# Atualiza yaw anterior
        await runloop.sleep_ms(10)# Pausa do ciclo de controlo

    motor.run(m_esq, 0)# Para motor esquerdo
    motor.run(m_dir, 0)# Para motor direito

    heading_atual_deg = (heading_atual_deg + angulo_alvo) % 360# Atualiza orientação global normalizada em [0, 360)
    await runloop.sleep_ms(50)# Pausa final pós-giro

async def mover_frente_por_tempo(tempo_ms, velocidade):
    # Move o robô em frente durante um intervalo de tempo em milissegundos
    cm_estimados = (velocidade / 100.0) * (tempo_ms / 1000.0) * 20.0# Calcula a distância percorrida aproximada
    motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Liga motor esquerdo
    motor.run(m_dir, velocidade * POLARIDADE_DIR)# Liga motor direito
    await runloop.sleep_ms(tempo_ms)# Aguarda o tempo do movimento
    atualizar_grid_por_deslocamento(cm_estimados)# Atualiza a posição estimada no grid

async def parar_motores(tempo_ms=0):
    # Para imediatamente ambos os motores e opcionalmente faz uma pausa
    motor.run(m_esq, 0)# Desliga motor esquerdo
    motor.run(m_dir, 0)# Desliga motor direito
    if tempo_ms > 0:
        await runloop.sleep_ms(tempo_ms)# Pausa de espera se especificada

async def recuar_motores(graus, velocidade):
    # Recua o robô por uma quantidade definida de graus nos motores
    cm_mov = graus / CFG_GERAL["graus_por_cm"]# Converte graus para centímetros
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ)# Inicia recuo no motor esquerdo
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR)# Recua motor direito e aguarda
    atualizar_grid_por_deslocamento(-cm_mov)# Atualiza posição negativa no grid

async def avancar_motores(graus, velocidade):
    # Avança o robô por uma quantidade definida de graus nos motores
    cm_mov = graus / CFG_GERAL["graus_por_cm"]# Converte graus para centímetros
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ)# Inicia avanço no motor esquerdo
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR)# Avança motor direito e aguarda
    atualizar_grid_por_deslocamento(cm_mov)# Atualiza posição positiva no grid

# ==============================================================================
# 4. SUB-AÇÕES DA SALA DE MISSÃO[cite: 2]
# ==============================================================================
async def acao_area_missao(cfg, cor_nome):
    # Executa a sequência de aproximação, pausa e recuo em áreas marcadas de resgate
    print("[MISSAO] Area de missao:", cor_nome)
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Avança sobre a zona de missão
    await parar_motores(cfg["tempo_pausa_ms"])# Aguarda o tempo estático da ação
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Recua a distância configurada

    mult = obter_mult_lado(cfg.get("lado_giro", "direita"))# Determina o lado da rotação
    await girar_giroscopio(90 * mult, cfg["vel_giro"])# Gira 90° para desviar da zona

async def acao_muro(cfg, incrementacao_muro):
    # Executa a rotina de desvio quando encontra paredes na sala de resgate
    angulo_giro = cfg["angulo_base"] + (cfg["incremento"] * incrementacao_muro)# Ângulo com incremento progressivo
    mult = obter_mult_lado(cfg.get("lado_giro", "direita"))# Obtém multiplicador de direção

    print("[MISSAO] Muro detetado! Incremento:", incrementacao_muro, "Angulo:", angulo_giro * mult)

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Aproxima do muro
    await parar_motores(cfg["tempo_pausa_ms"])# Pausa temporária
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Recua para obter espaço
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])# Realiza giro de escape
    return incrementacao_muro + 1# Retorna o contador incrementado

async def acao_saida(cfg_saida):
    # Executa a rotina de fuga rápida para localizar e cruzar a fita preta de saída
    global coordenada_saida# Acede à coordenada mapeada da saída
    print("[RESGATE] INICIANDO ROTA DE SAÍDA RÁPIDA (2ª MARCAÇÃO)...")

    if coordenada_saida is not None:
        print("[RESGATE] Saída localizada nas coordenadas mapeadas:", coordenada_saida)

    while True:
        c_esq = color_sensor.color(s_esq)# Lê cor no sensor esquerdo
        c_dir = color_sensor.color(s_dir)# Lê cor no sensor direito

        # Condição de término: deteção da fita preta de saída
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            await parar_motores()# Paragem total dos motores
            print("[RESGATE] Linha de saída alcançada com sucesso!")
            break# Encerra o loop de saída

        dist_frente_mm = distance_sensor.distance(s_frente)# Distância do ultrassónico frontal U1
        dist_tras_mm = distance_sensor.distance(s_tras)# Distância do ultrassónico traseiro U2

        # Conversão das distâncias para cm
        dist_u1_cm = (dist_frente_mm / 10.0) if (dist_frente_mm is not None and dist_frente_mm > 0) else None
        dist_u2_cm = (dist_tras_mm / 10.0) if (dist_tras_mm is not None and dist_tras_mm > 0) else None

        mult = obter_mult_lado(cfg_saida.get("lado_giro_objeto", "direita"))# Multiplicador do lado de rotação

        # Se houver obstáculo muito próximo à frente durante a fuga
        if dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]:
            await parar_motores()# Interrompe movimento
            await recuar_motores(cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"])# Recua de segurança

            # Se detetar vão livre na lateral pelo sensor U2
            if dist_u2_cm is not None and dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]:
                print("[RESGATE U1+U2] Abertura lateral livre detetada na fuga! A girar...")
                await girar_giroscopio(90 * mult, cfg_saida["vel_giro"])# Gira 90° em direção ao vão livre
            else:
                await girar_giroscopio(cfg_saida["angulo_giro_objeto"] * mult, cfg_saida["vel_giro"])# Giro parcial de desvio
            continue# Reinicia o ciclo de verificação

        # Avanço livre em velocidade máxima
        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)
        await runloop.sleep_ms(20)# Pequena pausa assíncrona

# ==============================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE MISSÃO / RESGATE[cite: 2]
# ==============================================================================
async def missao():
    # Gerencia a exploração autônoma da sala de resgate com tempo limite
    global coordenada_entrada, coordenada_saida, aberturas_encontradas, grid_x, grid_y, heading_atual_deg
    # Redefine variáveis globais de estado ao iniciar a missão
    coordenada_entrada = None
    coordenada_saida = None
    aberturas_encontradas = []
    grid_x = 0.0
    grid_y = 0.0
    heading_atual_deg = 0.0

    cfg = CFG_MISSAO# Atalho para configurações de missão
    incrementacao_muro = 0# Inicializa contador de incrementos em muros
    paredes_encontradas = 0# Inicializa contagem de paredes encontradas

    print("[SALA DE RESGATE] Iniciando busca direcional inteligente...")
    light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)# Mostra seta direcional no ecrã LED

    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"])# Entra na sala de resgate

    t_inicio = ticks_ms()# Marca o tempo inicial da busca
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000# Tempo máximo em ms (60s)

    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms:
        dist_frente_mm = distance_sensor.distance(s_frente)# Leitura U1 frontal
        dist_tras_mm = distance_sensor.distance(s_tras)# Leitura U2 traseiro
        c_esq = color_sensor.color(s_esq)# Leitura cor esquerdo
        c_dir = color_sensor.color(s_dir)# Leitura cor direito

        # Converte leituras para cm
        dist_u1_cm = (dist_frente_mm / 10.0) if (dist_frente_mm is not None and dist_frente_mm > 0) else None
        dist_u2_cm = (dist_tras_mm / 10.0) if (dist_tras_mm is not None and dist_tras_mm > 0) else None

        # ----------------------------------------------------------------------
        # A. MAPEAMENTO INTELIGENTE DO AMBIENTE
        # ----------------------------------------------------------------------
        mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm)# Regista células no grid

        # ----------------------------------------------------------------------
        # A1. SE A 2ª MARCAÇÃO (SAÍDA) FOR ENCONTRADA, DIRECIONA-SE A ELA
        # ----------------------------------------------------------------------
        if coordenada_saida is not None:
            print("[RESGATE] 2ª marcação (SAÍDA) validada no mapa! A acionar rota de saída...")
            await parar_motores(100)# Pausa os motores
            await acao_saida(cfg["saida"])# Inicia rota de saída
            light_matrix.clear()# Limpa o ecrã LED
            return# Conclui a função de missão

        # ----------------------------------------------------------------------
        # B. RETORNO CASO ENCONTRE A LINHA DE SAÍDA ANTES DOS 60s
        # ----------------------------------------------------------------------
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            print("[RESGATE] Linha de saída encontrada! Retornando ao segue-linha...")
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Exibe seta no ecrã LED
            await parar_motores(100)# Pausa motores
            await avancar_motores(300, cfg["vel_frente_busca"])# Avança para cruzar a fita de saída
            light_matrix.clear()# Limpa matriz LED
            return# Retorna ao modo de pista principal

        # ----------------------------------------------------------------------
        # C. VERIFICAÇÃO DE FITA PRATA
        # ----------------------------------------------------------------------
        if verificar_prata():
            print("[RESGATE] Prata detetado! Meia-volta...")
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)# Seta no ecrã LED
            await recuar_motores(360, 250)# Recua para não sair da sala
            await girar_giroscopio(180, cfg["area_missao"]["vel_giro"])# Realiza meia-volta de 180°
            continue# Reinicia o loop

        # ----------------------------------------------------------------------
        # D. DECISÃO DE GIRO NA PAREDE: U1 ISOLADO
        # ----------------------------------------------------------------------
        tem_parede_frente_u1 = dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]

        if tem_parede_frente_u1:
            print("[RESGATE] Parede à frente detetada via U1!")

            # Verifica se há marcadores de cor na parede
            if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
                await acao_area_missao(cfg["area_missao"], "Limão")# Executa missão verde
                continue
            elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]:
                await acao_area_missao(cfg["area_missao"], "Fogo")# Executa missão vermelha
                continue
            else:
                paredes_encontradas += 1# Incrementa contagem de paredes encontradas
                print("[RESGATE] Muro detetado. Contagem total:", paredes_encontradas)

                mult = obter_mult_lado(cfg["muro"].get("lado_giro", "direita"))# Obtém multiplicador de direção

                if paredes_encontradas == 1:
                    await mover_frente_por_tempo(cfg["muro"]["tempo_frente_ms"], cfg["muro"]["vel_frente"])
                    await parar_motores(cfg["muro"]["tempo_pausa_ms"])
                    await recuar_motores(cfg["muro"]["graus_recuo"], cfg["muro"]["vel_recuo"])
                    await girar_giroscopio(90 * mult, cfg["muro"]["vel_giro"])# Giro inicial de 90°
                    continue
                else:
                    incrementacao_muro = await acao_muro(cfg["muro"], incrementacao_muro)# Aplica giro incremental
                    continue

        # Avanço padrão em varredura com atualização contínua de odometria no grid
        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)
        atualizar_grid_por_deslocamento(0.2)# Atualiza deslocamento incremental
        await runloop.sleep_ms(20)# Pausa do ciclo de amostragem

    print("[RESGATE] 60 segundos esgotados! Executando saída rápida...")
    await acao_saida(cfg["saida"])# Força a execução da rota de saída por estouro de tempo

# ==============================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA[cite: 2]
# ==============================================================================
async def semiseguelinha(integral=0, erro_anterior=0):
    # Algoritmo de alinhamento PID simplificado executado em ciclos curtos
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):
        # Trata leituras falso-positivas de verde durante o realinhamento
        if color_sensor.color(s_esq) == CFG_CORES["limao"]:
            motor.run(m_dir, 0)
            await motor.run_for_degrees(m_esq, CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"], -CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"])
        elif color_sensor.color(s_dir) == CFG_CORES["limao"]:
            motor.run(m_esq, 0)
            await motor.run_for_degrees(m_dir, CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"], CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"])
        else:
            valor_esq = color_sensor.reflection(s_esq)# Lê luz refletida no sensor esquerdo
            valor_dir = color_sensor.reflection(s_dir)# Lê luz refletida no sensor direito
            erro = valor_esq - valor_dir# Calcula o erro de alinhamento

            # Se o erro estiver dentro do limiar de tolerância
            if -CFG_SEMI_SEGUE_LINHA["limiar_erro"] < erro < CFG_SEMI_SEGUE_LINHA["limiar_erro"]:
                motor.run(m_esq, -CFG_SEMI_SEGUE_LINHA["vel_branco"])# Avança reto com motor esquerdo
                motor.run(m_dir, CFG_SEMI_SEGUE_LINHA["vel_branco"])# Avança reto com motor direito
            else:
                # Controlo PID simplificado
                integral = clamp(integral + erro, -CFG_SEMI_SEGUE_LINHA["max_integral"], CFG_SEMI_SEGUE_LINHA["max_integral"])
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (
                    CFG_SEMI_SEGUE_LINHA["controle_brusco"] * erro
                    + CFG_SEMI_SEGUE_LINHA["ajuste_fino"] * integral
                    + CFG_SEMI_SEGUE_LINHA["freio"] * derivada
                )
                erro_anterior = erro# Atualiza erro anterior

                # Aplica os limites de potência ajustados
                vel_esq = clamp(CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] + correcao, -CFG_SEMI_SEGUE_LINHA["max_power"], CFG_SEMI_SEGUE_LINHA["max_power"])
                vel_dir = clamp(CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] - correcao, -CFG_SEMI_SEGUE_LINHA["max_power"], CFG_SEMI_SEGUE_LINHA["max_power"])

                motor.run(m_esq, -int(vel_esq))# Liga motor esquerdo
                motor.run(m_dir, int(vel_dir))# Liga motor direito

        await runloop.sleep_ms(50)# Pausa entre iterações
    await parar_motores()# Desliga motores no final dos ciclos

def beep_inicializacao():
    # Executa sinal sonoro de sistema pronto
    try:
        hub.sound.beep(8, 2)# Emite primeiro tom
        runloop.sleep_ms(100)# Pausa
        hub.sound.beep(1, 3)# Emite segundo tom
    except:
        pass# Ignora erros de som se o hardware falhar
    print("[SISTEMA] Robô Inicializado com Mapeamento Direcional.")

# ==============================================================================
# 7. FUNÇÃO PRINCIPAL (LOOP CONTÍNUO E MÁQUINA DE ESTADOS)[cite: 2]
# ==============================================================================
async def main(integral=0, erro_anterior=0, run_white=False):
    light_matrix.clear()# Limpa ecrã LED
    beep_inicializacao()# Toca o sinal sonoro de inicialização

    while True:
        dist_frente_mm = distance_sensor.distance(s_frente)# Lê ultrassónico frontal U1
        c_esq = color_sensor.color(s_esq)# Lê cor do sensor esquerdo
        c_dir = color_sensor.color(s_dir)# Lê cor do sensor direito

        # Converte distância frontal para cm
        dist_u1_cm = (dist_frente_mm / 10.0) if (dist_frente_mm is not None and dist_frente_mm > 0) else None

        # ESTADO 1: PARAGEM NO FOGO (FIM DE PERCURSO)[cite: 2]
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]:
            light_matrix.show_image(light_matrix.IMAGE_HEART)# Desenha coração no LED do Hub
            await parar_motores()# Desliga motores
            break# Encerra o programa

        # ESTADO 2: FITA PRATA (ENTRADA NA SALA DE RESGATE)[cite: 2]
        elif verificar_prata():
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NE)# Exibe seta no ecrã LED
            await missao()# Inicia rotina da Sala de Resgate
            light_matrix.clear()# Limpa o ecrã LED ao retornar

        # ESTADO 3: OBJETO / OBSTÁCULO NA PISTA[cite: 2]
        elif (dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]) or \
            (dist_frente_mm is not None and 0 < dist_frente_mm < CFG_OBJETO["distancia_minima_mm"]):
            print("[PISTA] Objeto detetado. A desviar...")
            light_matrix.show_image(light_matrix.IMAGE_SURPRISED)# Ícone surpreso na matriz LED

            cfg_obs = CFG_OBJETO# Dicionário de configuração de objetos
            vel_a = cfg_obs["vel_avanco"]# Velocidade de avanço
            vel_g = cfg_obs["vel_giro"]# Velocidade de giro
            mult = obter_mult_lado(cfg_obs.get("lado_desvio", "direita"))# Multiplicador do lado do desvio
            mult_curva = obter_mult_lado(cfg_obs.get("lado_giro_curva", "esquerda"))# Multiplicador da curva
            graus_pos_preto = cfg_obs.get("graus_frente_pos_preto", 150)# Graus de avanço pós-preto

            # Step 1: Recuo inicial[cite: 2]
            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_inicial"], vel_a)

            # Step 2: Giro de 90° para fora da linha[cite: 2]
            await girar_giroscopio(90 * mult, vel_g)

            # Step 3: Avanço lateral 1 (afasta da linha)[cite: 2]
            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_1"], -vel_a)

            # Step 4: Giro de -90° (alinha paralelo ao obstáculo)[cite: 2]
            await girar_giroscopio(-90 * mult, vel_g)

            # Step 5: Avanço lateral 2 com verificação de PRETO PRETO na curva
            print("[PISTA] Avancando paralelamente ao obstaculo (graus_frente_2)...")
            motor.reset_relative_position(m_dir, 0)# Zera odometria relativa do motor direito
            motor.reset_relative_position(m_esq, 0)# Zera odometria relativa do motor esquerdo

            encontrou_preto_frente2 = False# Flag de deteção de linha durante avanço paralelo

            # Avança paralelamente monitorizando a linha preta
            while abs(motor.relative_position(m_dir)) < cfg_obs["graus_frente_2"]:
                motor.run(m_esq, vel_a * POLARIDADE_ESQ)
                motor.run(m_dir, vel_a * POLARIDADE_DIR)

                c_esq_obs = color_sensor.color(s_esq)# Lê cor no sensor esquerdo
                c_dir_obs = color_sensor.color(s_dir)# Lê cor no sensor direito

                # Se encontrar a linha preta na curva durante o avanço paralelo
                if c_esq_obs == CFG_CORES["preto"] and c_dir_obs == CFG_CORES["preto"]:
                    print("[PISTA] Preto/Preto detectado na curva durante graus_frente_2!")
                    await parar_motores(100)# Interrompe os motores

                    # 1. Avança os graus configurados para a frente
                    print("[PISTA] Avancando " + str(graus_pos_preto) + " graus para a frente...")
                    motor.run_for_degrees(m_dir, graus_pos_preto, vel_a)
                    await motor.run_for_degrees(m_esq, graus_pos_preto, -vel_a)

                    # 2. Gira para o lado configurado na variável
                    print("[PISTA] Girando para o lado configurado (" + str(cfg_obs["lado_giro_curva"]) + ")...")
                    await girar_giroscopio(90 * mult_curva, vel_g)

                    encontrou_preto_frente2 = True# Marca flag como verdadeira
                    break# Aborta o loop de avanço paralelo

                await runloop.sleep_ms(10)# Ciclo de leitura a cada 10 ms

            # Caso não tenha encontrado preto durante o avanço paralelo (reta normal)
            if not encontrou_preto_frente2:
                # Giro para apontar de volta para a pista
                await girar_giroscopio(-90 * mult, vel_g)

                # Avança em direção à linha até ler PRETO/PRETO
                print("[PISTA] Retornando a pista: avancando ate identificar PRETO/PRETO...")
                while True:
                    motor.run(m_esq, vel_a * POLARIDADE_ESQ)
                    motor.run(m_dir, vel_a * POLARIDADE_DIR)

                    c_esq_obs = color_sensor.color(s_esq)# Lê cor no sensor esquerdo
                    c_dir_obs = color_sensor.color(s_dir)# Lê cor no sensor direito

                    if c_esq_obs == CFG_CORES["preto"] and c_dir_obs == CFG_CORES["preto"]:
                        print("[PISTA] Preto/Preto lido no final! Avançando e alinhando com a pista...")
                        await parar_motores(100)# Interrompe motores ao encontrar a linha

                        # Avança para a frente ao encontrar a linha preta no final
                        print("[PISTA] Avancando " + str(graus_pos_preto) + " graus para a frente no final...")
                        motor.run_for_degrees(m_dir, graus_pos_preto, vel_a)
                        await motor.run_for_degrees(m_esq, graus_pos_preto, -vel_a)
                        break# Sai do loop de busca da linha

                    await runloop.sleep_ms(10)

                # Giro para alinhar com o sentido da pista
                await girar_giroscopio(90 * mult, vel_g)

                # Recuo de ajuste final
                motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)
                await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_final"], vel_a)

            integral = 0# Reinicia termo integral do PID
            erro_anterior = 0# Reinicia erro anterior do PID
            light_matrix.clear()# Limpa o ecrã LED

        # ESTADO 4: MARCADORES LIMÃO / VERDE[cite: 2]
        elif c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
            cfg_v = CFG_LIMAO# Atalho para configurações de verde/limão
            # Avanço curto de confirmação
            motor.run_for_degrees(m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"])
            await motor.run_for_degrees(m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"])

            # Reavalia leituras para confirmação
            c_esq_confirma = color_sensor.color(s_esq)
            c_dir_confirma = color_sensor.color(s_dir)

            # Caso A: Verde Duplo (Meia-volta de 180°)
            if (c_esq_confirma == CFG_CORES["limao"] and c_dir_confirma == CFG_CORES["limao"]) or \
            (c_esq == CFG_CORES["limao"] and c_dir == CFG_CORES["limao"]):
                light_matrix.show_image(light_matrix.IMAGE_ARROW_N)# Seta direcional no LED
                motor.run_for_degrees(m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])# Giro de 180°
                light_matrix.clear()
            # Caso B: Verde Simples à Esquerda (Curva 90° Esquerda)
            elif c_esq == CFG_CORES["limao"] or c_esq_confirma == CFG_CORES["limao"]:
                light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Seta direcional no LED
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])# Giro à esquerda
                light_matrix.clear()
            # Caso C: Verde Simples à Direita (Curva 90° Direita)
            elif c_dir == CFG_CORES["limao"] or c_dir_confirma == CFG_CORES["limao"]:
                light_matrix.show_image(light_matrix.IMAGE_ARROW_W)# Seta direcional no LED
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])# Giro à direita
                light_matrix.clear()

        # ESTADO 5: PRETO / PRETO (CRUZAMENTO)[cite: 2]
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:
            light_matrix.show_image(light_matrix.IMAGE_YES)# Exibe ícone de confirmação no LED
            cfg_p = CFG_PRETO_PRETO# Atalho para configurações do cruzamento
            motor.run_for_time(m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"])# Avança motor direito
            await motor.run_for_time(m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"])# Avança motor esquerdo

            limite = CFG_CORES["limite_reflexao_cruzamento"]
            # Garante que ambos os sensores ultrapassam a área do cruzamento
            while color_sensor.reflection(s_dir) > limite and color_sensor.reflection(s_esq) > limite:
                motor.run(m_dir, -cfg_p["vel_frente_dir"])
                motor.run(m_esq, cfg_p["vel_frente_esq"])
            await semiseguelinha()# Executa o semi-PID para estabilizar após o cruzamento
            light_matrix.clear()

        # ESTADO 6: SEGUIDOR DE LINHA PRINCIPAL (PID)[cite: 2]
        else:
            valor_esq = color_sensor.reflection(s_esq)# Lê luz refletida no sensor esquerdo
            valor_dir = color_sensor.reflection(s_dir)# Lê luz refletida no sensor direito
            erro = valor_esq - valor_dir# Calcula o erro de alinhamento
            cfg_segue_linha = CFG_SEGUE_LINHA

            # Se o erro estiver dentro do limiar configurado
            if -cfg_segue_linha["limiar_erro"] < erro < cfg_segue_linha["limiar_erro"]:
                motor.run(m_dir, cfg_segue_linha["vel_branco"])# Liga motor direito no branco
                motor.run(m_esq, -cfg_segue_linha["vel_branco"])# Liga motor esquerdo no branco
                run_white = True
            else:
                run_white = False
                # Ajuste da velocidade base proporcional à intensidade da curva
                if abs(erro) > 65:
                    vel_base_atual = 0# Para o avanço em curvas extremamente fechadas
                elif abs(erro) > 35:
                    vel_base_atual = 100# Reduz velocidade em curvas moderadas
                else:
                    vel_base_atual = cfg_segue_linha["vel_base"]# Mantém velocidade base nominal

                # Cálculo das componentes do PID
                integral = clamp(integral + erro, -cfg_segue_linha["max_integral"], cfg_segue_linha["max_integral"])
                derivada = erro - erro_anterior
                correcao = CFG_GERAL["ganho_extra"] * (
                    cfg_segue_linha["controle_brusco"] * erro
                    + cfg_segue_linha["ajuste_fino"] * integral
                    + cfg_segue_linha["freio"] * derivada
                )
                erro_anterior = erro# Guarda erro atual para o próximo ciclo

                # Limita e aplica as correções de velocidade nos motores
                vel_esq = clamp(CFG_GERAL["sentido_global"] * vel_base_atual + correcao, -cfg_segue_linha["max_power"], cfg_segue_linha["max_power"])
                vel_dir = clamp(CFG_GERAL["sentido_global"] * vel_base_atual - correcao, -cfg_segue_linha["max_power"], cfg_segue_linha["max_power"])

                motor.run(m_esq, -int(vel_esq))# Aciona motor esquerdo com correção
                motor.run(m_dir, int(vel_dir))# Aciona motor direito com correção

        await runloop.sleep_ms(10)# Aguarda 10 ms para manter o ciclo fluido

# ==============================================================================
# EXECUÇÃO DO PROGRAMA[cite: 2]
# ==============================================================================
runloop.run(main())# Inicia o loop assíncrono do programa principal[cite: 2]
