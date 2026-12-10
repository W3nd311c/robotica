# =========================================================================================================
# ROBÔ SEGUELINHA + SALA DE MISSÃO AVANÇADA (LEGO SPIKE / Pybricks Async)
# ===== ROBÔ SEGUELINHA + SALA DE MISSÃO AVANÇADA (LEGO SPIKE / Pybricks Async)
# =========================================================================================================
import color# Importa o módulo de cores pré-definidas (BLACK, WHITE, GREEN, RED, etc.)
import color_sensor# Importa o módulo de controlo e leitura dos sensores de cor
import distance_sensor# Importa o módulo de leitura dos sensores ultrassónicos de distância
import hub# Importa o módulo de recursos de hardware do Hub LEGO SPIKE (ecrã, som, etc.)
import math# Importa a biblioteca matemática padrão para operações numéricas
import motor# Importa o módulo de controlo de rotação e velocidade dos motores
import runloop# Importa o gerenciador de tarefas assíncronas (loop de execução)
from hub import light_matrix, motion_sensor, port# Importa matriz de LED, giroscópio e portas do Hub
from time import sleep, ticks_diff, ticks_ms, time# Importa funções de medição de tempo e temporizadores

# =========================================================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS DE PARÂMETROS
# =========================================================================================================

# Dicionário que mapeia as portas físicas do Hub aos respetivos motores e sensores
CFG_PORTAS = {
    "motor_esq": port.B,# Define a porta B para o motor esquerdo
    "motor_dir": port.A,# Define a porta A para o motor direito
    "sensor_esq": port.D,# Define a porta D para o sensor de cor esquerdo
    "sensor_dir": port.C,# Define a porta C para o sensor de cor direito
    "sensor_frente": port.F,# Define a porta F para o sensor ultrassónico frontal (U1)
    "sensor_tras": port.E,# Define a porta E para o sensor ultrassónico traseiro/lateral (U2)
}

# Dicionário com as configurações gerais de mobilidade e cinemática do robô
CFG_GERAL = {
    "sentido_global": 1,# Define a orientação global de avanço (1 para normal, -1 para invertido)
    "ganho_extra": 1,# Fator multiplicador do ganho do algoritmo PID de navegação
    "vel_padrao": 1000,# Velocidade nominal máxima padrão dos motores
    "vel_giro": 150,# Velocidade padrão para manobras de rotação com o giroscópio
    "graus_por_cm": 20.4,# Fator de conversão entre graus de rotação do motor e centímetros percorridos
    "cor_cego": -1,# Valor numérico atribuído quando nenhuma cor válida é identificada
}

# --- MAPEAMENTO DA ARENA EM GRID (SALA DE RESGATE) ---
CFG_GRID = {
    "tamanho_celula_cm": 30.0,# Define o tamanho de cada bloco da grelha cartesiana em cm
    "coord_min": -2.0,# Limite mínimo da coordenada cartesiana (eixos X e Y)
    "coord_max": 2.0,# Limite máximo da coordenada cartesiana (eixos X e Y)
}

# --- LÓGICA DE SENSORES DENTRO DA SALA DE RESGATE ---
CFG_DECISAO_SENSORES = {
    "u1_limite_parede_cm": 10.0,# Distância limite em cm do sensor U1 (Frente) para detetar parede
    "u2_limite_parede_cm": 15.0,# Distância limite em cm do sensor U2 (Lateral) para mapear parede
    "u2_limite_abertura_cm": 100.0,# Distância limite em cm do sensor U2 para identificar portas/vãos
}

# Configurações do algoritmo de Controlo PID para o Seguidor de Linha Principal
CFG_SEGUE_LINHA = {
    "controle_brusco": 5.0,# Ganho Proporcional (Kp) do PID
    "ajuste_fino": 0.0,# Ganho Integral (Ki) do PID
    "freio": 0.1,# Ganho Derivativo (Kd) do PID
    "max_power": 500,# Limite máximo de correção de potência aplicada aos motores
    "max_integral": 1000,# Limite de saturação do termo integral para evitar windup
    "vel_base": 220,# Velocidade de cruzeiro do robô durante o seguimento de linha
    "vel_branco": 300,# Velocidade aplicada quando ambos os sensores detetam fundo branco
    "limiar_erro": 0,# Margem de tolerância do erro de alinhamento antes de iniciar correção
}

# Configurações do algoritmo de PID simplificado (Semi-Segue-Linha) para pós-cruzamentos
CFG_SEMI_SEGUE_LINHA = {
    "controle_brusco": 5.0,# Ganho Proporcional (Kp) do PID reduzido
    "ajuste_fino": 0.0,# Ganho Integral (Ki) do PID reduzido
    "freio": 0.1,# Ganho Derivativo (Kd) do PID reduzido
    "max_power": 250,# Limite máximo de potência para correções de baixa velocidade
    "max_integral": 1000,# Limite de saturação do termo integral do semi-PID
    "vel_base": 120,# Velocidade base reduzida para estabilização
    "vel_branco": 120,# Velocidade constante no branco no modo de estabilização
    "limiar_erro": 15,# Limiar de tolerância aumentado para evitar oscilações bruscas
    "graus_correcao_limao": 50,# Rotação do motor em graus para atenuar leituras falsas de verde
    "vel_correcao_limao": 75,# Velocidade do motor durante a correção de leitura do verde
}

# Configurações para tratamento de cruzamentos com marcas verdes (Limão)
CFG_LIMAO = {
    "graus_confirmacao": 20,# Avanço em graus para confirmar se a leitura do verde é real
    "graus_recuo_duplo": 180,# Recuo em graus no caso de verde duplo (meia-volta)
    "angulo_duplo": 180,# Ângulo de rotação completa para inversão de sentido (180°)
    "graus_avanco_simples": 300,# Avanço em graus necessário antes de girar 90°
    "angulo_esq": -85,# Ângulo de rotação em graus para curva à esquerda
    "angulo_dir": 85,# Ângulo de rotação em graus para curva à direita
    "vel_avanco": 250,# Velocidade de translação durante o alinhamento no verde
    "vel_giro": 300,# Velocidade de rotação dos motores na manobra do verde
}

# Configurações para tratamento de cruzamentos perpendiculares (Preto / Preto)
CFG_PRETO_PRETO = {
    "tempo_frente": 1000,# Tempo em ms para avançar e ultrapassar o cruzamento
    "vel_frente_dir": -180,# Velocidade do motor direito no avanço sobre o cruzamento
    "vel_frente_esq": -120,# Velocidade do motor esquerdo no avanço sobre o cruzamento
    "iteracoes_semi_pid": 25,# Ciclos de execução do semi-PID para realinhar após o cruzamento
}

# Configurações para desvio de obstáculos (caixas/blocos) na pista
CFG_OBJETO = {
    "distancia_minima_mm": 100,# Distância mínima em mm para acionar o desvio de obstáculo
    "lado_desvio": "direita",# Lado padrão para contorno do obstáculo ("direita" ou "esquerda")
    "graus_recuo_inicial": 180,# Grau de recuo inicial ao detetar o obstáculo frontal
    "graus_frente_1": 790,# Rotação para afastar o robô lateralmente da linha
    "graus_frente_2": 1800,# Rotação para avançar paralelamente ao obstáculo
    "graus_frente_3": 700,# Rotação para retornar em direção à linha principal
    "graus_recuo_final": 180,# Rotação de recuo final para alinhar perfeitamente com a linha
    "vel_giro": 150,# Velocidade de rotação durante as curvas do desvio
    "vel_avanco": 250,# Velocidade de translação durante os segmentos do desvio
}

# Configurações de navegação da Sala de Resgate / Sala de Missão
CFG_MISSAO = {
    "tempo_maximo_s": 60,# Tempo máximo em segundos permitido para explorar a sala de resgate
    "graus_entrada_sala": 900,# Avanço dos motores em graus ao cruzar a fita prata de entrada
    "vel_frente_busca": 300,# Velocidade de deslocação durante a varredura da sala
    "area_missao": {
        "vel_frente": 150,# Velocidade de aproximação de zonas de resgate
        "tempo_frente_ms": 1000,# Tempo de avanço em ms ao interagir com uma área de missão
        "tempo_pausa_ms": 1000,# Tempo de permanência estática para operações da missão
        "graus_recuo": 1000,# Graus de recuo após concluir a interação na zona
        "vel_recuo": 250,# Velocidade de recuo após a missão
        "lado_giro": "direita",# Lado de rotação padrão após interagir na área ("direita"/"esquerda")
        "vel_giro": 100,# Velocidade de rotação ao sair da área de missão
    },
    "muro": {
        "vel_frente": 100,# Velocidade de toque/aproximação de muros na sala
        "tempo_frente_ms": 1000,# Tempo de avanço ao detetar um muro em ms
        "tempo_pausa_ms": 1000,# Tempo de espera em ms encostado ao muro
        "graus_recuo": 90,# Graus de recuo antes de girar ao encontrar muro
        "vel_recuo": 100,# Velocidade de recuo ao afastar-se do muro
        "angulo_base": 90,# Ângulo base de rotação em graus para escapar de muros
        "incremento": 30,# Incremento angular em graus a cada colisão sequencial com muro
        "lado_giro": "esquerda",# Lado padrão do giro ao colidir com muro ("direita"/"esquerda")
        "vel_giro": 80,# Velocidade de rotação da manobra de escape do muro
    },
    "saida": {
        "vel_maxima": 300,# Velocidade máxima na rotina de busca rápida da saída
        "vel_giro": 150,# Velocidade de rotação durante a busca da saída
        "distancia_objeto_mm": 100,# Distância de segurança para obstáculos na rota de saída
        "graus_recuo_objeto": 300,# Recuo ao encontrar um bloqueio no caminho da saída
        "angulo_giro_objeto": 45,# Ângulo de desvio angular ao encontrar bloqueio
        "lado_giro_objeto": "direita",# Lado de rotação de fuga preferencial para a saída
    },
}

# Tabela de calibração e identificação de cores/refletividade
CFG_CORES = {
    "preto": color.BLACK,# Referência do objeto de cor preta
    "branco": color.WHITE,# Referência do objeto de cor branca
    "limao": color.GREEN,# Referência do objeto de cor verde (Limão)
    "fogo": color.RED,# Referência do objeto de cor vermelha (Fogo)
    "prata_reflexao_min": 85,# Limiar mínimo de luz refletida para classificar como prata
    "prata_rgbi_min": 850,# Limiar de intensidade nos canais RGBI para validar a fita prata
    "limite_reflexao_cruzamento": 85,# Limiar de refletividade para sair da zona de cruzamento
}

# =========================================================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO E ESTADO
# =========================================================================================================
m_esq = CFG_PORTAS["motor_esq"]# Atribui o identificador da porta B à variável do motor esquerdo
m_dir = CFG_PORTAS["motor_dir"]# Atribui o identificador da porta A à variável do motor direito
s_esq = CFG_PORTAS["sensor_esq"]# Atribui a porta D ao sensor de cor esquerdo
s_dir = CFG_PORTAS["sensor_dir"]# Atribui a porta C ao sensor de cor direito
s_frente = CFG_PORTAS["sensor_frente"]# Atribui a porta F ao sensor ultrassónico frontal U1
s_tras = CFG_PORTAS["sensor_tras"]# Atribui a porta E ao sensor ultrassónico traseiro/lateral U2

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação lógico do motor esquerdo
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação lógico do motor direito

grid_x = 0.0# Inicializa a posição X no sistema de coordenadas da arena
grid_y = 0.0# Inicializa a posição Y no sistema de coordenadas da arena
mapa_paredes = []# Cria a lista vazia para armazenar as coordenadas com paredes identificadas
aberturas_encontradas = []# Cria a lista vazia para guardar coordenadas de aberturas/vãos
coordenada_entrada = None# Inicializa a variável da coordenada da porta de entrada
coordenada_saida = None# Inicializa a variável da coordenada da porta de saída

# =========================================================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MAPEAMENTO
# =========================================================================================================
def clamp(val, min_val, max_val):# Define a função de limitação de intervalo (saturation/clamp)
    return max(min(val, max_val), min_val)# Retorna o valor restringido entre os limites min_val e max_val

def obter_mult_lado(lado_str):# Define a função para converter o nome do lado num multiplicador (+1/-1)
    """
    Retorna 1 para 'direita' e -1 para 'esquerda',
    ignorando diferenças de maiúsculas/minusculas ou espaços.
    """
    if isinstance(lado_str, str) and lado_str.strip().lower() == "esquerda":# Verifica se a string indica "esquerda"
        return -1# Retorna -1 para rotações no sentido esquerdo
    return 1# Retorna 1 para rotações no sentido direito (caso padrão)

def atualizar_grid(deslocamento_cm_x, deslocamento_cm_y):# Define a função para atualizar a posição no grid
    global grid_x, grid_y# Declara o uso das variáveis globais das coordenadas do grid
    fator = CFG_GRID["tamanho_celula_cm"]# Carrega o tamanho de cada célula da grelha em cm
    grid_x = clamp(# Atualiza a posição cartesiana X garantindo que fica dentro dos limites definidos
        grid_x + (deslocamento_cm_x / fator),# Converte a variação em cm para unidades de grelha
        CFG_GRID["coord_min"],# Aplica o limite inferior de X
        CFG_GRID["coord_max"],# Aplica o limite superior de X
    )# Fecha a função clamp para a coordenada X
    grid_y = clamp(# Atualiza a posição cartesiana Y garantindo que fica dentro dos limites definidos
        grid_y + (deslocamento_cm_y / fator),# Converte a variação em cm para unidades de grelha
        CFG_GRID["coord_min"],# Aplica o limite inferior de Y
        CFG_GRID["coord_max"],# Aplica o limite superior de Y
    )# Fecha a função clamp para a coordenada Y

def mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm):# Define a função de mapeamento de paredes e aberturas
    global mapa_paredes, aberturas_encontradas, coordenada_entrada, coordenada_saida# Importa variáveis globais de mapeamento

    if (# Inicia bloco condicional de validação das leituras dos ultrassónicos
        dist_u1_cm is None# Verifica se a distância de U1 é nula
        or dist_u2_cm is None# Verifica se a distância de U2 é nula
        or dist_u1_cm <= 0# Descarta medições negativas ou inválidas de U1
        or dist_u2_cm <= 0# Descarta medições negativas ou inválidas de U2
    ):# Fecha a condição de validação
        return# Aborta a execução do mapeamento caso os dados sejam inválidos

    tem_parede_frente = dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]# Avalia presença de parede frontal
    tem_parede_lateral = dist_u2_cm < CFG_DECISAO_SENSORES["u2_limite_parede_cm"]# Avalia presença de parede lateral
    tem_abertura_lateral = dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]# Avalia se há abertura lateral

    pos_atual = (round(grid_x, 1), round(grid_y, 1))# Arredonda e cria a tupla da posição atual (X, Y)

    if tem_parede_frente or tem_parede_lateral:# Condição para registo de obstáculos
        if pos_atual not in mapa_paredes:# Evita duplicar a mesma coordenada na lista
            mapa_paredes.append(pos_atual)# Regista a coordenada de parede na lista do mapa
            print("[MAPA RESGATE] Parede registrada na coordenada:", pos_atual)# Exibe mensagem de registo no terminal

    if tem_abertura_lateral:# Condição para registo de portas/aberturas
        if pos_atual not in aberturas_encontradas:# Verifica se o vão ainda não foi adicionado
            aberturas_encontradas.append(pos_atual)# Adiciona a nova abertura encontrada à lista
            if len(aberturas_encontradas) == 1:# Se for a primeira abertura encontrada
                coordenada_entrada = pos_atual# Define esta abertura como a porta de entrada
                print(# Exibe no terminal a marcação da entrada
                    "[MAPA RESGATE] 1ª MARCAÇÃO (ENTRADA) MAPEADA EM:",# Texto informativo
                    coordenada_entrada,# Exibe o par ordenado mapeado
                )# Fecha função print
            elif len(aberturas_encontradas) == 2:# Se for a segunda abertura encontrada
                coordenada_saida = pos_atual# Define a abertura como a porta de saída
                print(# Exibe no terminal a marcação da saída
                    "[MAPA RESGATE] 2ª MARCAÇÃO (SAÍDA) MAPEADA EM:",# Texto informativo
                    coordenada_saida,# Exibe o par ordenado mapeado
                )# Fecha função print

def verificar_prata():# Define a função de deteção validada da fita prata de entrada/saída
    ref_esq = color_sensor.reflection(s_esq)# Obtém o valor da reflexão luminosa do sensor esquerdo
    ref_dir = color_sensor.reflection(s_dir)# Obtém o valor da reflexão luminosa do sensor direito
    limite_ref = CFG_CORES["prata_reflexao_min"]# Carrega o limiar mínimo de refletividade do prata

    if ref_esq >= limite_ref or ref_dir >= limite_ref:# Se algum sensor indicar alta refletividade
        c_esq = color_sensor.rgbi(s_esq)# Lê os valores absolutos do canal RGBI no sensor esquerdo
        c_dir = color_sensor.rgbi(s_dir)# Lê os valores absolutos do canal RGBI no sensor direito
        min_rgbi = CFG_CORES["prata_rgbi_min"]# Carrega o valor mínimo de intensidade RGBI

        def eh_prata(cor):# Função auxiliar interna para validação spectral do prata
            if cor is None:# Verifica se a leitura da cor retornou nula
                return False# Retorna FALSO se não houver leitura válida
            return (# Verifica se a intensidade em R, G e B ultrapassa simultaneamente o limiar
                cor[0] >= min_rgbi and cor[1] >= min_rgbi and cor[2] >= min_rgbi# Comparação lógica dos 3 canais
            )# Retorna True se preencher todos os requisitos de intensidade luminosa

        if (ref_esq >= limite_ref and eh_prata(c_esq)) or (# Confirmação composta no sensor esquerdo OR...
            ref_dir >= limite_ref and eh_prata(c_dir)# ...confirmação composta no sensor direito
        ):# Fecha a validação das condições
            print("[PRATA CONFIRMADO VIA REFLEXAO + RGBI]")# Imprime mensagem de confirmação
            return True# Retorna VERDADEIRO (fita prata confirmada)

    return False# Retorna FALSO caso não seja fita prata

def obter_yaw():# Define a função de leitura do ângulo de guinada/yaw do giroscópio
    try:# Tenta executar o método padrão do firmware
        return float(motion_sensor.yaw_angle())# Retorna o valor de yaw lido diretamente do hub
    except AttributeError:# Captura erro caso a versão do método seja diferente
        return float(motion_sensor.tilt_angles()[0]) / 10.0# Converte e retorna o valor equivalente

async def girar_giroscopio(angulo_alvo, velocidade):# Define a corrotina assíncrona para giros de precisão
    if angulo_alvo == 0:# Se o ângulo solicitado for zero
        return# Sai da função sem realizar manobras

    try:# Tenta redefinir o ponto zero do sensor
        motion_sensor.reset_yaw(0)# Zera a leitura do ângulo de guinada
    except AttributeError:# Trata exceções de compatibilidade de API
        pass# Ignora caso o método não exista na versão do firmware
    await runloop.sleep_ms(50)# Aguarda 50ms para estabilização do hardware do sensor

    yaw_inicial = obter_yaw()# Armazena a leitura angular de referência antes do giro
    angulo_viajado = 0# Inicializa a variável acumuladora do ângulo percorrido

    if angulo_alvo > 0:# Para rotações no sentido horário (ângulo positivo)
        motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Aciona o motor esquerdo para a frente
        motor.run(m_dir, -velocidade * POLARIDADE_DIR)# Aciona o motor direito para trás
    else:# Para rotações no sentido anti-horário (ângulo negativo)
        motor.run(m_esq, -velocidade * POLARIDADE_ESQ)# Aciona o motor esquerdo para trás
        motor.run(m_dir, velocidade * POLARIDADE_DIR)# Aciona o motor direito para a frente

    yaw_anterior = yaw_inicial# Define o registo inicial para o cálculo da variação angular delta
    t_timeout = ticks_ms()# Regista o instante inicial em milissegundos para controlo de timeout

    while abs(angulo_viajado) < abs(angulo_alvo):# Ciclo de Controlo: executa até atingir o ângulo desejado
        if ticks_diff(ticks_ms(), t_timeout) > 7000:# Verifica se o tempo decorrido ultrapassou 7 segundos
            print("[AVISO] Giro travado! Abortando.")# Exibe aviso de bloqueio mecânico no terminal
            break# Força a saída do ciclo para evitar queima dos motores

        yaw_atual = obter_yaw()# Lê o valor do ângulo de yaw atualizado
        delta = yaw_atual - yaw_anterior# Calcula a variação angular instantânea desde a última iteração

        if delta > 180:# Trata a transição descontínua de limite do giroscópio (>180°)
            delta -= 360# Ajusta a escala do delta positivo
        elif delta < -180:# Trata a transição descontínua de limite do giroscópio (<-180°)
            delta += 360# Ajusta a escala do delta negativo

        angulo_viajado += delta# Acumula a variação angular ao total percorrido
        yaw_anterior = yaw_atual# Atualiza a variável de referência para o próximo ciclo
        await runloop.sleep_ms(10)# Pausa de 10ms para permitir execução de outras tarefas assíncronas

    motor.run(m_esq, 0)# Interrompe a rotação do motor esquerdo
    motor.run(m_dir, 0)# Interrompe a rotação do motor direito
    await runloop.sleep_ms(50)# Pausa de 50ms para acomodação mecânica do robô

async def mover_frente_por_tempo(tempo_ms, velocidade):# Define a corrotina para deslocamento direto temporizado
    motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Liga o motor esquerdo na velocidade definida
    motor.run(m_dir, velocidade * POLARIDADE_DIR)# Liga o motor direito na velocidade definida
    await runloop.sleep_ms(tempo_ms)# Mantém os motores a trabalhar durante o tempo estipulado

async def parar_motores(tempo_ms=0):# Define a corrotina de paragem imediata dos motores
    motor.run(m_esq, 0)# Desliga a tração do motor esquerdo
    motor.run(m_dir, 0)# Desliga a tração do motor direito
    if tempo_ms > 0:# Se for especificado um tempo de pausa
        await runloop.sleep_ms(tempo_ms)# Mantém o robô imobilizado pelo tempo em ms

async def recuar_motores(graus, velocidade):# Define a corrotina para recuo por encoders
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ)# Inicia o recuo do motor esquerdo por X graus
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR)# Executa o recuo do motor direito e aguarda conclusão

async def avancar_motores(graus, velocidade):# Define a corrotina para avanço por encoders
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ)# Inicia o avanço do motor esquerdo por X graus
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR)# Executa o avanço do motor direito e aguarda conclusão

# =========================================================================================================
# 4. SUB-AÇÕES DA SALA DE MISSÃO
# =========================================================================================================
async def acao_area_missao(cfg, cor_nome):# Define a manobra de interação com a zona de resgate
    print("[MISSAO] Area de missao:", cor_nome)# Notifica no terminal a cor identificada
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Avança para aproximar da área
    await parar_motores(cfg["tempo_pausa_ms"])# Aguarda na zona o tempo programado
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Recua para afastar da área de resgate

    mult = obter_mult_lado(cfg.get("lado_giro", "direita"))# Determina o multiplicador do sentido de rotação
    await girar_giroscopio(90 * mult, cfg["vel_giro"])# Realiza giro de 90° para continuar a exploração

async def acao_muro(cfg, incrementacao_muro):# Define a estratégia de escape ao colidir contra muros
    angulo_giro = cfg["angulo_base"] + (cfg["incremento"] * incrementacao_muro)# Calcula o ângulo progressivo do giro
    mult = obter_mult_lado(cfg.get("lado_giro", "direita"))# Determina a direção da rotação

    print(# Exibe o estado da manobra de muro
        "[MISSAO] Muro detectado! Incremento:",# Texto fixo
        incrementacao_muro,# Número de colisões acumuladas
        "Angulo:",# Texto informativo
        angulo_giro * mult,# Ângulo resultante
    )# Fecha print

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Toca ligeiramente o muro para alinhamento
    await parar_motores(cfg["tempo_pausa_ms"])# Aguarda momento estático
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Afasta-se do muro recuando
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])# Executa rotação com ângulo adaptativo
    return incrementacao_muro + 1# Incrementa o contador de colisões e retorna o novo valor

async def acao_saida(cfg_saida):# Define a rotina de navegação prioritária para encontrar a saída
    global coordenada_saida# Carrega a variável global do ponto de saída mapeado
    print("[RESGATE] INICIANDO ROTA DE SAÍDA RÁPIDA (2ª MARCAÇÃO)...")# Alerta o início do modo de fuga

    if coordenada_saida is not None:# Se a saída tiver sido mapeada anteriormente
        print("[RESGATE] Saída localizada no mapa em:", coordenada_saida)# Exibe a posição mapeada da saída

    while True:# Ciclo contínuo de busca ativa pela linha exterior
        c_esq = color_sensor.color(s_esq)# Lê a cor do sensor esquerdo
        c_dir = color_sensor.color(s_dir)# Lê a cor do sensor direito

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:# Se detetar a linha preta exterior
            await parar_motores()# Imobiliza os motores imediatamente
            print("[RESGATE] Linha de saída alcançada com sucesso!")# Notifica o sucesso da manobra
            break# Sai do ciclo de fuga

        dist_frente_mm = distance_sensor.distance(s_frente)# Medição ultrassónica frontal em mm
        dist_tras_mm = distance_sensor.distance(s_tras)# Medição ultrassónica traseira em mm

        dist_u1_cm = (# Converte leitura do U1 para centímetros se for válida
            (dist_frente_mm / 10.0)# Divisão por 10 para converter mm em cm
            if (dist_frente_mm is not None and dist_frente_mm > 0)# Condição de validação
            else None# Define como Nulo se for inválida
        )# Termina atribuição
        dist_u2_cm = (# Converte leitura do U2 para centímetros se for válida
            (dist_tras_mm / 10.0)# Divisão por 10 para converter mm em cm
            if (dist_tras_mm is not None and dist_tras_mm > 0)# Condição de validação
            else None# Define como Nulo se for inválida
        )# Termina atribuição

        mult = obter_mult_lado(cfg_saida.get("lado_giro_objeto", "direita"))# Define orientação do giro

        if (# Se encontrar parede frontal durante o percurso de fuga
            dist_u1_cm is not None# Verifica se a distância de U1 existe
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]# Avalia proximidade da parede
        ):# Inicia desvio da parede na busca da saída
            await parar_motores()# Para o movimento
            await recuar_motores(# Recua o robô
                cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"]# Recuo com a velocidade máxima
            )# Termina comando de recuo

            if (# Se o sensor U2 identificar uma abertura lateral desimpedida
                dist_u2_cm is not None# Verifica se a medição U2 existe
                and dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]# Condição de vão livre
            ):# Inicia manobra direcionada para o vão
                print("[RESGATE U1+U2] Girando para a abertura detectada!")# Exibe no terminal
                await girar_giroscopio(90 * mult, cfg_saida["vel_giro"])# Aponta diretamente para o vão
            else:# Caso contrário, gira num ângulo parcial padrão
                await girar_giroscopio(# Executa rotação de desvio
                    cfg_saida["angulo_giro_objeto"] * mult,# Ângulo de desvio configurado
                    cfg_saida["vel_giro"],# Velocidade do giro
                )# Termina comando do giroscópio
            continue# Reinicia a iteração da busca

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)# Move motor esquerdo na velocidade máxima
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)# Move motor direito na velocidade máxima
        await runloop.sleep_ms(20)# Pausa assíncrona de 20ms

# =========================================================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE MISSÃO / RESGATE
# =========================================================================================================
async def missao():# Corrotina principal para controlo e navegação na sala de resgate
    global coordenada_entrada, coordenada_saida, aberturas_encontradas# Declara uso de variáveis globais
    coordenada_entrada = None# Reseta o registo da porta de entrada
    coordenada_saida = None# Reseta o registo da porta de saída
    aberturas_encontradas = []# Esvazia o histórico de aberturas encontradas

    cfg = CFG_MISSAO# Carrega as configurações de missão para variável local acelerando o acesso
    incrementacao_muro = 0# Inicializa o contador de colisões consecutivas com muros
    paredes_encontradas = 0# Inicializa o contador total de paredes detetadas

    print("[SALA DE RESGATE] Iniciando busca...")# Exibe mensagem de início
    light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)# Mostra seta direcional no ecrã LED do Hub

    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"])# Cruza a entrada da sala
    atualizar_grid(30, 0)# Atualiza a posição teórica no grid cartesiano

    t_inicio = ticks_ms()# Marca o tempo inicial de entrada na sala em milissegundos
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000# Converte o tempo limite de segundos para milissegundos

    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms:# Executa enquanto não atingir o limite de 60s
        dist_frente_mm = distance_sensor.distance(s_frente)# Lê o sensor de distância frontal U1
        dist_tras_mm = distance_sensor.distance(s_tras)# Lê o sensor de distância traseiro/lateral U2
        c_esq = color_sensor.color(s_esq)# Lê a cor do sensor esquerdo
        c_dir = color_sensor.color(s_dir)# Lê a cor do sensor direito

        dist_u1_cm = (# Converte leitura do U1 para centímetros
            (dist_frente_mm / 10.0)# Divisão para conversão de mm para cm
            if (dist_frente_mm is not None and dist_frente_mm > 0)# Validação de leitura válida
            else None# Atribui Nulo se for inválida
        )# Fim da atribuição
        dist_u2_cm = (# Converte leitura do U2 para centímetros
            (dist_tras_mm / 10.0)# Divisão para conversão de mm para cm
            if (dist_tras_mm is not None and dist_tras_mm > 0)# Validação de leitura válida
            else None# Atribui Nulo se for inválida
        )# Fim da atribuição

        # ----------------------------------------------------------------------
        # A. MAPEAMENTO DA SALA: U1 + U2
        # ----------------------------------------------------------------------
        mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm)# Processa e regista o ambiente no mapa virtual

        # ----------------------------------------------------------------------
        # A1. SE A 2ª MARCAÇÃO (SAÍDA) FOR ENCONTRADA, VAI DIRETO A ELA
        # ----------------------------------------------------------------------
        if coordenada_saida is not None:# Se a saída foi identificada pelo mapeamento
            print(# Exibe notificação no terminal
                "[RESGATE] 2ª marcação (SAÍDA) localizada! Dirigindo-se"# Mensagem de estado
                " imediatamente..."# Continuação do texto
            )# Fim do print
            await parar_motores(100)# Pausa breve de 100ms
            await acao_saida(cfg["saida"])# Aciona a rotina de saída rápida
            light_matrix.clear()# Limpa o ecrã LED do Hub
            return# Termina a execução da corrotina de missão

        # ----------------------------------------------------------------------
        # B. RETORNO CASO ENCONTRE A LINHA DE SAÍDA ANTES DOS 60s
        # ----------------------------------------------------------------------
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:# Se cruzar a linha preta de saída
            print(# Notifica identificação visual da linha
                "[RESGATE] Linha de saída encontrada! Retornando ao"# Texto informativo
                " segue-linha..."# Texto informativo
            )# Fim do print
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Exibe seta a indicar saída
            await parar_motores(100)# Pausa de 100ms
            await avancar_motores(300, cfg["vel_frente_busca"])# Avança para ultrapassar a linha de contorno
            light_matrix.clear()# Desliga LEDs da matriz
            return# Encerra a missão e regressa ao ciclo principal do PID

        # ----------------------------------------------------------------------
        # C. VERIFICAÇÃO DE FITA PRATA
        # ----------------------------------------------------------------------
        if verificar_prata():# Se a fita prata de limite for detetada
            print("[RESGATE] Prata detectado! Meia-volta...")# Notifica a deteção
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)# Exibe indicador visual
            await recuar_motores(360, 250)# Recua para afastar da borda
            await girar_giroscopio(180, cfg["area_missao"]["vel_giro"])# Executa rotação de 180° para retornar
            continue# Reinicia a iteração da busca

        # ----------------------------------------------------------------------
        # D. DECISÃO DE GIRO NA PAREDE: U1 ISOLADO
        # ----------------------------------------------------------------------
        tem_parede_frente_u1 = (# Verifica se há bloqueio frontal
            dist_u1_cm is not None# Leitura válida em U1
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]# Proximidade menor que o limite
        )# Fim do teste lógico

        if tem_parede_frente_u1:# Se houver parede frontal detetada
            print("[RESGATE] Parede à frente detectada via U1 isolado!")# Imprime no terminal

            if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:# Se detetar cor limão na zona
                await acao_area_missao(cfg["area_missao"], "Limão")# Ativa manobra para área Limão
                continue# Avança para a próxima iteração
            elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]:# Se detetar cor fogo na zona
                await acao_area_missao(cfg["area_missao"], "Fogo")# Ativa manobra para área Fogo
                continue# Avança para a próxima iteração
            else:# Caso seja um muro cinzento/comum
                paredes_encontradas += 1# Incrementa o contador total de paredes
                print("[RESGATE] Parede acionada por U1! Total:", paredes_encontradas)# Exibe total acumulado

                mult = obter_mult_lado(cfg["muro"].get("lado_giro", "direita"))# Obtém multiplicador direcional

                if paredes_encontradas == 1:# Se for o primeiro muro detetado
                    print("[RESGATE] Parede 1! Efetuando giro de 90° para " + str(cfg["muro"]["lado_giro"]) + "...")# Notifica manobra
                    await mover_frente_por_tempo(# Toca o muro para alinhamento
                        cfg["muro"]["tempo_frente_ms"], cfg["muro"]["vel_frente"]# Duração e velocidade
                    )# Fim do comando
                    await parar_motores(cfg["muro"]["tempo_pausa_ms"])# Pausa temporizada
                    await recuar_motores(# Afasta do muro
                        cfg["muro"]["graus_recuo"], cfg["muro"]["vel_recuo"]# Graus e velocidade
                    )# Fim do recuo
                    await girar_giroscopio(90 * mult, cfg["muro"]["vel_giro"])# Realiza giro fixo de 90°
                    atualizar_grid(0, 30)# Atualiza a posição lógica no grid
                    continue# Reinicia o ciclo de varredura
                else:# Para colisões de muros subsequentes
                    incrementacao_muro = await acao_muro(# Executa escape angular incremental
                        cfg["muro"], incrementacao_muro# Passa parâmetros e índice atual
                    )# Atualiza o índice de incrementação
                    continue# Reinicia o ciclo de varredura

        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)# Mantém motor esquerdo em movimento
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)# Mantém motor direito em movimento
        await runloop.sleep_ms(20)# Pausa de 20ms para estabilização de leitura

    # --------------------------------------------------------------------------
    # E. FIM DOS 60s: EXECUTA SAÍDA RÁPIDA
    # --------------------------------------------------------------------------
    print("[RESGATE] 60 segundos esgotados! Executando saída rápida...")# Notifica fim do tempo limite
    await acao_saida(cfg["saida"])# Força o modo de saída rápida da área de resgate

# =========================================================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA
# =========================================================================================================
async def semiseguelinha(integral=0, erro_anterior=0):# Corrotina do algoritmo Semi-PID de transição
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):# Executa o número de ciclos definido na configuração
        if color_sensor.color(s_esq) == CFG_CORES["limao"]:# Se o sensor esquerdo detetar verde
            motor.run(m_dir, 0)# Imobiliza motor direito
            await motor.run_for_degrees(# Recua motor esquerdo para afastar da marca
                m_esq,# Motor afetado
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],# Graus de recuo
                -CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],# Velocidade negativa
            )# Fim do comando
        elif color_sensor.color(s_dir) == CFG_CORES["limao"]:# Se o sensor direito detetar verde
            motor.run(m_esq, 0)# Imobiliza motor esquerdo
            await motor.run_for_degrees(# Recua motor direito para afastar da marca
                m_dir,# Motor afetado
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],# Graus de recuo
                CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],# Velocidade
            )# Fim do comando
        else:# Caso continue sobre a pista normal
            valor_esq = color_sensor.reflection(s_esq)# Leitura de reflexão esquerda
            valor_dir = color_sensor.reflection(s_dir)# Leitura de reflexão direita
            erro = valor_esq - valor_dir# Cálculo da diferença do erro de alinhamento

            if (# Se o erro estiver dentro da margem de tolerância definida
                -CFG_SEMI_SEGUE_LINHA["limiar_erro"]# Limiar negativo
                < erro# Valor do erro
                < CFG_SEMI_SEGUE_LINHA["limiar_erro"]# Limiar positivo
            ):# Avança em reta simples
                motor.run(m_esq, -CFG_SEMI_SEGUE_LINHA["vel_branco"])# Motor esquerdo em marcha constante
                motor.run(m_dir, CFG_SEMI_SEGUE_LINHA["vel_branco"])# Motor direito em marcha constante
            else:# Caso haja erro relevante, executa o cálculo do PID
                integral = clamp(# Acumula o erro integral com limitação de intervalo
                    integral + erro,# Soma do erro atual
                    -CFG_SEMI_SEGUE_LINHA["max_integral"],# Limite inferior
                    CFG_SEMI_SEGUE_LINHA["max_integral"],# Limite superior
                )# Fim do clamp
                derivada = erro - erro_anterior# Cálculo do termo derivativo (taxa de variação)
                correcao = CFG_GERAL["ganho_extra"] * (# Cálculo da correção ponderada do PID
                    CFG_SEMI_SEGUE_LINHA["controle_brusco"] * erro# Proporcional
                    + CFG_SEMI_SEGUE_LINHA["ajuste_fino"] * integral# Integral
                    + CFG_SEMI_SEGUE_LINHA["freio"] * derivada# Derivativo
                )# Fim da fórmula do PID
                erro_anterior = erro# Armazena erro atual para o próximo ciclo

                vel_esq = clamp(# Aplica correção com limite de segurança no motor esquerdo
                    CFG_GERAL["sentido_global"]# Orientação
                    * CFG_SEMI_SEGUE_LINHA["vel_base"]# Velocidade base
                    + correcao,# Adiciona sinal de correção
                    -CFG_SEMI_SEGUE_LINHA["max_power"],# Potência mínima
                    CFG_SEMI_SEGUE_LINHA["max_power"],# Potência máxima
                )# Fim clamp esquerdo
                vel_dir = clamp(# Aplica correção com limite de segurança no motor direito
                    CFG_GERAL["sentido_global"]# Orientação
                    * CFG_SEMI_SEGUE_LINHA["vel_base"]# Velocidade base
                    - correcao,# Subtrai sinal de correção
                    -CFG_SEMI_SEGUE_LINHA["max_power"],# Potência mínima
                    CFG_SEMI_SEGUE_LINHA["max_power"],# Potência máxima
                )# Fim clamp direito

                motor.run(m_esq, -int(vel_esq))# Atualiza velocidade do motor esquerdo
                motor.run(m_dir, int(vel_dir))# Atualiza velocidade do motor direito

        await runloop.sleep_ms(50)# Intervalo de 50ms por iteração do semi-PID
    await parar_motores()# Desliga motores ao concluir todas as iterações do semi-PID

def beep_inicializacao():# Função de aviso sonoro do sistema
    try:# Tenta emitir bipes no hardware
        hub.sound.beep(8, 2)# Emite o primeiro sinal sonoro (frequência 8, duração 2)
        runloop.sleep_ms(100)# Pausa de 100ms
        hub.sound.beep(1, 3)# Emite o segundo sinal sonoro (frequência 1, duração 3)
    except:# Ignora se houver falha de hardware no som
        pass# Continua a execução sem interrupções
    print("[SISTEMA] Robô Inicializado.")# Exibe notificação de robô pronto no terminal

# =========================================================================================================
# 7. FUNÇÃO PRINCIPAL (LOOP CONTÍNUO E MÁQUINA DE ESTADOS)
# =========================================================================================================
async def main(integral=0, erro_anterior=0, run_white=False):# Corrotina principal do robô
    light_matrix.clear()# Apaga todos os LEDs da matriz visual do Hub
    beep_inicializacao()# Executa a rotina de som de arranque

    while True:# Ciclo de controlo contínuo do robô (Máquina de Estados)
        dist_frente_mm = distance_sensor.distance(s_frente)# Lê distância frontal do ultrassónico em mm
        c_esq = color_sensor.color(s_esq)# Lê identificação da cor no sensor esquerdo
        c_dir = color_sensor.color(s_dir)# Lê identificação da cor no sensor direito

        dist_u1_cm = (# Converte valor lido em U1 para centímetros
            (dist_frente_mm / 10.0)# Divisão para conversão de unidades
            if (dist_frente_mm is not None and dist_frente_mm > 0)# Validação de dados do sensor
            else None# Nulo se inválido
        )# Fim da conversão

        # ----------------------------------------------------------------------
        # ESTADO 1: PARAGEM NO FOGO (FIM DE PERCURSO)
        # ----------------------------------------------------------------------
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]:# Se ambos os sensores detetarem vermelho
            light_matrix.show_image(light_matrix.IMAGE_HEART)# Desenha um coração na matriz de LEDs
            await parar_motores()# Desliga a tração dos motores
            break# Encerra o ciclo principal e encerra a execução do robô

        # ----------------------------------------------------------------------
        # ESTADO 2: FITA PRATA (ENTRADA NA SALA DE RESGATE)
        # ----------------------------------------------------------------------
        elif verificar_prata():# Se a fita prata for identificada pelos sensores
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NE)# Exibe ícone indicador no Hub
            await missao()# Transfere o controlo para o módulo da Sala de Missão
            light_matrix.clear()# Limpa o ecrã após o retorno da missão

        # ----------------------------------------------------------------------
        # ESTADO 3: OBJETO / OBSTÁCULO NA PISTA
        # ----------------------------------------------------------------------
        elif (# Verifica se existe um obstáculo no caminho do robô
            dist_u1_cm is not None# Valida presença de leitura em cm
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]# Proximidade menor que o limite de parede
        ) or (# OU...
            dist_frente_mm is not None# Valida leitura em mm
            and 0 < dist_frente_mm < CFG_OBJETO["distancia_minima_mm"]# Proximidade menor que a distância de obstáculo
        ):# Inicia desvio do obstáculo
            print("[PISTA] Objeto detectado por U1. Efetuando desvio...")# Notifica no terminal
            light_matrix.show_image(light_matrix.IMAGE_SURPRISED)# Exibe imagem surpresa na matriz LED

            cfg_obs = CFG_OBJETO# Carrega parâmetros de desvio de obstáculo
            vel_a = cfg_obs["vel_avanco"]# Atribui velocidade de avanço
            vel_g = cfg_obs["vel_giro"]# Atribui velocidade de giro
            mult = obter_mult_lado(cfg_obs.get("lado_desvio", "direita"))# Determina direção do contorno

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)# Recua motor direito
            await motor.run_for_degrees(# Recua motor esquerdo em simultâneo
                m_esq, cfg_obs["graus_recuo_inicial"], vel_a# Graus e velocidade
            )# Fim do recuo inicial
            await girar_giroscopio(90 * mult, vel_g)# Gira 90° para sair da direção da linha

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)# Avança motor direito na lateral
            await motor.run_for_degrees(# Avança motor esquerdo em simultâneo
                m_esq, cfg_obs["graus_frente_1"], -vel_a# Graus e velocidade
            )# Fim do avanço lateral
            await girar_giroscopio(-90 * mult, vel_g)# Gira -90° para alinhar paralelamente ao obstáculo

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_2"], vel_a)# Avança motor direito a ultrapassar objeto
            await motor.run_for_degrees(# Avança motor esquerdo em simultâneo
                m_esq, cfg_obs["graus_frente_2"], -vel_a# Graus e velocidade
            )# Fim da Ultrapassagem
            await girar_giroscopio(-90 * mult, vel_g)# Gira -90° apontando de volta para a pista

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_3"], vel_a)# Avança motor direito de regresso
            await motor.run_for_degrees(# Avança motor esquerdo de regresso
                m_esq, cfg_obs["graus_frente_3"], -vel_a# Graus e velocidade
            )# Fim do regresso à linha
            await girar_giroscopio(90 * mult, vel_g)# Gira 90° alinhando com a orientação original da linha

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)# Ajuste fino de recuo no motor direito
            await motor.run_for_degrees(# Ajuste fino de recuo no motor esquerdo
                m_esq, cfg_obs["graus_recuo_final"], vel_a# Graus e velocidade
            )# Fim do alinhamento final

            integral = 0# Reseta o erro acumulado da integral do PID
            erro_anterior = 0# Reseta o registo do erro derivativo anterior
            light_matrix.clear()# Limpa o visor de LED

        # ----------------------------------------------------------------------
        # ESTADO 4: MARCADORES LIMÃO / VERDE (CRUZAMENTOS E MANOBRAS)
        # ----------------------------------------------------------------------
        elif c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:# Se detetar marcador verde em algum sensor
            cfg_v = CFG_LIMAO# Carrega as configurações de curva/verde
            motor.run_for_degrees(# Avança motor direito ligeiramente para confirmação
                m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"]# Graus e velocidade
            )# Fim do avanço direito
            await motor.run_for_degrees(# Avança motor esquerdo em simultâneo
                m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"]# Graus e velocidade
            )# Fim do avanço de confirmação

            c_esq_confirma = color_sensor.color(s_esq)# Lê novamente a cor no sensor esquerdo
            c_dir_confirma = color_sensor.color(s_dir)# Lê novamente a cor no sensor direito

            # Caso 4.1: Verde Duplo (Inversão de sentido / Meia-Volta)
            if (# Se a leitura confirmada indicar verde nos dois sensores
                c_esq_confirma == CFG_CORES["limao"]# Esquerda confirmada verde
                and c_dir_confirma == CFG_CORES["limao"]# Direita confirmada verde
            ) or (c_esq == CFG_CORES["limao"] and c_dir == CFG_CORES["limao"]):# Ou se a primeira leitura já era verde duplo
                light_matrix.show_image(light_matrix.IMAGE_ARROW_N)# Aponta seta para cima no Hub
                motor.run_for_degrees(# Recua motor direito antes da rotação
                    m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"]# Graus e velocidade
                )# Fim recuo direito
                await motor.run_for_degrees(# Recua motor esquerdo em simultâneo
                    m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"]# Graus e velocidade
                )# Fim recuo esquerdo
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])# Realiza giro de 180°
                light_matrix.clear()# Limpa ecrã LED

            # Caso 4.2: Verde Simples na Esquerda (Curva de 90° à Esquerda)
            elif c_esq == CFG_CORES["limao"] or c_esq_confirma == CFG_CORES["limao"]:# Se apenas a esquerda for verde
                light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Exibe seta apontada para a esquerda
                motor.run_for_degrees(# Avança motor direito para cruzar a intersecção
                    m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]# Graus e velocidade
                )# Fim avanço direito
                await motor.run_for_degrees(# Avança motor esquerdo em simultâneo
                    m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]# Graus e velocidade
                )# Fim avanço esquerdo
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])# Realiza rotação de -90° à esquerda
                light_matrix.clear()# Limpa matriz LED

            # Caso 4.3: Verde Simples na Direita (Curva de 90° à Direita)
            elif c_dir == CFG_CORES["limao"] or c_dir_confirma == CFG_CORES["limao"]:# Se apenas a direita for verde
                light_matrix.show_image(light_matrix.IMAGE_ARROW_W)# Exibe seta apontada para a direita
                motor.run_for_degrees(# Avança motor direito para cruzar a intersecção
                    m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]# Graus e velocidade
                )# Fim avanço direito
                await motor.run_for_degrees(# Avança motor esquerdo em simultâneo
                    m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]# Graus e velocidade
                )# Fim avanço esquerdo
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])# Realiza rotação de 90° à direita
                light_matrix.clear()# Limpa matriz LED

        # ----------------------------------------------------------------------
        # ESTADO 5: PRETO / PRETO (CRUZAMENTO EM T OU CRUZ)
        # ----------------------------------------------------------------------
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:# Se ambos os sensores virem a linha preta
            light_matrix.show_image(light_matrix.IMAGE_YES)# Mostra marca de validação na matriz de LED
            cfg_p = CFG_PRETO_PRETO# Carrega parâmetros de cruzamento
            motor.run_for_time(# Move motor direito por tempo fixo
                m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"]# Tempo em ms e velocidade
            )# Fim impulso direito
            await motor.run_for_time(# Move motor esquerdo simultaneamente por tempo fixo
                m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"]# Tempo em ms e velocidade
            )# Fim impulso esquerdo

            limite = CFG_CORES["limite_reflexao_cruzamento"]# Carrega o limite de refletividade do branco
            while (# Mantém avanço reto enquanto os dois sensores continuarem a ver o fundo branco
                color_sensor.reflection(s_dir) > limite# Reflexão do sensor direito acima do limite
                and color_sensor.reflection(s_esq) > limite# Reflexão do sensor esquerdo acima do limite
            ):# Ciclo de passagem do cruzamento
                motor.run(m_dir, -cfg_p["vel_frente_dir"])# Força movimento contúnior do motor direito
                motor.run(m_esq, cfg_p["vel_frente_esq"])# Força movimento contínuo do motor esquerdo
            await semiseguelinha()# Executa o semi-PID para estabilizar na linha após o cruzamento
            light_matrix.clear()# Apaga matriz LED

        # ----------------------------------------------------------------------
        # ESTADO 6: SEGUIDOR DE LINHA PRINCIPAL (CONTROLO PID)
        # ----------------------------------------------------------------------
        else:# Caso geral: seguimento normal da linha preta sobre fundo branco
            valor_esq = color_sensor.reflection(s_esq)# Lê refletividade luminosa do sensor esquerdo
            valor_dir = color_sensor.reflection(s_dir)# Lê refletividade luminosa do sensor direito
            erro = valor_esq - valor_dir# Calcula o erro diferencial de alinhamento sobre a linha
            cfg_segue_linha = CFG_SEGUE_LINHA# Carrega atalho para as configurações do PID principal

            if (# Verifica se o erro está dentro do limiar de linha reta
                -cfg_segue_linha["limiar_erro"]# Limiar inferior
                < erro# Valor atual do erro
                < cfg_segue_linha["limiar_erro"]# Limiar superior
            ):# Se estiver perfeitamente centrado
                motor.run(m_dir, cfg_segue_linha["vel_branco"])# Avança motor direito à velocidade de reta
                motor.run(m_esq, -cfg_segue_linha["vel_branco"])# Avança motor esquerdo à velocidade de reta
                run_white = True# Define a flag de marcha em piso branco como verdadeira
            else:# Caso haja desvio em relação ao centro da linha
                run_white = False# Desativa a flag de marcha reta
                if abs(erro) > 65:# Para erros muito elevados (curvas acentuadas / 90°)
                    vel_base_atual = 0# Reduz a velocidade de avanço a zero para girar sobre o próprio eixo
                elif abs(erro) > 35:# Para erros médios (curvas moderadas)
                    vel_base_atual = 100# Reduz a velocidade base para 100
                else:# Para pequenos erros
                    vel_base_atual = cfg_segue_linha["vel_base"]# Mantém a velocidade cruzeiro normal

                integral = clamp(# Calcula o termo integral acumulado com travão anti-windup
                    integral + erro,# Soma o erro atual ao acumulador
                    -cfg_segue_linha["max_integral"],# Limite mínimo
                    cfg_segue_linha["max_integral"],# Limite máximo
                )# Fim clamp integral
                derivada = erro - erro_anterior# Calcula a variação do erro (termo derivativo)
                correcao = CFG_GERAL["ganho_extra"] * (# Calcula o valor total do sinal de correção PID
                    cfg_segue_linha["controle_brusco"] * erro# Parcela Proporcional (Kp * erro)
                    + cfg_segue_linha["ajuste_fino"] * integral# Parcela Integral (Ki * integral)
                    + cfg_segue_linha["freio"] * derivada# Parcela Derivativa (Kd * derivada)
                )# Fim da equação do PID
                erro_anterior = erro# Guarda o erro atual para a derivada do próximo ciclo

                vel_esq = clamp(# Calcula e limita a velocidade do motor esquerdo
                    CFG_GERAL["sentido_global"] * vel_base_atual + correcao,# Soma a correção à velocidade base
                    -cfg_segue_linha["max_power"],# Limite mínimo de potência
                    cfg_segue_linha["max_power"],# Limite máximo de potência
                )# Fim clamp motor esquerdo
                vel_dir = clamp(# Calcula e limita a velocidade do motor direito
                    CFG_GERAL["sentido_global"] * vel_base_atual - correcao,# Subtrai a correção da velocidade base
                    -cfg_segue_linha["max_power"],# Limite mínimo de potência
                    cfg_segue_linha["max_power"],# Limite máximo de potência
                )# Fim clamp motor direito

                motor.run(m_esq, -int(vel_esq))# Aplica a velocidade calculada ao motor esquerdo
                motor.run(m_dir, int(vel_dir))# Aplica a velocidade calculada ao motor direito

        await runloop.sleep_ms(10)# Pausa de 10ms para permitir o agendamento de outras tarefas assíncronas

# =========================================================================================================
# EXECUÇÃO DO PROGRAMA
# =========================================================================================================
runloop.run(main())# Inicia o loop de execução assíncrona chamando a corrotina main(
