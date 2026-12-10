# ==============================================================================
# LINE FOLLOWER ROBOT
# ==============================================================================
import color            # Import the default color module.
import color_sensor    # Import the color sensor module.
import distance_sensor# Import the ultrasonic distance sensor module.
import hub            # Import the hardware hub module.
import math            # Import the standard math module.
import motor            # Import the motor control module.
import runloop        # Import the asynchronous task manager.
from hub import light_matrix, motion_sensor, port
from time import sleep, ticks_diff, ticks_ms, time

# ==============================================================================
# 1. CONFIGURATION AND PARAMETERS
# ==============================================================================

# This dictionary maps the physical ports to the motors and the sensors.
CFG_PORTAS = {
    "motor_esq": port.B,    # Set port B for the left motor.
    "motor_dir": port.A,    # Set port A for the right motor.
    "sensor_esq": port.D,    # Set port D for the left color sensor.
    "sensor_dir": port.C,    # Set port C for the right color sensor.
    "sensor_frente": port.F, # Set port F for the front ultrasonic sensor (U1).
    "sensor_tras": port.E,# Set port E for the rear ultrasonic sensor (U2).
}

# General mobility settings.
CFG_GERAL = {
    "sentido_global": 1,    # Set the forward direction (1 is normal, -1 is inverted).
    "ganho_extra": 1,        # Set the multiplier for the PID algorithm.
    "vel_padrao": 1000,    # Set the maximum motor speed.
    "vel_giro": 150,        # Set the default speed for gyro turns.
    "graus_por_cm": 20.4,    # Set the ratio of motor degrees to centimeters.
    "cor_cego": -1,        # Set the value for an unknown color.
}

# Grid mapping settings for the rescue room.
CFG_GRID = {
    "tamanho_celula_cm": 30.0, # Set the size of each grid block in centimeters.
    "coord_min": -2,        # Set the minimum coordinate limit.
    "coord_max": 2,            # Set the maximum coordinate limit.
}

# Sensor logic settings for the rescue room.
CFG_DECISAO_SENSORES = {
    "u1_limite_parede_cm": 10.0,# Set the minimum distance to detect a front wall (U1).
    "u2_limite_parede_cm": 15.0,# Set the minimum distance to map a side wall (U2).
    "u2_limite_abertura_cm": 100.0,# Set the minimum distance to identify an open door (U2).
}

# PID control settings for the main line follower.
CFG_SEGUE_LINHA = {
    "controle_brusco": 5.0,# Set the Proportional (Kp) gain.
    "ajuste_fino": 0.0,    # Set the Integral (Ki) gain.
    "freio": 0.1,            # Set the Derivative (Kd) gain.
    "max_power": 500,        # Set the maximum power for motor correction.
    "max_integral": 1000,    # Set the integral saturation limit.
    "vel_base": 500,        # Set the normal speed for the line follower.
    "vel_branco": 300,    # Set the speed when both sensors detect white.
    "limiar_erro": 0,        # Set the error tolerance.
}

# Simplified PID settings for post-intersection stabilization.
CFG_SEMI_SEGUE_LINHA = {
    "controle_brusco": 5.0,    # Set the reduced Proportional (Kp) gain.
    "ajuste_fino": 0.0,        # Set the reduced Integral (Ki) gain.
    "freio": 0.1,            # Set the reduced Derivative (Kd) gain.
    "max_power": 300,        # Set the maximum power for low-speed correction.
    "max_integral": 1000,    # Set the integral saturation limit.
    "vel_base": 300,        # Set the base speed for stabilization.
    "vel_branco": 120,        # Set the constant speed on white areas.
    "limiar_erro": 15,        # Set the tolerance to prevent sudden changes.
    "graus_correcao_limao": 50,# Set the motor degrees to correct a false green read.
    "vel_correcao_limao": 75,# Set the motor speed to correct a false green read.
}

# Settings for green (Limão) intersections.
CFG_LIMAO = {
    "graus_confirmacao": 20,    # Move forward to confirm the green color.
    "graus_recuo_duplo": 180,    # Move backward if the robot detects two green marks.
    "angulo_duplo": -180,        # Turn 180 degrees to reverse direction.
    "graus_avanco_simples": 300, # Move forward before a 90-degree turn.
    "angulo_esq": -85,        # Turn left.
    "angulo_dir": 85,            # Turn right.
    "vel_avanco": 250,        # Set the forward speed during the green maneuver.
    "vel_giro": 300,            # Set the turn speed during the green maneuver.
}

# Settings for black-to-black perpendicular intersections.
CFG_PRETO_PRETO = {
    "tempo_frente": 1000,    # Move forward for this time (ms) to cross the intersection.
    "vel_frente_dir": -180,    # Set the right motor speed during the crossing.
    "vel_frente_esq": -120,    # Set the left motor speed during the crossing.
    "iteracoes_semi_pid": 25,# Do the semi-PID loop this number of times.
}

# Settings to avoid obstacles on the track.
CFG_OBJETO = {
    "distancia_minima_mm": 100,    # Set the minimum distance to start obstacle avoidance.
    "lado_desvio": "esquerda",    # Go around the obstacle on this side.
    "lado_giro_curva": "direita",# Turn this way when you see black on the curve.
    "graus_frente_pos_preto": 150, # Move forward this many degrees after you see black.
    "graus_recuo_inicial": 180,    # Move backward when you detect the obstacle.
    "graus_frente_1": 790,        # Turn to move away from the line.
    "graus_frente_2": 1650,        # Move parallel to the obstacle.
    "graus_recuo_final": 180,    # Turn to align with the line again.
    "vel_giro": 150,            # Set the turn speed for obstacle avoidance.
    "vel_avanco": 250,            # Set the forward speed for obstacle avoidance.
}

# Navigation settings for the rescue room.
CFG_MISSAO = {
    "tempo_maximo_s": 60,    # Set the maximum time in the rescue room.
    "graus_entrada_sala": 900,# Move forward this many degrees to enter the room.
    "vel_frente_busca": 300,    # Set the search speed.
    "area_missao": {
        "vel_frente": 150,        # Set the approach speed.
        "tempo_frente_ms": 1000,# Move forward for this time (ms) in the mission area.
        "tempo_pausa_ms": 1000,    # Stop for this time (ms) in the mission area.
        "graus_recuo": 1000,    # Move backward after the mission task.
        "vel_recuo": 250,        # Set the backward speed.
        "lado_giro": "esquerda",# Turn this way after the mission task.
        "vel_giro": 100,        # Set the turn speed.
    },
    "muro": {
        "vel_frente": 100,        # Set the approach speed to the wall.
        "tempo_frente_ms": 1000,# Move forward when you detect a wall.
        "tempo_pausa_ms": 1000,    # Stop at the wall.
        "graus_recuo": 90,        # Move backward from the wall.
        "vel_recuo": 100,        # Set the backward speed.
        "angulo_base": 90,        # Turn this many degrees to escape the wall.
        "incremento": 30,        # Add this angle for each wall hit.
        "lado_giro": "direita",# Turn this way to escape the wall.
        "vel_giro": 80,            # Set the turn speed.
    },
    "saida": {
        "vel_maxima": 300,            # Set the speed to find the exit.
        "vel_giro": 150,                # Set the turn speed to find the exit.
        "distancia_objeto_mm": 100,    # Set the safety distance from objects.
        "graus_recuo_objeto": 300,    # Move backward if the exit path is blocked.
        "angulo_giro_objeto": 45,    # Turn this many degrees to avoid the block.
        "lado_giro_objeto": "esquerda", # Turn this way to escape the block.
        "limite_paredes_inversao": 3,# Set the number of walls to invert the turn.
    },
}

# Color calibration table.
CFG_CORES = {
    "preto": color.BLACK,            # Black object.
    "branco": color.WHITE,            # White object.
    "limao": color.GREEN,            # Green object.
    "fogo": color.RED,                # Red object.
    "prata_reflexao_min": 85,        # Minimum reflection for silver.
    "prata_rgbi_min": 850,            # Minimum RGBI intensity for silver.
    "limite_reflexao_cruzamento": 85,# Reflection limit to exit an intersection.
}

# ==============================================================================
# 2. GLOBAL VARIABLES
# ==============================================================================
m_esq = CFG_PORTAS["motor_esq"]
m_dir = CFG_PORTAS["motor_dir"]
s_esq = CFG_PORTAS["sensor_esq"]
s_dir = CFG_PORTAS["sensor_dir"]
s_frente = CFG_PORTAS["sensor_frente"]
s_tras = CFG_PORTAS["sensor_tras"]

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]

# Geometric mapping variables.
grid_x = 0.0                    # Set the real X position.
grid_y = 0.0                    # Set the real Y position.
heading_atual_deg = 0.0        # Set the current heading.
mapa_paredes = set()            # Store the wall coordinates.
aberturas_encontradas = []    # Store the open doors.
coordenada_entrada = None    # Store the entry coordinate.
coordenada_saida = None        # Store the exit coordinate.
tinha_parede_lateral = False    # Store the previous side wall status.

# ==============================================================================
# 3. HELPER FUNCTIONS AND MAPPING
# ==============================================================================
def clamp(val, min_val, max_val):
    # Keep the value between the minimum and the maximum limits.
    return max(min(val, max_val), min_val)

def obter_mult_lado(lado_str):
    # Get the multiplier for the direction.
    if isinstance(lado_str, str) and lado_str.strip().lower() == "esquerda":
        return -1
    return 1

def atualizar_grid_por_deslocamento(deslocamento_cm):
    # Update the Cartesian coordinates on the grid.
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
    # Record walls and doors on the grid.
    global mapa_paredes, aberturas_encontradas, coordenada_entrada, coordenada_saida, tinha_parede_lateral

    if dist_u1_cm is None or dist_u2_cm is None or dist_u1_cm <= 0 or dist_u2_cm <= 0:
        return

    tem_parede_frente = dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
    tem_parede_lateral = dist_u2_cm < CFG_DECISAO_SENSORES["u2_limite_parede_cm"]
    tem_abertura_lateral = dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]

    celula_atual = (int(round(grid_x)), int(round(grid_y)))

    if tem_parede_frente or tem_parede_lateral:
        if celula_atual not in mapa_paredes:
            mapa_paredes.add(celula_atual)
            print("[MAP] Wall detected at cell:", celula_atual)

    # Mark the door only if a wall was present before.
    if tem_abertura_lateral and tinha_parede_lateral:
        if celula_atual not in aberturas_encontradas:
            aberturas_encontradas.append(celula_atual)
            if len(aberturas_encontradas) == 1:
                coordenada_entrada = celula_atual
                print("[MAP] Entry mapped at:", coordenada_entrada)
            elif len(aberturas_encontradas) >= 2:
                coordenada_saida = celula_atual
                print("[MAP] Exit mapped at:", coordenada_saida)

    if tem_parede_lateral:
        tinha_parede_lateral = True
    elif tem_abertura_lateral:
        tinha_parede_lateral = False

def verificar_prata():
    # Check if the floor has a silver tape.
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
            print("[STATUS] Silver confirmed.")
            return True

    return False

def obter_yaw():
    # Get the yaw angle from the gyro.
    try:
        return float(motion_sensor.yaw_angle())
    except AttributeError:
        return float(motion_sensor.tilt_angles()[0]) / 10.0

async def girar_giroscopio(angulo_alvo, velocidade):
    # Turn the robot with the gyro sensor.
    global heading_atual_deg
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

    while abs(angulo_viajado) < abs(angulo_alvo):
        if ticks_diff(ticks_ms(), t_timeout) > 7000:
            print("[WARNING] Turn blocked. Task stopped.")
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
    heading_atual_deg = (heading_atual_deg + angulo_alvo) % 360
    await runloop.sleep_ms(50)

async def mover_frente_por_tempo(tempo_ms, velocidade):
    # Move the robot forward for a set time.
    cm_estimados = (velocidade / 100.0) * (tempo_ms / 1000.0) * 20.0
    motor.run(m_esq, velocidade * POLARIDADE_ESQ)
    motor.run(m_dir, velocidade * POLARIDADE_DIR)
    await runloop.sleep_ms(tempo_ms)
    atualizar_grid_por_deslocamento(cm_estimados)

async def parar_motores(tempo_ms=0):
    # Stop the motors.
    motor.run(m_esq, 0)
    motor.run(m_dir, 0)
    if tempo_ms > 0:
        await runloop.sleep_ms(tempo_ms)

async def recuar_motores(graus, velocidade):
    # Move the robot backward.
    cm_mov = graus / CFG_GERAL["graus_por_cm"]
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ)
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR)
    atualizar_grid_por_deslocamento(-cm_mov)

async def avancar_motores(graus, velocidade):
    # Move the robot forward.
    cm_mov = graus / CFG_GERAL["graus_por_cm"]
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ)
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR)
    atualizar_grid_por_deslocamento(cm_mov)

# ==============================================================================
# 4. MISSION TASKS
# ==============================================================================
async def acao_area_missao(cfg, cor_nome):
    # Do the task for the mission area.
    print("[MISSION] Area:", cor_nome)
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])
    await parar_motores(cfg["tempo_pausa_ms"])
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])

    mult = obter_mult_lado(cfg.get("lado_giro", "direita"))
    await girar_giroscopio(90 * mult, cfg["vel_giro"])

async def acao_muro(cfg, incrementacao_muro):
    # Do the task for the wall collision.
    angulo_giro = cfg["angulo_base"] + (cfg["incremento"] * incrementacao_muro)
    mult = obter_mult_lado(cfg.get("lado_giro", "direita"))

    print("[MISSION] Wall detected. Angle:", angulo_giro * mult)

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])
    await parar_motores(cfg["tempo_pausa_ms"])
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])
    return incrementacao_muro + 1

async def acao_saida(cfg_saida):
    # Find the exit from the room.
    global coordenada_saida
    print("[RESCUE] Start the fast exit route.")

    if coordenada_saida is not None:
        print("[RESCUE] Exit coordinate:", coordenada_saida)

    contador_paredes = 0# Count the blocked paths.

    while True:
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        # Move forward 180 degrees and stop when you find the exit line.
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            print("[RESCUE] Exit line found. Moving 180 degrees forward.")
            await avancar_motores(180, cfg_saida["vel_maxima"])
            await parar_motores()
            break

        dist_frente_mm = distance_sensor.distance(s_frente)
        dist_tras_mm = distance_sensor.distance(s_tras)

        dist_u1_cm = (dist_frente_mm / 10.0) if (dist_frente_mm is not None and dist_frente_mm > 0) else None
        dist_u2_cm = (dist_tras_mm / 10.0) if (dist_tras_mm is not None and dist_tras_mm > 0) else None

        mult = obter_mult_lado(cfg_saida.get("lado_giro_objeto", "direita"))

        # Avoid blocks in the exit route.
        if dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]:
            contador_paredes += 1
            await parar_motores()
            await recuar_motores(cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"])

            # Invert the turn direction if the wall limit is reached.
            if contador_paredes >= cfg_saida.get("limite_paredes_inversao", 999):
                print("[RESCUE] Wall limit reached. Turn to the other side.")
                mult = mult * -1

            if dist_u2_cm is not None and dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]:
                print("[RESCUE] Side door is free. Turn.")
                await girar_giroscopio(90 * mult, cfg_saida["vel_giro"])
            else:
                await girar_giroscopio(cfg_saida["angulo_giro_objeto"] * mult, cfg_saida["vel_giro"])
            continue

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)
        await runloop.sleep_ms(20)

# ==============================================================================
# 5. MAIN MISSION LOGIC
# ==============================================================================
async def missao():
    # Control the rescue room mission.
    global coordenada_entrada, coordenada_saida, aberturas_encontradas, grid_x, grid_y, heading_atual_deg, tinha_parede_lateral
    coordenada_entrada = None
    coordenada_saida = None
    aberturas_encontradas = []
    grid_x = 0.0
    grid_y = 0.0
    heading_atual_deg = 0.0
    tinha_parede_lateral = False

    cfg = CFG_MISSAO
    incrementacao_muro = 0
    paredes_encontradas = 0

    print("[RESCUE ROOM] Start the directional search.")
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

        # Map the environment.
        mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm)

        # Return to the line follower if you find the exit early.
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            print("[RESCUE] Exit line found. Return to line follower.")
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E)
            await parar_motores(100)
            await avancar_motores(300, cfg["vel_frente_busca"])
            light_matrix.clear()
            return

        # Check for silver tape.
        if verificar_prata():
            print("[RESCUE] Silver tape detected. Turn back.")
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)
            await recuar_motores(360, 250)
            await girar_giroscopio(180, cfg["area_missao"]["vel_giro"])
            continue

        # Check for green or red marks on the floor.
        if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
            await parar_motores(100)
            await acao_area_missao(cfg["area_missao"], "Green")
            continue
        elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]:
            await parar_motores(100)
            await acao_area_missao(cfg["area_missao"], "Red")
            continue

        # Check for a front wall.
        tem_parede_frente_u1 = dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]

        if tem_parede_frente_u1:
            print("[RESCUE] Front wall detected by U1.")
            paredes_encontradas += 1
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

        # Move the robot forward.
        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)
        atualizar_grid_por_deslocamento(0.2)
        await runloop.sleep_ms(20)

    print("[RESCUE] The time limit is over. Do the fast exit.")
    await acao_saida(cfg["saida"])

# ==============================================================================
# 6. LINE FOLLOWER FUNCTIONS
# ==============================================================================
async def semiseguelinha(integral=0, erro_anterior=0):
    # Align the robot after an intersection.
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
    # Play a sound to show that the system is ready.
    try:
        hub.sound.beep(8, 2)
        runloop.sleep_ms(100)
        hub.sound.beep(1, 3)
    except:
        pass
    print("[SYSTEM] Robot is ready.")

# ==============================================================================
# 7. MAIN FUNCTION
# ==============================================================================
async def main(integral=0, erro_anterior=0, run_white=False):
    # Start the main state machine loop.
    light_matrix.clear()
    beep_inicializacao()

    while True:
        dist_frente_mm = distance_sensor.distance(s_frente)
        c_esq = color_sensor.color(s_esq)
        c_dir = color_sensor.color(s_dir)

        dist_u1_cm = (dist_frente_mm / 10.0) if (dist_frente_mm is not None and dist_frente_mm > 0) else None

        # STATE 1: STOP AT RED TAPE
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]:
            light_matrix.show_image(light_matrix.IMAGE_HEART)
            await parar_motores()
            break

        # STATE 2: ENTER THE RESCUE ROOM AT SILVER TAPE
        elif verificar_prata():
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NE)
            await missao()
            light_matrix.clear()

        # STATE 3: AVOID THE OBSTACLE ON THE TRACK
        elif (dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]) or \
            (dist_frente_mm is not None and 0 < dist_frente_mm < CFG_OBJETO["distancia_minima_mm"]):
            print("[TRACK] Obstacle detected. Do the avoidance task.")
            light_matrix.show_image(light_matrix.IMAGE_SURPRISED)

            cfg_obs = CFG_OBJETO
            vel_a = cfg_obs["vel_avanco"]
            vel_g = cfg_obs["vel_giro"]
            mult = obter_mult_lado(cfg_obs.get("lado_desvio", "direita"))
            mult_curva = obter_mult_lado(cfg_obs.get("lado_giro_curva", "esquerda"))
            graus_pos_preto = cfg_obs.get("graus_frente_pos_preto", 150)

            # Step 1: Move backward.
            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_inicial"], vel_a)

            # Step 2: Turn 90 degrees away from the line.
            await girar_giroscopio(90 * mult, vel_g)

            # Step 3: Move forward.
            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_1"], -vel_a)

            # Step 4: Turn back to align parallel to the obstacle.
            await girar_giroscopio(-90 * mult, vel_g)

            # Step 5: Move forward and check for a curve.
            print("[TRACK] Move parallel to the obstacle.")
            motor.reset_relative_position(m_dir, 0)
            motor.reset_relative_position(m_esq, 0)

            encontrou_preto_frente2 = False

            while abs(motor.relative_position(m_dir)) < cfg_obs["graus_frente_2"]:
                motor.run(m_esq, vel_a * POLARIDADE_ESQ)
                motor.run(m_dir, vel_a * POLARIDADE_DIR)

                c_esq_obs = color_sensor.color(s_esq)
                c_dir_obs = color_sensor.color(s_dir)

                if c_esq_obs == CFG_CORES["preto"] and c_dir_obs == CFG_CORES["preto"]:
                    print("[TRACK] Black detected on the curve.")
                    await parar_motores(100)

                    # Move forward.
                    motor.run_for_degrees(m_dir, graus_pos_preto, vel_a)
                    await motor.run_for_degrees(m_esq, graus_pos_preto, -vel_a)

                    # Turn to the correct side.
                    await girar_giroscopio(90 * mult_curva, vel_g)

                    encontrou_preto_frente2 = True
                    break

                await runloop.sleep_ms(10)

            # If no black line is found on a straight track.
            if not encontrou_preto_frente2:
                # Turn to point back to the track.
                await girar_giroscopio(-90 * mult, vel_g)

                # Move forward until you read the black line.
                print("[TRACK] Return to the track.")
                while True:
                    motor.run(m_esq, vel_a * POLARIDADE_ESQ)
                    motor.run(m_dir, vel_a * POLARIDADE_DIR)

                    c_esq_obs = color_sensor.color(s_esq)
                    c_dir_obs = color_sensor.color(s_dir)

                    if c_esq_obs == CFG_CORES["preto"] and c_dir_obs == CFG_CORES["preto"]:
                        print("[TRACK] Black line found. Align the robot.")
                        await parar_motores(100)

                        # Move forward.
                        motor.run_for_degrees(m_dir, graus_pos_preto, vel_a)
                        await motor.run_for_degrees(m_esq, graus_pos_preto, -vel_a)
                        break

                    await runloop.sleep_ms(10)

                # Turn to align with the track direction.
                await girar_giroscopio(90 * mult, vel_g)

                # Do the final adjustment.
                motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)
                await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_final"], vel_a)

            integral = 0
            erro_anterior = 0
            light_matrix.clear()

        # STATE 4: GREEN MARKS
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

        # STATE 5: BLACK INTERSECTIONS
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

        # STATE 6: MAIN LINE FOLLOWER (PID)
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
# RUN THE PROGRAM
# ==============================================================================
runloop.run(main())
